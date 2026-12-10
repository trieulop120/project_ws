"""Bounded, transport-independent ingestion of observed robot telemetry."""

from collections import deque
from dataclasses import replace
from heapq import merge
from itertools import islice
import math
from threading import RLock
from uuid import uuid4

from .contract import (
    NSEC, AlignmentThresholds, Event, MapOdomBaseline, MissionContext, NavigationContext, PalletError, Sample, Source,
    Validity, difference, finite_number, quaternion_yaw, stamp_ns, wrap_degrees,
    wrap_radians,
)


_AGE_NS = {
    Source.PALLET: int(1.5 * NSEC),
    Source.COMPARISON: int(0.8 * NSEC),
    Source.MAP_ODOM: NSEC,
}
_ODOM_AGE_NS = int(0.5 * NSEC)
_AMCL_FUTURE_NS = int(1.25 * NSEC)  # Humble AMCL post-dates TF by its tolerance.
_SENSOR_FUTURE_NS = NSEC // 10
_PAUSED_PALLET = {'WAITING_FOR_SENSOR', 'AUTO_RECOVERING', 'RECOVERY'}
_COMPARISON_METHOD = 'map_base_tf_at_image_stamp'


def _text(value):
    return value if isinstance(value, str) and value else None


def _operation(value):
    return value if type(value) is int and value >= 0 else None


def _json_stamp(data):
    return stamp_ns(data.get('sec'), data.get('nanosec')) if isinstance(data, dict) else None


def _thresholds(data):
    if not isinstance(data, dict):
        return None
    groups = []
    for key in ('gate_acceptance', 'lock_abort'):
        fields = data.get(key)
        if not isinstance(fields, dict):
            return None
        lat, yaw = (finite_number(fields.get(unit)) for unit in ('lateral_cm', 'yaw_deg'))
        if lat is None or yaw is None or min(lat, yaw) < 0:
            return None
        groups.append(PalletError(lat, yaw))
    return AlignmentThresholds(*groups)


def _age_problem(stamp, now, max_age, future):
    if stamp is None or now <= 0:
        return 'invalid_stamp_or_clock'
    if stamp - now > future:
        return 'future_stamp'
    if now - stamp > max_age:
        return 'stale_source_stamp'
    return None


class PassiveCollector:
    def __init__(self, map_frame='map', odom_frame='odom', base_frame='base_footprint',
                 pallet_topic='/pallet_mission/status', capacity=2048):
        self.map_frame = map_frame
        self.odom_frame = odom_frame
        self.base_frame = base_frame
        self.pallet_topic = pallet_topic
        self._lock = RLock()
        self._samples = {source: deque(maxlen=capacity) for source in Source}
        self._events = deque(maxlen=capacity)
        self._segments = dict.fromkeys(Source, 0)
        self._sequence = 0
        self._cursor = 0
        self._evicted_through = 0
        self.stream_id = uuid4().hex
        self._sink = None
        self._baseline_provenance = None
        self._last_receive = None
        self._navigation = NavigationContext()
        self._epoch = None
        self._baseline = None
        self._owner = None
        self._ekf_endpoints = None
        self._last_tf_stamp = None
        self._last_tf_pose = None
        self._last_tf_receive = None
        self._odom = None
        self._odom_available = False
        self._odom_stamp = None
        self._amcl_stamp = None
        self._comparison_stamp = None
        self._aruco_status = None
        self._aruco_gap_ros_ns = None
        self._aruco_session = None
        self._retired_aruco_sessions = deque(maxlen=32)
        self._aruco_observation = None
        self._aruco_comparison_seq = None
        self._corrections = {}
        self._correction_highwater = 0
        self._correction_decision_stamp = None
        self._pallet_key = (None, None)
        self._pallet_phase = (None, None, None)
        self._pallet_seq = None
        self._pallet_revision = None
        self._pallet_sample_stamp = None
        self._pallet_producer_segment = None
        self._retired_pallet_sessions = deque(maxlen=32)
        self._missions = {}

    def samples(self, source):
        with self._lock:
            return tuple(self._samples[source])

    def events(self):
        with self._lock:
            return tuple(self._events)

    def attach_sink(self, sink):
        """Register one ordered, nonblocking observer. Existing history is live-only."""
        with self._lock:
            self._sink = sink

    def ingestion_fence(self):
        """Synchronize a lifecycle cutover with rows already entering the sink."""
        return self._lock

    def live_page(self, after=None, limit=64, stream_id=None):
        with self._lock:
            head, floor = self._cursor, self._evicted_through
            gap = None
            if stream_id is not None and stream_id != self.stream_id:
                gap, after = 'stream_reset', None
            if after is None:
                after = max(floor, head - limit)
            elif after < floor:
                gap, after = 'cursor_evicted', floor
            elif after > head:
                gap, after = 'cursor_ahead', max(floor, head - limit)
            streams = (*self._samples.values(), self._events)
            tails = []
            for rows in streams:
                if not rows or rows[-1].cursor <= after:
                    continue
                recent = []
                for row in reversed(rows):
                    if row.cursor <= after:
                        break
                    recent.append(row)
                tails.append(reversed(recent))
            items = tuple(islice(merge(*tails, key=lambda row: row.cursor), limit))
            next_cursor = items[-1].cursor if items else after
        return {'stream_id': self.stream_id, 'after': after, 'next_cursor': next_cursor,
                'head_cursor': head, 'has_more': next_cursor < head,
                'gap': {'reason': gap, 'retained_after': floor} if gap else None, 'items': items}

    def _retain(self, stream, row):
        if stream.maxlen and len(stream) == stream.maxlen:
            self._evicted_through = max(self._evicted_through, stream[0].cursor)
        stream.append(row)
        if self._sink is not None:
            self._sink(row)

    def latest(self, source, received):
        """Check staleness on read even when the publisher stops completely."""
        with self._lock:
            rows = self._samples[source]
            if not rows:
                return None
            row = rows[-1]
            if row.validity is Validity.INVALID:
                return row
            if (received.clock_domain != row.received.clock_domain
                    or received.ros_ns < row.received.ros_ns):
                return replace(row, validity=Validity.INVALID, reason='clock_changed', values=None)
            if (received.monotonic_ns - row.received.monotonic_ns > _AGE_NS[source]
                    or (source is Source.COMPARISON and
                        received.ros_ns - row.source_stamp_ns > _AGE_NS[source])):
                return replace(row, validity=Validity.INVALID, reason='stale_receive', values=None)
            return row

    def _event(self, kind, received, **metadata):
        self._cursor += 1
        self._retain(self._events, Event(kind, received, self._navigation, self._epoch, cursor=self._cursor,
                                        baseline=self._baseline_provenance, **metadata))

    def _sample(self, source, topic, received, validity, reason=None, **metadata):
        self._sequence += 1
        self._cursor += 1
        row = Sample(self._sequence, source, topic, validity, reason, received,
                     navigation=self._navigation, localization_epoch_id=self._epoch,
                     segment=self._segments[source], cursor=self._cursor,
                     baseline=self._baseline_provenance, **metadata)
        self._retain(self._samples[source], row)
        return row

    def _gap(self, source, topic, received, reason, **metadata):
        rows = self._samples[source]
        if rows and rows[-1].validity is not Validity.INVALID:
            self._segments[source] += 1
        elif rows and rows[-1].reason == reason and rows[-1].segment == self._segments[source]:
            return None
        return self._sample(source, topic, received, Validity.INVALID, reason, **metadata)

    def _reset_localization(self, received, reason, **tf_metadata):
        if self._epoch is not None:
            self._event('localization_epoch_ended', received, detail=reason)
        self._epoch = self._baseline = None
        self._baseline_provenance = None
        self._owner = None
        self._last_tf_stamp = self._last_tf_pose = self._last_tf_receive = None
        self._amcl_stamp = self._comparison_stamp = None
        self._aruco_gap_ros_ns = None
        row = self._gap(Source.MAP_ODOM, '/tf', received, reason, **tf_metadata)
        self._gap(Source.COMPARISON, '/aruco_b1/comparison', received, reason)
        return row

    def _begin(self, received, navigation):
        previous = self._last_receive
        if previous is not None:
            if received.monotonic_ns < previous.monotonic_ns:
                return False
            if (received.clock_domain != previous.clock_domain
                    or received.ros_ns < previous.ros_ns):
                self._reset_localization(received, 'clock_reset')
                self._gap(Source.PALLET, self.pallet_topic, received, 'clock_reset')
                self._odom = self._odom_stamp = self._aruco_status = None
                self._odom_available = False
                self._pallet_key = (None, None)
                self._pallet_phase = (None, None, None)
                self._pallet_seq = self._pallet_revision = self._pallet_sample_stamp = None
                self._pallet_producer_segment = None
                self._retired_pallet_sessions.clear()
                self._aruco_observation = self._aruco_comparison_seq = None
                self._correction_decision_stamp = None
                self._missions.clear()
        self._last_receive = received
        if navigation != self._navigation:
            if previous is not None:
                self._reset_localization(received, 'navigation_context_changed')
                self._gap(Source.PALLET, self.pallet_topic, received, 'navigation_context_changed')
            self._navigation = navigation
            self._missions.clear()
            self._event('navigation_context_changed', received)
        return True

    def _fresh_missions(self, received):
        return tuple(context for context in self._missions.values()
                     if received.monotonic_ns - context.received.monotonic_ns <= 2 * NSEC)

    def mission_status(self, topic, data, received, navigation):
        with self._lock:
            if self._begin(received, navigation):
                self._missions[topic] = MissionContext(
                    topic, _text(data.get('state')), _text(data.get('run_id')),
                    _text(data.get('supervisor_session_id')), _operation(data.get('operation_id')),
                    received)

    def pallet_status(self, data, received, navigation):
        with self._lock:
            if not self._begin(received, navigation):
                return None
            session = _text(data.get('session_id'))
            operation = _operation(data.get('operation_id'))
            old_session, old_operation = self._pallet_key
            if session is None:
                operation = None
            if session and (session in self._retired_pallet_sessions or (
                    session == old_session and old_operation is not None
                    and (operation is None or operation < old_operation))):
                return None
            if session and (session, operation) != self._pallet_key:
                if old_session and old_session != session:
                    self._retired_pallet_sessions.append(old_session)
                self._pallet_key = (session, operation)
                self._pallet_seq = self._pallet_revision = self._pallet_sample_stamp = None
                self._pallet_producer_segment = None
                self._segments[Source.PALLET] += 1
                self._pallet_phase = (None, None, None)
                self._event('pallet_operation_observed', received,
                            pallet_session_id=session, operation_id=operation)
            state = _text(data.get('state'))
            phase = _text(data.get('phase'))
            handling = _text(data.get('handling_status'))
            marker = (state, phase, handling)
            if marker != self._pallet_phase:
                self._pallet_phase = marker
                self._event('pallet_status_changed', received, pallet_session_id=session,
                            operation_id=operation, detail=' / '.join(filter(None, marker)))
            metadata = dict(pallet_session_id=session, operation_id=operation, state=state,
                            phase=phase, handling_status=handling, mode=_text(data.get('mode')),
                            missions_observed=self._fresh_missions(received))
            if 'analytics' in data:
                return self._pallet_with_provenance(data['analytics'], received, metadata)
            error = data.get('err')
            if state in _PAUSED_PALLET:
                return self._gap(Source.PALLET, self.pallet_topic, received,
                                 'controller_paused', **metadata)
            if state not in ('ALIGNING', 'INSERTING') or not isinstance(error, dict):
                return self._gap(Source.PALLET, self.pallet_topic, received,
                                 'no_pallet_error', **metadata)
            lateral = finite_number(error.get('lat_cm'))
            yaw = finite_number(error.get('yaw_deg'))
            if lateral is None and yaw is None:
                return self._gap(Source.PALLET, self.pallet_topic, received,
                                 'invalid_pallet_error', **metadata)
            values = PalletError(lateral, None if yaw is None else wrap_degrees(yaw))
            rows = self._samples[Source.PALLET]
            if (rows and rows[-1].validity is not Validity.INVALID
                    and received.monotonic_ns - rows[-1].received.monotonic_ns > _AGE_NS[Source.PALLET]):
                self._segments[Source.PALLET] += 1
            # The status heartbeat has neither a controller stamp nor a sample counter.
            return self._sample(Source.PALLET, self.pallet_topic, received, Validity.UNVERIFIED,
                                'controller_sample_provenance_missing', values=values, **metadata)

    def _pallet_with_provenance(self, block, received, metadata):
        source, topic = Source.PALLET, self.pallet_topic
        if not isinstance(block, dict) or block.get('version') != 1:
            return self._gap(source, topic, received, 'invalid_alignment_metadata', **metadata)
        seq, revision = _operation(block.get('sample_seq')), _operation(block.get('target_revision'))
        if ((self._pallet_seq is not None and seq is not None and seq < self._pallet_seq)
                or (self._pallet_revision is not None and revision is not None and revision < self._pallet_revision)):
            return None
        segment = _operation(block.get('sample_segment_id'))
        if segment is not None and self._pallet_producer_segment is not None:
            if segment < self._pallet_producer_segment:
                return None
            if segment > self._pallet_producer_segment:
                self._gap(source, topic, received, 'pallet_sample_segment_changed', **metadata)
        if segment is not None:
            self._pallet_producer_segment = segment
        if revision is not None and revision != self._pallet_revision:
            if self._pallet_revision is not None:
                self._segments[source] += 1
                self._event('pallet_target_changed', received,
                            pallet_session_id=metadata['pallet_session_id'], operation_id=metadata['operation_id'],
                            detail=str(revision))
            self._pallet_revision = revision
        stamp, tf_stamp = _json_stamp(block.get('sample_stamp')), _json_stamp(block.get('tf_stamp'))
        status_phase = metadata['phase']
        metadata.update(
            producer_session_id=metadata['pallet_session_id'], producer_sequence=seq,
            producer_segment_id=segment,
            target_revision=revision, source_stamp_ns=stamp, tf_stamp_ns=tf_stamp,
            frame_id=_text(block.get('frame_id')), child_frame_id=_text(block.get('base_frame_id')),
            phase=_text(block.get('phase')), thresholds=_thresholds(block.get('thresholds')),
            align_only=block.get('align_only') if type(block.get('align_only')) is bool else None)
        if block.get('valid') is False:
            if seq is not None:
                self._pallet_seq = seq
            return self._gap(source, topic, received,
                             _text(block.get('invalid_reason')) or 'controller_sample_unavailable', **metadata)
        if seq is not None and seq == self._pallet_seq:
            return None
        lat, yaw = finite_number(block.get('lateral_cm')), finite_number(block.get('yaw_deg'))
        if (block.get('valid') is not True or not seq or not revision or segment is None or lat is None or yaw is None
                or not metadata['pallet_session_id'] or metadata['operation_id'] is None
                or metadata['child_frame_id'] != self.base_frame or not metadata['frame_id']
                or not metadata['phase'] or metadata['thresholds'] is None):
            return self._gap(source, topic, received, 'invalid_alignment_metadata', **metadata)
        problem = _age_problem(stamp, received.ros_ns, _AGE_NS[source], _SENSOR_FUTURE_NS)
        max_tf_age = finite_number(block.get('tf_max_age_s'))
        if (problem or tf_stamp is None or max_tf_age is None or max_tf_age < 0
                or tf_stamp - stamp > _SENSOR_FUTURE_NS or stamp - tf_stamp > max_tf_age * NSEC):
            return self._gap(source, topic, received, problem or 'invalid_alignment_tf_stamp', **metadata)
        if self._pallet_sample_stamp is not None and stamp < self._pallet_sample_stamp:
            return None
        self._pallet_seq, self._pallet_sample_stamp = seq, stamp
        after = _text(block.get('phase_after_step'))
        if after and after == status_phase and after != metadata['phase']:
            self._event('pallet_phase_transition', received, source_stamp_ns=stamp,
                        pallet_session_id=metadata['pallet_session_id'], operation_id=metadata['operation_id'],
                        detail=f"{metadata['phase']} -> {after}")
        rows = self._samples[source]
        if (rows and rows[-1].validity is not Validity.INVALID and rows[-1].source_stamp_ns is not None
                and stamp - rows[-1].source_stamp_ns > _AGE_NS[source]):
            self._segments[source] += 1
        return self._sample(source, topic, received, Validity.VERIFIED,
                            values=PalletError(lat, wrap_degrees(yaw)), **metadata)

    def odometry(self, parent, child, stamp, x, y, quaternion, vx, vy, wz, received, navigation):
        with self._lock:
            if not self._begin(received, navigation):
                return
            if (parent, child) != (self.odom_frame, self.base_frame):
                self._odom_available = False
                return
            if _age_problem(stamp, received.ros_ns, _ODOM_AGE_NS, _SENSOR_FUTURE_NS):
                return
            if self._odom_stamp is not None and stamp <= self._odom_stamp:
                return
            self._odom_stamp = stamp
            yaw = quaternion_yaw(quaternion)
            x, y, vx, vy, wz = map(finite_number, (x, y, vx, vy, wz))
            if None in (x, y, yaw, vx, vy, wz):
                self._odom_available = False
                return
            speed, angular = math.hypot(vx, vy), abs(wz)
            if not math.isfinite(speed):
                self._odom_available = False
                return
            if self._odom is not None:
                old_stamp, old_received, old_x, old_y, old_yaw, old_speed, old_angular = self._odom
                dt = (stamp - old_stamp) / NSEC
                if received.monotonic_ns - old_received > 3 * NSEC:
                    self._reset_localization(received, 'odometry_continuity_unknown')
                elif (math.hypot(x - old_x, y - old_y) > 0.5 + dt * max(speed, old_speed)
                      or abs(wrap_radians(yaw - old_yaw)) > math.pi / 4 + dt * max(angular, old_angular)):
                    self._reset_localization(received, 'odometry_discontinuity')
            self._odom = (stamp, received.monotonic_ns, x, y, yaw, speed, angular)
            self._odom_available = True

    def amcl_pose(self, frame, stamp, x, y, quaternion, received, navigation):
        """Keep independent localization evidence, which may be latched at rest."""
        with self._lock:
            if not self._begin(received, navigation):
                return
            if (frame == self.map_frame and stamp is not None and received.ros_ns > 0
                    and stamp - received.ros_ns <= _SENSOR_FUTURE_NS
                    and finite_number(x) is not None and finite_number(y) is not None
                    and quaternion_yaw(quaternion) is not None):
                self._amcl_stamp = max(self._amcl_stamp or stamp, stamp)

    def map_odom(self, parent, child, stamp, x, y, quaternion, owner, received, navigation,
                 *, ekf_endpoints=None):
        if (parent, child) != (self.map_frame, self.odom_frame):
            return None
        with self._lock:
            if not self._begin(received, navigation):
                return None
            metadata = dict(source_stamp_ns=stamp, frame_id=parent, child_frame_id=child, owner=owner)
            if ekf_endpoints is not None:
                if self._ekf_endpoints is not None and ekf_endpoints != self._ekf_endpoints:
                    self._reset_localization(received, 'ekf_endpoint_changed')
                    self._odom = self._odom_stamp = None
                    self._odom_available = False
                self._ekf_endpoints = ekf_endpoints
                if len(ekf_endpoints) > 1:
                    return self._gap(Source.MAP_ODOM, '/tf', received, 'ekf_endpoint_ambiguous', **metadata)
            if owner.kind not in ('amcl', 'slam'):
                reason = owner.reason or 'tf_owner_unknown'
                if self._epoch is not None:
                    return self._reset_localization(received, reason, **metadata)
                return self._gap(Source.MAP_ODOM, '/tf', received, reason, **metadata)
            if self._owner is not None and owner != self._owner:
                reason = ('amcl_endpoint_changed' if self._owner.kind == owner.kind == 'amcl'
                          and self._owner.endpoint_id != owner.endpoint_id else 'tf_owner_changed')
                self._reset_localization(received, reason)
            future = _AMCL_FUTURE_NS if owner.kind == 'amcl' else _SENSOR_FUTURE_NS
            problem = _age_problem(stamp, received.ros_ns, _AGE_NS[Source.MAP_ODOM], future)
            if problem:
                return self._gap(Source.MAP_ODOM, '/tf', received, problem, **metadata)
            x, y = map(finite_number, (x, y))
            yaw = quaternion_yaw(quaternion)
            if None in (x, y, yaw):
                return self._gap(Source.MAP_ODOM, '/tf', received, 'invalid_transform', **metadata)
            if (not self._odom_available
                    or received.monotonic_ns - self._odom[1] > _ODOM_AGE_NS
                    or _age_problem(self._odom[0], received.ros_ns, _ODOM_AGE_NS, _SENSOR_FUTURE_NS)):
                return self._gap(Source.MAP_ODOM, '/tf', received, 'missing_or_stale_odometry', **metadata)
            if self._last_tf_receive is not None:
                elapsed = received.monotonic_ns - self._last_tf_receive
                if elapsed > 3 * NSEC:
                    self._reset_localization(received, 'tf_continuity_unknown')
                elif stamp < self._last_tf_stamp:
                    return None
                elif stamp == self._last_tf_stamp:
                    if (x, y, yaw) != self._last_tf_pose:
                        return self._reset_localization(received, 'conflicting_transform_stamp', **metadata)
                    return None
                elif elapsed > _AGE_NS[Source.MAP_ODOM]:
                    self._segments[Source.MAP_ODOM] += 1
            self._owner = owner
            if self._baseline is None:
                self._epoch = uuid4().hex
                self._baseline = (x, y, yaw, stamp, received)
                self._baseline_provenance = MapOdomBaseline(x, y, yaw, stamp, received, parent, child, owner)
                self._event('localization_epoch_started', received, source_stamp_ns=stamp,
                            detail=owner.kind)
            x0, y0, yaw0, baseline_stamp, baseline_receive = self._baseline
            values = difference(x - x0, y - y0, math.degrees(wrap_radians(yaw - yaw0)))
            if values is None:
                return self._gap(Source.MAP_ODOM, '/tf', received, 'invalid_difference', **metadata)
            self._last_tf_stamp, self._last_tf_pose = stamp, (x, y, yaw)
            self._last_tf_receive = received.monotonic_ns
            validity = Validity.VERIFIED if owner.verified else Validity.UNVERIFIED
            reason = None if owner.verified else owner.reason
            return self._sample(Source.MAP_ODOM, '/tf', received, validity, reason, values=values,
                                baseline_tf_stamp_ns=baseline_stamp, baseline_received=baseline_receive,
                                observed_amcl_pose_stamp_ns=self._amcl_stamp if owner.kind == 'amcl' else None,
                                missions_observed=self._fresh_missions(received),
                                **metadata)

    def aruco_status(self, data, received, navigation):
        with self._lock:
            if not self._begin(received, navigation):
                return
            if 'analytics' in data:
                block = data['analytics']
                if not self._accept_aruco_session(block, received):
                    return
                self._correction_status(block, received)
                metadata = self._observation_metadata(block, received)
                if metadata is not None and block.get('valid') is False:
                    self._gap(Source.COMPARISON, '/aruco_b1/comparison', received,
                              _text(block.get('invalid_reason')) or 'aruco_comparison_unavailable', **metadata)
                return
            state = data.get('state')
            status = (state, data.get('marker_detected') is True,
                      data.get('mission_detection_enabled') is True)
            if status != self._aruco_status:
                self._aruco_status = status
                if state in ('anchor_sent', 'amcl_ack', 'amcl_ack_timeout'):
                    self._event('aruco_' + state, received, detail='receive_time_only')
            if (state in ('mission_disabled', 'aruco_valid_amcl_tf_unavailable', 'waiting_image_time_tf',
                          'waiting_camera', 'searching', 'geometry_rejected', 'stale_image',
                          'marker_too_small', 'confirming')
                    or data.get('marker_detected') is False
                    or data.get('mission_detection_enabled') is False):
                self._aruco_gap_ros_ns = received.ros_ns
                self._gap(Source.COMPARISON, '/aruco_b1/comparison', received,
                          'aruco_comparison_unavailable')

    def _accept_aruco_session(self, block, received):
        if not isinstance(block, dict) or block.get('version') != 1:
            return False
        session = _text(block.get('producer_session_id'))
        if not session or session in self._retired_aruco_sessions:
            return False
        if session != self._aruco_session:
            if self._aruco_session is not None:
                self._retired_aruco_sessions.append(self._aruco_session)
                self._gap(Source.COMPARISON, '/aruco_b1/comparison', received, 'aruco_producer_restarted')
            self._aruco_session = session
            self._aruco_observation = self._aruco_comparison_seq = None
            self._comparison_stamp = self._aruco_gap_ros_ns = None
            self._corrections.clear()
            self._correction_highwater = 0
            self._correction_decision_stamp = None
        return True

    def _observation_metadata(self, block, received):
        seq = _operation(block.get('observation_seq'))
        segment = _operation(block.get('observation_segment_id'))
        if seq is None or segment is None or type(block.get('valid')) is not bool:
            return None
        previous = self._aruco_observation
        if previous is not None:
            previous_seq, previous_segment, previous_valid = previous
            if seq < previous_seq or segment < previous_segment:
                return None
            if seq == previous_seq and (segment, block['valid']) != (previous_segment, previous_valid):
                return None
            if segment > previous_segment:
                self._gap(Source.COMPARISON, '/aruco_b1/comparison', received, 'aruco_observation_segment_changed')
        self._aruco_observation = (seq, segment, block['valid'])
        return dict(
            producer_session_id=self._aruco_session, producer_sequence=seq, producer_segment_id=segment,
            source_stamp_ns=_json_stamp(block.get('image_stamp')), frame_id=_text(block.get('frame_id')),
            child_frame_id=_text(block.get('base_frame_id')), state=_text(block.get('observation_state')),
            comparison_method=_text(block.get('comparison_method')))

    def _correction_status(self, block, received):
        correction = block.get('correction')
        if isinstance(correction, dict):
            self._correction_attempt(correction, received)
        decision = block.get('correction_decision')
        if isinstance(decision, dict) and decision.get('state') == 'rejected':
            stamp = _json_stamp(decision.get('image_stamp'))
            if stamp is not None and stamp > (self._correction_decision_stamp or 0):
                self._correction_decision_stamp = stamp
                self._event('aruco_correction_rejected', received, source_stamp_ns=stamp,
                            producer_session_id=self._aruco_session, detail=_text(decision.get('reason')))

    def _correction_attempt(self, correction, received):
        attempt = _text(correction.get('attempt_id'))
        state = correction.get('state')
        if (not attempt or not attempt.isascii() or not attempt.isdecimal() or len(attempt) > 19
                or state not in ('requested', 'acknowledged', 'timeout', 'rejected')):
            return
        number = int(attempt)
        request = _json_stamp(correction.get('request_stamp'))
        ack = _json_stamp(correction.get('ack_stamp'))
        outcome = _json_stamp(correction.get('outcome_stamp'))
        if (request is None or request - received.ros_ns > _SENSOR_FUTURE_NS or number <= 0
                or (state != 'requested' and (outcome is None or not request <= outcome <= received.ros_ns + _SENSOR_FUTURE_NS))
                or (state == 'acknowledged' and (ack is None or ack > outcome + _SENSOR_FUTURE_NS))):
            return
        saved = self._corrections.get(number)
        if saved is None and number <= self._correction_highwater:
            return
        if saved is not None and saved != (request, 'requested'):
            return
        fields = dict(producer_session_id=self._aruco_session, correction_attempt_id=attempt,
                      request_stamp_ns=request, image_stamp_ns=_json_stamp(correction.get('image_stamp')),
                      initialpose_stamp_ns=_json_stamp(correction.get('initialpose_stamp')))
        if saved is None:
            self._correction_highwater = number
            self._corrections[number] = (request, 'requested')
            if len(self._corrections) > 128:
                del self._corrections[next(iter(self._corrections))]
            self._event('aruco_anchor_sent', received, source_stamp_ns=request, **fields)
        if state != 'requested':
            self._corrections[number] = (request, state)
            kinds = {'acknowledged': 'aruco_amcl_ack', 'timeout': 'aruco_amcl_ack_timeout',
                     'rejected': 'aruco_correction_rejected'}
            self._event(kinds[state], received, source_stamp_ns=outcome,
                        ack_stamp_ns=ack, outcome_stamp_ns=outcome, detail=_text(correction.get('reason')), **fields)

    def comparison(self, data, received, navigation):
        source, topic = Source.COMPARISON, '/aruco_b1/comparison'
        with self._lock:
            if not self._begin(received, navigation):
                return None
            stamp = _json_stamp(data.get('stamp'))
            metadata = dict(source_stamp_ns=stamp)
            modern = 'analytics' in data
            if modern:
                block = data['analytics']
                if not self._accept_aruco_session(block, received):
                    return None
                metadata = self._observation_metadata(block, received)
                if metadata is None:
                    return None
                if self._aruco_comparison_seq is not None and metadata['producer_sequence'] <= self._aruco_comparison_seq:
                    return None
                self._aruco_comparison_seq = metadata['producer_sequence']
                if block['valid'] is False:
                    return self._gap(source, topic, received,
                                     _text(block.get('invalid_reason')) or 'aruco_comparison_unavailable', **metadata)
                if (stamp != metadata['source_stamp_ns'] or metadata['frame_id'] != self.map_frame
                        or metadata['child_frame_id'] != self.base_frame or metadata['state'] != 'marker_valid'
                        or metadata['comparison_method'] != _COMPARISON_METHOD):
                    return self._gap(source, topic, received, 'invalid_comparison_metadata', **metadata)
            if stamp is not None and self._comparison_stamp is not None and stamp <= self._comparison_stamp:
                return None
            problem = _age_problem(stamp, received.ros_ns, _AGE_NS[source], _SENSOR_FUTURE_NS)
            if problem:
                return self._gap(source, topic, received, problem, **metadata)
            if self._comparison_stamp is not None and stamp - self._comparison_stamp > _AGE_NS[source]:
                self._segments[source] += 1
            self._comparison_stamp = stamp
            if not modern and self._aruco_gap_ros_ns is not None and stamp < self._aruco_gap_ros_ns:
                return self._gap(source, topic, received, 'comparison_precedes_aruco_gap', **metadata)
            if (self._epoch is None or self._owner.kind != 'amcl'
                    or self._samples[Source.MAP_ODOM][-1].validity is Validity.INVALID
                    or received.monotonic_ns - self._last_tf_receive > _AGE_NS[Source.MAP_ODOM]
                    or stamp < self._baseline[4].ros_ns):
                return self._gap(source, topic, received, 'amcl_tf_context_unavailable', **metadata)
            dx, dy, yaw, norm = (finite_number(data.get(key)) for key in
                                 ('delta_x', 'delta_y', 'delta_yaw', 'error_xy'))
            if None in (dx, dy, yaw, norm) or not math.isclose(math.hypot(dx, dy), norm, abs_tol=1e-8):
                return self._gap(source, topic, received, 'invalid_comparison', **metadata)
            values = difference(dx, dy, yaw)
            if values is None:
                return self._gap(source, topic, received, 'invalid_comparison', **metadata)
            # The bridge's edge evidence does not attest to the separate TF
            # lookup that the localizer performed at the image stamp.
            reason = ('comparison_tf_authority_unproven' if modern else 'comparison_frame_or_authority_unproven')
            return self._sample(source, topic, received, Validity.UNVERIFIED,
                                reason, values=values, owner=self._owner,
                                assumed_frame_id=None if modern else self.map_frame,
                                missions_observed=self._fresh_missions(received), **metadata)
