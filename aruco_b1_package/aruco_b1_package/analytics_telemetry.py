"""Observation and correction provenance for existing ArUco publications."""

from uuid import uuid4


COMPARISON_METHOD = 'map_base_tf_at_image_stamp'

STATUS_OBSERVATIONS = {
    'mission_disabled': ('detection_disabled', 'mission_gate_closed'),
    'waiting_camera': ('marker_unknown', 'camera_unavailable'),
    'waiting_camera_info': ('marker_unknown', 'camera_info_unavailable'),
    'waiting_image_time_tf': ('tf_unavailable', 'image_time_tf_unavailable'),
    'aruco_valid_amcl_tf_unavailable': ('tf_unavailable', 'reference_tf_unavailable'),
    'stale_image': ('marker_unknown', 'stale_image'),
    'timestamp_rejected': ('marker_unknown', 'timestamp_rejected'),
    'marker_too_small': ('marker_rejected', 'marker_too_small'),
    'geometry_rejected': ('marker_rejected', 'geometry_rejected'),
    'confirming': ('marker_confirming', 'confirmation_pending'),
}


def stamp_payload(stamp):
    return None if stamp is None else {'sec': stamp.sec, 'nanosec': stamp.nanosec}


def ns_payload(nanoseconds):
    sec, nanosec = divmod(nanoseconds, 1_000_000_000)
    return {'sec': sec, 'nanosec': nanosec}


class ArucoTelemetry:
    def __init__(self, frame_id, base_frame_id):
        self._session = uuid4().hex
        self._frame_id = frame_id
        self._base_frame_id = base_frame_id
        self._seq = 0
        self._segment = 0
        self._seen_marker = False
        self._observation = ('marker_unknown', 'no_observation', None)
        self._attempt_counter = 0
        self._correction = None
        self._decision = None

    def observe(self, state, reason=None, stamp=None):
        observation = (state, reason, stamp_payload(stamp))
        if observation == self._observation:
            return
        if self._observation[0] == 'marker_valid' and state != 'marker_valid':
            self._segment += 1
        self._seq += 1
        self._observation = observation

    def marker_seen(self):
        self._seen_marker = True

    def gate_cleared(self):
        self._seen_marker = False
        self.observe('detection_disabled', 'mission_gate_reset')

    def observe_status(self, state, stamp=None):
        if state == 'searching':
            self.observe('marker_lost' if self._seen_marker else 'marker_not_detected', 'no_marker', stamp)
        elif state in STATUS_OBSERVATIONS:
            self.observe(*STATUS_OBSERVATIONS[state], stamp)

    def request(self, image_stamp, request_ns, initialpose_stamp):
        self._attempt_counter += 1
        attempt_id = str(self._attempt_counter)
        self._decision = None
        self._correction = {
            'attempt_id': attempt_id, 'state': 'requested', 'reason': None,
            'image_stamp': stamp_payload(image_stamp), 'request_stamp': ns_payload(request_ns),
            'initialpose_stamp': stamp_payload(initialpose_stamp), 'ack_stamp': None,
            'outcome_stamp': None,
        }
        return attempt_id

    def finish(self, attempt_id, state, outcome_ns, *, ack_stamp=None, reason=None):
        current = self._correction
        if current is not None and current['attempt_id'] == attempt_id and current['state'] == 'requested':
            self._correction = {**current, 'state': state, 'reason': reason,
                                'ack_stamp': stamp_payload(ack_stamp), 'outcome_stamp': ns_payload(outcome_ns)}

    def decision(self, result, image_stamp):
        if result != 'anchor_sent':
            skipped = result in {'mission_disabled', 'observe_only', 'already_used_measurement', 'awaiting_amcl_ack',
                                 'retry_cooldown', 'already_aligned', 'cooldown'}
            self._decision = {'state': 'skipped' if skipped else 'rejected',
                              'reason': result, 'image_stamp': stamp_payload(image_stamp)}

    def snapshot(self):
        state, reason, image_stamp = self._observation
        return {
            'version': 1, 'producer_session_id': self._session,
            'observation_seq': self._seq, 'observation_segment_id': self._segment,
            'image_stamp': image_stamp, 'frame_id': self._frame_id, 'base_frame_id': self._base_frame_id,
            'observation_state': state, 'valid': state == 'marker_valid', 'invalid_reason': reason,
            'comparison_method': COMPARISON_METHOD, 'correction': self._correction,
            'correction_decision': self._decision,
        }
