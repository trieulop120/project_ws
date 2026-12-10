"""Observation of a completed controller evaluation, with no control inputs."""

import math


def stamp_payload(nanoseconds):
    if nanoseconds is None or nanoseconds <= 0:
        return None
    sec, nanosec = divmod(nanoseconds, 1_000_000_000)
    return {'sec': sec, 'nanosec': nanosec}


class AlignmentTelemetry:
    def __init__(self):
        self.tf_input = None
        self._sequence = 0
        self._segment = 0
        self._last_published = 0
        self._target = None
        self._revision = 0
        self._sample = None
        self._reason = 'not_evaluated'

    def _track_target(self, frame, base, line, params):
        if line is None or not all(math.isfinite(value) for value in (*line, params['face_offset_m'])):
            return None
        target = (frame, base, tuple(line), params['face_offset_m'])
        if target != self._target:
            self._target = target
            self._revision += 1
        return target

    def invalidate(self, reason):
        if self._sample is not None:
            self._segment += 1
        self._sample = None
        self._reason = reason

    def evaluated(self, identity, frame, base, line, params, pose, error, phase,
                  phase_after_step, sample_ns, tf_input, *, tf_max_age_s=None):
        target = self._track_target(frame, base, line, params)
        if tf_input is None:
            self.invalidate('tf_provenance_missing')
            return
        tf_ns, tf_frame, tf_child, q = tf_input
        age = (sample_ns - tf_ns) / 1_000_000_000
        lateral, yaw = error[0] * 100.0, math.degrees(error[1])
        if (target is None or not all(math.isfinite(v) for v in (*pose, *line, *error, lateral, yaw))
                or (tf_frame, tf_child) != (frame, base)
                or not all(math.isfinite(v) for v in q) or abs(math.hypot(*q) - 1) > 0.01):
            self.invalidate('invalid_controller_input')
            return
        max_age = params['tf_stale_s'] if tf_max_age_s is None else tf_max_age_s
        if (tf_ns <= 0 or sample_ns <= 0 or not math.isfinite(max_age)
                or not -0.1 <= age <= max_age):
            self.invalidate('invalid_tf_time')
            return
        self._sequence += 1
        self._sample = (identity, self._revision, {
            'sample_stamp': stamp_payload(sample_ns), 'tf_stamp': stamp_payload(tf_ns),
            'sample_segment_id': self._segment, 'tf_max_age_s': max_age,
            'lateral_cm': lateral, 'yaw_deg': yaw, 'phase': phase,
            'phase_after_step': phase_after_step, 'thresholds': self._thresholds(params),
        })

    @staticmethod
    def _thresholds(params):
        def threshold(name):
            value = params[name]
            return value if math.isfinite(value) and value >= 0 else None

        return {
            'gate_acceptance': {'lateral_cm': threshold('gate_lat_cm'), 'yaw_deg': threshold('gate_yaw_deg')},
            'lock_abort': {'lateral_cm': threshold('lock_lat_abort_cm'), 'yaw_deg': threshold('lock_yaw_abort_deg')},
        }

    def snapshot(self, identity, frame, base, line, params, active, waiting, phase, align_only):
        target = self._track_target(frame, base, line, params)
        sample = None
        reason = self._reason
        fresh = self._sequence > self._last_published
        if waiting:
            reason = 'tf_unavailable' if waiting == 'tf' else 'waiting_for_' + waiting
            self.invalidate(reason)
        elif self._sample is not None:
            session, revision, values = self._sample
            if target is None or session != identity or revision != self._revision:
                reason = 'target_or_operation_changed'
                self.invalidate(reason)
            elif active or fresh:
                sample = values
        if not active and not waiting:
            # Preserve the last real evaluation once if it just caused a pause,
            # lift or terminal transition. Subsequent heartbeats report a gap.
            self.invalidate('controller_inactive')
        result = {
            'version': 1, 'sample_seq': self._sequence, 'frame_id': frame,
            'sample_segment_id': self._segment, 'tf_max_age_s': None,
            'base_frame_id': base, 'valid': sample is not None,
            'invalid_reason': None if sample else reason,
            'sample_state': ('computed' if fresh else 'repeated') if sample else 'unavailable',
            'target_revision': self._revision, 'sample_stamp': None, 'tf_stamp': None,
            'lateral_cm': None, 'yaw_deg': None, 'phase': phase, 'phase_after_step': None,
            'align_only': align_only, 'thresholds': self._thresholds(params),
        }
        if sample is not None:
            result.update(sample)
            self._last_published = self._sequence
        return result
