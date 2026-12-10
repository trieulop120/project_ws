"""Producer payload and offline collector replay tests. No ROS nodes are started."""

from copy import deepcopy
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import numpy as np
from rclpy.clock import ClockType
from rclpy.time import Time

from amr_mission_manager.alignment_telemetry import AlignmentTelemetry, stamp_payload
from amr_mission_manager.pallet_mission_node import ApproachController, DEFAULTS, PalletMission
from aruco_b1_package.analytics_telemetry import ArucoTelemetry
from aruco_b1_package.aruco_b1_localizer_node import ArucoB1Localizer
from amr_web.analytics.collector import PassiveCollector
from amr_web.analytics.contract import NSEC, NavigationContext, Source, Validity, resolve_owner
from amr_web.analytics.ros_input import RosAnalyticsInput

from test_analytics import AMCL, IDENTITY, NAV, comparison_at, receive


FIXTURE = Path(__file__).parent / 'fixtures' / 'analytics_provenance_v1.jsonl'
LINE = (0.0, 0.0, 0.0)
IDENT = ('pallet-test', 7)
TF_TIME = 99_950_000_000


def ros_stamp(ns):
    return Time(nanoseconds=ns).to_msg()


def pallet_payload(controller, telemetry, *, line=LINE, frame='odom', state='INSERTING', waiting=''):
    phase = controller.phase if state in ('ALIGNING', 'INSERTING', 'AUTO_RECOVERING') else None
    return {'session_id': IDENT[0], 'operation_id': IDENT[1], 'state': state, 'phase': phase,
            'analytics': telemetry.snapshot(IDENT, frame, 'base_footprint', line, controller.p,
                                            phase is not None, waiting, controller.phase, controller.align_only)}


def evaluate(controller, telemetry, *, clock=100 * NSEC, line=LINE, frame='odom', pose=(-1, .012345, .021)):
    phase = controller.phase
    outcome = controller.step(clock / NSEC, pose, line, 0, True)
    telemetry.evaluated(IDENT, frame, 'base_footprint', line, controller.p, pose, controller.err,
                        phase, controller.phase, clock, (clock - 50_000_000, frame, 'base_footprint', IDENTITY))
    return outcome


def odom(collector, when, x=0.0, nav=NAV):
    now = receive(when)
    collector.odometry('odom', 'base_footprint', now.ros_ns, x, 0, IDENTITY, 0, 0, 0, now, nav)


def tf(collector, when, x=0.0, owner=AMCL, ekf=('ekf-a',), nav=NAV):
    now = receive(when)
    return collector.map_odom('map', 'odom', now.ros_ns + 900_000_000, x, 0, IDENTITY, owner, now, nav,
                              ekf_endpoints=ekf)


def aruco_payload(telemetry, when):
    data = comparison_at(when)
    telemetry.observe('marker_valid', stamp=ros_stamp(round(when * NSEC)))
    return data | {'analytics': telemetry.snapshot()}


class AlignmentProducerTests(unittest.TestCase):
    def test_start_gate_lock_and_heartbeat_share_sample_provenance(self):
        collector = PassiveCollector()
        params = DEFAULTS | {'gate_lat_cm': 2.5, 'gate_yaw_deg': 3.25,
                             'lock_lat_abort_cm': 5.0, 'lock_yaw_abort_deg': 6.5}
        controller = ApproachController(params, .65)
        controller._goto(controller.GATE, 99)
        telemetry = AlignmentTelemetry()
        initial = pallet_payload(controller, telemetry)
        self.assertFalse(initial['analytics']['valid'])
        self.assertIsNone(initial['analytics']['lateral_cm'])
        self.assertEqual(collector.pallet_status(initial, receive(99.9), NAV).validity, Validity.INVALID)

        outcome = evaluate(controller, telemetry)
        self.assertEqual(outcome, (0.0, 0.0, None, None))
        gate = pallet_payload(controller, telemetry)
        self.assertEqual((gate['analytics']['phase'], gate['phase']), ('GATE', 'LOCK'))
        row = collector.pallet_status(gate, receive(100.01), NAV)
        self.assertEqual((row.validity, row.source_stamp_ns, row.tf_stamp_ns),
                         (Validity.VERIFIED, 100 * NSEC, TF_TIME))
        self.assertAlmostEqual(row.values.lateral_cm, 1.2345)
        self.assertAlmostEqual(row.values.yaw_deg, -math.degrees(.021))
        self.assertEqual(row.thresholds.gate_acceptance.lateral_cm, 2.5)
        self.assertEqual(row.thresholds.lock_abort.yaw_deg, 6.5)
        self.assertEqual(collector.events()[-1].detail, 'GATE -> LOCK')
        heartbeat = pallet_payload(controller, telemetry)
        self.assertEqual(heartbeat['analytics']['sample_state'], 'repeated')
        self.assertIsNone(collector.pallet_status(heartbeat, receive(100.02), NAV))
        evaluate(controller, telemetry, clock=100_050_000_000)
        lock = collector.pallet_status(pallet_payload(controller, telemetry), receive(100.06), NAV)
        self.assertEqual((lock.phase, lock.producer_sequence), ('LOCK', row.producer_sequence + 1))

    def test_gap_recovery_target_and_frame_revision(self):
        collector = PassiveCollector()
        controller = ApproachController(DEFAULTS.copy(), .65)
        telemetry = AlignmentTelemetry()
        evaluate(controller, telemetry)
        first = collector.pallet_status(pallet_payload(controller, telemetry), receive(100.01), NAV)
        wait = pallet_payload(controller, telemetry, state='WAITING_FOR_SENSOR', waiting='tf')
        gap = collector.pallet_status(wait, receive(100.02), NAV)
        self.assertEqual(gap.reason, 'tf_unavailable')
        self.assertIsNone(collector.pallet_status(wait, receive(100.03), NAV))
        self.assertFalse(pallet_payload(controller, telemetry)['analytics']['valid'])
        evaluate(controller, telemetry, clock=100_050_000_000)
        recovered = collector.pallet_status(pallet_payload(controller, telemetry), receive(100.06), NAV)
        self.assertEqual(recovered.target_revision, first.target_revision)
        self.assertNotEqual(recovered.segment, first.segment)

        changed = (0.0, .02, 0.0)
        invalid_target = pallet_payload(controller, telemetry, line=changed)
        self.assertEqual(invalid_target['analytics']['invalid_reason'], 'target_or_operation_changed')
        collector.pallet_status(invalid_target, receive(100.07), NAV)
        evaluate(controller, telemetry, clock=100_100_000_000, line=changed)
        changed_row = collector.pallet_status(pallet_payload(controller, telemetry, line=changed), receive(100.11), NAV)
        self.assertEqual(changed_row.target_revision, first.target_revision + 1)
        recovering = pallet_payload(controller, telemetry, line=changed, state='STOPPED')
        self.assertFalse(recovering['analytics']['valid'])
        recovered = pallet_payload(controller, telemetry, line=changed)
        self.assertFalse(recovered['analytics']['valid'])
        evaluate(controller, telemetry, clock=100_150_000_000, line=changed, frame='map')
        mapped = collector.pallet_status(pallet_payload(controller, telemetry, line=changed, frame='map'), receive(100.16), NAV)
        self.assertEqual(mapped.target_revision, first.target_revision + 2)
        self.assertEqual(mapped.frame_id, 'map')

    def test_control_hook_pick_drop_retrieval_uses_the_actual_tf(self):
        for mode, retrieval, align_only in [('pick', False, False), ('drop', False, False),
                                             ('pick', True, False), ('retrieval_align', False, True)]:
            with self.subTest(mode=mode, retrieval=retrieval):
                fake = SimpleNamespace(
                    p=DEFAULTS.copy(), _session_id=IDENT[0], _operation_id=IDENT[1],
                    _alignment_telemetry=AlignmentTelemetry(), _line=LINE, _state='ALIGNING',
                    _mode=mode, _waiting_sensor='', _rack_trimmed=True, _phase_shown='ALIGN',
                    _retrieval_mode=retrieval, _retrieval_align_only=align_only, _retrieval_slot='B1',
                    _ctl=ApproachController(DEFAULTS.copy(), .65, align_only=align_only),
                    get_clock=lambda: SimpleNamespace(
                        now=lambda: Time(nanoseconds=100 * NSEC, clock_type=ClockType.ROS_TIME)),
                    _insertion_range_fresh=lambda _: True, _insertion_range_hold=lambda *args: False,
                    _insertion_echo_ready=lambda _: False, _retrieval_alignment_error=lambda _: None,
                    _halt=Mock(), _set_state=Mock(), _cmd=Mock(), get_logger=Mock(),
                )
                edge = TransformStamped()
                edge.header.frame_id, edge.child_frame_id = 'odom', 'base_footprint'
                edge.header.stamp = ros_stamp(TF_TIME)
                edge.transform.rotation.w = 1.0
                edge.transform.translation.x = -1.0
                fake.tf_buffer = SimpleNamespace(lookup_transform=lambda *args: edge)
                fake._tf_pose = lambda *args, **kwargs: PalletMission._tf_pose(fake, *args, **kwargs)
                fake._robot_pose = lambda frame: PalletMission._robot_pose(fake, frame)
                if align_only:
                    fake._ctl._goto('ALIGN', 99)
                    fake._ctl._wait_t0 = 98  # The real turn controller has finished settling.
                PalletMission._control(fake, 100)
                data = pallet_payload(fake._ctl, fake._alignment_telemetry, state='READY' if align_only else 'ALIGNING')
                self.assertTrue(data['analytics']['valid'])
                self.assertEqual(data['analytics']['tf_stamp'], stamp_payload(TF_TIME))
                self.assertEqual(data['analytics']['align_only'], align_only)
                if align_only:
                    fake._set_state.assert_called_once()
                    self.assertEqual(fake._set_state.call_args.args[0], 'READY')
                    self.assertEqual(data['analytics']['phase'], 'ALIGN')
                    fake._cmd.assert_not_called()

    def test_bad_alignment_data_cannot_fall_back_to_legacy_zero(self):
        controller = ApproachController(DEFAULTS.copy(), .65)
        telemetry = AlignmentTelemetry()
        evaluate(controller, telemetry)
        data = pallet_payload(controller, telemetry) | {'err': {'lat_cm': 0, 'yaw_deg': 0}}
        for replacement, reason in [({'lateral_cm': math.nan}, 'invalid_alignment_metadata'),
                                    ({'sample_stamp': {'sec': 120, 'nanosec': 0}}, 'future_stamp'),
                                    ({'tf_stamp': None}, 'invalid_alignment_tf_stamp')]:
            collector = PassiveCollector()
            broken = data | {'analytics': data['analytics'] | replacement}
            self.assertEqual(collector.pallet_status(broken, receive(100.01), NAV).reason, reason)
        row = PassiveCollector().pallet_status(data | {'analytics': None}, receive(100.01), NAV)
        self.assertIsNone(row.values)

    def test_producer_preserves_a_pallet_gap_even_if_status_is_missed(self):
        collector = PassiveCollector()
        controller = ApproachController(DEFAULTS.copy(), .65)
        telemetry = AlignmentTelemetry()
        evaluate(controller, telemetry)
        first = collector.pallet_status(pallet_payload(controller, telemetry), receive(100.01), NAV)
        telemetry.invalidate('tf_unavailable')
        evaluate(controller, telemetry, clock=100_050_000_000)
        after = collector.pallet_status(pallet_payload(controller, telemetry), receive(100.06), NAV)
        self.assertNotEqual(first.segment, after.segment)
        self.assertEqual(after.producer_segment_id, first.producer_segment_id + 1)
        self.assertEqual(after.target_revision, first.target_revision)


class ArucoProvenanceTests(unittest.TestCase):
    def setUp(self):
        self.collector = PassiveCollector()
        odom(self.collector, 100)
        tf(self.collector, 100)
        self.telemetry = ArucoTelemetry('map', 'base_footprint')

    def status(self, when, telemetry=None):
        self.collector.aruco_status({'analytics': (telemetry or self.telemetry).snapshot()}, receive(when), NAV)

    def test_comparison_at_two_hz_preserves_continuity_until_stale(self):
        samples = []
        for stamp in (100.0, 100.5, 101.4):
            odom(self.collector, stamp)
            tf(self.collector, stamp)
            payload = aruco_payload(self.telemetry, stamp)
            row = self.collector.comparison(payload, receive(stamp + .01), NAV)
            self.assertEqual(row.validity, Validity.UNVERIFIED)
            samples.append(row)
        self.assertEqual(samples[0].segment, samples[1].segment)
        self.assertNotEqual(samples[1].segment, samples[2].segment)

    def test_marker_loss_between_status_publications(self):
        telemetry = self.telemetry
        telemetry.observe_status('searching', ros_stamp(100 * NSEC))
        self.assertEqual(telemetry.snapshot()['observation_state'], 'marker_not_detected')
        telemetry.marker_seen()
        telemetry.observe_status('confirming', ros_stamp(100_020_000_000))
        self.assertEqual(telemetry.snapshot()['observation_state'], 'marker_confirming')
        before = aruco_payload(telemetry, 100.03)
        self.status(100.04)  # status precedes the comparison with the same observation sequence
        first = self.collector.comparison(before, receive(100.05), NAV)
        self.assertEqual(first.comparison_method, 'map_base_tf_at_image_stamp')
        telemetry.observe_status('searching', ros_stamp(100_060_000_000))
        self.assertEqual(telemetry.snapshot()['observation_state'], 'marker_lost')
        gap_status = deepcopy(telemetry.snapshot())
        # The loss status is throttled away by the producer. The next comparison still splits.
        second_payload = aruco_payload(telemetry, 100.07)
        second = self.collector.comparison(second_payload, receive(100.08), NAV)
        self.assertNotEqual(first.segment, second.segment)
        self.assertNotEqual(first.producer_segment_id, second.producer_segment_id)
        self.assertIsNone(self.collector.comparison(before, receive(100.09), NAV))
        self.collector.aruco_status({'analytics': gap_status}, receive(100.1), NAV)
        self.assertIs(self.collector.latest(Source.COMPARISON, receive(100.11)), second)
        telemetry.gate_cleared()
        self.status(100.12)
        self.assertEqual(self.collector.latest(Source.COMPARISON, receive(100.13)).state, 'detection_disabled')

    def test_actual_comparison_publication_and_tf_unavailable(self):
        pub = Mock()
        fake = SimpleNamespace(_analytics=self.telemetry, map_frame='map', base_frame='base_footprint',
                               matrix_tf=Mock(return_value=np.identity(4)), comparison_pub=pub, status=Mock())
        stamp = ros_stamp(100_100_000_000)
        ArucoB1Localizer._publish_comparison(fake, .03, -.04, .1, stamp)
        data = json.loads(pub.publish.call_args.args[0].data)
        self.assertEqual(data['stamp'], data['analytics']['image_stamp'])
        row = self.collector.comparison(data, receive(100.2), NAV)
        self.assertEqual(row.values.xy_cm, 5.0)
        fake.matrix_tf.side_effect = RuntimeError('no TF')
        ArucoB1Localizer._publish_comparison(fake, .03, -.04, .1, stamp)
        self.assertEqual(fake.status.call_args.kwargs['state'], 'aruco_valid_amcl_tf_unavailable')
        pub.publish.assert_called_once()

    def test_corrections_join_by_id_dedupe_terminal_and_keep_baseline(self):
        first = self.telemetry.request(ros_stamp(100 * NSEC), 100_100_000_000, ros_stamp(100 * NSEC))
        self.status(100.11)
        self.status(100.12)
        self.telemetry.finish(first, 'acknowledged', 100_200_000_000, ack_stamp=ros_stamp(100_090_000_000))
        self.status(100.21)
        self.status(100.22)
        second = self.telemetry.request(ros_stamp(100_300_000_000), 100_320_000_000, ros_stamp(100_310_000_000))
        self.status(100.33)
        self.telemetry.finish(second, 'timeout', 105_400_000_000, reason='amcl_ack_timeout')
        self.status(105.41)
        self.telemetry.finish(second, 'acknowledged', 105_420_000_000, ack_stamp=ros_stamp(105_410_000_000))
        self.status(105.43)
        late = deepcopy(self.telemetry.snapshot())
        late['correction'].update(state='acknowledged', ack_stamp={'sec': 105, 'nanosec': 450_000_000},
                                  outcome_stamp={'sec': 105, 'nanosec': 460_000_000})
        self.collector.aruco_status({'analytics': late}, receive(105.47), NAV)
        events = [evt for evt in self.collector.events() if evt.correction_attempt_id]
        self.assertEqual([(e.kind, e.correction_attempt_id) for e in events], [
            ('aruco_anchor_sent', first), ('aruco_amcl_ack', first),
            ('aruco_anchor_sent', second), ('aruco_amcl_ack_timeout', second)])
        self.assertLess(events[1].ack_stamp_ns, events[1].request_stamp_ns)  # Existing ACK source-stamp slack.
        self.assertEqual(events[0].localization_epoch_id, events[1].localization_epoch_id)

    def test_actual_ack_handler_keeps_the_original_acceptance_and_timeout(self):
        settings = {'anchor_ack_stamp_slack_s': .2, 'anchor_ack_xy_m': .12, 'anchor_ack_yaw_deg': 8.0,
                    'moving_anchor_retry_interval_s': 1.0, 'anchor_ack_timeout_s': 5.0,
                    'anchor_retry_interval_s': 2.0}
        fake = SimpleNamespace(
            _analytics=self.telemetry, map_frame='map', odom_frame='odom', base_frame='base_footprint',
            pending_amcl_ack=None, _check_pending_anchor=Mock(), matrix_tf=lambda *args: np.identity(4),
            get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=101 * NSEC)),
            get_parameter=lambda name: SimpleNamespace(value=settings[name]), get_logger=Mock(), status=Mock(),
        )
        stamp = ros_stamp(100 * NSEC)
        attempt = self.telemetry.request(stamp, 100_100_000_000, stamp)
        fake.pending_anchor = {'leg': 'fixture', 'sent_wall': 0.0, 'sent_ros': 100.1, 'placement': None,
                               'old_map_odom': (0, 0, 0), 'map_odom': (.05, 0, 0), 'bounded': True,
                               'analytics_attempt_id': attempt}
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', ros_stamp(100_200_000_000)
        msg.pose.pose.orientation.w = 1.0
        ArucoB1Localizer.on_amcl_pose(fake, msg)
        self.assertIsNotNone(fake.pending_anchor)
        self.assertEqual(self.telemetry.snapshot()['correction']['state'], 'requested')
        msg.pose.pose.position.x = .05
        sent = fake.pending_anchor.copy()
        ArucoB1Localizer.on_amcl_pose(fake, msg)
        self.assertIsNone(fake.pending_anchor)
        self.assertEqual(self.telemetry.snapshot()['correction']['state'], 'acknowledged')

        attempt = self.telemetry.request(stamp, 100_600_000_000, stamp)
        fake.pending_anchor = sent | {'analytics_attempt_id': attempt, 'sent_wall': 10.0}
        ArucoB1Localizer._check_pending_anchor(fake, 16.0)
        ArucoB1Localizer.on_amcl_pose(fake, msg)
        self.assertEqual(self.telemetry.snapshot()['correction']['state'], 'timeout')
        self.assertIsNone(self.telemetry.snapshot()['correction']['ack_stamp'])
        self.telemetry.decision('moving_too_fast_for_reset', msg.header.stamp)
        self.assertEqual(self.telemetry.snapshot()['correction_decision']['state'], 'rejected')

    def test_comparison_stamp_and_numbers_are_independently_validated(self):
        self.assertEqual(self.collector.comparison(
            aruco_payload(self.telemetry, 100.1) | {'delta_x': math.nan}, receive(100.2), NAV).reason,
            'invalid_comparison')
        payload = aruco_payload(self.telemetry, 100.3)
        payload['analytics']['image_stamp'] = {'sec': 100, 'nanosec': 310_000_000}
        self.assertEqual(self.collector.comparison(payload, receive(100.35), NAV).reason,
                         'invalid_comparison_metadata')
        row = self.collector.comparison(aruco_payload(self.telemetry, 102), receive(100.4), NAV)
        self.assertEqual(row.reason, 'future_stamp')

    def test_new_aruco_session_and_exact_frame_metadata(self):
        first = aruco_payload(self.telemetry, 100.01)
        a = self.collector.comparison(first, receive(100.02), NAV)
        other = ArucoTelemetry('map', 'base_footprint')
        b = self.collector.comparison(aruco_payload(other, 100.03), receive(100.04), NAV)
        self.assertNotEqual(a.producer_session_id, b.producer_session_id)
        self.assertIsNone(self.collector.comparison(first, receive(100.05), NAV))
        wire = aruco_payload(other, 100.06)
        wire['analytics']['frame_id'] = 'odom'
        self.assertEqual(self.collector.comparison(wire, receive(100.07), NAV).reason, 'invalid_comparison_metadata')


class LocalizationProvenanceTests(unittest.TestCase):
    def test_adapter_refreshes_discovery_at_observation_boundaries(self):
        def endpoint(name, gid):
            return SimpleNamespace(node_name=name, endpoint_gid=[gid])

        node = SimpleNamespace(get_clock=Mock(), resolve_topic_name=lambda topic: topic,
                               get_publishers_info_by_topic=Mock(side_effect=[
                                   [endpoint('amcl', 1), endpoint('ekf_filter_node', 2)],
                                   [endpoint('amcl', 3), endpoint('ekf_filter_node', 4)],
                                   [endpoint('amcl', 3), endpoint('slam_toolbox', 5)],
                               ]))
        adapter = RosAnalyticsInput(node, NavigationContext, 'map', 'base_footprint', '/pallet_mission/status')
        first = adapter._ownership(receive(100), NAV, None)
        self.assertEqual(first[0].endpoint_id, '01')
        self.assertFalse(first[0].verified)
        self.assertEqual(first[1], ('02',))
        self.assertEqual(adapter._ownership(receive(100.1), NAV, None), first)
        node.get_publishers_info_by_topic.assert_called_once_with('/tf')
        second = adapter._ownership(receive(102), NAV, None)
        self.assertEqual((second[0].endpoint_id, second[1]), ('03', ('04',)))
        new_nav = NavigationContext('bridge-1', 'nav-2', 'test-map')
        ambiguous, _ = adapter._ownership(receive(102.1), new_nav, None)
        self.assertEqual(ambiguous.reason, 'tf_owner_ambiguous')

    def test_amcl_restart_ekf_restart_and_normal_correction(self):
        collector = PassiveCollector()
        odom(collector, 100)
        first = tf(collector, 100)
        inferred = resolve_owner([('amcl', 'amcl-b')])
        ordinary = tf(collector, 100.1, x=.08)
        self.assertEqual(first.localization_epoch_id, ordinary.localization_epoch_id)
        self.assertAlmostEqual(ordinary.values.xy_cm, 8.0)
        restarted = tf(collector, 100.2, x=.09, owner=inferred)
        self.assertNotEqual(ordinary.localization_epoch_id, restarted.localization_epoch_id)
        self.assertEqual(restarted.validity, Validity.UNVERIFIED)
        self.assertEqual(restarted.values.xy_cm, 0)
        gap = tf(collector, 100.3, owner=inferred, ekf=('ekf-b',))
        self.assertEqual(gap.reason, 'missing_or_stale_odometry')
        odom(collector, 100.4)
        after = tf(collector, 100.4, x=.2, owner=inferred, ekf=('ekf-b',))
        self.assertNotEqual(after.localization_epoch_id, restarted.localization_epoch_id)
        self.assertEqual(after.values.xy_cm, 0)
        self.assertIn('ekf_endpoint_changed', [evt.detail for evt in collector.events()])
        self.assertIn('amcl_endpoint_changed', [evt.detail for evt in collector.events()])

    def test_fixture_replay_records_source_segments_and_correction_id(self):
        collector = PassiveCollector()
        odom(collector, 100)
        tf(collector, 100)
        with FIXTURE.open() as f:
            for line in f:
                item = json.loads(line)
                method = getattr(collector, item['source'])
                method(item['payload'], receive(item['received']), NAV)
        pallet = [s for s in collector.samples(Source.PALLET) if s.values]
        compare = [s for s in collector.samples(Source.COMPARISON) if s.values]
        self.assertEqual([(p.phase, p.producer_sequence) for p in pallet], [('GATE', 1), ('LOCK', 2)])
        self.assertEqual([s.producer_segment_id for s in compare], [0, 1])
        self.assertNotEqual(compare[0].segment, compare[1].segment)
        self.assertEqual([(e.kind, e.correction_attempt_id) for e in collector.events() if e.correction_attempt_id],
                         [('aruco_anchor_sent', '1'), ('aruco_amcl_ack', '1')])


if __name__ == '__main__':
    unittest.main()
