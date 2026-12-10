"""Captured pallet status replay and synthetic geometry/ROS edge cases."""

from decimal import Decimal
import json
import math
from pathlib import Path
import unittest

from amr_web.analytics.collector import PassiveCollector
from amr_web.analytics.contract import (
    CHARTS, NSEC, NavigationContext, PalletError, ReceiveTime, Source, Validity,
    difference, pallet_error, quaternion_yaw, resolve_owner, stamp_ns, wrap_degrees,
)


IDENTITY = (0.0, 0.0, 0.0, 1.0)
NAV = NavigationContext('bridge-1', 'nav-1', 'test-map')
AMCL = resolve_owner([('amcl', 'amcl-1')], 'amcl-1')
SLAM = resolve_owner([('slam_toolbox', 'slam-1')], 'slam-1')


def receive(seconds, *, ros_seconds=None, domain='system'):
    return ReceiveTime(round((seconds if ros_seconds is None else ros_seconds) * NSEC),
                       round(seconds * NSEC), domain)


def quaternion(degrees):
    half = math.radians(degrees) / 2
    return (0.0, 0.0, math.sin(half), math.cos(half))


def comparison_at(seconds):
    sec, nanosec = divmod(round(seconds * NSEC), NSEC)
    return {'stamp': {'sec': sec, 'nanosec': nanosec}, 'delta_x': 0.03, 'delta_y': -0.04,
            'error_xy': 0.05, 'delta_yaw': -358}


class GeometryTests(unittest.TestCase):
    def test_signed_lateral_and_yaw(self):
        self.assertAlmostEqual(pallet_error(1, .03, 0, 0, 0, 0).lateral_cm, 3)
        row = pallet_error(.02, 1, 0, 0, 0, math.pi / 2)
        self.assertAlmostEqual(row.lateral_cm, -2)
        self.assertAlmostEqual(row.yaw_deg, 90)

    def test_units_and_xy_discrepancy(self):
        values = difference(-0.03, 0.04, 12)
        self.assertEqual((values.delta_x_cm, values.delta_y_cm, values.xy_cm), (-3, 4, 5))
        self.assertIsNone(difference(1e308, 0, 0))
        self.assertEqual([(chart.source, chart.unit) for chart in CHARTS], [
            (Source.PALLET, 'cm'), (Source.PALLET, 'deg'),
            (Source.COMPARISON, 'cm'), (Source.COMPARISON, 'deg'),
            (Source.MAP_ODOM, 'cm'), (Source.MAP_ODOM, 'deg')])

    def test_wrap_near_pi(self):
        self.assertAlmostEqual(wrap_degrees(-179 - 179), 2)
        self.assertAlmostEqual(wrap_degrees(179 - (-179)), -2)
        self.assertAlmostEqual(wrap_degrees(180), 180)
        self.assertAlmostEqual(wrap_degrees(-180), -180)

    def test_quaternion_and_stamp_validation(self):
        self.assertAlmostEqual(quaternion_yaw(quaternion(-179)), math.radians(-179))
        for q in [(0, 0, 0, 0), (0, 0, 0, 0.5), (0, math.nan, 0, 1), (0, 0, 0, True)]:
            self.assertIsNone(quaternion_yaw(q))
        self.assertEqual(stamp_ns(1, 99), NSEC + 99)
        self.assertIsNone(stamp_ns(1, NSEC))
        self.assertIsNone(stamp_ns(0, 0))


class CollectorTests(unittest.TestCase):
    def setUp(self):
        self.collector = PassiveCollector(capacity=20)

    def odom(self, at, *, x=0, time=None, nav=NAV):
        time = time or receive(at)
        self.collector.odometry('odom', 'base_footprint', time.ros_ns,
                                x, 0, IDENTITY, 0, 0, 0, time, nav)

    def tf(self, at, x=1, y=2, yaw=0, *, owner=AMCL, offset=.9, q=None, time=None, nav=NAV):
        time = time or receive(at)
        return self.collector.map_odom('map', 'odom', time.ros_ns + round(offset * NSEC),
                                       x, y, q or quaternion(yaw), owner, time, nav)

    def test_baseline_fixed_and_future_stamp_preserved(self):
        self.odom(10)
        first = self.tf(10, yaw=179)
        self.odom(10.2)
        second = self.tf(10.2, x=1.03, y=1.96, yaw=-179)
        self.assertEqual(first.validity, Validity.VERIFIED)
        self.assertEqual(first.frame_id, 'map')
        self.assertEqual(first.child_frame_id, 'odom')
        self.assertEqual(first.source_stamp_ns, round(10.9 * NSEC))
        self.assertEqual(first.received.ros_ns, 10 * NSEC)
        self.assertEqual(first.baseline_received, first.received)
        self.assertEqual(first.values.xy_cm, 0)
        self.assertEqual(second.baseline_tf_stamp_ns, first.source_stamp_ns)
        self.assertEqual(first.localization_epoch_id, second.localization_epoch_id)
        self.assertAlmostEqual(second.values.delta_x_cm, 3)
        self.assertAlmostEqual(second.values.delta_y_cm, -4)
        self.assertAlmostEqual(second.values.xy_cm, 5)
        self.assertAlmostEqual(second.values.yaw_deg, 2)

    def test_missing_stale_future_and_invalid_transform(self):
        self.assertEqual(self.tf(10).reason, 'missing_or_stale_odometry')
        self.odom(10.1)
        self.assertEqual(self.tf(10.1, offset=2).reason, 'future_stamp')
        self.assertEqual(self.tf(10.2, offset=-2).reason, 'stale_source_stamp')
        self.assertEqual(self.tf(10.3, q=(0, 0, 0, 0)).reason, 'invalid_transform')
        self.assertIsNone(self.tf(10.4, x=math.nan))  # same gap episode
        self.assertIsNone(self.collector.latest(Source.MAP_ODOM, receive(10.4)).values)
        self.assertEqual(self.tf(11).reason, 'missing_or_stale_odometry')
        self.odom(11.1)
        self.tf(11.1)
        latest = self.collector.latest(Source.MAP_ODOM, receive(12.2))
        self.assertEqual(latest.reason, 'stale_receive')
        self.assertIsNone(latest.values)

    def test_duplicate_transform_keeps_original_receive_time(self):
        self.odom(10)
        first = self.tf(10)
        self.assertIsNone(self.tf(10.1, offset=.8))
        self.assertIs(self.collector.latest(Source.MAP_ODOM, receive(10.1)), first)
        self.tf(10.2, x=2, offset=.7)
        self.assertEqual(self.collector.latest(Source.MAP_ODOM, receive(10.2)).reason,
                         'conflicting_transform_stamp')

    def test_navigation_odom_and_clock_epoch_restart(self):
        self.odom(10)
        first = self.tf(10)
        new_nav = NavigationContext('bridge-1', 'nav-2', 'test-map')
        second = self.tf(10.2, nav=new_nav, x=2)
        self.assertNotEqual(first.localization_epoch_id, second.localization_epoch_id)
        self.assertEqual(second.values.xy_cm, 0)
        self.odom(10.3, nav=new_nav, x=2)
        third = self.tf(10.4, nav=new_nav, x=3)
        self.assertNotEqual(second.localization_epoch_id, third.localization_epoch_id)
        self.assertEqual(third.values.xy_cm, 0)
        rewind = receive(10.5, ros_seconds=1, domain='sim')
        self.odom(10.5, nav=new_nav, time=rewind)
        fourth = self.tf(10.5, nav=new_nav, time=rewind, x=4)
        self.assertNotEqual(third.localization_epoch_id, fourth.localization_epoch_id)
        self.assertEqual(fourth.values.xy_cm, 0)
        rewind = receive(10.6, ros_seconds=.2, domain='sim')
        self.odom(10.6, nav=new_nav, time=rewind)
        fifth = self.tf(10.6, nav=new_nav, time=rewind, x=5)
        self.assertNotEqual(fourth.localization_epoch_id, fifth.localization_epoch_id)
        reasons = [event.detail for event in self.collector.events()]
        self.assertIn('odometry_discontinuity', reasons)
        self.assertIn('clock_reset', reasons)

    def test_tf_and_odom_outage_recovery(self):
        self.odom(10)
        first = self.tf(10)
        self.odom(11.2)
        second = self.tf(11.2, x=1.01)
        self.assertEqual(first.localization_epoch_id, second.localization_epoch_id)
        self.assertNotEqual(first.segment, second.segment)
        self.odom(14.4)
        third = self.tf(14.4, x=2)
        self.assertNotEqual(second.localization_epoch_id, third.localization_epoch_id)
        self.assertEqual(third.values.xy_cm, 0)

    def test_ownership_ambiguity_and_humble_fallback(self):
        endpoints = [('amcl', 'amcl-1'), ('ekf_filter_node', 'ekf-1')]
        inferred = resolve_owner(endpoints)
        self.assertEqual(inferred.kind, 'amcl')
        self.assertFalse(inferred.verified)
        self.assertEqual(resolve_owner(endpoints, 'ekf-1').reason, 'tf_unexpected_publisher')
        self.assertEqual(resolve_owner([]).reason, 'tf_owner_unknown')
        ambiguous = resolve_owner(endpoints + [('slam_toolbox', 'slam-1')], 'amcl-1')
        self.assertEqual(ambiguous.reason, 'tf_owner_ambiguous')
        self.assertEqual(resolve_owner(endpoints + [('amcl', 'amcl-2')]).reason, 'tf_owner_ambiguous')
        self.odom(10)
        first = self.tf(10, owner=inferred)
        self.assertEqual(first.validity, Validity.UNVERIFIED)
        gap = self.tf(10.1, owner=ambiguous)
        self.assertEqual(gap.owner, ambiguous)
        self.assertEqual(gap.source_stamp_ns, 11 * NSEC)
        self.assertIsNone(self.collector.latest(Source.MAP_ODOM, receive(10.1)).values)
        slam = self.tf(10.2, owner=SLAM, offset=0)
        self.assertEqual(slam.owner.kind, 'slam')
        self.assertNotEqual(slam.localization_epoch_id, first.localization_epoch_id)
        self.assertEqual(self.tf(10.3, owner=SLAM).reason, 'future_stamp')

    def test_aruco_same_stamp_discrepancy_gap_and_events(self):
        self.odom(10)
        baseline = self.tf(10)
        row = self.collector.comparison(comparison_at(10.05), receive(10.1), NAV)
        self.assertEqual(row.validity, Validity.UNVERIFIED)
        self.assertEqual(row.localization_epoch_id, baseline.localization_epoch_id)
        self.assertAlmostEqual(row.values.xy_cm, 5)
        self.assertAlmostEqual(row.values.yaw_deg, 2)
        self.assertIsNone(self.collector.comparison(comparison_at(10.05), receive(10.2), NAV))
        self.collector.aruco_status({'state': 'searching', 'marker_detected': False}, receive(10.21), NAV)
        self.assertIsNone(self.collector.latest(Source.COMPARISON, receive(10.21)).values)
        delayed = self.collector.comparison(comparison_at(10.2), receive(10.23), NAV)
        self.assertEqual(delayed.reason, 'comparison_precedes_aruco_gap')
        new = self.collector.comparison(comparison_at(10.24), receive(10.25), NAV)
        self.assertNotEqual(row.segment, new.segment)
        for at, state in [(10.3, 'anchor_sent'), (10.301, 'anchor_sent'), (10.4, 'amcl_ack')]:
            self.collector.aruco_status({'state': state}, receive(at), NAV)
        events = [event.kind for event in self.collector.events() if event.kind.startswith('aruco_')]
        self.assertEqual(events, ['aruco_anchor_sent', 'aruco_amcl_ack'])

    def test_aruco_rejects_invalid_missing_and_stale_samples(self):
        row = self.collector.comparison(comparison_at(10), receive(10.1), NAV)
        self.assertEqual(row.reason, 'amcl_tf_context_unavailable')
        self.odom(10.1)
        self.tf(10.1)
        row = self.collector.comparison(comparison_at(10.2) | {'delta_x': math.nan}, receive(10.2), NAV)
        self.assertEqual(row.reason, 'invalid_comparison')
        row = self.collector.comparison(comparison_at(10.25), receive(11.3), NAV)
        self.assertEqual(row.reason, 'stale_source_stamp')
        row = self.collector.comparison({}, receive(11.4), NAV)
        self.assertEqual(row.reason, 'invalid_stamp_or_clock')

    def test_pallet_operation_restart_and_mission_scope(self):
        data = {'state': 'INSERTING', 'phase': 'GATE', 'session_id': 'pallet-1', 'operation_id': 3,
                'err': {'lat_cm': -3, 'yaw_deg': 4}}
        self.collector.mission_status('/mission_supervisor/status', {
            'run_id': 'auto-1', 'supervisor_session_id': 'supervisor-1', 'operation_id': 3,
        }, receive(10), NAV)
        first = self.collector.pallet_status(data, receive(10.1), NAV)
        self.assertEqual(first.missions_observed[0].run_id, 'auto-1')
        self.assertEqual(first.values, PalletError(-3, 4))
        self.assertEqual(first.validity, Validity.UNVERIFIED)
        heartbeat = self.collector.pallet_status(data, receive(10.2), NAV)
        self.assertIsNone(heartbeat.source_stamp_ns)
        self.assertEqual(heartbeat.segment, first.segment)
        self.assertIsNone(self.collector.pallet_status(data | {'operation_id': 2}, receive(10.3), NAV))
        next_op = self.collector.pallet_status(data | {'operation_id': 4}, receive(10.4), NAV)
        self.assertNotEqual(next_op.segment, first.segment)
        resumed = self.collector.pallet_status(data | {'operation_id': 4}, receive(10.45), NAV)
        self.assertEqual(resumed.segment, next_op.segment)
        new = self.collector.pallet_status(data | {'session_id': 'pallet-2', 'operation_id': 1}, receive(10.5), NAV)
        self.assertEqual((new.pallet_session_id, new.operation_id), ('pallet-2', 1))
        self.assertNotEqual(new.segment, next_op.segment)
        self.assertIsNone(self.collector.pallet_status(data, receive(10.6), NAV))

    def test_pallet_partial_and_paused(self):
        row = self.collector.pallet_status({'state': 'ALIGNING', 'err': {'lat_cm': False, 'yaw_deg': 4}},
                                           receive(10), NAV)
        self.assertEqual(row.values, PalletError(None, 4))
        hold = self.collector.pallet_status({'state': 'WAITING_FOR_SENSOR', 'err': {'lat_cm': 1}}, receive(10.1), NAV)
        self.assertEqual(hold.reason, 'controller_paused')
        self.assertIsNone(hold.values)

    def test_historical_pallet_replay(self):
        fixture = Path(__file__).parent / 'fixtures' / 'analytics_pallet_capture_20261116.jsonl'
        observations = []
        with fixture.open() as stream:
            for line in stream:
                item = json.loads(line)
                ns = int(Decimal(str(item['received_at'])) * NSEC)
                row = self.collector.pallet_status(item['data'], ReceiveTime(ns, ns, 'replay'), NAV)
                observations.append(row)
        self.assertEqual([row.phase for row in observations], [None, 'CONVERGE', 'GATE', 'LOCK', None])
        self.assertIsNone(observations[0].values)
        self.assertEqual(observations[1].values, PalletError(1.3, -1.1))
        self.assertEqual(observations[2].validity, Validity.UNVERIFIED)
        self.assertIsNone(observations[2].pallet_session_id)
        self.assertIsNone(observations[4].values)


if __name__ == '__main__':
    unittest.main()
