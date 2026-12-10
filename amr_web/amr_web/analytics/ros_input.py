"""ROS input adapter. Reuses the bridge's TF listener and decoded status callbacks."""

import json
from threading import Lock
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import TransformListener

from .collector import PassiveCollector
from .contract import NSEC, ReceiveTime, resolve_owner, stamp_ns


def _stamp(header):
    return stamp_ns(header.stamp.sec, header.stamp.nanosec)


def _quaternion(q):
    return q.x, q.y, q.z, q.w


def _gid(value):
    if value:
        identifier = bytes(value)
        if any(identifier):
            return identifier.hex()
    return None


class AnalyticsTransformListener(TransformListener):
    def __init__(self, buffer, node, analytics, **kwargs):
        self._analytics = analytics
        super().__init__(buffer, node, **kwargs)

    def callback(self, data, info=None):
        super().callback(data)
        self._analytics.observe(self._analytics.transforms, data, info)


class RosAnalyticsInput:
    def __init__(self, node, navigation_context, map_frame, base_frame, pallet_topic):
        self.collector = PassiveCollector(map_frame=map_frame, base_frame=base_frame,
                                          pallet_topic=pallet_topic)
        self._node = node
        self._navigation_context = navigation_context
        self._clock = node.get_clock()
        self._clock_lock = Lock()
        self._tf_lock = Lock()
        self._last_warning = -10 * NSEC
        self._tf_topic = node.resolve_topic_name('/tf')
        self._tf_context = None
        self._tf_receive = None
        self._tf_ros_ns = None
        self._tf_gid = None
        self._tf_endpoints = ()
        self._last_odom_receive = None
        self._last_amcl_receive = None

    def subscribe(self):
        self._node.create_subscription(String, '/aruco_b1/comparison', self._on_comparison, 10)
        self._node.create_subscription(String, '/aruco_b1/status', self._on_aruco_status, 10)
        # AMCL offers a latched pose, useful when the robot is stationary at bridge startup.
        pose_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, pose_qos)

    def observe(self, method, *args):
        """Keep an Analytics fault from propagating to an existing bridge callback."""
        try:
            method(*args)
        except Exception as error:
            now = time.monotonic_ns()
            if now - self._last_warning >= 10 * NSEC:
                self._last_warning = now
                self._node.get_logger().warning(f'Analytics input skipped: {error}')

    def _receive(self):
        with self._clock_lock:
            domain = 'sim' if self._clock.ros_time_is_active else 'system'
            return ReceiveTime(self._clock.now().nanoseconds, time.monotonic_ns(), domain)

    def pallet(self, data):
        self.collector.pallet_status(data, self._receive(), self._navigation_context())

    def mission(self, topic, data):
        self.collector.mission_status(topic, data, self._receive(), self._navigation_context())

    def odometry(self, message):
        received = self._receive()
        with self._tf_lock:
            if (self._last_odom_receive is None
                    or received.monotonic_ns - self._last_odom_receive > NSEC // 2):
                self._tf_context = None
            self._last_odom_receive = received.monotonic_ns
        p, q = message.pose.pose.position, message.pose.pose.orientation
        twist = message.twist.twist
        self.collector.odometry(
            message.header.frame_id, message.child_frame_id, _stamp(message.header),
            p.x, p.y, _quaternion(q), twist.linear.x, twist.linear.y, twist.angular.z,
            received, self._navigation_context())

    def _on_amcl_pose(self, message):
        self.observe(self._amcl_pose, message)

    def _amcl_pose(self, message):
        received = self._receive()
        with self._tf_lock:
            if (self._last_amcl_receive is None
                    or received.monotonic_ns - self._last_amcl_receive > NSEC):
                self._tf_context = None
            self._last_amcl_receive = received.monotonic_ns
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.collector.amcl_pose(message.header.frame_id, _stamp(message.header),
                                 p.x, p.y, _quaternion(q), received, self._navigation_context())

    def _read_json(self, method, message):
        received = self._receive()
        try:
            data = json.loads(message.data)
        except ValueError:
            data = None
        if isinstance(data, dict):
            method(data, received, self._navigation_context())

    def _on_comparison(self, message):
        self.observe(self._read_json, self.collector.comparison, message)

    def _on_aruco_status(self, message):
        self.observe(self._read_json, self.collector.aruco_status, message)

    def _ownership(self, received, navigation, gid):
        # Local DDS graph snapshot on input boundaries. Humble's Python executor
        # discards MessageInfo, so graph candidates alone are provisional.
        with self._tf_lock:
            context = (navigation, received.clock_domain)
            last = self._tf_receive
            if (context != self._tf_context or gid != self._tf_gid or last is None
                    or received.ros_ns < self._tf_ros_ns or received.monotonic_ns - last > NSEC):
                self._tf_endpoints = tuple(
                    (item.node_name, _gid(item.endpoint_gid))
                    for item in self._node.get_publishers_info_by_topic(self._tf_topic))
                self._tf_context, self._tf_gid = context, gid
            self._tf_receive, self._tf_ros_ns = received.monotonic_ns, received.ros_ns
            ekf_endpoints = tuple(sorted({endpoint for name, endpoint in self._tf_endpoints
                                          if name == 'ekf_filter_node' and endpoint is not None}))
            return resolve_owner(self._tf_endpoints, gid), ekf_endpoints

    def transforms(self, message, info=None):
        for edge in message.transforms:
            parent, child = edge.header.frame_id, edge.child_frame_id
            if (parent, child) != (self.collector.map_frame, self.collector.odom_frame):
                continue
            received, navigation = self._receive(), self._navigation_context()
            gid = _gid(info.get('publisher_gid')) if isinstance(info, dict) else None
            owner, ekf_endpoints = self._ownership(received, navigation, gid)
            t, q = edge.transform.translation, edge.transform.rotation
            self.collector.map_odom(parent, child, _stamp(edge.header), t.x, t.y, _quaternion(q),
                                    owner, received, navigation, ekf_endpoints=ekf_endpoints)
