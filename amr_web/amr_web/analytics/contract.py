"""Analytics provenance contract, independent of ROS and the web transport."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional


NSEC = 1_000_000_000


class Source(str, Enum):
    PALLET = 'pallet_status'
    COMPARISON = 'aruco_comparison'
    MAP_ODOM = 'map_odom_tf'


class Validity(str, Enum):
    """VERIFIED qualifies provenance, never absolute measurement accuracy."""

    VERIFIED = 'verified'
    UNVERIFIED = 'unverified'
    INVALID = 'invalid'


@dataclass(frozen=True)
class ReceiveTime:
    ros_ns: int
    monotonic_ns: int
    clock_domain: str


@dataclass(frozen=True)
class NavigationContext:
    bridge_session_id: Optional[str] = None
    navigation_session_id: Optional[str] = None
    map_id: Optional[str] = None
    slam_active: bool = False


@dataclass(frozen=True)
class MissionContext:
    topic: str
    state: Optional[str]
    run_id: Optional[str]
    producer_session_id: Optional[str]
    observed_operation_id: Optional[int]
    received: ReceiveTime


@dataclass(frozen=True)
class Ownership:
    kind: Optional[str]
    endpoint_id: Optional[str]
    verified: bool
    reason: Optional[str] = None


def resolve_owner(endpoints, publisher_gid=None):
    kinds = {'amcl': 'amcl', 'slam_toolbox': 'slam'}
    candidates = [(kinds[name], gid) for name, gid in endpoints if name in kinds]
    if len(candidates) > 1:
        return Ownership(None, None, False, 'tf_owner_ambiguous')
    if not candidates:
        return Ownership(None, None, False, 'tf_owner_unknown')
    kind, endpoint_gid = candidates[0]
    if publisher_gid is not None:
        if publisher_gid != endpoint_gid:
            return Ownership(None, None, False, 'tf_unexpected_publisher')
        return Ownership(kind, endpoint_gid, True)
    return Ownership(kind, endpoint_gid, False, 'tf_owner_inferred_from_graph')


@dataclass(frozen=True)
class PalletError:
    lateral_cm: Optional[float]
    yaw_deg: Optional[float]


@dataclass(frozen=True)
class AlignmentThresholds:
    gate_acceptance: PalletError
    lock_abort: PalletError


@dataclass(frozen=True)
class LocalizationDifference:
    delta_x_cm: float
    delta_y_cm: float
    xy_cm: float
    yaw_deg: float


@dataclass(frozen=True)
class MapOdomBaseline:
    x_m: float
    y_m: float
    yaw_rad: float
    tf_stamp_ns: int
    received: ReceiveTime
    frame_id: str
    child_frame_id: str
    owner: Ownership


@dataclass(frozen=True)
class Sample:
    sequence: int
    source: Source
    topic: str
    validity: Validity
    reason: Optional[str]
    received: ReceiveTime
    source_stamp_ns: Optional[int] = None
    producer_session_id: Optional[str] = None
    producer_sequence: Optional[int] = None
    producer_segment_id: Optional[int] = None
    tf_stamp_ns: Optional[int] = None
    target_revision: Optional[int] = None
    thresholds: Optional[AlignmentThresholds] = None
    align_only: Optional[bool] = None
    comparison_method: Optional[str] = None
    frame_id: Optional[str] = None
    child_frame_id: Optional[str] = None
    assumed_frame_id: Optional[str] = None
    pallet_session_id: Optional[str] = None
    operation_id: Optional[int] = None
    navigation: NavigationContext = NavigationContext()
    localization_epoch_id: Optional[str] = None
    segment: int = 0
    values: Optional[PalletError | LocalizationDifference] = None
    owner: Optional[Ownership] = None
    baseline_tf_stamp_ns: Optional[int] = None
    baseline_received: Optional[ReceiveTime] = None
    observed_amcl_pose_stamp_ns: Optional[int] = None
    state: Optional[str] = None
    phase: Optional[str] = None
    mode: Optional[str] = None
    handling_status: Optional[str] = None
    missions_observed: tuple[MissionContext, ...] = ()
    cursor: int = 0
    baseline: Optional[MapOdomBaseline] = None


@dataclass(frozen=True)
class Event:
    kind: str
    received: ReceiveTime
    navigation: NavigationContext
    localization_epoch_id: Optional[str]
    source_stamp_ns: Optional[int] = None
    pallet_session_id: Optional[str] = None
    operation_id: Optional[int] = None
    detail: Optional[str] = None
    producer_session_id: Optional[str] = None
    correction_attempt_id: Optional[str] = None
    request_stamp_ns: Optional[int] = None
    ack_stamp_ns: Optional[int] = None
    outcome_stamp_ns: Optional[int] = None
    image_stamp_ns: Optional[int] = None
    initialpose_stamp_ns: Optional[int] = None
    cursor: int = 0
    baseline: Optional[MapOdomBaseline] = None


@dataclass(frozen=True)
class Chart:
    title: str
    source: Source
    fields: tuple[str, ...]
    unit: str


CHARTS = (
    Chart('Pallet Lateral Error', Source.PALLET, ('lateral_cm',), 'cm'),
    Chart('Pallet Yaw Error', Source.PALLET, ('yaw_deg',), 'deg'),
    Chart('ArUco–AMCL Position Difference', Source.COMPARISON,
          ('delta_x_cm', 'delta_y_cm', 'xy_cm'), 'cm'),
    Chart('ArUco–AMCL Yaw Difference', Source.COMPARISON, ('yaw_deg',), 'deg'),
    Chart('Map–Odom Translation Variation', Source.MAP_ODOM,
          ('delta_x_cm', 'delta_y_cm', 'xy_cm'), 'cm'),
    Chart('Map–Odom Yaw Variation', Source.MAP_ODOM, ('yaw_deg',), 'deg'),
)


def finite_number(value):
    if type(value) not in (int, float):
        return None
    try:
        return float(value) if math.isfinite(value) else None
    except OverflowError:
        return None


def stamp_ns(sec, nanosec):
    if type(sec) is not int or type(nanosec) is not int or not 0 <= nanosec < NSEC:
        return None
    value = sec * NSEC + nanosec
    return value if 0 < value < 2**63 else None


def wrap_radians(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_degrees(angle):
    angle = math.fmod(angle, 360.0)
    if angle > 180.0:
        return angle - 360.0
    if angle < -180.0:
        return angle + 360.0
    return angle


def pallet_error(robot_x, robot_y, robot_yaw, target_x, target_y, target_yaw):
    """Compute signed controller-relative error from positions in m and yaws in rad."""
    dx, dy = robot_x - target_x, robot_y - target_y
    lateral_m = -math.sin(target_yaw) * dx + math.cos(target_yaw) * dy
    return PalletError(100.0 * lateral_m, math.degrees(wrap_radians(target_yaw - robot_yaw)))


def difference(dx_m, dy_m, yaw_deg):
    """Build signed XY components and their nonnegative planar norm in cm."""
    dx_cm, dy_cm = 100.0 * dx_m, 100.0 * dy_m
    norm_cm = math.hypot(dx_cm, dy_cm)
    if not math.isfinite(norm_cm):
        return None
    return LocalizationDifference(dx_cm, dy_cm, norm_cm, wrap_degrees(yaw_deg))


def quaternion_yaw(quaternion):
    x, y, z, w = (finite_number(value) for value in quaternion)
    if None in (x, y, z, w):
        return None
    norm = math.hypot(x, y, z, w)
    if abs(norm - 1.0) > 0.01:
        return None
    x, y, z, w = (value / norm for value in (x, y, z, w))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
