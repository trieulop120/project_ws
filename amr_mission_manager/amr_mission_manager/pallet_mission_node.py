#!/usr/bin/env python3
"""
pallet_mission_node.py
======================

Pallet approach mission for amr_mission_manager.

Luong:
    [Detect ON]  -> bat inference cua pallet_detector, gom /pallet/pose
    [Detect OFF] -> dung inference, chot x, y, yaw (map). Model van duoc nap san
                    nhung khong xu ly camera khi dang idle. DONG BANG pallet vao khung odom
                    ngay luc nay (xe dang dung yen) -> sai so AMCL sau do khong con anh huong.
    [Go to pallet] -> Nav2 toi diem dem (staging) cach MAT TRUOC pallet `staging` m
                      (cat Nav2 som khi con <= handoff_m de tranh "nhich tung ti")
                   -> ALIGNING: lui ra neu qua gan, xoay thang huong, DI NGANG (sidestep)
                      cho het lech ngang x,y (con cho de xoay), roi xoay lai
                   -> INSERTING: tien, DUNG o cong (cach mat pallet gate_margin_m), do lai
                      lech ngang + lech goc; KHONG dat thi lui ra lam lai (khong lao vao)
                      qua cong: giu huong, siêu am dung
                   -> LIFTING : nang lift len lift_height_cm (mac dinh 5 cm)
                   -> BACKING : lui thang backoff_m = 0.40 m (neu backoff_m = 0 thi dung handoff_m)
                   -> HOMING  : Nav2 ve HOME trong graph do Nav2 launch chon (hoac set_home)
                   -> LOWERING: ha lift ve 0 (lenh HOME)
                   -> DONE    : xong 1 chu trinh
    [STOP]       -> huy Nav2, dung xe, DUNG LIFT (M0), pause detector inference

Drop / retrieval: xoay + di ngang TRUOC khi nang cang. DROP giu muc tieu odom tu D_1.
Sau nang cang: CONVERGE -> GATE -> LOCK, bu goc/ngang trong luc tien.
Sai lech qua nguong hoac khong qua cong -> dung; khong lui/xoay canh lai.

Bo dieu khien (class ApproachController) la python thuan, khong phu thuoc ROS,
da duoc mo phong kiem tra rieng.

GIOI HAN TRUNG THUC: sau Detect OFF khong co cam bien nao nhin lai pallet
(camera chi thay tu >= 1.6 m). Xe "bam" duong thang da luu trong odom, KHONG phai bam
pallet that. Sai so con lai = sai so detector/camera tai luc detect + troi odom
(vai mm .. 1-2 cm tren < 1.5 m). Dung pallet_lat_offset_m / pallet_yaw_offset_deg de
bu sai so he thong (luon lech cung mot chieu).

Quy uoc: yaw cua pallet = huong +X (huong VAO pallet). Diem (x, y) cua detector duoc coi
la diem tren MAT TRUOC pallet (detector dung depth mat truoc). Neu thuc te la TAM pallet:
dat face_offset_m = -(nua chieu sau pallet), vi du -0.5.

Services (std_srvs):
    pallet_mission/detect        SetBool  true: bat inference | false: tat + chot
    pallet_mission/go_to_pallet  Trigger
    pallet_mission/lift_home     Trigger
    pallet_mission/stop          Trigger
    pallet_mission/calibrate     Trigger
    pallet_mission/set_home      Trigger  dat Home = pose hien tai cua xe (khung map)
"""

import json
import math
import os
import shutil
import signal
import subprocess
import time
import uuid
from collections import deque
from typing import Optional, Tuple

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from amr_mission_manager.detector_args import with_cargo_classes
from amr_mission_manager.aruco_route_gate import placement_leg
from amr_mission_manager.pallet_recovery import PalletRecovery, finite_pose
from amr_mission_manager.nav_retry import NAV_RETRY_DELAY_S, NAV_RETRY_LIMIT
from amr_mission_manager.alignment_telemetry import AlignmentTelemetry

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, Twist, Point
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import String, ColorRGBA, Int8MultiArray, Bool
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


NODE_NAME = 'pallet_mission'

# States (GUI dung cac ten nay -> KHONG doi)
IDLE = 'IDLE'
DETECTING = 'DETECTING'
READY = 'READY'
NAVIGATING = 'NAVIGATING'
SETTLING = 'SETTLING'
ALIGNING = 'ALIGNING'
INSERTING = 'INSERTING'
AUTO_RECOVERING = 'AUTO_RECOVERING'
WAITING_FOR_SENSOR = 'WAITING_FOR_SENSOR'
LIFTING = 'LIFTING'
BACKING = 'BACKING'         # moi: lui ra sau khi nang
HOMING = 'HOMING'           # moi: ve Home
LOWERING = 'LOWERING'       # moi: ha lift ve 0
DONE = 'DONE'
FAILED = 'FAILED'
STOPPED = 'STOPPED'
CARRYING = 'CARRYING'       # giu pallet sau khi lui (after_pick=hold), xe dung yen, lift van nang

# Loai hang theo do cao hop (detector /pallet/cargo): medium -> A (A1/A2), tall -> B (B1/B2)
CARGO_TYPE_BY_CLASS = {'medium': 'A', 'tall': 'B'}

BUSY_STATES = (NAVIGATING, SETTLING, ALIGNING, INSERTING, AUTO_RECOVERING,
               WAITING_FOR_SENSOR, LIFTING,
               BACKING, HOMING, LOWERING)

CONTROL_PERIOD_S = 0.05
MIN_PING_SPACING_S = 0.04

# Tham so (gia tri mac dinh). Launch chi truyen mot phan; phan con lai lay o day.
DEFAULTS = {
    'resume_max_pause_s': 120.0,
    'resume_pose_tol_m': 0.03,
    'resume_yaw_tol_deg': 3.0,
    # detector
    'detector_package': 'amr_perception',
    'detector_executable': 'pallet_detector_ov',   # OpenVINO; 'pallet_detector' = best.pt
    'detector_prewarm': True,        # preload only while travelling to PICK
    'detector_prewarm_retry_s': 5.0,
    'detector_camera_info_in': '/camera/color/camera_info',
    'detector_camera_info_out': '/color/camera_info',
    # Giong pallet_detector_ov.launch.py: da luong + 15 Hz + TF timeout 50 ms
    'detector_extra_args': ['-p', 'mt_executor:=true',
                            '-p', 'timer_period:=0.066',
                            '-p', 'tf_timeout:=0.05'],
    'detector_omp_threads': 4,
    # topics / frames
    'pose_topic': '/pallet/pose',
    'range_topic': '/ultrasonic/range',
    'cmd_vel_topic': '/cmd_vel_mission',
    'map_frame': 'map',
    'base_frame': 'base_footprint',
    'insertion_frame': 'odom',
    # chot ket qua
    'final_window_s': 3.0,
    'min_samples': 10,
    'max_sample_age_s': 2.0,
    'max_pos_std_m': 0.03,
    'max_yaw_std_deg': 3.0,
    'require_stable': True,
    'max_tf_jump_m': 0.05,          # map->odom nhay > nguong trong luc detect -> khong on dinh
    'max_tf_jump_deg': 2.5,
    'retrieval_tf_jump_m': 0.10,
    'retrieval_tf_jump_deg': 10.0,
    # hieu chinh he thong (khung pallet: +x vao pallet, +y trai)
    'pallet_lat_offset_m': 0.0,     # Positive shifts the target left in the pallet frame.
    'pallet_yaw_offset_deg': 0.0,   # Positive turns the target left.
    # Additional PICK trim for a pallet facing the robot within 10 degrees.
    'pick_frontal_lat_offset_m': -0.01,
    'pick_frontal_yaw_offset_deg': 0.0,
    'pick_frontal_right_lat_offset_m': -0.03,
    'pick_frontal_right_yaw_offset_deg': 3.0,
    # Additional PICK trim at 45 degrees of skew. Lateral values use pallet +Y (left).
    'pick_right_skew_lat_m': 0.0,
    'pick_left_skew_lat_m': 0.0,
    'pick_skew_yaw_trim_deg': 0.0,  # Extra turn towards the detected pallet heading.
    'pick_sharp_right_lat_offset_m': -0.025,  # Additional PICK shift for yaw below -35 degrees.
    'pick_sharp_left_lat_offset_m': 0.025,    # Additional PICK shift for yaw above +35 degrees.
    'face_offset_m': 0.0,           # vi tri mat truoc so voi diem detector, doc +X
    # Hieu chinh LECH DO NGHIENG: detector lay tia qua pixel TAM OBB nhung do sau = percentile
    # (gan nhat) -> khi pallet nghieng, diem bi keo ve phia xe va lech ngang cung chieu nghieng.
    'skew_corr_gain': 1.0,          # 0 = tat; 1 = bu day du theo mo hinh; chinh 0.5..1.3 theo thuc te
    'pallet_width_m': 0.4,          # chieu dai mat truoc pallet (m)
    'obb_shrink': 0.6,              # = shrink trong extract_depth_in_obb cua detector
    'depth_percentile': 25.0,       # = depth_percentile cua detector
    'camera_x_m': 0.20,             # camera cach base_footprint ve phia truoc (m), uoc luong
    # hinh hoc xe
    'fork_front_m': 0.42,           # base_footprint -> mui cang
    'rot_clear_m': 0.60,            # can >= nua dai xe + du de xoay tai cho (bk goc ~0.50)
    # approach
    'standoff_m': 0.50,             # khoang cach base_footprint -> mat pallet (se nang len min_staging_m)
    'min_staging_m': 0.65,
    'nav_bt_package': 'amr_navigation',
    'nav_bt_file': 'return_home.xml',
    'handoff_m': 0.20,              # trong ban kinh nay MA Nav2 chua xong sau handoff_hold_s -> cat Nav2 (0 = tat)
    'handoff_hold_s': 4.0,          # Nav2 tu toi dich duoc thi khong bi cat (khong con 'cancel')
    'nav_abort_ok_m': 0.35,         # Nav2 abort nhung xe trong ban kinh nay -> van tiep tuc
    'settle_s': 1.0,
    'auto_insert': True,
    # canh chinh (xoay + di ngang)
    'align_tol_deg': 1.5,           # dung xoay khi vao dung sai nay
    'align_accept_deg': 3.0,        # sau khi dung + cho on dinh: chap nhan neu <= nguong nay
                                    # (CONVERGE + Stanley tu keo yaw ve ~0 truoc cong, cong kiem lai <= gate_yaw_deg)
    'pulse_zone_deg': 8.0,          # lech < nguong nay: xoay tung NHIP ngan roi dung do (khong xoay lien tuc)
    'pulse_gain': 0.6,              # moi nhip xoay ~60% goc con lai; tu giam 1/2 neu phat hien vot qua
    'max_pulses': 14,
    'rot_settle_s': 0.5,
    'lat_tol_cm': 1.5,              # lech ngang > nguong -> di ngang (cong gate_lat_cm van bat 3cm)
    'max_sidestep_m': 0.30,
    'max_sidesteps': 2,
    'side_speed': 0.04,
    'side_tol_deg': 3.0,
    'side_accept_deg': 6.0,
    'side_done_cm': 0.5,
    'retreat_speed': 0.08,
    'retreat_max_m': 0.80,
    'k_yaw': 1.5,
    'min_wz': 0.20,                 # toc do xoay TAI CHO toi thieu (phai > ma sat tinh)
    'max_wz': 0.35,
    'drive_min_wz': 0.0,            # 0 = tat. Khi dang CHAY, lenh xoay nho hon ma sat tinh khong lam xe
                                    # quay -> dat = wz nho nhat that su lam xe quay (do bang cmd_vel)
    'drive_db_on_deg': 1.0,         # lech huong > nguong nay moi bat bu
    'drive_db_off_deg': 0.4,        # < nguong nay tat (tranh chop)
    # tien vao
    'insert_speed': 0.10,
    'gate_margin_m': 0.05,          # cong cach mat pallet (tinh tu mui cang)
    'gate_pause_s': 0.4,
    'gate_lat_cm': 3.0,
    'gate_yaw_deg': 4.0,
    'max_gate_retries': 2,
    'realign_deg': 6.0,             # trong vung hoi tu: lech goc > nguong -> dung, xoay lai
    'k_lat_conv': 2.0,
    'conv_max_offset_deg': 8.0,
    'lock_k_lat': 0.5,              # sau cong: gan nhu chi giu huong
    'lock_max_offset_deg': 2.0,
    'lock_lat_abort_cm': 3.0,
    'lock_yaw_abort_deg': 4.0,
    # dung (sieu am)
    'stop_dist_cm': 4.5,
    'confirm_count': 2,
    'us_arm_m': 0.10,               # chi tin sieu am sau khi da di vao >= 10 cm tu cong
    'us_below_min_is_close': True,  # doc < min_range cung tinh la "sat"
    'max_insert_m': 0.90,           # quang toi da tu cong (= chieu dai cang + du)
    'insert_timeout_s': 60.0,
    'align_timeout_s': 60.0,
    'total_timeout_s': 300.0,
    'range_stale_s': 0.7,
    'echo_window_s': 0.20,          # maximum age/gap for insertion evidence
    'sensor_wait_timeout_s': 2.0,
    'tf_stale_s': 3.0,
    'tf_miss_max': 100,             # 5 s missing lookups at 20 Hz; command stays zero while waiting
    # lift
    'esp32_cmd_topic': '/esp32_cmd',
    'joint_states_topic': '/joint_states',
    'lift_joint_name': 'encoder_lift_joint',
    'auto_lift': True,              # True: vao pallet xong tu nang -> lui -> Home -> ha lift
    'lift_height_cm': 5.0,          # chieu cao nang (cm)
    'lift_tol_cm': 1.0,
    'lift_timeout_s': 180.0,
    'lift_start_timeout_s': 10.0,
    'lift_move_eps_cm': 0.3,
    'lift_settle_s': 0.5,            # sau khi lift dat du chieu cao (nang/ha): cho
                                      # on dinh `lift_settle_s` (vung bi, lech vai mm)
                                      # roi moi sang buoc ke. 0 = tat.
    'joint_stale_s': 2.0,
    # sau khi nang: lui -> ve Home -> ha lift
    'backoff_m': 0.50,              # quang lui (m); 0 = dung handoff_m
    'backoff_speed': 0.08,          # toc do lui (m/s)
    'backoff_timeout_s': 20.0,
    'after_pick': 'home',           # 'home': lui -> ve Home -> ha lift | 'hold': lui xong DUNG giu pallet (CARRYING)
    # ---- phan loai hang (detector publish /pallet/cargo) ----
    'cargo_topic': '/pallet/cargo',
    'cargo_min_samples': 5,         # so mau co class hop le trong cua so cuoi
    'cargo_agree_frac': 0.7,        # ti le mau dong y toi thieu, khong dat -> 'unknown' (KHONG doan)
    'cargo_type_override': '',      # '' = theo detector | 'A' | 'B' (GUI)
    # ---- DROP (dat pallet len ke) ----
    'shelf_config': '',             # '' = config/shelf.yaml cua package
    'shelf_topic': '/shelf/occupancy',
    'shelf_stale_s': 2.0,
    'drop_slot': '',                # '' = tu chon o TRONG theo uu tien | 'A1'|'A2'|'B1'|'B2'
    'drop_ignore_occupancy': False, # True: bo qua cam bien o ke (chi de commissioning)
    'drop_stop_dist_cm': 3.0,       # sieu am dung; shelf.yaml insert.stop_dist_cm uu tien neu co
    'drop_start_tol_m': 0.40,       # xe phai o gan D_1: sai so doc/ngang toi da so voi vi tri mong doi
    'drop_start_yaw_deg': 25.0,
    'drop_stage_m': 0.65,           # khoang lui khi can cho xoay; vi tri ke lay tu shelf.yaml
    'drop_anchor_max_age_s': 2.0,   # Both the image and measured AMCL ACK must still be recent.
    'drop_prelift_range_stale_s': 2.0,  # Max age of the range message for a stationary lift.
    # DROP Nav2 staging and local retreat use the same base-to-rack distance.
    'drop_nav_timeout_s': 180.0,
    'drop_stop_timeout_s': 10.0,
    'drop_odom_topic': '/odometry/filtered',
    'drop_odom_stale_s': 0.5,
    'drop_stop_linear_mps': 0.02,
    'drop_stop_angular_rps': 0.04,
    'drop_rot_clear_m': 0.60,       # cho de xoay tai cho khi dang mang pallet
    'drop_max_sidestep_m': 0.80,    # cho phep di ngang toi 0.60 m (cot A / B2)
    'drop_side_speed': 0.04,
    'drop_gate_margin_m': 0.10,     # cong cach mat ke (tinh tu mui cang)
    'drop_insert_speed': 0.08,
    'drop_max_insert_m': 0.60,      # chot an toan, KHONG phai do sau ke
    'drop_clear_m': 0.30,           # lui ra cho mui cang cach mat ke >= nay roi ha lift
    'drop_backoff_min_m': 0.50,
    'drop_backoff_timeout_s': 40.0,
    'drop_total_timeout_s': 480.0,
    # HOME pose is supplied by the active Nav2 launch via
    # /navigation/route_yaml_path; set_home remains an explicit runtime override.
    'lower_on_detect': True,        # bam Detect ON thi ha lift ve Home (lenh lift_home_cmd)
    'lift_home_cmd': 'HOME',        # lenh ha lift ve 0 (giong nut Lift HOME)
    'lift_home_tol_cm': 1.0,        # lift <= nguong nay thi coi la da ve Home
    # kiem tra nhat quan
    'amcl_shift_warn_m': 0.10,
    'yaw_warn_deg': 1.5,            # map->odom xoay > nguong tu luc detect -> canh bao
    'map_yaw_trim': False,          # True: truoc khi tien vao, chinh lai huong theo yaw MAP hien tai
                                    # (AMCL) thay vi yaw odom da dong bang luc detect
    'amcl_shift_fail_m': 0.60,
    # Retained for parameter-file compatibility. Placement always uses its D_1 target.
    'drop_map_trim': False,
    # Retrieval rack alignment keeps its previous trim default independently.
    'retrieval_map_trim': False,
    # Observation alignment is local to the selected Nav2 stance, not D_1.
    'retrieval_align_max_offset_m': 0.20,
    'retrieval_stage_m': 0.65,      # base_footprint -> detected pallet face
    'retrieval_rot_clear_m': 0.54,  # Minimum clearance for retrieval pick handoff and alignment.
    'retrieval_insert_yaw_offset_deg': 0.0,  # Positive turns the target left.
    'retrieval_nav_position_tol_m': 0.10,
    'retrieval_nav_timeout_s': 180.0,
    'retrieval_stop_timeout_s': 10.0,
    'drop_trim_shift_cm': 2.0,
    'drop_trim_yaw_deg': 1.0,
    'drop_trim_max_shift_m': 0.15,  # larger jump: warn and keep the original line
    # marker
    'face_width_m': 1.2,
}


# ----------------------------------------------------------------------
# Pure helpers
# ----------------------------------------------------------------------
def norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def estimate_pallet(samples, now, window_s, min_samples, max_age_s,
                    max_pos_std_m, max_yaw_std_deg):
    """Chot x, y, yaw tu cac mau (t, x, y, yaw). Return (dict | None, reason)."""
    n_all = len(samples)
    if n_all < min_samples:
        return None, f'chua du mau ({n_all}/{min_samples})'
    t_last = samples[-1][0]
    if now - t_last > max_age_s:
        return None, f'pallet khong con trong tam nhin (mau cuoi {now - t_last:.1f}s truoc)'
    win = [s for s in samples if s[0] >= t_last - window_s]
    if len(win) < min_samples:
        return None, f'chua du mau trong {window_s:.0f}s cuoi ({len(win)}/{min_samples})'

    arr = np.array([(s[1], s[2], s[3]) for s in win], dtype=np.float64)
    x = float(np.median(arr[:, 0]))
    y = float(np.median(arr[:, 1]))
    yaws = arr[:, 2]
    ref = math.atan2(float(np.mean(np.sin(yaws))), float(np.mean(np.cos(yaws))))
    d = np.array([norm_angle(v - ref) for v in yaws])
    yaw = norm_angle(ref + float(np.mean(d)))
    yaw_std = math.degrees(float(np.std(d)))
    pos_std = math.sqrt(float(np.std(arr[:, 0])) ** 2 + float(np.std(arr[:, 1])) ** 2)
    stable = (pos_std <= max_pos_std_m) and (yaw_std <= max_yaw_std_deg)
    return {'x': x, 'y': y, 'yaw': yaw, 'n': len(win), 'pos_std': pos_std,
            'yaw_std_deg': yaw_std, 'stable': stable}, ''


def _detector_bias(dist, yc, phi, W, shrink, pct):
    """Mo hinh lech cua diem detector so voi tam mat truoc that (he truc xe: x truoc, y trai).

    Detector: tia qua pixel tam OBB, do sau = percentile `pct` trong vung OBB thu `shrink`.
    Mat truoc nghieng phi -> do sau thay doi doc mat -> diem bi keo ve phia xe + lech ngang."""
    c = np.array([dist, yc], dtype=np.float64)
    yp = np.array([-math.sin(phi), math.cos(phi)])
    s = np.linspace(-W / 2.0, W / 2.0, 801)
    P = c[None, :] + s[:, None] * yp[None, :]
    if np.any(P[:, 0] < 0.3):
        return np.zeros(2)
    u = P[:, 1] / P[:, 0]
    uc = 0.5 * (u.min() + u.max())
    half = 0.5 * (u.max() - u.min())
    m = np.abs(u - uc) <= shrink * half
    d = float(np.percentile(P[m, 0], pct))
    return np.array([d, d * uc]) - c


def correct_skew_bias(xb, yb, phi, cam_x, W, shrink, pct, gain):
    """Diem tam mat truoc DA HIEU CHINH (khung xe) tu diem detector (xb, yb), phi = yaw pallet so voi xe."""
    if gain == 0.0:
        return xb, yb
    meas = np.array([xb - cam_x, yb], dtype=np.float64)
    c = meas.copy()
    for _ in range(8):
        c = meas - gain * _detector_bias(float(c[0]), float(c[1]), phi, W, shrink, pct)
    return float(c[0]) + cam_x, float(c[1])


def apply_offsets(x, y, yaw, lat_off, yaw_off_deg):
    """Bu sai so he thong: dich ngang (khung pallet) + cong yaw."""
    x += -math.sin(yaw) * lat_off
    y += math.cos(yaw) * lat_off
    return x, y, norm_angle(yaw + math.radians(yaw_off_deg))


def approach_pose(x, y, yaw, dist_back):
    """Diem cach diem pallet `dist_back` (doc phap tuyen), huong xe = yaw pallet."""
    return x - dist_back * math.cos(yaw), y - dist_back * math.sin(yaw), yaw


def line_errors(rx, ry, ryaw, px, py, psi, face_off=0.0):
    """Sai so cua xe so voi duong thang qua (px,py) huong psi.

    e_yaw : psi - yaw_xe          (>0: xe can quay trai)
    e_lat : >0 = xe nam ben TRAI duong (can di sang phai)
    a     : toa do doc duong tinh tu MAT TRUOC pallet (am = chua toi mat pallet)
    """
    e_yaw = norm_angle(psi - ryaw)
    dx, dy = rx - px, ry - py
    e_lat = -math.sin(psi) * dx + math.cos(psi) * dy
    a = math.cos(psi) * dx + math.sin(psi) * dy - face_off
    return e_yaw, e_lat, a


def steer_wz(e_lat, ryaw, psi, k_yaw, k_lat, max_offset_rad, max_wz):
    """Stanley: huong muc tieu = psi - atan(k_lat * e_lat) (gioi han)."""
    off = clamp(math.atan(k_lat * e_lat), -max_offset_rad, max_offset_rad)
    e_h = norm_angle(psi - off - ryaw)
    return clamp(k_yaw * e_h, -max_wz, max_wz)


def rotate_wz(e, k_yaw, min_wz, max_wz):
    mag = clamp(k_yaw * abs(e), min_wz, max_wz)
    return math.copysign(mag, e)


# ----------------------------------------------------------------------
# Bo dieu khien tiep can (python thuan -> test duoc ngoai ROS)
# ----------------------------------------------------------------------
class ApproachController:
    """Lui (neu gan) -> xoay -> di ngang -> xoay lai -> tien toi cong -> kiem tra ->
    tien thang -> dung theo sieu am. Moi pose o khung `insertion_frame`."""

    ENTER, RETREAT, ALIGN, SIDE_TURN, SIDE_DRIVE = \
        'ENTER', 'RETREAT', 'ALIGN', 'SIDE_TURN', 'SIDE_DRIVE'
    CONVERGE, GATE, LOCK = 'CONVERGE', 'GATE', 'LOCK'
    ALIGN_PHASES = (ENTER, RETREAT, ALIGN, SIDE_TURN, SIDE_DRIVE)

    def __init__(self, p: dict, stage_m: float, align_only: bool = False):
        self.p = p
        self.stage_m = stage_m
        self.align_only = bool(align_only)
        self.log = []
        self.reset()

    def reset(self):
        self.phase = self.ENTER
        self.insertion_only = False
        self.t_start = None
        self.t_phase = 0.0
        self._wait_t0 = None
        self._rot_tries = 0
        self._steer_on = False
        self._pulse_until = None
        self._pulse_wz = 0.0
        self._pgain = None
        self._last_e = None
        self.sidesteps = 0
        self.sidestep_distance_m = 0.0
        self.gate_retries = 0
        # DROP-only recovery budget. This belongs to the controller instance so
        # STOP/Resume and phase transitions cannot silently reset it.
        self.alignment_retries = 0
        self._alignment_error_before_retry = None
        self.err = (0.0, 0.0, 0.0)      # e_lat, e_yaw, a
        self._ref = (0.0, 0.0)
        self._side_dir = 1.0
        self._side_h = 0.0
        self._side_e0 = 0.0
        self._side_last_pose = None
        self._side_progress_start = None
        self._progress_phase = None
        self._progress_start_metric = None
        self._progress_metric_now = None
        self._a_lock0 = 0.0
        self.log = []

    # ---- helpers ----
    def _goto(self, phase, now):
        self.phase = phase
        self.t_phase = now
        self._wait_t0 = None
        self._rot_tries = 0
        self._steer_on = False
        self._pulse_until = None
        self._pgain = None
        self._last_e = None

    def _fail(self, msg):
        return 0.0, 0.0, None, msg

    def _phase_metric(self, ph, e_lat, e_yaw, a, ryaw):
        p = self.p
        if ph == self.RETREAT:
            return max(0.0, a + self.stage_m)
        if ph == self.ALIGN:
            return max(abs(e_yaw) / max(math.radians(p['align_accept_deg']), 1e-6),
                       abs(e_lat) / max(p['lat_tol_cm'] / 100.0, 1e-6))
        if ph == self.SIDE_TURN:
            return abs(norm_angle(self._side_h - ryaw))
        if ph == self.SIDE_DRIVE:
            return abs(e_lat)
        if ph == self.CONVERGE:
            a_gate = -(float(p['fork_front_m']) + float(p['gate_margin_m']))
            return max(0.0, a_gate - a)
        if ph == self.GATE:
            return max(abs(e_lat) / max(float(p['gate_lat_cm']) / 100.0, 1e-6),
                       abs(e_yaw) / max(math.radians(float(p['gate_yaw_deg'])), 1e-6))
        return 0.0

    def phase_progress_ratio(self):
        start, current = self._progress_start_metric, self._progress_metric_now
        if start is None or current is None or start <= 1e-6:
            return 0.0
        return max(0.0, (start - current) / start)

    def restart_align(self, now):
        self._goto(self.ALIGN, now)

    def resume_converge(self, now, insertion_only=False):
        """Resume driving; raised forks may steer, but never turn/side-step."""
        self.insertion_only = bool(insertion_only)
        self._goto(self.CONVERGE, now)

    def begin_drop_alignment_retry(self, now, pose, error):
        """Reuse the original straight RETREAT -> ALIGN path before raising forks."""
        if (self.insertion_only or self.phase not in (*self.ALIGN_PHASES, self.CONVERGE)
                or self.alignment_retries >= 2):
            return False, 'Alignment retry budget exhausted, phase not retryable, or forks already raised'
        rx, ry, ryaw = pose
        e_lat, e_yaw, a = error
        if (not all(math.isfinite(v) for v in (*pose, *error))
                or a + float(self.p['fork_front_m']) >= -0.02
                or abs(e_lat) > float(self.p['max_sidestep_m'])
                or abs(e_yaw) > math.radians(float(self.p['side_accept_deg']))):
            return False, 'Alignment retry refused: approach geometry/angle is outside the safe pre-lift envelope'
        quality = max(abs(e_lat) / max(float(self.p['lat_tol_cm']) / 100.0, 1e-6),
                      abs(e_yaw) / max(math.radians(float(self.p['align_accept_deg'])), 1e-6))
        if (self._alignment_error_before_retry is not None
                and quality >= self._alignment_error_before_retry - 0.05):
            return (False, f'Alignment did not improve (quality={quality:.3f}, '
                    f'previous={self._alignment_error_before_retry:.3f})')
        self.alignment_retries += 1
        self._alignment_error_before_retry = quality
        self._ref = (rx, ry)
        self._goto(self.RETREAT, now)
        self.log.append(
            f'[ALIGN_RETRY {self.alignment_retries}/2] stop confirmed; '
            f'retreat to alignment distance then reuse ALIGN (lat={e_lat*100:+.3f} cm, '
            f'yaw={math.degrees(e_yaw):+.3f} deg, a={a:.3f} m, quality={quality:.3f})')
        return True, 'alignment retry started'

    def _min_wz(self, wz, e_h):
        """Bu vung chet ma sat khi dang chay: co tre hai nguong de khong chop."""
        m = self.p['drive_min_wz']
        if m <= 0.0:
            return wz
        e = abs(e_h)
        if self._steer_on:
            if e < math.radians(self.p['drive_db_off_deg']):
                self._steer_on = False
        elif e > math.radians(self.p['drive_db_on_deg']):
            self._steer_on = True
        if self._steer_on and abs(wz) < m:
            return math.copysign(m, e_h if wz == 0.0 else wz)
        return wz

    def _steer(self, e_lat, ryaw, psi, k_lat, max_off_deg):
        p = self.p
        off = clamp(math.atan(k_lat * e_lat), -math.radians(max_off_deg), math.radians(max_off_deg))
        e_h = norm_angle(psi - off - ryaw)
        wz = clamp(p['k_yaw'] * e_h, -p['max_wz'], p['max_wz'])
        return self._min_wz(wz, e_h)

    def _turn(self, now, e, stop, accept):
        """Xoay tai cho ve e=0. Return (wz, state): 'run' | 'ok' | 'fail'.

        Lech lon: xoay lien tuc. Lech nho (< pulse_zone): xoay tung NHIP ngan o min_wz,
        dung, cho het quan tinh, DO LAI roi moi quyet dinh nhip tiep. Neu sau nhip
        sai so doi dau (vot qua) -> nhip sau ngan di mot nua. Khong bao gio xoay lien tuc
        khi gan dich nen khong the lac trai-phai."""
        p = self.p
        if self._pgain is None:
            self._pgain = float(p['pulse_gain'])
        if self._pulse_until is not None:                 # dang trong 1 nhip
            if now < self._pulse_until:
                return self._pulse_wz, 'run'
            self._pulse_until = None
            self._wait_t0 = now
            return 0.0, 'run'
        if self._wait_t0 is not None:                     # cho on dinh
            if now - self._wait_t0 < p['rot_settle_s']:
                return 0.0, 'run'
            self._wait_t0 = None
            if self._last_e is not None and e * self._last_e < 0.0 and abs(e) > 0.3 * stop:
                self._pgain = max(0.15, self._pgain * 0.5)   # vua vot qua -> nhip ngan hon
            self._last_e = e
            if abs(e) <= stop:
                return 0.0, 'ok'
            self._rot_tries += 1
            if self._rot_tries > int(p['max_pulses']):
                return (0.0, 'ok') if abs(e) <= accept else (0.0, 'fail')
            dur = clamp(self._pgain * abs(e) / p['min_wz'], 0.05, 0.5)
            self._pulse_wz = math.copysign(p['min_wz'], e)
            self._pulse_until = now + dur
            return self._pulse_wz, 'run'
        if abs(e) <= math.radians(p['pulse_zone_deg']):   # vao vung nhip: dung lai, do
            self._wait_t0 = now
            return 0.0, 'run'
        return rotate_wz(e, p['k_yaw'], p['min_wz'], p['max_wz']), 'run'

    # ---- main step: (vx, wz, done_msg|None, fail_msg|None) ----
    def step(self, now, pose, line, us_count, us_fresh):
        p = self.p
        rx, ry, ryaw = pose
        px, py, psi = line
        e_yaw, e_lat, a = line_errors(rx, ry, ryaw, px, py, psi, p['face_offset_m'])
        self.err = (e_lat, e_yaw, a)
        fork = p['fork_front_m']
        a_gate = -(fork + p['gate_margin_m'])
        tol = math.radians(p['align_tol_deg'])

        if self.t_start is None:
            self.t_start = now
        if now - self.t_start > p['total_timeout_s']:
            return self._fail('Qua thoi gian tong')

        ph = self.phase
        metric = self._phase_metric(ph, e_lat, e_yaw, a, ryaw)
        if self._progress_phase != ph:
            self._progress_phase = ph
            self._progress_start_metric = metric
        self._progress_metric_now = metric

        if self.insertion_only and ph in self.ALIGN_PHASES:
            return self._fail('Sau lift chi duoc tien bu sai lech, khong xoay/di ngang')

        if ph == self.ENTER:
            if a + fork > -0.02:
                return self._fail(f'Mui cang da toi/qua mat pallet (a={a*100:.0f} cm) -> khong tu dong')
            if abs(e_lat) > p['max_sidestep_m']:
                return self._fail(f'Lech ngang {e_lat*100:.0f} cm > {p["max_sidestep_m"]*100:.0f} cm '
                                  f'(pose pallet hoac Nav2 sai) -> detect lai')
            self._ref = (rx, ry)
            self._goto(self.RETREAT if a > -p['rot_clear_m'] else self.ALIGN, now)
            if self.phase == self.RETREAT:
                self.log.append(f'Qua gan pallet (a={a*100:.0f} cm) -> lui ra de co cho xoay')
            return 0.0, 0.0, None, None

        if ph == self.RETREAT:
            if a <= -self.stage_m:
                self._goto(self.ALIGN, now)
                return 0.0, 0.0, None, None
            if math.hypot(rx - self._ref[0], ry - self._ref[1]) > p['retreat_max_m'] \
                    or now - self.t_phase > 25.0:
                return self._fail('Lui qua xa/qua thoi gian ma van chua du cho xoay')
            wz = self._min_wz(clamp(p['k_yaw'] * e_yaw, -0.2, 0.2), e_yaw)
            return -p['retreat_speed'], wz, None, None

        if ph == self.ALIGN:
            if now - self.t_phase > p['align_timeout_s']:
                return self._fail('Canh goc qua thoi gian')
            wz, st = self._turn(now, e_yaw, tol, math.radians(p['align_accept_deg']))
            if st == 'fail':
                return self._fail(f'Xoay {self._rot_tries} nhip van lech {math.degrees(e_yaw):+.1f} deg '
                                  f'(min_wz qua lon/qua nho? xem odom)')
            if st != 'ok':
                return 0.0, wz, None, None
            lat_tol = p['lat_tol_cm'] / 100.0
            if abs(e_lat) > lat_tol:
                if self.sidesteps < int(p['max_sidesteps']):
                    self.sidesteps += 1
                    self._side_dir = 1.0 if e_lat > 0 else -1.0
                    self._side_h = norm_angle(psi - self._side_dir * math.pi / 2.0)
                    self._side_e0 = abs(e_lat)
                    self.log.append(f'Lech ngang {e_lat*100:+.1f} cm -> di ngang (lan {self.sidesteps})')
                    self._goto(self.SIDE_TURN, now)
                    return 0.0, 0.0, None, None
                if abs(e_lat) > p['gate_lat_cm'] / 100.0:
                    return self._fail(f'Di ngang {self.sidesteps} lan van lech {e_lat*100:+.1f} cm')
            if self.align_only:
                return 0.0, 0.0, 'TF alignment complete', None
            self._goto(self.CONVERGE, now)
            return 0.0, 0.0, None, None

        if ph == self.SIDE_TURN:
            if now - self.t_phase > p['align_timeout_s']:
                return self._fail('Xoay de di ngang qua thoi gian')
            e_h = norm_angle(self._side_h - ryaw)
            wz, st = self._turn(now, e_h, math.radians(p['side_tol_deg']),
                                math.radians(p['side_accept_deg']))
            if st == 'fail':
                return self._fail('Xoay de di ngang khong dat huong')
            if st != 'ok':
                return 0.0, wz, None, None
            self._ref = (rx, ry)
            self._side_last_pose = (rx, ry)
            self._side_progress_start = self.sidestep_distance_m
            self._goto(self.SIDE_DRIVE, now)
            return 0.0, 0.0, None, None

        if ph == self.SIDE_DRIVE:
            traveled = math.hypot(rx - self._ref[0], ry - self._ref[1])
            # Account each observed increment immediately. A stop/retry during
            # SIDE_DRIVE must not erase the distance already travelled.
            if self._side_last_pose is None:
                self._side_last_pose = self._ref
                dx, dy = rx - self._side_last_pose[0], ry - self._side_last_pose[1]
                self.sidestep_distance_m += math.hypot(dx, dy)
                self._side_last_pose = (rx, ry)
            else:
                dx, dy = rx - self._side_last_pose[0], ry - self._side_last_pose[1]
                self.sidestep_distance_m += math.hypot(dx, dy)
                self._side_last_pose = (rx, ry)
            budget = float(p['max_sidestep_m']) * int(p['max_sidesteps'])
            if self.sidestep_distance_m > budget + 1e-6:
                return self._fail('Tong quang duong di ngang da vuot ngan sach operation')
            if e_lat * self._side_dir <= p['side_done_cm'] / 100.0:
                self._goto(self.ALIGN, now)
                return 0.0, 0.0, None, None
            if (traveled > min(self._side_e0 + 0.05, float(p['max_sidestep_m']))
                    or now - self.t_phase > 20.0):
                return self._fail('Di ngang khong het lech (odom/ban xe?)')
            e_h = norm_angle(self._side_h - ryaw)
            wz = self._min_wz(clamp(p['k_yaw'] * e_h, -0.2, 0.2), e_h)
            return p['side_speed'], wz, None, None

        if ph == self.CONVERGE:
            if now - self.t_phase > p['insert_timeout_s']:
                return self._fail('Tien toi cong qua thoi gian')
            if a >= a_gate:
                self._goto(self.GATE, now)
                return 0.0, 0.0, None, None
            if abs(e_yaw) > math.radians(p['realign_deg']):
                if self.insertion_only:
                    return self._fail(
                        f'Lech goc sau lift {math.degrees(e_yaw):+.1f} deg -> dung, khong xoay lai')
                self.log.append(f'Lech goc {math.degrees(e_yaw):+.1f} deg khi tien -> dung xoay lai')
                self._goto(self.ALIGN, now)
                return 0.0, 0.0, None, None
            wz = self._steer(e_lat, ryaw, psi, p['k_lat_conv'], p['conv_max_offset_deg'])
            return p['insert_speed'], wz, None, None

        if ph == self.GATE:
            if now - self.t_phase < p['gate_pause_s']:
                return 0.0, 0.0, None, None
            lat_cm, yaw_deg = e_lat * 100.0, math.degrees(e_yaw)
            if abs(lat_cm) <= p['gate_lat_cm'] and abs(yaw_deg) <= p['gate_yaw_deg']:
                self.log.append(f'QUA CONG: lat={lat_cm:+.1f} cm yaw={yaw_deg:+.1f} deg '
                                f'(mui cang cach mat pallet {-(a + fork)*100:.0f} cm)')
                self._a_lock0 = a
                self._goto(self.LOCK, now)
                return 0.0, 0.0, None, None
            if self.insertion_only:
                return self._fail(f'Khong qua cong sau lift: lat={lat_cm:+.1f} cm '
                                  f'yaw={yaw_deg:+.1f} deg -> dung, khong lui canh lai')
            if (self.gate_retries < int(p['max_gate_retries'])
                    and self.alignment_retries < 2):
                self.gate_retries += 1
                self.alignment_retries += 1
                self._alignment_error_before_retry = max(
                    abs(e_lat) / max(float(p['lat_tol_cm']) / 100.0, 1e-6),
                    abs(e_yaw) / max(math.radians(float(p['align_accept_deg'])), 1e-6))
                self.log.append(f'KHONG QUA CONG: lat={lat_cm:+.1f} cm yaw={yaw_deg:+.1f} deg '
                                f'-> lui ra lam lai (alignment retry '
                                f'{self.alignment_retries}/2; gate {self.gate_retries}/'
                                f'{int(p["max_gate_retries"])})')
                self._goto(self.RETREAT, now)
                self._ref = (rx, ry)
                return 0.0, 0.0, None, None
            return self._fail(f'Khong qua cong sau {self.gate_retries} lan lui: '
                              f'lat={lat_cm:+.1f} cm yaw={yaw_deg:+.1f} deg')

        if ph == self.LOCK:
            depth = a - self._a_lock0                    # quang da tien tu cong
            if abs(e_lat) * 100.0 > p['lock_lat_abort_cm'] or \
                    abs(math.degrees(e_yaw)) > p['lock_yaw_abort_deg']:
                return self._fail(f'Lech trong luc vao: lat={e_lat*100:+.1f} cm '
                                  f'yaw={math.degrees(e_yaw):+.1f} deg -> dung')
            if depth > p['max_insert_m']:
                return self._fail(f'Da tien {depth:.2f} m tu cong ma sieu am chua dat nguong -> dung')
            if now - self.t_phase > p['insert_timeout_s']:
                return self._fail('Tien vao qua thoi gian')
            if not us_fresh:
                return self._fail('Mat du lieu sieu am -> dung xe')
            if us_count > 0:
                if depth >= p['us_arm_m'] and us_count >= max(1, int(p['confirm_count'])):
                    return 0.0, 0.0, f'Vao pallet {depth*100:.0f} cm tu cong, sieu am du mau', None
                return 0.0, 0.0, None, None
            wz = self._steer(e_lat, ryaw, psi, p['lock_k_lat'], p['lock_max_offset_deg'])
            return p['insert_speed'], wz, None, None

        return self._fail(f'phase la: {ph}')


PHASE_TEXT = {
    'ENTER': 'Kiem tra vi tri...',
    'RETREAT': 'Lui ra de co cho xoay',
    'ALIGN': 'Xoay thang huong pallet',
    'SIDE_TURN': 'Xoay de di ngang',
    'SIDE_DRIVE': 'Di ngang cho het lech',
    'CONVERGE': 'Tien toi cong pallet',
    'GATE': 'Dung o cong, do lai x,y,yaw',
    'LOCK': 'Tien vao pallet (giu huong)',
}


class PalletMission(PalletRecovery, Node):

    def __init__(self):
        super().__init__(NODE_NAME)

        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in DEFAULTS}

        # diem dem (khoang cach base_footprint -> mat pallet)
        self.stage_m = max(float(self.p['standoff_m']), float(self.p['min_staging_m']),
                           float(self.p['rot_clear_m']) + 0.03)
        if self.stage_m > float(self.p['standoff_m']) + 1e-6:
            self.get_logger().warn(
                f"standoff_m={self.p['standoff_m']:.2f} qua gan de xoay/di ngang an toan "
                f"-> dung {self.stage_m:.2f} m (mat pallet -> base_footprint)")

        # ---------------- State ----------------
        self._session_id = uuid.uuid4().hex
        self._operation_id = 0
        self._alignment_telemetry = AlignmentTelemetry()
        self._visual_release = None
        self._resume_operation_id = None
        self._last_resumed_checkpoint_id = 0
        self._checkpoint = None
        self._manager_busy = None
        self._manager_status_t = 0.0
        self._nav_epoch = 0
        self._nav_retry_at = None
        self._nav_retry_count = 0
        self._owned_nav_result = None
        self._nav_pending = None
        self._nav_results = []
        self._stop_request_futures = []
        self._resume_still_since = None
        self._lift_still_since = None
        self._lift_still_anchor = None
        self._lift_resume_after = None
        self._state = IDLE
        self._msg = 'San sang'
        self._samples = deque(maxlen=600)
        self._tf_hist = deque(maxlen=120)   # (t, x, y, yaw) map->odom luc detect
        self._result = None
        self._pre = None
        self._pallet_ins = None             # (x, y, yaw) trong insertion_frame, DONG BANG luc Detect OFF
        self._line = None
        self._det_proc = None
        self._det_kill_at = None
        self._det_prewarm_retry_t = 0.0
        self._pick_warming = False
        self._pick_start_pending = False
        self._detector_command = None
        self._pick_route_state = ''
        self._pick_route_classes = []
        self._pick_route_time = 0.0

        self._goal_handle = None
        self._settle_t0 = 0.0
        self._settle_tf = []
        self._handoff_t0 = None
        self._retrieval_pick_nav = None
        self._retrieval_pick_nav_elapsed = 0.0
        self._tf_miss = 0
        self._tf_wait_since = None
        self._range_wait_since = None
        self._waiting_sensor = ''
        self._sensor_return_state = None
        self._ctl = ApproachController(self.p, self.stage_m)
        self._phase_shown = None
        self._trimmed = False

        self._calib = None              # (y pallet trong khung xe, yaw pallet so voi xe) luc Detect OFF
        self._us_cm = None
        self._us_echoes = deque(maxlen=32)  # (measurement time, cm) for distinct-ping checks
        self._us_contact_stop = False
        self._us_stamp_ns = 0
        self._us_close_vote_t = 0.0
        self._us_valid_for_prelift = False
        self._us_t = 0.0
        self._us_count = 0
        self._us_pick_confirmed = False

        self._lift_cm = None
        self._lift_t = 0.0
        self._lift_t0 = 0.0
        self._lift_h0 = 0.0
        self._lift_moved = False
        self._lift_settle_t0 = None    # thang do "da dat du chieu cao" (cho on dinh)
        self._ins_msg = ''
        self._lift_goal = 0.0           # chieu cao dich cua lan nang/ha hien tai (cm)
        self._lift_is_home = False      # True: dang ha ve Home (LOWERING)

        # ---------------- Cargo (box on lift?) ----------------
        # True/False/None, OWNED by the state machine so the web cargo card is
        # meaningful in EVERY phase (the raw ultrasonic only says "something
        # in front", not whether we are actually carrying a box):
        #   True  - box grabbed: set when lift reached its goal and we back
        #           away with the load (_begin_backoff).
        #   False - box placed / before pickup: set when the cycle is DONE
        #           (lift lowered onto the shelf) or when a fresh detect
        #           (pickup) starts.
        #   None  - unknown (node just started, no cycle yet).
        self._cargo = None

        self._bo_ref = (0.0, 0.0)       # diem bat dau lui (insertion_frame)
        self._bo_t0 = 0.0
        self._bo_dist = 0.0
        self._bo_tf_miss = 0
        self._home = None               # (x, y, yaw) trong map, dat bang set_home
        self._route_path_loaded = None
        self._route_path_last_received = 0.0

        # ---------------- Drop / cargo / shelf ----------------
        self._mode = 'pick'             # 'pick' | 'drop' (dung chung ApproachController)
        self._retrieval_mode = False
        self._retrieval_align_only = False
        self._retrieval_nav_active = None
        self._retrieval_nav_t = 0.0
        self._retrieval_slot = ''
        self._retrieval_pose = None
        self._retrieval_pose_t = 0.0
        self._retrieval_pose_stamp_ns = 0
        self._retrieval_carry_height_cm = None
        self._retrieval_pick_lift_cm = None
        self._lift_next = 'pick_backoff'
        self._bo_after = 'pick'
        self._bo_timeout = float(self.p['backoff_timeout_s'])
        self._drop = None               # dict thong tin lan drop hien tai
        self._placement_anchor = None
        self._drop_nav = None           # per-goal ownership; late callbacks cannot resume DROP
        self._drop_odom_t = 0.0
        self._drop_odom_speed = None
        self._drop_lifted = False
        self._rack_trimmed = False
        self._rack_trim_frame = None
        self._drop_back_m = 0.0
        self._cargo_samples = deque(maxlen=300)   # (t, class, height_m) tu /pallet/cargo
        self._cargo_class = None        # 'medium' | 'tall' | 'unknown' | None
        self._cargo_type = None         # 'A' | 'B' | None
        self._cargo_h = None            # m
        self._cargo_why = ''
        self._shelf = None
        self._shelf_cfg = {}
        self._shelf_err = ''
        self._shelf_data = None
        self._shelf_t = 0.0
        self._drop_stop_cm = float(self.p['drop_stop_dist_cm'])
        self._load_shelf()

        # ---------------- ROS I/O ----------------
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_status = self.create_publisher(String, f'/{NODE_NAME}/status', 10)
        route_qos = QoSProfile(depth=1)
        route_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        route_qos.reliability = ReliabilityPolicy.RELIABLE
        self._route_path_sub = self.create_subscription(
            String, '/navigation/route_yaml_path', self._on_route_path, route_qos)
        self.pub_markers = self.create_publisher(MarkerArray, f'/{NODE_NAME}/markers', 10)
        self.pub_pallet = self.create_publisher(PoseStamped, f'/{NODE_NAME}/pallet_pose', latched)
        self.pub_pre = self.create_publisher(PoseStamped, f'/{NODE_NAME}/pre_pose', latched)
        self.pub_cmd = self.create_publisher(Twist, self.p['cmd_vel_topic'], 10)
        self.pub_esp32 = self.create_publisher(String, self.p['esp32_cmd_topic'], 10)
        detector_enable_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub_detector_enable = self.create_publisher(
            Bool, '/pallet_detector/enable', detector_enable_qos)
        self.pub_detector_enable.publish(Bool(data=False))

        self.create_subscription(String, '/mission_supervisor/status', self._on_pick_route, 1)
        self.create_subscription(PoseStamped, self.p['pose_topic'], self._on_pose, 10)
        self.create_subscription(PoseStamped, '/pallet_retrieval/selected_pose',
                                 self._on_retrieval_pose, 10)
        self.create_subscription(String, '/pallet_retrieval/selected_slot',
                                 self._on_retrieval_slot, 10)
        self.create_subscription(Range, self.p['range_topic'], self._on_range, 10)
        self.create_subscription(String, self.p['esp32_cmd_topic'], self._on_lift_command, 10)
        self.create_subscription(JointState, self.p['joint_states_topic'],
                                 self._on_joint_states, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.p['drop_odom_topic'],
                                 self._on_drop_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/aruco_b1/status', self._on_anchor_status, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self._on_retrieval_nav_status, 10)
        self.create_subscription(String, self.p['cargo_topic'], self._on_cargo, 10)
        self.create_subscription(Int8MultiArray, self.p['shelf_topic'], self._on_shelf, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._manager_stop_cli = self.create_client(Trigger, '/mission_manager/stop')
        self.create_subscription(String, '/mission/status', self._on_manager_status, 10)
        self._cancel_all_cli = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal')

        self.create_service(SetBool, f'{NODE_NAME}/detect', self._srv_detect)
        self.create_service(Trigger, f'{NODE_NAME}/go_to_pallet', self._srv_go)
        self.create_service(Trigger, f'{NODE_NAME}/lift_home', self._srv_lift_home)
        self.create_service(Trigger, f'{NODE_NAME}/stop', self._srv_stop)
        self.create_service(Trigger, f'{NODE_NAME}/resume', self._srv_resume)
        self.create_service(Trigger, f'{NODE_NAME}/confirm_empty', self._srv_confirm_empty)
        self.create_service(Trigger, f'{NODE_NAME}/reset', self._srv_reset)
        self.create_service(Trigger, f'{NODE_NAME}/discard_recovery', self._srv_discard_recovery)
        self.create_service(Trigger, f'{NODE_NAME}/calibrate', self._srv_calibrate)
        self.create_service(Trigger, f'{NODE_NAME}/set_home', self._srv_set_home)
        self.create_service(Trigger, f'{NODE_NAME}/drop', self._srv_drop)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_pick',
                            self._srv_retrieval_pick)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_home',
                            self._srv_retrieval_home)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_align',
                            self._srv_retrieval_align)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_release',
                            self._srv_retrieval_release)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_backoff',
                            self._srv_retrieval_backoff)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_detector_start',
                            self._srv_retrieval_detector_start)
        self.create_service(Trigger, f'{NODE_NAME}/retrieval_detector_stop',
                            self._srv_retrieval_detector_stop)

        self.create_timer(CONTROL_PERIOD_S, self._tick)
        self.create_timer(0.5, self._slow_tick)

        self.get_logger().info(f'Pallet Mission ready (staging {self.stage_m:.2f} m)')
        self._publish_status()

    def _reload_params(self, recompute_stage: bool):
        """Doc lai tham so (ros2 param set ... co hieu luc ngay, khong can khoi dong lai node)."""
        try:
            self.p.update({k: self.get_parameter(k).value for k in DEFAULTS})
        except Exception as e:
            self.get_logger().warn(f'reload params failed: {e}')
            return
        if recompute_stage:
            self.stage_m = max(float(self.p['standoff_m']), float(self.p['min_staging_m']),
                               float(self.p['rot_clear_m']) + 0.03)

    # ==================================================================
    def _set_state(self, state: str, msg: str = '', fail_phase=None):
        if state not in (NAVIGATING, HOMING):
            self._nav_retry_at = None
        if state in (*BUSY_STATES, DETECTING) and self._state not in (*BUSY_STATES, DETECTING):
            if self._resume_operation_id is None:
                self._operation_id += 1
            self._resume_operation_id = None
        if state in (FAILED, STOPPED):
            self._capture_recovery()
            if self._waiting_sensor == 'ultrasonic':
                self._waiting_sensor = ''
                self._sensor_return_state = self._range_wait_since = None
            self._cancel_all_nav()
            self._halt()
            self._lift_stop()
        self._state = state
        self._msg = msg
        # pha ApproachController luc FAILED (None neu khong phai loi approach) -> supervisor
        # chi tu thu lai khi cang chua vao pallet/ke.
        self._fail_phase = fail_phase if state == FAILED else None
        self.get_logger().info(f'[{state}] {msg}')
        self._publish_status()

    def _publish_status(self):
        pallet = None
        if self._result:
            pallet = {'x': round(self._result['x'], 4), 'y': round(self._result['y'], 4),
                      'yaw_deg': round(math.degrees(self._result['yaw']), 2),
                      'stable': bool(self._result['stable'])}
        pre = None
        if self._pre:
            pre = {'x': round(self._pre[0], 4), 'y': round(self._pre[1], 4),
                   'yaw_deg': round(math.degrees(self._pre[2]), 2)}
        us = None
        if self._us_cm is not None and math.isfinite(self._us_cm):
            us = round(self._us_cm, 1)
        us_fresh = (self._us_t > 0.0 and
                    time.monotonic() - self._us_t <= float(self.p['range_stale_s']))
        live = None
        if self._state == DETECTING and self._samples:
            s = self._samples[-1]
            live = {'x': round(s[1], 3), 'y': round(s[2], 3),
                    'yaw_deg': round(math.degrees(s[3]), 1)}
        sampling_ready = False
        if live:
            est, _ = estimate_pallet(
                list(self._samples), time.monotonic(), self.p['final_window_s'],
                int(self.p['min_samples']), self.p['max_sample_age_s'],
                self.p['max_pos_std_m'], self.p['max_yaw_std_deg'])
            sampling_ready = bool(est and (est['stable'] or not self.p['require_stable'])
                                  and self._cargo_estimate()[1] is not None)
        lift = self._lift_height_now()
        err = None
        if self._state in (ALIGNING, INSERTING, AUTO_RECOVERING, WAITING_FOR_SENSOR):
            e_lat, e_yaw, a = self._ctl.err
            my = self._map_yaw_err()
            err = {'lat_cm': round(e_lat * 100, 1), 'yaw_deg': round(math.degrees(e_yaw), 1),
                   'to_face_cm': round(-a * 100, 0),
                   'yaw_map_deg': None if my is None else round(my, 1)}
        d = {'session_id': self._session_id, 'operation_id': self._operation_id,
             'last_resumed_checkpoint_id': self._last_resumed_checkpoint_id, 'state': self._state, 'msg': self._msg, 'samples': len(self._samples),
             'sampling_ready': sampling_ready, 'live': live, 'pallet': pallet, 'pre': pre, 'us_cm': us,
             'us_count': self._us_count if self._recent_echo(time.monotonic()) else 0,
             'us_fresh': us_fresh,
             'recent_echo_cm': round(self._us_echoes[-1][1], 1) if self._recent_echo(time.monotonic()) else None,
             'us_pick_confirmed': self._us_pick_confirmed,
             'lift_cm': None if lift is None else round(lift, 1),
             'cargo': self._cargo,
             'cargo_class': self._cargo_class, 'cargo_type': self._cargo_type,
             'cargo_h_cm': None if self._cargo_h is None else round(self._cargo_h * 100.0, 1),
             'cargo_why': self._cargo_why,
             'mode': self._mode, 'drop': self._drop_status(), 'shelf': self._shelf_status(),
             'sel': {'cargo': str(self.get_parameter('cargo_type_override').value),
                     'slot': str(self.get_parameter('drop_slot').value)},
             'phase': self._ctl.phase if self._state in (ALIGNING, INSERTING,
                                                          AUTO_RECOVERING, WAITING_FOR_SENSOR) else None,
             'handling_status': self._handling_status(),
             'waiting_for': getattr(self, '_waiting_sensor', '') or None,
             'retries': {'alignment': self._ctl.alignment_retries,
                         'gate': self._ctl.gate_retries,
                         'sidesteps': self._ctl.sidesteps,
                         'sidestep_distance_m': round(self._ctl.sidestep_distance_m, 4)},
             'rack_trimmed': self._rack_trimmed,
             'insertion_only': self._ctl.insertion_only,
             'fail_phase': getattr(self, '_fail_phase', None),
             'recovery': self._recovery_status(),
             'err': err}
        # Display-only travel endpoints. A DROP pre-lift or retrieval alignment
        # also uses LIFTING, but neither transfers ownership onto a shelf.
        lifting = (self._state == LIFTING or (self._state in (FAILED, STOPPED)
                   and (self._checkpoint or {}).get('state') == LIFTING))
        if lifting and lift is not None:
            if ((self._lift_next == 'pick_backoff' and self._mode == 'pick' and self._us_pick_confirmed)
                    or (self._lift_next == 'drop_release' and self._mode == 'drop')):
                d['visual_lift'] = {'action': self._lift_next, 'start_m': self._lift_h0 / 100,
                                    'goal_m': self._lift_goal / 100, 'height_m': lift / 100}
        release = self._visual_release
        if release and release['operation_id'] == self._operation_id:
            d['visual_release'] = {**release, 'age_s': time.monotonic() - release['at']}
            del d['visual_release']['at']
        d['analytics'] = self._alignment_telemetry.snapshot(
            (self._session_id, self._operation_id), self.p['insertion_frame'], self.p['base_frame'],
            self._line, self._ctl.p, self._state in (ALIGNING, INSERTING, AUTO_RECOVERING),
            self._waiting_sensor, self._ctl.phase, self._ctl.align_only)
        m = String()
        m.data = json.dumps(d)
        self.pub_status.publish(m)

    def _handling_status(self):
        if self._nav_retry_at is not None:
            return AUTO_RECOVERING
        if self._state in (AUTO_RECOVERING, WAITING_FOR_SENSOR):
            return self._state
        if self._state in (FAILED, STOPPED) and self._checkpoint is not None:
            return 'NEED_OPERATOR'
        if self._state == FAILED:
            return FAILED
        return None

    # ==================================================================
    # Subscriptions
    # ==================================================================
    def _on_pose(self, msg: PoseStamped):
        if self._state != DETECTING:
            return
        if msg.header.frame_id != self.p['map_frame']:
            self.get_logger().warn(
                f"/pallet/pose frame '{msg.header.frame_id}' != '{self.p['map_frame']}'",
                throttle_duration_sec=3.0)
            return
        self._samples.append((time.monotonic(), msg.pose.position.x,
                              msg.pose.position.y, yaw_from_quat(msg.pose.orientation)))

    def _recent_echo(self, now):
        return (bool(self._us_echoes) and
                0 <= now - self._us_echoes[-1][0] <= min(self.p['echo_window_s'], self.p['range_stale_s']))

    def _insertion_echo_ready(self, now):
        return self._us_cm is not None and math.isfinite(self._us_cm) and self._recent_echo(now)

    def _insertion_range_fresh(self, now):
        # A stamped +inf is a live ping without a distance measurement.
        return (self._us_cm is not None and
                0 <= now - self._us_t <= min(self.p['echo_window_s'], self.p['range_stale_s']))

    def _contact_cleared(self, now):
        """Release a measured close stop only on two independent clear returns."""
        if not self._insertion_echo_ready(now):
            return False
        latest = self._us_echoes[-1][0]
        window = min(self.p['echo_window_s'], self.p['range_stale_s'])
        stop_cm = 100.0 * float(np.float32(self._stop_cm_now() / 100.0))
        for stamp, cm in reversed(self._us_echoes):
            if cm < stop_cm or not 0 <= now - stamp <= window:
                return False
            if latest - stamp >= MIN_PING_SPACING_S:
                return True
        return False

    def _monitor_insertion_range(self):
        return (self._ctl.phase in (self._ctl.CONVERGE, self._ctl.GATE, self._ctl.LOCK)
                and self._mode != 'retrieval_align' and (self._mode != 'drop' or self._drop_lifted))

    def _reset_insertion_samples(self, *, keep_contact_stop=False):
        # Buffered pre-lift or pre-Resume pings cannot confirm or clear a stop.
        self._us_stamp_ns = max(self._us_stamp_ns, self.get_clock().now().nanoseconds)
        self._us_echoes.clear()
        self._us_count = 0
        self._us_cm = None
        self._us_t = 0.0
        self._us_valid_for_prelift = False
        if not keep_contact_stop:
            self._us_contact_stop = False

    def _on_range(self, msg: Range):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= self._us_stamp_ns or not 0 <= age <= self.p['range_stale_s']:
            return
        self._us_stamp_ns = stamp
        measured = time.monotonic() - age
        distance = msg.range
        limits_valid = (0 <= msg.min_range <= msg.max_range and
                        msg.max_range > 0.0 and math.isfinite(msg.max_range))
        no_echo = limits_valid and distance == math.inf
        finite = limits_valid and math.isfinite(distance) and 0.0 < distance <= msg.max_range
        valid = finite and (distance >= msg.min_range or self.p['us_below_min_is_close'])
        self._us_valid_for_prelift = no_echo or (finite and distance >= msg.min_range)
        if not valid:
            # Bridge +inf means no echo. Keep at most one dropout between
            # close samples. Other invalid data breaks the sequence immediately.
            if not no_echo or self._us_cm == math.inf or not self._recent_echo(measured):
                self._us_count = 0
            self._us_t = measured
            self._us_cm = math.inf if no_echo else None
            if not no_echo:
                self._us_echoes.clear()
            return
        cm = distance * 100.0
        if distance < float(np.float32(self._stop_cm_now() / 100.0)):
            if (not self._us_contact_stop
                    and self._state in (ALIGNING, INSERTING, AUTO_RECOVERING, WAITING_FOR_SENSOR)
                    and self._monitor_insertion_range()):
                # Stop on receipt even when another ping arrives before the control timer.
                self._us_contact_stop = True
                self._cmd(0.0, 0.0)
            if (not self._us_count or not self._recent_echo(measured)
                    or measured - self._us_close_vote_t > self.p['echo_window_s']):
                self._us_count = 1
                self._us_close_vote_t = measured
            elif measured - self._us_close_vote_t >= MIN_PING_SPACING_S:
                # Buffered serial frames delivered together cannot confirm contact.
                self._us_count += 1
                self._us_close_vote_t = measured
        else:
            self._us_count = 0
        self._us_echoes.append((measured, cm))
        self._us_cm, self._us_t = cm, measured

    def _on_manager_status(self, msg):
        try:
            data = json.loads(msg.data)
            self._manager_busy = data.get('busy')
            self._manager_status_t = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _on_lift_command(self, msg):
        cp = self._checkpoint
        command = msg.data.strip().upper()
        if cp is not None and self._state in (STOPPED, FAILED) and command != 'M0':
            if command == 'HOME' or command.startswith(('H', 'M')):
                cp['invalidated'] = 'Lift was commanded outside the paused operation; inspect and reset'

    def _on_joint_states(self, msg: JointState):
        try:
            i = msg.name.index(self.p['lift_joint_name'])
            cm = float(msg.position[i]) * 100.0
            now = time.monotonic()
            if not math.isfinite(cm):
                self._lift_cm = None
                self._lift_still_since = None
                return
            if (self._lift_cm is None or now - self._lift_t > self.p['joint_stale_s']
                    or self._lift_still_anchor is None
                    or abs(cm - self._lift_still_anchor) > float(self.p['lift_move_eps_cm'])):
                self._lift_still_anchor = cm
                self._lift_still_since = now
            elif self._lift_still_since is None:
                self._lift_still_since = now
            self._lift_cm, self._lift_t = cm, now
        except (ValueError, IndexError):
            pass

    def _on_drop_odom(self, msg: Odometry):
        """Track measured motion for insertion and confirm stationary handoffs."""
        twist = msg.twist.twist
        speed = (math.hypot(twist.linear.x, twist.linear.y), abs(twist.angular.z))
        now = time.monotonic()
        ctx = self._drop_nav
        if ctx is not None and (self._drop_odom_t <= 0.0
                or now - self._drop_odom_t > float(self.p['drop_odom_stale_s'])
                or not all(math.isfinite(v) for v in speed)
                or speed[0] > float(self.p['drop_stop_linear_mps'])
                or speed[1] > float(self.p['drop_stop_angular_rps'])):
            ctx['stopped_since'] = None
        if (now - self._drop_odom_t > self.p['drop_odom_stale_s']
                or not all(math.isfinite(v) for v in speed)
                or speed[0] > self.p['drop_stop_linear_mps']
                or speed[1] > self.p['drop_stop_angular_rps']):
            self._resume_still_since = None
        elif self._resume_still_since is None:
            self._resume_still_since = now
        self._drop_odom_t = now
        self._drop_odom_speed = speed

    def _lift_height_now(self) -> Optional[float]:
        if self._lift_cm is None or not math.isfinite(self._lift_cm):
            return None
        if time.monotonic() - self._lift_t > self.p['joint_stale_s']:
            return None
        return self._lift_cm

    # ==================================================================
    # Services
    # ==================================================================
    def _srv_detect(self, req, res):
        if req.data:
            res.success, res.message = self._start_detect()
        else:
            res.success, res.message = self._stop_detect()
        return res

    def _srv_go(self, req, res):
        res.success, res.message = self._go_to_pallet()
        return res

    def _on_retrieval_slot(self, msg: String):
        self._retrieval_slot = str(msg.data).strip().upper()

    def _on_retrieval_pose(self, msg: PoseStamped):
        if msg.header.frame_id != self.p['map_frame']:
            return
        q = msg.pose.orientation
        self._retrieval_pose = (
            float(msg.pose.position.x), float(msg.pose.position.y),
            float(msg.pose.position.z), yaw_from_quat(q))
        self._retrieval_pose_t = time.monotonic()
        stamp = msg.header.stamp
        self._retrieval_pose_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

    def _on_retrieval_nav_status(self, msg):
        # Action status is event-driven; keep the last known ownership state.
        self._retrieval_nav_active = any(s.status in (1, 2, 3) for s in msg.status_list)
        self._retrieval_nav_t = time.monotonic()

    def _retrieval_navigation_idle(self):
        return (self._retrieval_nav_t > 0.0 and self._retrieval_nav_active is False
                and self._goal_handle is None and self._drop_nav is None)

    def _retrieval_alignment_error(self, pose):
        """Bound the existing align-only controller around its frozen stance."""
        if not self._retrieval_navigation_idle():
            return 'Nav2 is active or its ownership is unknown'
        if (not self._ctl.align_only or self._ctl.phase not in self._ctl.ALIGN_PHASES
                or not all(math.isfinite(v) for v in (*pose, *self._line))):
            return 'Invalid retrieval observation alignment state/TF'
        _, lateral, along = line_errors(*pose, *self._line, 0.0)
        if math.hypot(lateral, along + self._ctl.stage_m) > self._ctl.p['max_sidestep_m'] + 1e-9:
            return 'Retrieval alignment exceeded the small-correction stance window'
        return None

    def _srv_retrieval_align(self, _req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        """Align to the selected rack TF with Drop's controller, without insertion."""
        self._reload_params(recompute_stage=False)
        if self._state in BUSY_STATES or self._cargo is True:
            res.success = False
            res.message = f'pallet mission busy or carrying (state={self._state})'
            return res
        if self._shelf is None or self._retrieval_slot not in self._shelf._slot_by_id:
            res.success = False
            res.message = f'invalid retrieval slot: {self._retrieval_slot!r}'
            return res

        model, p = self._shelf, self.p
        frame = model.slot_tf_frame(self._retrieval_slot)
        slot_map = self._tf_pose(p['map_frame'], frame)
        rp = self._robot_pose(p['map_frame'])
        if (slot_map is None or rp is None
                or not all(math.isfinite(v) for v in (*slot_map, *rp))):
            res.success = False
            res.message = f'missing rack or robot TF for retrieval alignment ({frame})'
            return res

        e_yaw, e_lat, a = line_errors(
            rp[0], rp[1], rp[2], slot_map[0], slot_map[1], slot_map[2], 0.0)
        expected_a = -float(model.front_distance_m)
        # The column offset is already handled by Nav2. Only residual error
        # around this slot's waiting pose may be corrected, never a full pitch.
        tol = min(float(p['retrieval_align_max_offset_m']),
                  float(p['drop_max_sidestep_m']), abs(float(model.col_pitch_m)) / 2.0)
        if (not math.isfinite(tol) or tol <= 0.0 or
                math.hypot(a - expected_a, e_lat) > tol + 1e-9 or
                abs(math.degrees(e_yaw)) > float(p['drop_start_yaw_deg'])):
            res.success = False
            res.message = (
                f'robot is not at the waiting pose for {self._retrieval_slot}: '
                f'shelf distance {-a:.2f} m (expected {-expected_a:.2f} m), '
                f'lateral error {e_lat * 100:+.0f} cm, '
                f'yaw error {math.degrees(e_yaw):+.0f} deg')
            return res

        if not self._retrieval_navigation_idle():
            res.success, res.message = False, 'Nav2 must finish before retrieval alignment'
            return res
        speed = self._drop_odom_speed
        if (self._drop_odom_t <= 0.0 or time.monotonic() - self._drop_odom_t > 0.5
                or speed is None or not all(math.isfinite(v) for v in speed)
                or speed[0] > 0.02 or speed[1] > 0.04):
            res.success, res.message = False, 'Fresh stopped odometry is required for retrieval alignment'
            return res

        ins = self._map_to_ins(*slot_map)
        if ins is None or not all(math.isfinite(v) for v in ins):
            res.success = False
            res.message = 'cannot transform selected rack TF from map to odom'
            return res
        if self._lift_height_now() is None:
            res.success = False
            res.message = 'no fresh lift joint state for retrieval alignment'
            return res

        pd = dict(p)
        pd.update({
            'face_offset_m': 0.0,
            'max_sidestep_m': tol,
            'max_sidesteps': 2,
            'side_speed': float(p['drop_side_speed']),
            'rot_clear_m': float(p['drop_rot_clear_m']),
            'total_timeout_s': float(p['drop_total_timeout_s']),
        })
        self._retrieval_mode = False
        self._retrieval_align_only = True
        self._retrieval_pose = None
        self._retrieval_pose_t = 0.0
        self._line = ins
        self._mode = 'retrieval_align'
        self._rack_trim_frame = frame
        self._rack_trimmed = False
        self._ctl = ApproachController(
            pd, float(model.front_distance_m), align_only=True)
        self._tf_miss = 0
        self._phase_shown = None
        self._set_state(ALIGNING, f'Aligning with rack TF for {self._retrieval_slot}')
        res.success = True
        res.message = f'Drop-style TF alignment started for {self._retrieval_slot}'
        return res

    def _srv_retrieval_home(self, _req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        """Home the lift and report completion through pallet_mission status."""
        if self._state in BUSY_STATES or self._cargo is True:
            res.success = False
            res.message = f'pallet mission busy or carrying (state={self._state})'
            return res
        self._lift_next = 'retrieval_home_ready'
        self._begin_lift(0.0, home=True, nxt='retrieval_home_ready',
                         label='Homing lift before pallet retrieval')
        res.success = self._state == LOWERING
        res.message = ('Lift homing started' if res.success else self._msg)
        return res

    def _srv_retrieval_pick(self, _req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        """Retrieval-only entry point; reuses the existing approach controller."""
        if self._state in BUSY_STATES or self._cargo is True:
            res.success = False
            res.message = f'pallet_mission busy or carrying (state={self._state})'
            return res
        if self._shelf is None or self._retrieval_slot not in self._shelf._slot_by_id:
            res.success = False
            res.message = f'invalid retrieval slot: {self._retrieval_slot!r}'
            return res
        pose_age_ns = self.get_clock().now().nanoseconds - self._retrieval_pose_stamp_ns
        if (self._retrieval_pose is None or self._retrieval_pose_stamp_ns <= 0
                or time.monotonic() - self._retrieval_pose_t > 2.0
                or not -250_000_000 <= pose_age_ns <= 2_000_000_000):
            res.success = False
            res.message = 'no fresh slot-matched retrieval pose'
            return res
        self._reload_params(recompute_stage=False)
        error = self._retrieval_pick_navigation_error()
        if error:
            res.success, res.message = False, error
            return res

        slot = self._shelf._slot_by_id[self._retrieval_slot]
        level = (self._shelf_cfg.get('slot_level') or {}).get(slot.id)
        level_cfg = (self._shelf_cfg.get('levels') or {}).get(level, {})
        if not level_cfg or 'insert_lift_cm' not in level_cfg:
            res.success = False
            res.message = f'missing fork insertion height for {slot.id}'
            return res
        x, y, z, yaw = self._retrieval_pose
        if not all(math.isfinite(v) for v in (x, y, z, yaw)):
            res.success, res.message = False, 'invalid detected retrieval pose'
            return res
        yaw_offset_deg = float(self.get_parameter('retrieval_insert_yaw_offset_deg').value)
        if not math.isfinite(yaw_offset_deg):
            res.success, res.message = False, 'invalid retrieval insertion yaw offset'
            return res
        detected_yaw = yaw
        yaw = norm_angle(detected_yaw + math.radians(yaw_offset_deg))
        ins = self._map_to_ins(x, y, yaw)
        if ins is None:
            res.success = False
            res.message = 'cannot transform selected pallet pose from map to odom'
            return res
        self.get_logger().info(
            f'Retrieval {slot.id} yaw in map: detected={math.degrees(detected_yaw):+.1f} deg, '
            f'offset={yaw_offset_deg:+.1f} deg, target={math.degrees(yaw):+.1f} deg')

        self._retrieval_mode = True
        self._retrieval_align_only = False
        # Reverse the configured drop levels: enter at release height, then
        # lift the pallet to insert height before backing out.
        release_height_cm = float(level_cfg['release_lift_cm'])
        self._retrieval_carry_height_cm = float(level_cfg['insert_lift_cm'])
        self._result = {'x': x, 'y': y, 'z': z, 'yaw': yaw,
                        'stable': True, 'pos_std_m': 0.0, 'yaw_std_deg': 0.0}
        self._pallet_ins = ins
        self._line = ins
        self._pre = approach_pose(x, y, yaw, self.p['retrieval_stage_m'] - self.p['face_offset_m'])
        self._mode = 'pick'
        self._cargo = False
        self._cargo_type = slot.product_type
        self._cargo_class = 'medium' if slot.product_type == 'A' else 'tall'
        self._cargo_h = None
        self._us_pick_confirmed = False
        self._ins_msg = f'Retrieval pick from {slot.id}'
        # Finish alignment to the detected pallet with forks still lowered.
        # CONVERGE pauses for lift, then resumes without another alignment.
        self._retrieval_pick_lift_cm = release_height_cm
        self._retrieval_pick_nav_elapsed = 0.0
        res.success, res.message = self._start_retrieval_pick_navigation()
        # A failure after entering NAVIGATING retains an operation checkpoint;
        # the coordinator must keep its issued-step record and await status.
        if self._checkpoint is not None:
            res.success = True
        return res

    def _retrieval_pick_navigation_error(self):
        """Preflight without changing the previously completed observation step."""
        for key in ('retrieval_nav_position_tol_m', 'retrieval_nav_timeout_s',
                    'retrieval_stop_timeout_s', 'retrieval_rot_clear_m'):
            value = float(self.p[key])
            if not math.isfinite(value) or value <= 0.0:
                return f'Invalid retrieval navigation parameter: {key}'
        stage = float(self.p['retrieval_stage_m'])
        if (not math.isfinite(stage) or stage < float(self.p['retrieval_rot_clear_m']) + 0.03
                or stage <= float(self.p['fork_front_m']) + float(self.p['gate_margin_m'])):
            return 'Retrieval staging is too close for rotation/gate clearance'
        if not self._nav.server_is_ready():
            return 'NavigateToPose server is not ready for retrieval staging'
        if (self._nav_pending is not None or any(not f.done() for f in self._nav_results)
                or not self._retrieval_navigation_idle()):
            return 'Previous navigation must finish before retrieval staging'
        height = self._lift_height_now()
        if height is None or abs(height) > float(self.p['lift_home_tol_cm']):
            return 'Fresh lift HOME feedback is required before retrieval staging'
        return ''

    def _start_retrieval_pick_navigation(self):
        """Navigate to the camera-derived staging pose with forks still at HOME."""
        error = self._retrieval_pick_navigation_error()
        if error:
            return False, error
        if not self._retrieval_mode or self._mode != 'pick' or self._pre is None or self._pallet_ins is None:
            return False, 'Missing locked retrieval staging context'
        if not all(math.isfinite(v) for v in (*self._pre, *self._pallet_ins)):
            return False, 'Invalid retrieval staging geometry'
        if self._retrieval_pick_lift_cm is None or self._cargo is not False:
            return False, 'Retrieval navigation cannot restart after insertion/lift'
        if self._retrieval_pick_nav_elapsed >= float(self.p['retrieval_nav_timeout_s']):
            return False, 'Retrieval staging active-time budget exhausted'
        self._nav_epoch += 1
        ctx = {'started': time.monotonic(), 'handoff': False, 'cancel_at': None,
               'terminal': False, 'stopped_since': None, 'near_since': None}
        self._retrieval_pick_nav = ctx
        self._set_state(NAVIGATING, f'Retrieval staging: {self.p["retrieval_stage_m"]:.2f} m from detected pallet face')
        try:
            self._start_nav_leg(self._staging_goal(), lambda f: self._on_retrieval_pick_goal(f, ctx))
        except Exception as exc:
            self._fail_retrieval_pick_navigation(f'Cannot send retrieval staging goal: {exc}')
            return False, self._msg
        return True, 'Retrieval staging started; align and lift will follow after Nav2 stops'

    def _fail_retrieval_pick_navigation(self, message, state=FAILED):
        ctx, self._retrieval_pick_nav = self._retrieval_pick_nav, None
        if ctx is not None:
            self._retrieval_pick_nav_elapsed += time.monotonic() - ctx['started']
        self._nav_epoch += 1
        handle, self._goal_handle = self._goal_handle, None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warn(f'Retrieval staging cancel failed: {exc}')
        self._finish(state, message, fail_phase='RETRIEVAL_NAV')

    def _on_retrieval_pick_goal(self, future, ctx):
        if self._nav_pending is future:
            self._nav_pending = None
        try:
            handle = future.result()
        except Exception as exc:
            if self._retrieval_pick_nav is ctx and self._state == NAVIGATING:
                self._fail_retrieval_pick_navigation(f'Retrieval goal response error: {exc}')
            return
        if self._retrieval_pick_nav is not ctx or self._state != NAVIGATING:
            if handle is not None and handle.accepted:
                self._nav_results.append(handle.get_result_async())
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self._fail_retrieval_pick_navigation('Nav2 rejected retrieval staging goal')
            return
        self._goal_handle = handle
        try:
            self._watch_nav_result(handle, lambda f: self._on_retrieval_pick_nav_result(f, ctx))
        except Exception as exc:
            self._fail_retrieval_pick_navigation(f'Retrieval result subscription error: {exc}')

    def _retrieval_staging_reached(self):
        """Bound map staging AND frozen-odom clearance before local alignment."""
        mapped = self._robot_pose(self.p['map_frame'])
        local = self._robot_pose(self.p['insertion_frame'])
        if (mapped is None or local is None or self._pre is None or self._pallet_ins is None
                or not all(math.isfinite(v) for v in (*mapped, *local, *self._pre, *self._pallet_ins))):
            return False
        _, _, along = line_errors(*local, *self._pallet_ins, self.p['face_offset_m'])
        return (math.hypot(mapped[0] - self._pre[0], mapped[1] - self._pre[1])
                <= float(self.p['retrieval_nav_position_tol_m']) + 1e-9
                and abs(math.degrees(norm_angle(mapped[2] - self._pre[2])))
                <= float(self.p['drop_start_yaw_deg'])
                and -along >= float(self.p['retrieval_rot_clear_m']))

    def _on_retrieval_pick_nav_result(self, future, ctx):
        if self._retrieval_pick_nav is not ctx or self._state != NAVIGATING:
            return
        self._goal_handle = None
        try:
            status = future.result().status
        except Exception as exc:
            self._fail_retrieval_pick_navigation(f'Retrieval Nav2 result error: {exc}')
            return
        if status == GoalStatus.STATUS_CANCELED and not ctx['handoff']:
            self._fail_retrieval_pick_navigation('Retrieval staging canceled', state=STOPPED)
            return
        if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                          GoalStatus.STATUS_CANCELED) or not self._retrieval_staging_reached():
            if not ctx['handoff'] and self._schedule_nav_retry(status):
                ctx['near_since'] = None
                return
            self._fail_retrieval_pick_navigation('Retrieval staging outside position/yaw/clearance limits')
            return
        # Only a terminal result, not a cancel acknowledgement, releases Nav2.
        ctx['terminal'] = True
        self._start_settling('Retrieval staging reached; waiting for measured stop')

    def _retrieval_pick_staging_tick(self, now):
        ctx = self._retrieval_pick_nav
        if ctx is None:
            self._fail_retrieval_pick_navigation('Missing retrieval staging navigation context')
            return
        if ctx.get('tf_hold_since') is not None:
            paused = max(0.0, now - ctx['tf_hold_since'])
            ctx['started'] += paused
            self._settle_t0 += paused
            ctx['tf_hold_since'] = now
        if self._retrieval_pick_nav_elapsed + now - ctx['started'] > float(self.p['retrieval_nav_timeout_s']):
            self._fail_retrieval_pick_navigation('Retrieval staging navigation/settle timeout')
            return
        height = self._lift_height_now()
        if height is None or abs(height) > float(self.p['lift_home_tol_cm']):
            self._fail_retrieval_pick_navigation('Lift HOME feedback lost during retrieval staging')
            return
        if self._state == NAVIGATING:
            if self._run_pending_nav_retry(now):
                return
            if ctx['cancel_at'] is not None:
                if now - ctx['cancel_at'] > float(self.p['retrieval_stop_timeout_s']):
                    self._fail_retrieval_pick_navigation('Retrieval Nav2 cancellation not confirmed')
                return
            distance = self._dist_to_pre()
            near = (float(self.p['handoff_m']) > 0.0 and self._goal_handle is not None
                    and distance is not None and distance <= float(self.p['handoff_m'])
                    and self._retrieval_staging_reached())
            if not near:
                ctx['near_since'] = None
                return
            if ctx['near_since'] is None:
                ctx['near_since'] = now
            if now - ctx['near_since'] >= float(self.p['handoff_hold_s']):
                ctx['handoff'], ctx['cancel_at'] = True, now
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception as exc:
                    self._fail_retrieval_pick_navigation(f'Retrieval handoff cancel error: {exc}')
            return
        self._halt()
        if now - self._settle_t0 > float(self.p['retrieval_stop_timeout_s']):
            self._fail_retrieval_pick_navigation('Retrieval measured stop timed out')
            return
        speed = self._drop_odom_speed
        stopped = (ctx['terminal'] and self._nav_pending is None and self._retrieval_navigation_idle()
                   and self._drop_odom_t >= self._settle_t0
                   and now - self._drop_odom_t <= float(self.p['drop_odom_stale_s'])
                   and speed is not None and all(math.isfinite(v) for v in speed)
                   and speed[0] <= float(self.p['drop_stop_linear_mps'])
                   and speed[1] <= float(self.p['drop_stop_angular_rps']))
        if not stopped or not self._retrieval_staging_reached():
            ctx['stopped_since'] = None
            return
        if ctx['stopped_since'] is None:
            ctx['stopped_since'] = now
        if now - ctx['stopped_since'] < float(self.p['settle_s']):
            return
        current = self._map_to_ins(self._result['x'], self._result['y'], self._result['yaw'])
        stored = self._pallet_ins
        if (current is None or not all(math.isfinite(v) for v in current)
                or math.hypot(current[0] - stored[0], current[1] - stored[1]) > float(self.p['retrieval_tf_jump_m'])
                or abs(math.degrees(norm_angle(current[2] - stored[2]))) > float(self.p['retrieval_tf_jump_deg'])):
            self._halt()
            ctx['tf_hold_since'] = now
            if self._msg != 'Waiting for stable map/odom at retrieval staging':
                self._set_state(SETTLING, 'Waiting for stable map/odom at retrieval staging')
            return
        self._retrieval_pick_nav = None
        self._begin_alignment()

    def _srv_retrieval_detector_start(self, _req, res):
        if self._state in BUSY_STATES or self._cargo is True:
            res.success = False
            res.message = f'pallet mission busy or carrying (state={self._state})'
            return res
        self._pick_warming = False
        args = list(self.p['detector_extra_args'])
        height = self._shelf.retrieval_height_m(self._retrieval_slot) if self._shelf else None
        if height is not None:
            tolerance = float(self._shelf.retrieval.get('height_tolerance_m', 0.14))
            args += ['-p', f'retrieval_preview_slot:={self._retrieval_slot}',
                     '-p', f'retrieval_preview_height_m:={float(height)}',
                     '-p', f'retrieval_preview_height_tolerance_m:={tolerance}']
        if self._detector_alive() and self._detector_command != self._detector_cmd(args):
            self._terminate_detector()
            res.success, res.message = False, 'Previous detector is shutting down; resume detection after it stops'
            return res
        ok, message = self._start_detector(args)
        if ok:
            # Use this node's latched publisher as the single authority for
            # detector enable. Retrieval must not publish a competing value
            # on the same transient-local topic from another node.
            self.pub_detector_enable.publish(Bool(data=True))
        res.success, res.message = ok, message
        return res

    def _srv_retrieval_detector_stop(self, _req, res):
        self.pub_detector_enable.publish(Bool(data=False))
        self._terminate_detector()
        res.success, res.message = True, 'retrieval inference stopped'
        return res

    def _srv_retrieval_release(self, _req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        if not self._retrieval_mode or self._state != CARRYING or self._cargo is not True:
            res.success = False
            res.message = f'not carrying a retrieval pallet (state={self._state})'
            return res
        self._begin_lift(0.0, home=True, nxt='retrieval_released',
                         label='Lower pallet onto the D_2 drop area')
        res.success = self._state == LOWERING
        res.message = 'lowering pallet at D_2' if res.success else self._msg
        return res

    def _srv_retrieval_backoff(self, _req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        if not self._retrieval_mode or self._state != DONE or self._cargo is not False:
            res.success = False
            res.message = f'retrieval pallet is not released (state={self._state})'
            return res
        self._begin_backoff(dist=0.40, after='retrieval_release', cargo=False,
                            msg='Pallet released at D_2; backing off 40 cm')
        res.success = self._state == BACKING
        res.message = 'backing off 40 cm' if res.success else self._msg
        return res

    def _srv_lift_home(self, req, res):
        if self._checkpoint is not None:
            res.success, res.message = False, 'Saved pallet operation retained; Resume or explicitly reset first'
            return res
        if self._state in BUSY_STATES:
            res.success, res.message = False, f'Pallet mission busy ({self._state})'
            return res
        self._begin_lift(0.0, home=True, nxt='manual_home_done',
                         label='Lowering forks to HOME; waiting for joint_states')
        res.success = self._state == LOWERING
        res.message = 'Lift HOME started; cargo is retained until confirmed empty' if res.success else self._msg
        return res

    def _srv_calibrate(self, req, res):
        """Dat xe DONG TRUC that voi pallet (hai cang thang hai khe), pallet THANG, Detect ON -> OFF,
        roi goi dich vu nay: node tu tinh pallet_lat_offset_m = -(y pallet trong khung xe)."""
        if self._state != READY or self._calib is None:
            res.success, res.message = False, 'Can Detect ON/OFF xong (state READY) truoc'
            return res
        yb, phi = self._calib
        if abs(math.degrees(phi)) > 4.0:
            res.success = False
            res.message = (f'Pallet dang nghieng {math.degrees(phi):+.1f} deg so voi xe: dat pallet THANG '
                           f'(<4 deg) roi detect lai de calibrate')
            return res
        off = -yb
        if abs(off) > 0.15:
            res.success = False
            res.message = f'Offset tinh ra {off * 100:+.1f} cm qua lon (>15 cm): kiem tra lai xe co dong truc that khong'
            return res
        try:
            self.set_parameters([Parameter('pallet_lat_offset_m', Parameter.Type.DOUBLE, float(off))])
        except Exception as e:
            res.success, res.message = False, f'khong dat duoc tham so: {e}'
            return res
        self.p['pallet_lat_offset_m'] = float(off)
        msg = (f'pallet_lat_offset_m = {off:+.4f} m (y pallet trong khung xe luc dong truc = {yb * 100:+.1f} cm). '
               f'Detect ON/OFF lai de ap dung; ghi so nay vao DEFAULTS de giu lau dai.')
        self.get_logger().info('[calib] ' + msg)
        res.success, res.message = True, msg
        return res

    def _srv_stop(self, req, res):
        res.success, res.message = self._emergency_stop()
        return res

    def _srv_confirm_empty(self, req, res):
        """Operator attestation after manual unloading; never moves robot/lift."""
        if self._state not in (IDLE, DONE, FAILED, STOPPED, CARRYING):
            res.success, res.message = False, 'Stop pallet handling before confirming empty forks'
            return res
        res = self._srv_reset(req, res)
        if not res.success:
            return res
        self._cargo = False
        self._cargo_class = self._cargo_type = self._cargo_h = None
        self._cargo_why = 'operator_confirmed_empty'
        self._retrieval_mode = self._retrieval_align_only = False
        self._retrieval_slot = ''
        self._retrieval_pose = None
        self._retrieval_pose_t = 0.0
        self._retrieval_carry_height_cm = self._retrieval_pick_lift_cm = None
        self._set_state(IDLE, 'Operator confirmed forks empty; lift position preserved')
        res.success, res.message = True, 'Forks confirmed empty; lift position preserved'
        return res

    def _srv_reset(self, req, res):
        if self._state in BUSY_STATES:
            res.success = False
            res.message = f'Cannot reset active pallet state {self._state}; stop first'
            return res
        if self._state not in (IDLE, DONE, FAILED, STOPPED, CARRYING):
            res.success = False
            res.message = f'Cannot reset pallet state {self._state}'
            return res

        # Keep cargo ownership/type when resetting navigation logic while the
        # robot is still carrying a pallet.  Entering MANUAL must not make a
        # loaded robot look empty or erase medium/tall classification.
        carrying = self._cargo is True or self._state == CARRYING
        self.pub_detector_enable.publish(Bool(data=False))
        self._terminate_detector()
        if not carrying:
            self._retrieval_mode = False
            self._retrieval_align_only = False
            self._retrieval_slot = ''
            self._retrieval_pose = None
            self._retrieval_pose_t = 0.0
            self._retrieval_carry_height_cm = None
            self._retrieval_pick_lift_cm = None
        self._rack_trimmed = False
        self._rack_trim_frame = None
        self._goal_handle = None
        self._session_id = uuid.uuid4().hex
        self._checkpoint = None
        self._samples.clear()
        self._tf_hist.clear()
        self._result = self._pre = self._pallet_ins = self._line = None
        self._ctl.reset()
        self._phase_shown = None
        self._trimmed = False
        self._settle_t0 = 0.0
        self._settle_tf.clear()
        self._handoff_t0 = None
        self._tf_miss = 0
        self._bo_ref = (0.0, 0.0)
        self._bo_t0 = self._bo_dist = 0.0
        self._bo_tf_miss = 0
        self._drop = None
        self._drop_nav = None
        self._drop_lifted = False
        self._drop_back_m = 0.0
        self._lift_next = 'pick_backoff'
        self._bo_after = 'pick'
        self._bo_timeout = float(self.p['backoff_timeout_s'])
        self._lift_t0 = self._lift_h0 = 0.0
        self._lift_moved = False
        self._lift_settle_t0 = None
        self._lift_is_home = False
        self._lift_goal = self._lift_height_now() or 0.0
        self._ins_msg = ''
        self._mode = 'pick'
        self._reset_insertion_samples()
        self._us_pick_confirmed = False
        self._cargo_samples.clear()
        if not carrying:
            # Robot is empty: clear stale cargo/type data on MANUAL reset.
            self._cargo = False
            self._cargo_class = self._cargo_type = self._cargo_h = None
            self._cargo_why = ''
        else:
            # Robot is loaded: preserve cargo ownership and classification.
            # Switching navigation mode must not make a loaded robot appear
            # empty or lose its medium/tall type.
            self._cargo = True

        params = self.set_parameters([
            Parameter('drop_slot', value=''),
            Parameter('cargo_type_override', value=''),
        ])
        if not all(result.successful for result in params):
            res.success = False
            res.message = 'Pallet logic reset incomplete: failed to clear reserved shelf slot'
            return res
        self.p['drop_slot'] = ''
        self.p['cargo_type_override'] = ''
        state = CARRYING if carrying else IDLE
        self._set_state(state, 'Entered MANUAL; cargo/type preserved' if carrying
                        else 'Logic reset by operator entering MANUAL; cargo state cleared')
        res.success, res.message = True, (
            f'{state}; cargo={str(carrying).lower()}; '
            f'cargo class={self._cargo_class or "none"}; lift position preserved; '
            'reserved slot cleared')
        return res

    def _srv_set_home(self, req, res):
        """Dat Home = pose hien tai cua xe trong khung map (dung xe o vi tri Home roi goi)."""
        r = self._robot_pose(self.p['map_frame'])
        if r is None:
            res.success, res.message = False, 'Khong doc duoc TF map->base'
            return res
        self._home = r
        msg = (f'Home runtime override = ({r[0]:.3f}, {r[1]:.3f}, '
               f'{math.degrees(r[2]):.1f}deg)')
        self.get_logger().info('[home] ' + msg)
        res.success, res.message = True, msg
        return res

    def _on_route_path(self, msg: String):
        """Take HOME from the graph selected by the active Nav2 launch."""
        self._route_path_last_received = time.monotonic()
        if msg.data == self._route_path_loaded:
            return
        try:
            from amr_navigation.route_graph_loader import RouteGraphLoader
            loader = RouteGraphLoader(yaml_path=msg.data)
            loader.get_all_node_names()
            home_name = loader.resolve('HOME')
            if home_name is None:
                names = loader.get_all_node_names()
                home_name = next((name for name in names
                                  if 'HOME' in name.upper()), None)
            home_pose = loader.get_node_pose(home_name) if home_name else None
            if home_pose is None:
                raise ValueError('graph khong co node HOME')
            q = home_pose.pose.orientation
            self._home = (home_pose.pose.position.x, home_pose.pose.position.y,
                          math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
            self._route_path_loaded = msg.data
            self.get_logger().info(
                f'HOME loaded from active Nav2 graph {msg.data}: '
                f'({self._home[0]:.3f}, {self._home[1]:.3f}, '
                f'{math.degrees(self._home[2]):.1f}deg)')
        except Exception as e:
            self._home = None
            self.get_logger().error(f'Cannot load HOME from active Nav2 graph {msg.data}: {e}')

    def _get_home(self):
        """HOME from active Nav2 graph, overridden by explicit set_home."""
        return self._home

    # ==================================================================
    # Detector process
    # ==================================================================
    def _detector_alive(self) -> bool:
        return self._det_proc is not None and self._det_proc.poll() is None

    def _on_pick_route(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            status = None
        if not isinstance(status, dict):
            status = {}
        self._pick_route_state = status.get('state')
        classes = status.get('pick_prewarm_classes')
        self._pick_route_classes = (classes if isinstance(classes, list)
                                    and all(c in ('medium', 'tall') for c in classes) else [])
        self._pick_route_time = time.monotonic()

    def _prewarm_pick_detector(self, now):
        fresh = now - self._pick_route_time <= 2.0
        eligible = (self.p['detector_prewarm'] and fresh and self._checkpoint is None
                    and self._state in (IDLE, DONE, READY) and self._cargo is not True)
        if self._pick_warming:
            if not eligible or self._pick_route_state not in ('GOTO_PICK', 'PICKING'):
                self._terminate_detector()
            if self._detector_alive():
                return
            self._pick_warming = False
        if (eligible and self._pick_route_state == 'GOTO_PICK' and self._pick_route_classes
                and not self._detector_alive() and now >= self._det_prewarm_retry_t):
            args = with_cargo_classes(self.get_parameter('detector_extra_args').value,
                                      self._pick_route_classes)
            ok, why = self._start_detector(args)
            self._pick_warming = ok
            self._det_prewarm_retry_t = now + float(self.p['detector_prewarm_retry_s'])
            if not ok:
                self.get_logger().warn(f'PICK detector prewarm deferred: {why}')

    def _detector_cmd(self, args=None):
        cmd = ['ros2', 'run', self.p['detector_package'], self.p['detector_executable'],
               '--ros-args', '-r',
               f"{self.p['detector_camera_info_in']}:={self.p['detector_camera_info_out']}"]
        cmd += self.p['detector_extra_args'] if args is None else args
        return cmd + ['-p', 'idle_preview_enabled:=false', '-p', 'detection_enabled:=false']

    def _start_detector(self, args=None) -> Tuple[bool, str]:
        if self._detector_alive():
            if self._det_kill_at is not None:
                return False, 'Detector shutdown in progress'
            return True, 'detector dang chay'
        if shutil.which('ros2') is None:
            return False, "khong tim thay lenh 'ros2' (chua source workspace?)"
        self.pub_detector_enable.publish(Bool(data=False))
        cmd = self._detector_cmd(args)
        env = os.environ.copy()
        n_thr = int(self.p['detector_omp_threads'])
        if n_thr > 0:
            env['OMP_NUM_THREADS'] = str(n_thr)
            env['OPENVINO_CPU_THREADS'] = str(n_thr)
        try:
            self._det_proc = subprocess.Popen(cmd, start_new_session=True, env=env)
        except Exception as e:
            self._det_proc = None
            return False, f'khong chay duoc detector: {e}'
        self._det_kill_at = None
        self._detector_command = cmd
        self.get_logger().info('Detector started: ' + ' '.join(cmd))
        return True, 'detector started'

    def _terminate_detector(self):
        self._pick_warming = False
        self._pick_start_pending = False
        if self._det_kill_at is not None:
            return
        if not self._detector_alive():
            self._det_proc = None
            return
        try:
            os.killpg(os.getpgid(self._det_proc.pid), signal.SIGINT)
        except Exception as e:
            self.get_logger().warn(f'SIGINT detector failed: {e}')
        self._det_kill_at = time.monotonic() + 4.0

    def _reap_detector(self):
        if self._det_proc is None:
            return
        if self._det_proc.poll() is not None:
            self._det_proc = None
            self._det_kill_at = None
        elif self._det_kill_at is not None and time.monotonic() > self._det_kill_at:
            try:
                os.killpg(os.getpgid(self._det_proc.pid), signal.SIGKILL)
            except Exception:
                pass
            self._det_kill_at = time.monotonic() + 2.0

    # ==================================================================
    # TF helpers
    # ==================================================================
    def _tf_pose(self, parent: str, child: str, check_stale=False, *, max_future_s=None):
        """Pose cua `child` trong `parent`: (x, y, yaw) hoac None."""
        try:
            tf = self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:
            return None
        if check_stale:
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if max_future_s is not None and (
                    (tf.header.stamp.sec, tf.header.stamp.nanosec) <= (0, 0) or age < -max_future_s):
                return None
            if tf.header.stamp.sec != 0 and age > self.p['tf_stale_s']:
                return None
        t, q = tf.transform.translation, tf.transform.rotation
        if check_stale and (parent, child) == (self.p['insertion_frame'], self.p['base_frame']):
            header = tf.header
            self._alignment_telemetry.tf_input = (
                header.stamp.sec * 1_000_000_000 + header.stamp.nanosec,
                header.frame_id, tf.child_frame_id, (q.x, q.y, q.z, q.w))
        return t.x, t.y, yaw_from_quat(q)

    def _robot_pose(self, frame: str):
        return self._tf_pose(frame, self.p['base_frame'], check_stale=True)

    def _map_yaw_err(self) -> Optional[float]:
        """yaw pallet (map, luc chot) - yaw xe trong map hien tai (deg). ~0 = xe song song pallet
        THEO AMCL. Khac so voi err.yaw (theo odom dong bang) neu odom troi hoac AMCL doi."""
        if self._mode == 'drop' or not self._result:
            return None
        r = self._robot_pose(self.p['map_frame'])
        if r is None:
            return None
        return math.degrees(norm_angle(self._result['yaw'] - r[2]))

    def _map_to_ins(self, x, y, yaw):
        """Doi pose tu map sang insertion_frame bang TF map->odom hien tai."""
        ins, mp = self.p['insertion_frame'], self.p['map_frame']
        if ins == mp:
            return x, y, yaw
        tf = self._tf_pose(ins, mp)
        if tf is None:
            return None
        return self._transform_planar(tf, x, y, yaw)

    @staticmethod
    def _transform_planar(tf, x, y, yaw):
        tx, ty, th = tf
        c, s = math.cos(th), math.sin(th)
        return c * x - s * y + tx, s * x + c * y + ty, norm_angle(yaw + th)

    # ==================================================================
    # Detect on / off
    # ==================================================================
    def _start_detect(self) -> Tuple[bool, str]:
        if self._checkpoint is not None and self._checkpoint['state'] not in (DETECTING, READY, NAVIGATING, SETTLING):
            return False, 'Interrupted mechanical operation retained; Resume or explicitly reset before detecting again'
        if self._state in BUSY_STATES:
            return False, f'dang ban ({self._state}), khong the detect'
        if self._state == CARRYING or self._cargo is True:
            return False, 'dang giu pallet: Drop hoac Ha lift (bo pallet) truoc khi detect'
        if self._state == DETECTING:
            return True, 'dang detect'
        self._reload_params(recompute_stage=True)
        self._retrieval_mode = False
        self._retrieval_align_only = False
        # The shelf may have changed during travel. Activate only a child
        # started with the final PICK filter and current detector arguments.
        self._pick_warming = False
        self._pick_start_pending = False
        if self._detector_alive() and (self._det_kill_at is not None
                                      or self._detector_command != self._detector_cmd()):
            self._terminate_detector()
            self._pick_start_pending = True
        else:
            ok, why = self._start_detector()
            if not ok:
                self._set_state(FAILED, why)
                return False, why
        self._checkpoint = None
        self._samples.clear()
        self._tf_hist.clear()
        self._result = None
        self._pre = None
        self._pallet_ins = None
        self._mode = 'pick'
        self._us_pick_confirmed = False
        self._cargo_samples.clear()
        self._cargo_class = None
        self._cargo_type = None
        self._cargo_h = None
        self._cargo_why = ''
        self._drop = None
        if self.p['lower_on_detect']:
            self._esp32(self.p['lift_home_cmd'])        # ha lift ve Home truoc khi di vao pallet
        self._cargo = False               # chu ky moi: chua co box tren thang
        self._set_state(DETECTING, 'Dang detect + ha lift ve Home... (xe phai DUNG YEN, cho detector lay mau)')
        if not self._pick_start_pending:
            self.pub_detector_enable.publish(Bool(data=True))
        return True, 'detect ON'

    def _tf_spread(self, window_s: float):
        """Do nhay cua map->odom trong cua so cuoi luc detect: (m, deg)."""
        h = list(self._tf_hist)
        if len(h) < 2:
            return 0.0, 0.0
        t_last = h[-1][0]
        w = [s for s in h if s[0] >= t_last - window_s]
        xs = [s[1] for s in w]
        ys = [s[2] for s in w]
        yw = [s[3] for s in w]
        ref = yw[-1]
        dy = [abs(norm_angle(v - ref)) for v in yw]
        return math.hypot(max(xs) - min(xs), max(ys) - min(ys)), math.degrees(max(dy))

    def _stop_detect(self) -> Tuple[bool, str]:
        if self._state != DETECTING:
            return False, 'khong o trang thai detect'
        # This scan is complete. The next PICK leg can preload its own filter.
        self.pub_detector_enable.publish(Bool(data=False))
        self._terminate_detector()
        self._reload_params(recompute_stage=True)
        est, why = estimate_pallet(
            list(self._samples), time.monotonic(),
            self.p['final_window_s'], int(self.p['min_samples']),
            self.p['max_sample_age_s'], self.p['max_pos_std_m'],
            self.p['max_yaw_std_deg'])
        if est is None:
            self._set_state(IDLE, f'Detect that bai: {why}')
            return False, f'Detect that bai: {why}'

        # ---- vi tri pallet trong khung xe + hieu chinh lech do pallet NGHIENG (detector) ----
        skew_txt = ''
        self._calib = None
        lat_offset = self.p['pallet_lat_offset_m']
        yaw_offset_deg = self.p['pallet_yaw_offset_deg']
        rp = self._robot_pose(self.p['map_frame'])
        if rp is None:
            skew_txt = ' [thieu TF map->base: khong bu nghieng, khong calibrate duoc]'
        else:
            xr, yr, th = rp
            dx, dy = est['x'] - xr, est['y'] - yr
            xb = math.cos(th) * dx + math.sin(th) * dy
            yb = -math.sin(th) * dx + math.cos(th) * dy
            phi = norm_angle(est['yaw'] - th)
            xb2, yb2 = xb, yb
            if self.p['skew_corr_gain'] != 0.0:
                xb2, yb2 = correct_skew_bias(
                    xb, yb, phi, self.p['camera_x_m'], self.p['pallet_width_m'],
                    self.p['obb_shrink'], self.p['depth_percentile'], self.p['skew_corr_gain'])
                est['x'] = xr + math.cos(th) * xb2 - math.sin(th) * yb2
                est['y'] = yr + math.sin(th) * xb2 + math.cos(th) * yb2
                skew_txt = (f' [bu nghieng {math.degrees(phi):+.0f}deg: doc {(xb2 - xb) * 100:+.1f}cm '
                            f'ngang {(yb2 - yb) * 100:+.1f}cm]')
                self.get_logger().info(f'[diag] pallet nghieng {math.degrees(phi):+.1f} deg so voi xe, '
                                       f'bu detector: truoc {xb:.3f},{yb:.3f} -> sau {xb2:.3f},{yb2:.3f} (khung xe)')
            self._calib = (yb2, phi)
            phi_deg = math.degrees(phi)
            # Ramp the skew trim from 5 to 45 degrees and cap it there.
            weight = clamp((abs(phi_deg) - 5.0) / (45.0 - 5.0), 0.0, 1.0)
            trim_key = 'pick_right_skew_lat_m' if phi < 0 else 'pick_left_skew_lat_m'
            lat_offset += weight * self.p[trim_key]
            yaw_offset_deg += (weight if phi >= 0 else -weight) * self.p['pick_skew_yaw_trim_deg']
            # Keep the exact thresholds stable across floating-point frame conversions.
            if abs(phi_deg) <= 10.0 + 1e-9:
                if yb2 < -0.10 - 1e-9:
                    lat_offset += self.p['pick_frontal_right_lat_offset_m']
                    yaw_offset_deg += self.p['pick_frontal_right_yaw_offset_deg']
                else:
                    lat_offset += self.p['pick_frontal_lat_offset_m']
                    yaw_offset_deg += self.p['pick_frontal_yaw_offset_deg']
            elif phi_deg < -35.0 - 1e-9:
                lat_offset += self.p['pick_sharp_right_lat_offset_m']
            elif phi_deg > 35.0 + 1e-9:
                lat_offset += self.p['pick_sharp_left_lat_offset_m']

        # ---- bu sai so he thong ----
        x, y, yaw = apply_offsets(est['x'], est['y'], est['yaw'],
                                  lat_offset, yaw_offset_deg)
        est['x'], est['y'], est['yaw'] = x, y, yaw

        # ---- AMCL (map->odom) co nhay trong luc detect khong? ----
        jm, jd = self._tf_spread(self.p['final_window_s'])
        tf_ok = jm <= self.p['max_tf_jump_m'] and jd <= self.p['max_tf_jump_deg']
        if not tf_ok:
            est['stable'] = False

        txt = (f"x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.1f}deg{skew_txt} "
               f"[bu ngang {lat_offset * 100:+.1f}cm, bu yaw {yaw_offset_deg:+.1f}deg] "
               f"(n={est['n']}, std xy={est['pos_std'] * 100:.1f}cm, "
               f"yaw={est['yaw_std_deg']:.1f}deg, AMCL nhay {jm * 100:.1f}cm/{jd:.1f}deg)")
        self._classify_cargo()
        txt += ' | ' + self._cargo_text()
        usable = est['stable'] or not self.p['require_stable']

        # ---- DONG BANG pallet vao khung odom ngay luc xe dang dung yen ----
        ins = self._map_to_ins(x, y, yaw)
        if ins is None and usable:
            self._result = est
            self._set_state(IDLE, 'Khong doc duoc TF map->odom luc chot -> detect lai')
            return False, 'Khong doc duoc TF map->odom luc chot'
        self._pallet_ins = ins

        self._result = est
        d_back = self.stage_m - self.p['face_offset_m']
        px, py, pyaw = approach_pose(x, y, yaw, d_back)
        self._pre = (px, py, pyaw)
        self._publish_pose(self.pub_pallet, x, y, yaw)
        self._publish_pose(self.pub_pre, px, py, pyaw)
        if usable:
            self._set_state(READY, txt)
            return True, txt
        reason = 'AMCL dang nhay' if not tf_ok else 'KHONG ON DINH'
        self._set_state(IDLE, f'{reason}: ' + txt)
        return False, f'{reason} (detect lai): ' + txt

    # ==================================================================
    # Go to pallet (Nav2)
    # ==================================================================
    def _go_to_pallet(self) -> Tuple[bool, str]:
        if self._state != READY or self._pre is None or self._pallet_ins is None:
            return False, f'chua co ket qua hop le (state={self._state})'
        self._reload_params(recompute_stage=False)
        if not self._nav.server_is_ready():
            return False, 'NavigateToPose server chua san sang'

        px, py, pyaw = self._pre
        goal = self._staging_goal()

        self._nav_epoch += 1
        epoch = self._nav_epoch
        self._handoff_t0 = None
        self._set_state(NAVIGATING,
                        f'Dang toi diem dem ({px:.2f}, {py:.2f}, {math.degrees(pyaw):.0f}deg), '
                        f'cach mat pallet {self.stage_m:.2f} m')
        try:
            self._start_nav_leg(goal, lambda f: self._on_goal_sent(f, epoch))
        except Exception as exc:
            self._set_state(FAILED, f'Cannot send pallet staging goal: {exc}')
            return False, self._msg
        return True, 'dang toi pallet'

    def _staging_goal(self):
        """Shared PICK/DROP goal construction; staging is already in map."""
        px, py, pyaw = self._pre
        pose = PoseStamped()
        pose.header.frame_id = self.p['map_frame']
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = px, py
        pose.pose.orientation.z = math.sin(pyaw / 2.0)
        pose.pose.orientation.w = math.cos(pyaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = self._bt_path()
        return goal

    def _start_nav_leg(self, goal, on_response):
        self._nav_retry_count = 0
        self._nav_retry_at = None
        self._nav_goal = goal
        self._nav_response = on_response
        self._nav_route = self._route_path_loaded
        self._send_nav_attempt()

    def _send_nav_attempt(self):
        self._nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
        self._nav_pending = self._nav.send_goal_async(self._nav_goal)
        self._nav_pending.add_done_callback(self._nav_response)

    def _watch_nav_result(self, handle, callback):
        result = handle.get_result_async()
        self._nav_results.append(result)
        self._owned_nav_result = result

        def complete(done):
            if self._owned_nav_result is done:
                self._owned_nav_result = None
                callback(done)

        result.add_done_callback(complete)

    def _schedule_nav_retry(self, status):
        if status != GoalStatus.STATUS_ABORTED or self._nav_retry_count >= NAV_RETRY_LIMIT:
            return False
        self._nav_retry_count += 1
        self._nav_retry_at = time.monotonic() + NAV_RETRY_DELAY_S
        self._handoff_t0 = None
        self._msg = f'Nav2 aborted (6), retry {self._nav_retry_count}/{NAV_RETRY_LIMIT} in {NAV_RETRY_DELAY_S}s'
        self.get_logger().warn(self._msg)
        self._publish_status()
        return True

    def _run_pending_nav_retry(self, now):
        if self._nav_retry_at is None:
            return False
        if now < self._nav_retry_at:
            return True
        self._nav_retry_at = None
        speed = self._drop_odom_speed
        stopped = (0 <= now - self._drop_odom_t <= self.p['drop_odom_stale_s'] and speed is not None
                   and speed[0] <= self.p['drop_stop_linear_mps'] and speed[1] <= self.p['drop_stop_angular_rps'])
        if (stopped and self._retrieval_nav_active is False and self._nav_pending is None
                and self._goal_handle is None and not any(not f.done() for f in self._nav_results)
                and self._nav.server_is_ready() and self._nav_route == self._route_path_loaded):
            try:
                self._send_nav_attempt()
                self._msg = f'Nav2 retry {self._nav_retry_count}/{NAV_RETRY_LIMIT} sent'
                return True
            except Exception as exc:
                reason = f'Cannot send navigation retry: {exc}'
        else:
            reason = 'Navigation retry blocked: check Nav2 ownership, route and stopped odometry'
        if self._mode == 'drop':
            self._fail_drop_navigation(reason)
        elif self._retrieval_pick_nav is not None:
            self._fail_retrieval_pick_navigation(reason)
        else:
            self._finish(FAILED, reason, fail_phase='NAVIGATION')
        return True

    def _bt_path(self) -> str:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory(self.p['nav_bt_package']),
                                'config', 'bt', self.p['nav_bt_file'])
            if os.path.exists(path):
                return path
            self.get_logger().warn(f'BT khong ton tai: {path} -> dung BT mac dinh cua Nav2')
        except Exception as e:
            self.get_logger().warn(f'Khong lay duoc BT path: {e} -> dung BT mac dinh')
        return ''

    def _on_goal_sent(self, future, epoch=None):
        if self._nav_pending is future:
            self._nav_pending = None
        try:
            handle = future.result()
        except Exception as e:
            if epoch == self._nav_epoch and self._mode != 'drop' and self._state == NAVIGATING:
                self._set_state(FAILED, f'Loi gui goal: {e}')
            return
        if (epoch != self._nav_epoch or self._mode == 'drop'
                or self._state != NAVIGATING):
            if handle and handle.accepted:
                self._nav_results.append(handle.get_result_async())
                handle.cancel_goal_async()
            return
        if not handle or not handle.accepted:
            self._set_state(FAILED, 'Nav2 tu choi goal')
            return
        self._goal_handle = handle
        self._watch_nav_result(handle, lambda f: self._on_nav_result(f, epoch))

    def _dist_to_pre(self) -> Optional[float]:
        pose = self._robot_pose(self.p['map_frame'])
        if pose is None or self._pre is None:
            return None
        return math.hypot(pose[0] - self._pre[0], pose[1] - self._pre[1])

    def _start_settling(self, msg: str):
        self._settle_t0 = time.monotonic()
        self._settle_tf = []
        self._set_state(SETTLING, msg)

    def _on_nav_result(self, future, epoch=None):
        if epoch != self._nav_epoch or self._mode == 'drop':
            return  # DROP owns a separate goal/result pair, including late PICK results.
        self._goal_handle = None
        if self._state != NAVIGATING:
            return
        try:
            status = future.result().status
        except Exception as e:
            self._set_state(FAILED, f'Loi ket qua Nav2: {e}')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._start_settling('Da toi diem dem, cho on dinh...')
        elif status == GoalStatus.STATUS_CANCELED:
            self._set_state(STOPPED, 'Nav2 bi huy')
        else:
            d = self._dist_to_pre()
            if status == GoalStatus.STATUS_ABORTED and d is not None and d <= self.p['nav_abort_ok_m']:
                self.get_logger().warn(f'Nav2 status={status} nhung xe chi cach diem dem {d:.2f} m '
                                       f'-> tu canh chinh tiep')
                self._start_settling(f'Nav2 khong dat dich chinh xac (con {d * 100:.0f} cm) -> tu canh')
            elif not self._schedule_nav_retry(status):
                self._set_state(FAILED, f'Nav2 that bai (status={status}, cach diem dem '
                                        f'{"?" if d is None else f"{d:.2f}"} m)')

    def _handoff_check(self):
        """Nav2 nhich tung ti gan diem dem (>= handoff_hold_s ma chua xong) -> cat Nav2,
        controller rieng lam tiep. Nav2 tu toi dich duoc thi KHONG bi cat (khong cancel)."""
        h = self.p['handoff_m']
        if h <= 0.0 or self._goal_handle is None:
            self._handoff_t0 = None
            return
        d = self._dist_to_pre()
        if d is None or d > h:
            self._handoff_t0 = None
            return
        now = time.monotonic()
        if self._handoff_t0 is None:
            self._handoff_t0 = now
            return
        if now - self._handoff_t0 < self.p['handoff_hold_s']:
            return
        handle = self._goal_handle
        self._goal_handle = None
        self._handoff_t0 = None
        self._start_settling(f'Nav2 nhich o {d * 100:.0f} cm cach diem dem > '
                             f'{self.p["handoff_hold_s"]:.0f}s -> cat Nav2, tu canh chinh')
        try:
            handle.cancel_goal_async()
        except Exception:
            pass

    # ==================================================================
    # Alignment + insertion (dung ApproachController)
    # ==================================================================
    def _begin_alignment(self):
        if not self.p['auto_insert']:
            self._set_state(DONE, 'Da toi diem dem (auto_insert=false)')
            return
        stored = self._pallet_ins
        # kiem tra nhat quan: AMCL co nhay lon / odom bi reset tu luc detect khong
        now_ins = self._map_to_ins(self._result['x'], self._result['y'], self._result['yaw'])
        if now_ins is not None and stored is not None:
            shift = math.hypot(now_ins[0] - stored[0], now_ins[1] - stored[1])
            dyaw = math.degrees(abs(norm_angle(now_ins[2] - stored[2])))
            if shift > self.p['amcl_shift_fail_m']:
                # fail_phase='DETECT_DRIFT': xe DUNG YEN tai diem lay, chua cam
                # pallet, chua dua cang vao pallet -> an toan de supervisor detect
                # lai va thu tiep (khong can nguoi). Truoc day fail_phase=None
                # nen loi nay luon bi day vao RECOVERY.
                self._finish(FAILED, f'map->odom doi {shift:.2f} m tu luc detect '
                                     f'(odom reset?) -> detect lai',
                             fail_phase='DETECT_DRIFT')
                return
            self.get_logger().info(f'[diag] map->odom doi {shift * 100:.1f} cm / {dyaw:.1f} deg '
                                   f'tu luc detect (yaw pallet map={math.degrees(self._result["yaw"]):.1f})')
            if shift > self.p['amcl_shift_warn_m'] or dyaw > self.p['yaw_warn_deg']:
                self.get_logger().warn(f'AMCL da dich {shift * 100:.0f} cm / {dyaw:.1f} deg tu luc '
                                       f'detect. Dang dung pose luc detect (map_yaw_trim='
                                       f'{self.p["map_yaw_trim"]}).')
        if stored is None:
            stored = now_ins
        if stored is None:
            self._set_state(FAILED, 'Khong doi duoc pose pallet sang khung odom (TF)')
            return
        self._rack_trimmed = False
        self._rack_trim_frame = None
        self._line = stored
        self._mode = 'pick'
        params = self.p
        stage = self.stage_m
        if self._retrieval_mode:
            params = {**self.p, 'rot_clear_m': self.p['retrieval_rot_clear_m']}
            stage = float(self.p['retrieval_stage_m'])
        self._ctl = ApproachController(params, stage)
        self._reset_insertion_samples()
        self._tf_miss = 0
        self._phase_shown = None
        self._trimmed = False
        self._set_state(ALIGNING, 'Bat dau canh chinh x, y, yaw...')

    def _cmd(self, vx: float, wz: float):
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.pub_cmd.publish(t)

    def _halt(self):
        for _ in range(3):
            self._cmd(0.0, 0.0)

    def _finish(self, state: str, msg: str, fail_phase=None):
        self._halt()
        self._set_state(state, msg, fail_phase=fail_phase)

    def _approach_fail_phase(self):
        # Do not let the supervisor create a fresh rack operation and reset
        # the two-manoeuvre lateral budget after both moves were consumed.
        if (self._mode in ('drop', 'retrieval_align') or self._retrieval_mode):
            if not self._ctl.insertion_only and self._ctl.sidesteps >= 2:
                return 'ALIGN_BUDGET'
        return self._ctl.phase

    def _try_alignment_recovery(self, now, pose, fail):
        """Retry only small pre-lift PICK/DROP errors via RETREAT -> ALIGN."""
        retryable = ('Xoay ', 'Di ngang ', 'Canh goc ', 'Lech ngang ')
        converge_timeout = ('Tien toi cong qua thoi gian' in str(fail)
                            and self._mode == 'pick' and not self._ctl.insertion_only)
        if (self._mode not in ('pick', 'drop') or self._drop_lifted
                or self._ctl.phase not in (*self._ctl.ALIGN_PHASES, self._ctl.CONVERGE)
                or not (converge_timeout or any(token in str(fail) for token in retryable))):
            return False
        if self._ctl.phase_progress_ratio() < 0.05:
            self.get_logger().warn(
                f'[ALIGN_RECOVERY] no measured progress before retry in {self._ctl.phase}; '
                f'progress={self._ctl.phase_progress_ratio():.1%}; refusing blind retry')
            return False
        ok, reason = self._ctl.begin_drop_alignment_retry(now, pose, self._ctl.err)
        if not ok:
            self.get_logger().warn(f'[ALIGN_RECOVERY] STOP -> RECOVERY: {reason}; fail={fail}')
            return False
        self._halt()
        self._phase_shown = None
        self._set_state(AUTO_RECOVERING,
                        f'{self._mode.upper()} {reason}; attempt {self._ctl.alignment_retries}/2')
        return True

    def _drop_live_alignment_error(self):
        pose = self._robot_pose(self.p['insertion_frame'])
        if pose is None or self._line is None:
            return None
        e_yaw, e_lat, a = line_errors(*pose, *self._line, self.p['face_offset_m'])
        return pose, (e_lat, e_yaw, a)

    def _restore_after_sensor_wait(self, message):
        prior = self._sensor_return_state
        started = self._tf_wait_since if self._waiting_sensor == 'tf' else self._range_wait_since
        if started is not None and self._waiting_sensor == 'tf':
            pause = max(0.0, time.monotonic() - started)
            for key in ('t_start', 't_phase', '_wait_t0', '_pulse_until'):
                value = getattr(self._ctl, key, None)
                if value is not None:
                    setattr(self._ctl, key, value + pause)
        if prior not in (ALIGNING, INSERTING, AUTO_RECOVERING):
            prior = ALIGNING if self._ctl.phase in self._ctl.ALIGN_PHASES else INSERTING
        self._waiting_sensor = ''
        self._sensor_return_state = None
        self._tf_wait_since = self._range_wait_since = None
        self._set_state(prior, message)

    def _wait_for_sensor(self, kind, now, message, timeout_s):
        if self._waiting_sensor != kind:
            self._waiting_sensor = kind
            self._sensor_return_state = self._state
            if kind == 'tf':
                self._tf_wait_since = now
            else:
                self._range_wait_since = now
            self.get_logger().warn(f'[WAITING_FOR_SENSOR] {kind}: {message}')
        started = self._tf_wait_since if kind == 'tf' else self._range_wait_since
        self._cmd(0.0, 0.0)
        if self._state != WAITING_FOR_SENSOR or self._msg != message:
            self._set_state(WAITING_FOR_SENSOR, message)
        if kind == 'tf' and started is not None and now - started >= float(timeout_s):
            self.get_logger().warn(
                f'[WAITING_FOR_SENSOR] {kind} unavailable for {now-started:.1f}s; '
                'mission and zero velocity retained', throttle_duration_sec=5.0)

    def _trim_rack_before_sidestep(self, now, previous_sidesteps):
        """Legacy TF trim once; True means this tick must stay stopped."""
        if self._rack_trimmed or self._ctl.insertion_only:
            return False
        self._rack_trimmed = True
        if self._mode == 'drop' or not self.p['retrieval_map_trim']:
            return False
        slot_map = self._tf_pose(self.p['map_frame'], self._rack_trim_frame)
        now_ins = self._map_to_ins(*slot_map) if slot_map is not None else None
        if now_ins is None:
            self._finish(FAILED, 'Khong doc duoc TF o ke de map trim truoc di ngang',
                         fail_phase='MAP_TRIM')
            return True
        shift = math.hypot(now_ins[0] - self._line[0], now_ins[1] - self._line[1])
        dyaw = math.degrees(norm_angle(now_ins[2] - self._line[2]))
        self.get_logger().info(
            f'[diag] {self._mode.upper()} truoc luot di ngang: map->odom dich '
            f'{shift * 100:.1f} cm / {dyaw:+.1f} deg (trim 1 lan truoc lift)')
        if shift > float(self.p['drop_trim_max_shift_m']):
            # Same policy as the legacy drop: a large localization jump is
            # not a new rack target. Keep the existing reference and guards.
            self.get_logger().warn(
                f'drop_map_trim: dich {shift * 100:.0f} cm qua lon, nghi AMCL nhay -> bo qua')
            return False
        if (shift * 100 <= float(self.p['drop_trim_shift_cm'])
                and abs(dyaw) <= float(self.p['drop_trim_yaw_deg'])):
            return False
        self._line = now_ins
        self._ctl.sidesteps = previous_sidesteps
        self._ctl.log.clear()  # SIDE_TURN was proposed, never physically issued.
        self._ctl.restart_align(now)
        self._phase_shown = None
        self._halt()
        self.get_logger().warn(
            f'drop_map_trim: cap nhat {shift * 100:.1f} cm / {dyaw:+.1f} deg '
            'TRUOC luot di ngang; giu tham chieu sau luot nay va sau lift')
        return True

    def _insertion_range_hold(self, now, pose, range_fresh):
        ctl = self._ctl
        if not self._monitor_insertion_range():
            return False
        if (self._waiting_sensor == 'ultrasonic' and self._range_wait_since is not None
                and now - self._range_wait_since >= self.p['sensor_wait_timeout_s']):
            self._finish(FAILED, self._msg + '; insertion stopped', fail_phase='ULTRASONIC')
            return True
        reason = ''
        if not range_fresh:
            reason = 'Waiting for a valid, fresh ultrasonic message'
        elif self._us_count > 0 and self._insertion_echo_ready(now):
            self._us_contact_stop = True
            if ctl.phase == ctl.LOCK and self._line is not None:
                _, _, along = line_errors(*pose, *self._line, ctl.p['face_offset_m'])
                armed = along - ctl._a_lock0 >= ctl.p['us_arm_m']
            else:
                armed = False
            if not armed:
                reason = 'Ultrasonic return below stop distance before insertion depth'
            elif self._us_count < max(1, int(ctl.p['confirm_count'])):
                reason = 'Waiting for another close ultrasonic echo'
        elif self._us_contact_stop:
            if self._contact_cleared(now):
                self._us_contact_stop = False
            else:
                reason = 'Holding after a close ultrasonic return'
        if reason:
            self._auto_hold_since = None
            self._wait_for_sensor('ultrasonic', now, reason, self.p['sensor_wait_timeout_s'])
            return True
        if self._waiting_sensor == 'ultrasonic':
            self._restore_after_sensor_wait('Ultrasonic insertion check restored')
        return False

    def _control(self, now: float):
        hold_since = getattr(self, '_auto_hold_since', None)
        if hold_since is not None and not self._waiting_sensor:
            paused = max(0.0, now - hold_since)
            for key in ('t_start', 't_phase', '_wait_t0', '_pulse_until'):
                value = getattr(self._ctl, key, None)
                if value is not None:
                    setattr(self._ctl, key, value + paused)
            self._auto_hold_since = now
        telemetry = self._alignment_telemetry
        telemetry.tf_input = None
        pose = self._robot_pose(self.p['insertion_frame'])
        tf_input = telemetry.tf_input
        if pose is None:
            telemetry.invalidate('tf_unavailable')
            self._tf_miss += 1
            tf_timeout = float(self.p['tf_miss_max']) / 20.0
            self._auto_hold_since = None
            self._wait_for_sensor('tf', now, 'robot TF missing; motion command is zero', tf_timeout)
            return
        if self._waiting_sensor == 'tf':
            self._restore_after_sensor_wait('Robot TF restored; resuming saved controller phase')
        self._tf_miss = 0
        if self._mode == 'retrieval_align':
            # Keep these checks outside the shared controller: PICK/DROP keep
            # their algorithms, while observation alignment cannot insert or
            # follow a large map-trim/odometry displacement into another column.
            error = self._retrieval_alignment_error(pose)
            if error:
                telemetry.invalidate('retrieval_stance_unavailable')
                self._halt()
                self._auto_hold_since = now
                self._set_state(AUTO_RECOVERING, error + '; waiting for a valid stationary stance')
                return
        previous_phase = self._ctl.phase
        previous_sidesteps = self._ctl.sidesteps
        range_fresh = self._insertion_range_fresh(now)
        if self._insertion_range_hold(now, pose, range_fresh):
            telemetry.invalidate('waiting_for_ultrasonic')
            return
        close_votes = self._us_count if self._insertion_echo_ready(now) else 0
        vx, wz, done, fail = self._ctl.step(now, pose, self._line, close_votes, range_fresh)
        telemetry.evaluated(
            (self._session_id, self._operation_id), self.p['insertion_frame'], self.p['base_frame'],
            self._line, self._ctl.p, pose, self._ctl.err, previous_phase, self._ctl.phase,
            self.get_clock().now().nanoseconds, tf_input, tf_max_age_s=self.p['tf_stale_s'])

        # ALIGN has settled the initial heading. Refresh the legacy map->odom
        # reference once, BEFORE any SIDE_TURN command is emitted. A changed
        # reference must not spend the pending physical sidestep budget.
        if (not fail and not self._rack_trimmed
                and self._mode in ('drop', 'retrieval_align')
                and previous_phase == self._ctl.ALIGN
                and (self._ctl.phase in (self._ctl.SIDE_TURN, self._ctl.CONVERGE) or done)):
            if self._trim_rack_before_sidestep(now, previous_sidesteps):
                return

        for line in self._ctl.log:
            self.get_logger().info(line)
        self._ctl.log.clear()

        if fail:
            if self._try_alignment_recovery(now, pose, fail):
                self._auto_hold_since = None
                return
            prelift = (not self._ctl.insertion_only and not self._drop_lifted
                       and self._ctl.phase in (*self._ctl.ALIGN_PHASES, self._ctl.CONVERGE,
                                                self._ctl.GATE))
            e_lat, e_yaw, a = self._ctl.err
            speed = getattr(self, '_drop_odom_speed', None)
            stopped = (now - getattr(self, '_drop_odom_t', 0.0) <= float(self.p['drop_odom_stale_s'])
                       and speed is not None and all(math.isfinite(v) for v in speed)
                       and speed[0] <= float(self.p['drop_stop_linear_mps'])
                       and speed[1] <= float(self.p['drop_stop_angular_rps']))
            restage_clear = a <= -float(self._ctl.p['rot_clear_m'])
            if (prelift and self._mode == 'drop' and stopped and restage_clear
                    and getattr(self, '_auto_restage_attempts', 0) < 1):
                self._halt()
                ok, why = self._resume_drop_navigation()
                if ok:
                    self._auto_restage_attempts += 1
                    self._auto_restage_active = True
                    self._auto_hold_since = None
                    return
                self.get_logger().warn(f'[AUTO_RECOVERING] DROP restaging deferred: {why}')
            if prelift or (self._ctl.insertion_only and
                           self._ctl.phase in (self._ctl.CONVERGE, self._ctl.GATE, self._ctl.LOCK)):
                self._halt()
                self._auto_hold_since = now
                reason = (f'{self._mode.upper()} phase {self._ctl.phase}: {fail}; '
                          'holding zero until geometry or safety data changes')
                if self._state != AUTO_RECOVERING or self._msg != reason:
                    self._set_state(AUTO_RECOVERING, reason)
                return
            self._finish(FAILED, f'{fail} [lat={e_lat * 100:+.1f}cm yaw={math.degrees(e_yaw):+.1f}deg]',
                         fail_phase=self._approach_fail_phase())
            return
        self._auto_hold_since = None
        if done:
            self._ins_msg = done
            if self._retrieval_align_only:
                self._halt()
                self._retrieval_align_only = False
                self._set_state(READY, f'Retrieval rack alignment ready for {self._retrieval_slot}')
                return
            # In pick mode ApproachController only completes after the fresh
            # ultrasonic samples confirm contact in the LOCK phase.
            if self._mode == 'pick':
                self._us_pick_confirmed = True
            self._halt()
            if self._mode == 'drop':
                self._drop_inserted()       # ha lift -> lui ra -> ha lift ve 0 -> DONE
            elif self._retrieval_mode:
                self._begin_lift(self._retrieval_carry_height_cm)
            elif self.p['auto_lift']:
                self._begin_lift()          # nang -> lui -> Home/CARRYING
            else:
                self._set_state(DONE, 'XONG: ' + done)
            return

        ph = self._ctl.phase
        if self._mode == 'pick' and ph == 'CONVERGE' and not self._trimmed:
            self._trimmed = True
            my = self._map_yaw_err()
            now_ins = self._map_to_ins(self._result['x'], self._result['y'], self._result['yaw'])
            if now_ins is not None:
                delta = math.degrees(norm_angle(now_ins[2] - self._line[2]))
                self.get_logger().info(
                    f'[diag] xe canh xong theo odom; yaw MAP: pallet - xe = '
                    f'{"?" if my is None else f"{my:+.1f}"} deg | duong pallet doi theo map->odom hien tai: {delta:+.1f} deg')
                if self.p['map_yaw_trim'] and abs(delta) > 0.5:
                    self._line = (self._line[0], self._line[1], now_ins[2])
                    self._halt()
                    self._ctl.restart_align(now)
                    self.get_logger().warn(f'map_yaw_trim: chinh huong duong pallet {delta:+.1f} deg theo yaw MAP, canh lai')
                    self._phase_shown = None
                    return
        if self._mode == 'drop' and ph == 'CONVERGE' and not self._drop_lifted:
            # The forks may rise only at a stopped, verified staging pose.
            lat, yaw, along = self._ctl.err
            speed = self._drop_odom_speed
            stopped = (now - self._drop_odom_t <= float(self.p['drop_odom_stale_s'])
                       and speed is not None and all(math.isfinite(v) for v in speed)
                       and speed[0] <= float(self.p['drop_stop_linear_mps'])
                       and speed[1] <= float(self.p['drop_stop_angular_rps']))
            geometry_ok = (self._line is not None and self._drop is not None
                           and self._drop_staging_reached()
                           and along <= -float(self._ctl.p['rot_clear_m'])
                           and abs(lat) * 100.0 <= float(self._ctl.p['gate_lat_cm'])
                           and abs(math.degrees(yaw)) <= float(self._ctl.p['gate_yaw_deg']))
            prelift_fresh = (self._us_t > 0.0 and
                             0.0 <= now - self._us_t <= self.p['drop_prelift_range_stale_s'])
            range_ok = prelift_fresh and self._us_valid_for_prelift and self._cargo is True
            clear_to_reposition = (self._insertion_echo_ready(now) and self._us_valid_for_prelift
                                   and self._us_count == 0)
            nav_idle = self._retrieval_navigation_idle()
            if (stopped and clear_to_reposition and nav_idle
                    and self._line is not None and along <= -float(self._ctl.p['rot_clear_m'])
                    and (abs(lat) * 100.0 > float(self._ctl.p['gate_lat_cm'])
                         or abs(math.degrees(yaw)) > float(self._ctl.p['gate_yaw_deg']))):
                self._halt()
                self._ctl.restart_align(now)
                self._set_state(AUTO_RECOVERING, 'DROP pre-lift geometry drifted; realigning with forks low')
                return
            if (stopped and clear_to_reposition and nav_idle
                    and self._line is not None and along <= -float(self._ctl.p['rot_clear_m'])
                    and not self._drop_staging_reached()
                    and getattr(self, '_auto_restage_attempts', 0) < 1):
                self._halt()
                ok, why = self._resume_drop_navigation()
                if ok:
                    self._auto_restage_attempts += 1
                    self._auto_restage_active = True
                    return
                self.get_logger().warn(f'[AUTO_RECOVERING] DROP restaging deferred: {why}')
            if not (stopped and geometry_ok and range_ok and nav_idle):
                self._halt()
                self._auto_hold_since = now
                reason = (f'DROP pre-lift staging not confirmed: stopped={stopped}, '
                          f'geometry={geometry_ok}, ultrasonic_fresh={prelift_fresh}, '
                          f'ultrasonic_valid={self._us_valid_for_prelift}, cargo={self._cargo}, '
                          f'nav_idle={nav_idle}')
                if self._state != AUTO_RECOVERING or self._msg != reason:
                    self._set_state(AUTO_RECOVERING, reason)
                return
            self._auto_hold_since = None
            self._drop_lifted = True
            self._halt()
            d = self._drop
            self._begin_lift(d['insert_cm'], nxt='drop_insert',
                             label=f"Nang lift len {d['insert_cm']:.0f} cm truoc khi vao o {d['slot']}")
            return
        if (self._retrieval_mode and self._mode == 'pick' and ph == 'CONVERGE'
                and self._retrieval_pick_lift_cm is not None):
            target = self._retrieval_pick_lift_cm
            self._retrieval_pick_lift_cm = None
            self._halt()
            self._begin_lift(target, nxt='retrieval_insert',
                             label=f'Alignment complete; raise forks to {target:.1f} cm')
            return
        if self._mode == 'pick' and ph in ('GATE', 'LOCK') and ph != self._phase_shown:
            my = self._map_yaw_err()
            self.get_logger().info(f'[diag] {ph}: lech yaw theo odom={math.degrees(self._ctl.err[1]):+.1f} deg, '
                                   f'theo MAP={"?" if my is None else f"{my:+.1f}"} deg, '
                                   f'lat={self._ctl.err[0] * 100:+.1f} cm')
        if ph != self._phase_shown:
            self._phase_shown = ph
            top = ALIGNING if ph in ApproachController.ALIGN_PHASES else INSERTING
            if not (self._state == AUTO_RECOVERING and ph in ApproachController.ALIGN_PHASES):
                self._set_state(top, PHASE_TEXT.get(ph, ph))
        self._cmd(vx, wz)

    # ==================================================================
    # Lift (nang / ha)
    # ==================================================================
    def _esp32(self, cmd: str):
        m = String()
        m.data = cmd
        self.pub_esp32.publish(m)

    def _lift_stop(self):
        self._esp32('M0')
        self._esp32('M0')

    def _begin_lift(self, target=None, home: bool = False, nxt=None, label=None):
        """home=False: nang len `target` cm (mac dinh lift_height_cm). home=True: ha ve 0."""
        h = self._lift_height_now()
        if h is None:
            self._set_state(FAILED, f'{self._ins_msg} | KHONG co /joint_states cua lift '
                                    f'-> khong dieu khien lift')
            return
        target = float(self.p['lift_height_cm'] if target is None else target)
        self._lift_goal = target
        self._lift_is_home = home
        self._lift_next = nxt or ('pick_done' if home else 'pick_backoff')
        self._lift_h0 = h
        self._lift_moved = False
        self._lift_settle_t0 = None
        self._lift_t0 = time.monotonic()
        if home:
            self._esp32(self.p['lift_home_cmd'])
            self._set_state(LOWERING, label or f'Ha lift ve Home (dang o {h:.1f} cm)...')
        else:
            self._esp32(f'H{target:g}')
            self._set_state(LIFTING, label or f'Nang lift len {target:.0f} cm (dang o {h:.1f} cm)...')

    def _lift_control(self, now: float):
        h = self._lift_height_now()
        if h is not None and self._lift_resume_after is not None:
            if self._lift_t <= self._lift_resume_after:
                return
            self._lift_resume_after = None
        if h is None:
            self._lift_stop()
            self._set_state(FAILED, 'Mat du lieu /joint_states (lift) -> dung lift')
            return
        tol = self.p['lift_home_tol_cm'] if self._lift_is_home else self.p['lift_tol_cm']
        if abs(h - self._lift_goal) <= tol:
            # Du chieu cao: cho `lift_settle_s` de on dinh (bin co lech
            # vai mm) roi moi sang buoc ke. Trong luc cho: xe giu dung.
            if self._lift_settle_t0 is None:
                self._lift_settle_t0 = now
            if now - self._lift_settle_t0 >= self.p['lift_settle_s']:
                self._on_lift_reached(h)
                return
            return
        self._lift_settle_t0 = None            # ra ngoai nguong -> do lai cho
        if abs(h - self._lift_h0) > self.p['lift_move_eps_cm']:
            self._lift_moved = True
        if not self._lift_moved and now - self._lift_t0 > self.p['lift_start_timeout_s']:
            self._lift_stop()
            self._set_state(FAILED, 'Lift khong chuyen dong - da bam Lift HOME chua '
                                    '(ESP32 reset thi mat HOME)?')
            return
        if now - self._lift_t0 > self.p['lift_timeout_s']:
            self._lift_stop()
            self._set_state(FAILED, f'Lift qua thoi gian (dang o {h:.1f} cm, can {self._lift_goal:.1f})')

    # ==================================================================
    # Lui ra sau khi nang
    # ==================================================================
    def _begin_backoff(self, dist=None, after='pick', cargo=True, msg=None):
        pose = self._robot_pose(self.p['insertion_frame'])
        if pose is None:
            self._set_state(FAILED, 'Mat TF robot, khong lui duoc')
            return
        d = float(self.p['backoff_m']) if dist is None else float(dist)
        self._bo_dist = d if d > 0.0 else float(self.p['handoff_m'])
        self._bo_after = after
        self._bo_timeout = float(self.p['drop_backoff_timeout_s'] if after == 'drop'
                                 else self.p['backoff_timeout_s'])
        self._bo_ref = (pose[0], pose[1])
        self._bo_yaw = pose[2]
        self._bo_t0 = time.monotonic()
        self._bo_tf_miss = 0
        self._cargo = cargo               # pick: box tren thang | drop: box da o tren ke
        self._publish_status()
        self._set_state(BACKING, msg or f'Da nang du {self._lift_goal:.0f} cm -> lui {self._bo_dist * 100:.0f} cm')

    def _backoff_control(self, now: float):
        pose = self._robot_pose(self.p['insertion_frame'])
        if pose is None:
            self._cmd(0.0, 0.0)
            self._bo_tf_miss += 1
            if self._bo_tf_miss >= 6:
                self._finish(FAILED, 'Mat TF robot khi lui -> dung xe')
            return
        self._bo_tf_miss = 0
        dx, dy = pose[0] - self._bo_ref[0], pose[1] - self._bo_ref[1]
        lateral = -math.sin(self._bo_yaw) * dx + math.cos(self._bo_yaw) * dy
        yaw_error = abs(norm_angle(pose[2] - self._bo_yaw))
        if abs(lateral) > float(self.p['lock_lat_abort_cm']) / 100. or yaw_error > math.radians(self.p['lock_yaw_abort_deg']):
            self._finish(FAILED, 'Backoff deviated from its saved direction')
            return
        d = -(math.cos(self._bo_yaw) * dx + math.sin(self._bo_yaw) * dy)
        if d >= self._bo_dist:
            self._halt()
            if self._bo_after == 'drop':
                self._begin_lift(0.0, home=True, nxt='drop_done',
                                 label='Da lui khoi ke -> ha lift ve 0')
            elif self._bo_after == 'retrieval_release':
                self._retrieval_mode = False
                self._retrieval_slot = ''
                self._retrieval_carry_height_cm = None
                self._set_state(DONE, 'Retrieval complete; pallet released and robot clear')
            elif self._retrieval_mode:
                # Lower to transit height (5 cm) before the D_2 leg so the
                # robot does not travel at the shelf carry height.
                self._begin_lift(float(self.p['lift_height_cm']),
                                 nxt='retrieval_transit',
                                 label=f'Lower to {self.p["lift_height_cm"]:.0f} cm '
                                       f'transit height before D_2')
            elif str(self.p['after_pick']).lower() == 'hold':
                lift = self._lift_height_now()
                self._set_state(CARRYING,
                                f'Da lui {d * 100:.0f} cm, DANG GIU PALLET'
                                + ('' if lift is None else f' (lift {lift:.1f} cm)'))
            else:
                self._begin_home()
            return
        if now - self._bo_t0 > self._bo_timeout:
            self._finish(FAILED, f'Lui qua thoi gian (moi lui {d * 100:.0f} cm)')
            return
        self._cmd(-float(self.p['backoff_speed']), 0.0)

    # ==================================================================
    # Ve Home bang Nav2
    # ==================================================================
    def _begin_home(self):
        home = self._get_home()
        if home is None:
            self._set_state(FAILED, 'Chua nhan HOME tu Nav2 route graph; '
                                    'kiem tra route_graph_publisher hoac goi pallet_mission/set_home')
            return
        if not self._nav.server_is_ready():
            self._set_state(FAILED, 'NavigateToPose server chua san sang, khong ve Home duoc')
            return
        hx, hy, hyaw = home
        pose = PoseStamped()
        pose.header.frame_id = self.p['map_frame']
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = hx, hy
        pose.pose.orientation.z = math.sin(hyaw / 2.0)
        pose.pose.orientation.w = math.cos(hyaw / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = self._bt_path()
        self._nav_epoch += 1
        epoch = self._nav_epoch
        self._set_state(HOMING, f'Ve Home ({hx:.2f}, {hy:.2f}, {math.degrees(hyaw):.0f}deg)')
        try:
            self._start_nav_leg(goal, lambda f: self._on_home_goal_sent(f, epoch))
        except Exception as exc:
            self._set_state(FAILED, f'Cannot send HOME goal: {exc}')

    def _on_home_goal_sent(self, future, epoch=None):
        if self._nav_pending is future:
            self._nav_pending = None
        try:
            handle = future.result()
        except Exception as e:
            if epoch == self._nav_epoch and self._mode != 'drop' and self._state == HOMING:
                self._set_state(FAILED, f'Loi gui goal Home: {e}')
            return
        if epoch != self._nav_epoch or self._mode == 'drop' or self._state != HOMING:
            if handle and handle.accepted:
                self._nav_results.append(handle.get_result_async())
                handle.cancel_goal_async()
            return
        if not handle or not handle.accepted:
            self._set_state(FAILED, 'Nav2 tu choi goal Home')
            return
        self._goal_handle = handle
        self._watch_nav_result(handle, lambda f: self._on_home_result(f, epoch))

    def _on_home_result(self, future, epoch=None):
        if epoch != self._nav_epoch or self._mode == 'drop':
            return
        self._goal_handle = None
        if self._state != HOMING:
            return
        try:
            status = future.result().status
        except Exception as e:
            self._set_state(FAILED, f'Loi ket qua Nav2 (Home): {e}')
            return
        home = self._get_home()
        pose = self._robot_pose(self.p['map_frame'])
        d = None
        if home is not None and pose is not None:
            d = math.hypot(pose[0] - home[0], pose[1] - home[1])
        if status == GoalStatus.STATUS_SUCCEEDED or \
                (status == GoalStatus.STATUS_ABORTED and d is not None
                 and d <= self.p['nav_abort_ok_m']):
            self._begin_lift(0.0, home=True)    # den Home -> ha lift
        elif status == GoalStatus.STATUS_CANCELED:
            self._set_state(STOPPED, 'Nav2 (Home) bi huy')
        elif not self._schedule_nav_retry(status):
            self._set_state(FAILED, f'Ve Home that bai (status={status}, '
                                    f'cach Home {"?" if d is None else f"{d:.2f}"} m)')

    # ==================================================================
    # Cargo (phan loai hang tu detector), Shelf, DROP len ke
    # ==================================================================
    def _on_cargo(self, msg: String):
        if self._state != DETECTING:
            return
        try:
            d = json.loads(msg.data)
            cls = str(d.get('class', 'unknown'))
            h = d.get('height_m')
            h = None if h is None else float(h)
        except Exception:
            return
        self._cargo_samples.append((time.monotonic(), cls, h))

    def _on_shelf(self, msg: Int8MultiArray):
        self._shelf_data = [int(v) for v in msg.data]
        self._shelf_t = time.monotonic()

    def _stop_cm_now(self) -> float:
        if self._mode == 'drop' or self._retrieval_mode:
            return self._drop_stop_cm
        return float(self.p['stop_dist_cm'])

    @staticmethod
    def _default_shelf_path() -> str:
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory('amr_mission_manager'),
                                'config', 'shelf.yaml')
        except Exception:
            return os.path.expanduser('~/project_ws/src/amr_mission_manager/config/shelf.yaml')

    def _load_shelf(self):
        path = self.p['shelf_config'] or self._default_shelf_path()
        try:
            import yaml
            from amr_mission_manager.shelf_model import ShelfModel
            with open(path, 'r') as f:
                cfg = yaml.safe_load(f) or {}
            self._shelf = ShelfModel(cfg)
            self._shelf_cfg = cfg
            ins = cfg.get('insert') or {}
            if 'stop_dist_cm' in ins:
                self._drop_stop_cm = float(ins['stop_dist_cm'])
            self.get_logger().info(
                f'[ke] nap {path}: sieu am dung {self._drop_stop_cm:.1f} cm, '
                f'levels={sorted((cfg.get("levels") or {}).keys())}')
            for w in self._shelf.provisional_sensor_warnings():
                self.get_logger().warn(f'[ke][CAM BIEN TAM] {w}')
        except Exception as e:
            self._shelf = None
            self._shelf_err = f'{path}: {e}'
            self.get_logger().error(f'[ke] KHONG nap duoc shelf.yaml ({self._shelf_err}) -> Drop bi khoa')

    def _shelf_fresh(self) -> bool:
        return (self._shelf_data is not None and
                time.monotonic() - self._shelf_t <= float(self.p['shelf_stale_s']))

    def _shelf_status(self):
        if self._shelf is None:
            return None
        fresh = self._shelf_fresh()
        return {'states': self._shelf.slot_states(self._shelf_data, fresh),
                'raw': None if self._shelf_data is None else list(self._shelf_data),
                'fresh': fresh}

    def _drop_status(self):
        if not self._drop:
            return None
        d = self._drop
        return {'slot': d['slot'], 'level': d['level'], 'type': d['type'],
                'insert_cm': d['insert_cm'], 'release_cm': d['release_cm']}

    # ---- phan loai hang ----
    def _classify_cargo(self):
        self._cargo_class, self._cargo_type, self._cargo_h, self._cargo_why = self._cargo_estimate()

    def _cargo_estimate(self):
        """Chot class hop tu cac mau /pallet/cargo trong cua so cuoi. Khong du/khong dong y -> 'unknown'."""
        s = list(self._cargo_samples)
        if not s:
            return 'unknown', None, None, 'detector chua gui /pallet/cargo'
        t_last = s[-1][0]
        if time.monotonic() - t_last > float(self.p['max_sample_age_s']):
            return 'unknown', None, None, 'mau cargo cuoi qua cu'
        pose_time = self._samples[-1][0] if self._samples else t_last
        cutoff = max(pose_time, t_last) - float(self.p['final_window_s'])
        win = [x for x in s if x[0] >= cutoff]
        known = [x for x in win if x[1] in CARGO_TYPE_BY_CLASS
                 and x[2] is not None and math.isfinite(x[2]) and x[2] > 0]
        if len(known) < int(self.p['cargo_min_samples']):
            return 'unknown', None, None, f'chi {len(known)}/{int(self.p["cargo_min_samples"])} mau co do cao hop le'
        counts = {}
        for x in known:
            counts[x[1]] = counts.get(x[1], 0) + 1
        best = max(counts, key=counts.get)
        frac = counts[best] / float(len(known))
        if frac < float(self.p['cargo_agree_frac']):
            return 'unknown', None, None, f'cac mau khong dong y ({counts})'
        hs = [x[2] for x in known if x[1] == best and x[2] is not None]
        return best, CARGO_TYPE_BY_CLASS[best], float(np.median(hs)) if hs else None, ''

    def _cargo_text(self) -> str:
        if self._cargo_type is None:
            return f'hang: KHONG RO ({self._cargo_why}) -> chon A/B tren GUI truoc khi Drop'
        h = '' if self._cargo_h is None else f' {self._cargo_h * 100:.0f}cm'
        return f'hang: {self._cargo_class}{h} -> loai {self._cargo_type}'

    # ---- DROP ----
    def _on_anchor_status(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            data = None
        anchor = data.get('placement_anchor') if isinstance(data, dict) else None
        self._placement_anchor = anchor if isinstance(anchor, dict) else {}

    def _drop_target_at_d1(self, slot_map, leg):
        """Snapshot one measured transform, synchronously from data already available."""
        anchor = self._placement_anchor or {}
        ins, mp = self.p['insertion_frame'], self.p['map_frame']
        state, ack_age = 'no_leg_evidence', None
        if anchor.get('leg') == leg:
            state = anchor.get('state', 'unknown')
            if state == 'acknowledged':
                now = self.get_clock().now().nanoseconds * 1e-9
                try:
                    ack_age = now - anchor['ack_stamp']
                    image_age = now - anchor['image_stamp']
                    measured = anchor['odom_map']
                    if (anchor['map_frame'] != mp or anchor['odom_frame'] != ins
                            or not finite_pose(measured)):
                        state = 'invalid_ack'
                    elif not 0 <= ack_age <= image_age <= float(self.p['drop_anchor_max_age_s']):
                        state = 'stale_ack'
                    else:
                        return self._transform_planar(measured, *slot_map), 'aruco_amcl_ack', state, ack_age
                except (KeyError, TypeError, ValueError):
                    state = 'invalid_ack'
        # AMCL postdates map->odom by its transform tolerance. Sample the
        # latest published edge here, without waiting for a newer scan or TF.
        tf = self._tf_pose(ins, mp, check_stale=True, max_future_s=1.5)
        target = self._transform_planar(tf, *slot_map) if finite_pose(tf) else None
        return target, 'd1_tf', state, ack_age

    def _srv_drop(self, req, res):
        res.success, res.message = self._start_drop()
        return res

    def _fail_drop(self, why: str):
        self.get_logger().warn(f'[drop] tu choi: {why}')
        return False, why

    def _drop_staging_error(self, target=None):
        """Check base_footprint position AND yaw, even after Nav2 success."""
        target = self._pre if target is None else target
        pose = self._robot_pose(self.p['map_frame'])
        if pose is None or target is None or not all(math.isfinite(v) for v in (*pose, *target)):
            return None
        return (math.hypot(pose[0] - target[0], pose[1] - target[1]),
                abs(math.degrees(norm_angle(pose[2] - target[2]))))

    def _drop_staging_reached(self, target=None, position_tol=None):
        error = self._drop_staging_error(target)
        # Use PICK's existing handoff/abort radii. The existing DROP yaw
        # admission bound rejects a wrong heading; ApproachController does
        # the precision alignment with its unchanged angular/gate tolerances.
        tol = float(self.p['nav_abort_ok_m'] if position_tol is None else position_tol)
        return (error is not None and error[0] <= tol
                and error[1] <= float(self.p['drop_start_yaw_deg']))

    def _fail_drop_navigation(self, msg, state=FAILED):
        # Invalidate ownership BEFORE cancelling: pending/late goal responses
        # must cancel themselves and can never restart local control.
        self._drop_nav = None
        handle, self._goal_handle = self._goal_handle, None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as e:
                self.get_logger().warn(f'DROP cancel failed: {e}')
        self._lift_stop()
        self._finish(state, msg, fail_phase='DROP_NAV')

    def _on_drop_goal_sent(self, future, ctx):
        if self._nav_pending is future:
            self._nav_pending = None
        try:
            handle = future.result()
        except Exception as e:
            if self._drop_nav is ctx:
                self._fail_drop_navigation(f'DROP staging goal error: {e}')
            return
        if self._drop_nav is not ctx or self._state != NAVIGATING:
            if handle is not None and handle.accepted:
                self._nav_results.append(handle.get_result_async())
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self._fail_drop_navigation('Nav2 rejected DROP staging goal')
            return
        self._goal_handle = handle
        try:
            self._watch_nav_result(handle, lambda f: self._on_drop_nav_result(f, ctx))
        except Exception as e:
            self._fail_drop_navigation(f'DROP result subscription error: {e}')

    def _on_drop_nav_result(self, future, ctx):
        if self._drop_nav is not ctx or self._state != NAVIGATING:
            return
        self._goal_handle = None
        try:
            status = future.result().status
        except Exception as e:
            self._fail_drop_navigation(f'DROP Nav2 result error: {e}')
            return
        # A cancel acknowledgement alone is insufficient: this callback must
        # receive the terminal action result before local control can start.
        acceptable = status == GoalStatus.STATUS_SUCCEEDED
        if status == GoalStatus.STATUS_CANCELED:
            if not ctx['handoff']:
                self._fail_drop_navigation('DROP staging canceled', state=STOPPED)
                return
            acceptable = True
        elif status == GoalStatus.STATUS_ABORTED:
            acceptable = self._drop_staging_reached(position_tol=self.p['nav_abort_ok_m'])
        if not acceptable or not self._drop_staging_reached():
            if not ctx['handoff'] and self._schedule_nav_retry(status):
                return
            self._fail_drop_navigation(
                f'DROP staging outside position/yaw tolerance (Nav2 status={status}, '
                f'error={self._drop_staging_error()})')
            return
        ctx['stopped_since'] = None
        self._start_settling('DROP staging reached; verifying stopped odometry and rack TF')

    def _drop_staging_tick(self, now):
        ctx = self._drop_nav
        if ctx is None:
            self._fail_drop_navigation('DROP staging has no owned navigation goal')
            return
        if now - ctx['started'] > float(self.p['drop_nav_timeout_s']):
            self._fail_drop_navigation('DROP staging navigation/settle timeout')
            return
        if self._state == NAVIGATING:
            if self._run_pending_nav_retry(now):
                return
            if ctx['cancel_at'] is not None:
                self._halt()
                if now - ctx['cancel_at'] > float(self.p['drop_stop_timeout_s']):
                    self._fail_drop_navigation('DROP Nav2 cancellation not confirmed')
                return
            if (float(self.p['handoff_m']) <= 0.0 or self._goal_handle is None
                    or not self._drop_staging_reached(position_tol=self.p['handoff_m'])):
                self._handoff_t0 = None
                return
            if self._handoff_t0 is None:
                self._handoff_t0 = now
            if now - self._handoff_t0 >= float(self.p['handoff_hold_s']):
                ctx['handoff'], ctx['cancel_at'] = True, now
                self._halt()
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception as e:
                    self._fail_drop_navigation(f'DROP handoff cancel error: {e}')
            return

        # Terminal Nav2 result was received; keep the mission velocity zero
        # until measured odometry stays fresh and stopped for settle_s.
        self._halt()
        if now - self._settle_t0 > float(self.p['drop_stop_timeout_s']):
            self._fail_drop_navigation('DROP stop/pose confirmation timeout')
            return
        speed = self._drop_odom_speed
        stopped = (self._drop_odom_t >= self._settle_t0
                   and now - self._drop_odom_t <= float(self.p['drop_odom_stale_s'])
                   and speed is not None and all(math.isfinite(v) for v in speed)
                   and speed[0] <= float(self.p['drop_stop_linear_mps'])
                   and speed[1] <= float(self.p['drop_stop_angular_rps']))
        if not stopped or not self._drop_staging_reached():
            ctx['stopped_since'] = None
            return
        if ctx['stopped_since'] is None:
            ctx['stopped_since'] = now
        if now - ctx['stopped_since'] >= max(0.0, float(self.p['settle_s'])):
            self._begin_drop_alignment()

    def _begin_drop_alignment(self):
        # Validate staging against the rack in map. This check cannot rebase the local target.
        slot_map = self._tf_pose(self.p['map_frame'], self._drop['frame'])
        if slot_map is None:
            self._fail_drop_navigation('Missing rack TF at DROP handoff')
            return
        current_pre = approach_pose(*slot_map, float(self.p['drop_stage_m']))
        if not self._drop_staging_reached(current_pre):
            self._fail_drop_navigation('Updated rack TF is outside DROP staging tolerance')
            return
        ins = self._drop.get('target_odom')
        robot_ins = self._robot_pose(self.p['insertion_frame'])
        if (ins is None or robot_ins is None
                or not all(math.isfinite(v) for v in (*ins, *robot_ins))):
            self._fail_drop_navigation('Missing D_1 target or robot odom pose at DROP handoff')
            return
        if self._lift_height_now() is None:
            self._fail_drop_navigation('No fresh lift state at DROP handoff')
            return
        self._line = ins
        self._drop_nav = None
        if getattr(self, '_auto_restage_active', False):
            self._ctl._goto(self._ctl.ENTER, time.monotonic())
            self._auto_restage_active = False
        self._tf_miss = 0
        self._phase_shown = None
        self._rack_trimmed = False
        self._set_state(ALIGNING, f"DROP staging settled op={self._operation_id} slot={self._drop['slot']} "
                        f"controller {self.p['insertion_frame']}={ins} source={self._drop['target_source']}")

    def _start_drop(self) -> Tuple[bool, str]:
        if self._checkpoint is not None:
            return False, 'Interrupted pallet operation retained; use Resume or explicit reset after inspection'
        if self._drop_nav is not None:
            return self._fail_drop('Previous DROP navigation has not been released; STOP first')
        if self._cargo is not True or self._state not in (CARRYING, FAILED, STOPPED):
            return self._fail_drop(f'chi Drop khi dang giu pallet (state={self._state}, cargo={self._cargo})')
        self._reload_params(recompute_stage=False)
        p = self.p
        if self._shelf is None:
            return self._fail_drop(f'khong nap duoc shelf.yaml: {self._shelf_err}')
        model, cfg = self._shelf, self._shelf_cfg

        # ---- loai hang ----
        ov = str(p['cargo_type_override']).strip().upper()
        if ov in ('A', 'B'):
            ctype, src = ov, 'GUI'
        elif self._cargo_type in ('A', 'B'):
            ctype, src = self._cargo_type, f'detector ({self._cargo_class})'
        else:
            return self._fail_drop('chua biet loai hang (detector khong chac): chon A hoac B tren GUI')

        # ---- o ke ----
        fresh = self._shelf_fresh()
        states = model.slot_states(self._shelf_data, fresh)
        want = str(p['drop_slot']).strip().upper()
        if want:
            cand = [s for s in model.slots if s.id == want]
            if not cand:
                return self._fail_drop(f"o '{want}' khong co trong shelf.yaml")
            if cand[0].product_type != ctype:
                return self._fail_drop(f'o {want} la loai {cand[0].product_type}, hang dang mang la loai {ctype}')
            st = states.get(want, 'unknown')
            if st != 'empty' and not p['drop_ignore_occupancy']:
                return self._fail_drop(f'o {want} dang {st} (khong "empty") -> khong dat')
            sid = want
        else:
            sid, why = model.select_drop_slot(ctype, states)
            if sid is None:
                return self._fail_drop(why)
        slot = [s for s in model.slots if s.id == sid][0]

        # ---- tang / lift ----
        levels = cfg.get('levels') or {}
        slot_level = cfg.get('slot_level') or {}
        lvl = slot_level.get(sid)
        lv = levels.get(lvl) or levels.get(str(lvl)) if lvl is not None else None
        if lv is None:
            return self._fail_drop(f'shelf.yaml thieu levels/slot_level cho o {sid}')
        insert_cm = float(lv['insert_lift_cm'])
        release_cm = float(lv['release_lift_cm'])

        # ---- TF o ke + khung truoc ke ----
        frame = model.slot_tf_frame(sid)
        slot_map = self._tf_pose(p['map_frame'], frame)
        front_map = self._tf_pose(p['map_frame'], 'shelf_front')
        if (slot_map is None or front_map is None
                or not all(math.isfinite(v) for v in (*slot_map, *front_map))):
            return self._fail_drop(f"chua co TF map->{frame} / shelf_front (rack_tf_publisher chay chua?)")

        # ---- xe co dang o gan D_1 khong ----
        rp = self._robot_pose(p['map_frame'])
        if rp is None:
            return self._fail_drop('khong doc duoc TF map->base')
        e_yaw, e_lat, a = line_errors(rp[0], rp[1], rp[2], front_map[0], front_map[1], front_map[2], 0.0)
        exp_a = -float(model.front_distance_m)
        tol = float(p['drop_start_tol_m'])
        if abs(a - exp_a) > tol or abs(e_lat) > tol or abs(math.degrees(e_yaw)) > float(p['drop_start_yaw_deg']):
            return self._fail_drop(
                f'xe khong o gan D_1: cach mat ke {-a:.2f} m (can ~{-exp_a:.2f}), lech ngang {e_lat * 100:+.0f} cm, '
                f'lech goc {math.degrees(e_yaw):+.0f} deg -> bam P_x -> D_1 truoc')

        stage = float(p['drop_stage_m'])
        if (not math.isfinite(stage) or stage < float(p['drop_rot_clear_m']) + 0.03
                or stage <= float(p['fork_front_m']) + float(p['drop_gate_margin_m'])):
            return self._fail_drop('DROP staging is too close for rotation/gate clearance')
        if not self._nav.server_is_ready():
            return self._fail_drop('NavigateToPose server chua san sang cho DROP staging')
        if self._lift_height_now() is None:
            return self._fail_drop('khong co /joint_states cua lift')

        if p['insertion_frame'] in (p['map_frame'], p['base_frame']):
            return self._fail_drop('DROP requires an odometry frame for the D_1 target')
        leg = placement_leg(self._session_id, self._operation_id)
        target, source, evidence, ack_age = self._drop_target_at_d1(slot_map, leg)
        age = 'n/a' if ack_age is None else f'{ack_age:.3f}s'
        if not finite_pose(target):
            return self._fail_drop(f'D_1 slot={sid} evidence={evidence} ack_age={age}: '
                                   f'missing fresh {p["insertion_frame"]} <- {p["map_frame"]} TF')

        # ---- bo dieu khien (tham so rieng cho drop) ----
        self._retrieval_mode = False
        self._retrieval_align_only = False
        pd = dict(p)
        pd.update({
            'face_offset_m': 0.0,                       # goc khung o = MAT TRUOC ke
            'max_sidestep_m': float(p['drop_max_sidestep_m']),
            'max_sidesteps': 2,
            'side_speed': float(p['drop_side_speed']),
            'gate_margin_m': float(p['drop_gate_margin_m']),
            'insert_speed': float(p['drop_insert_speed']),
            'max_insert_m': float(p['drop_max_insert_m']),
            'rot_clear_m': float(p['drop_rot_clear_m']),
            'total_timeout_s': float(p['drop_total_timeout_s']),
        })
        self._ctl = ApproachController(pd, stage)
        self._line = None           # controller takes the stored target only after staging settles
        self._pre = approach_pose(*slot_map, stage)
        self._mode = 'drop'
        self._rack_trim_frame = frame
        self._rack_trimmed = False
        self._drop_lifted = False
        self._auto_restage_attempts = 0
        self._auto_restage_active = False
        self._auto_hold_since = None
        self._trimmed = False       # pick yaw-trim flag; rack trim is separate
        self._drop = {'slot': sid, 'level': lvl, 'type': ctype, 'frame': frame,
                      'target_odom': target, 'target_source': source,
                      'insert_cm': insert_cm, 'release_cm': release_cm}
        self._tf_miss = 0
        self._phase_shown = None
        self._reset_insertion_samples()
        self._ins_msg = ''
        msg = (f"DROP o {sid} (tang {lvl}, loai {ctype} theo {src}): nang {insert_cm:.0f} cm khi vao, "
               f"dat o {release_cm:.0f} cm, sieu am dung {self._drop_stop_cm:.1f} cm")
        self.get_logger().info('[drop] ' + msg)
        ctx = {'started': time.monotonic(), 'handoff': False,
               'cancel_at': None, 'stopped_since': None}
        self._drop_nav = ctx
        self._goal_handle = None
        self._handoff_t0 = None
        self._set_state(NAVIGATING, f'DROP {sid}: Nav2 toi staging cach mat ke {stage:.2f} m')
        self.get_logger().info(f'[drop] D_1 op={self._operation_id} leg={leg} slot={sid} source={source} '
                               f'evidence={evidence} ack_age={age} {p["insertion_frame"]}={target}')
        self._publish_pose(self.pub_pre, *self._pre)
        try:
            self._start_nav_leg(self._staging_goal(), lambda f: self._on_drop_goal_sent(f, ctx))
        except Exception as e:
            self._fail_drop_navigation(f'Cannot send DROP staging goal: {e}')
            return False, self._msg
        return True, msg

    def _drop_inserted(self):
        """Sieu am du mau -> ha lift xuong muc dat; xong thi lui ra."""
        d = self._drop
        a = self._ctl.err[2]
        tip_depth = a + float(self.p['fork_front_m'])          # mui cang vuot mat ke
        self._drop_back_m = max(tip_depth + float(self.p['drop_clear_m']),
                                float(self.p['drop_backoff_min_m']))
        self.get_logger().info(f'[drop] da vao {tip_depth * 100:.0f} cm tu mat ke -> ha lift '
                               f'{d["release_cm"]:.0f} cm, se lui {self._drop_back_m * 100:.0f} cm')
        self._begin_lift(d['release_cm'], nxt='drop_release',
                         label=f"Ha lift xuong {d['release_cm']:.0f} cm de dat pallet len o {d['slot']}")

    def _on_lift_reached(self, h: float):
        nxt = self._lift_next
        if nxt == 'manual_home_done':
            self._set_state(CARRYING if self._cargo is True else IDLE,
                            f'Forks at HOME ({h:.1f} cm); cargo state retained')
        elif nxt == 'retrieval_home_ready':
            self._set_state(IDLE, f'Retrieval lift homed at {h:.1f} cm')
        elif nxt == 'retrieval_insert':
            self._reset_insertion_samples()
            self._phase_shown = None
            self._ctl.resume_converge(time.monotonic(), insertion_only=True)
            self._set_state(INSERTING, f'Retrieval forks ready at {h:.1f} cm; inserting with steering')
        elif nxt == 'retrieval_transit':
            self._set_state(CARRYING,
                           f'Retrieved pallet from {self._retrieval_slot}; '
                           f'lift at transit {h:.1f} cm, ready for D_2')
        elif nxt == 'retrieval_released':
            self._visual_release = {'operation_id': self._operation_id, 'destination': 'D_2',
                                    'at': time.monotonic()}
            self._cargo = False
            self._set_state(DONE, f'Pallet lowered at D_2 ({h:.1f} cm)')
        elif nxt == 'pick_done':
            self._cargo = False
            self._set_state(DONE, f'XONG chu trinh: {self._ins_msg} | lift ve {h:.1f} cm')
        elif nxt == 'pick_backoff':
            self._begin_backoff()
        elif nxt == 'drop_insert':
            self._reset_insertion_samples()
            self._phase_shown = None
            self._ctl.resume_converge(time.monotonic(), insertion_only=True)
            self._set_state(INSERTING, f'Lift {h:.1f} cm -> tien vao ke')
        elif nxt == 'drop_release':
            self._visual_release = {'operation_id': self._operation_id, 'destination': 'rack_slot',
                                    'at': time.monotonic()}
            # Giu `cargo=True` cho toi khi lui xong + lift ve 0 (drop_done).
            # Truoc day dat False o day -> neu BACKING fail giua chung thi pallet
            # da nam tren ke nhung he thong "nghi" xe khong cam gi, supervisor goi
            # lai drop (bi tu choi) -> ket vao RECOVERY khong loi thoat.
            self._begin_backoff(dist=self._drop_back_m, after='drop', cargo=True,
                                msg=f'Da dat pallet len ke (lift {h:.1f} cm) -> lui {self._drop_back_m * 100:.0f} cm')
        elif nxt == 'drop_done':
            slot = (self._drop or {}).get('slot', '?')
            # Luu toi day moi xoa co hang: pallet da len ke va lui xong.
            self._cargo = False
            self._set_state(DONE, f'XONG DROP vao o {slot} | lift ve {h:.1f} cm')
        else:
            self._set_state(FAILED, f'lift_next khong hop le: {nxt}')

    # ==================================================================
    # Emergency stop
    # ==================================================================
    def _cancel_all_nav(self):
        try:
            if self._manager_stop_cli.service_is_ready():
                self._stop_request_futures.append(self._manager_stop_cli.call_async(Trigger.Request()))
            if self._cancel_all_cli.service_is_ready():
                self._nav_cancel_future = self._cancel_all_cli.call_async(CancelGoal.Request())
                self._stop_request_futures.append(self._nav_cancel_future)
        except Exception as e:
            self.get_logger().warn(f'Cancel all Nav2 goals failed: {e}')

    def _emergency_stop(self):
        """Issue drive zero and lift M0 without changing cargo or lift target."""
        self._capture_recovery()
        self._nav_epoch += 1
        self._drop_nav = None
        if self._retrieval_pick_nav is not None:
            self._retrieval_pick_nav_elapsed += time.monotonic() - self._retrieval_pick_nav['started']
            self._retrieval_pick_nav = None
        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._goal_handle = None
        self.pub_detector_enable.publish(Bool(data=False))
        self._terminate_detector()
        # Retain operation context, insertion-only guard and consumed alignment budget.
        self._halt()
        self._lift_stop()
        missing = []
        if self.pub_cmd.get_subscription_count() == 0:
            missing.append(self.p['cmd_vel_topic'])
        if self.pub_esp32.get_subscription_count() == 0:
            missing.append(self.p['esp32_cmd_topic'])
        if missing:
            message = 'STOP not confirmed; no subscriber for ' + ', '.join(missing)
            self._set_state(FAILED, message)
            return False, message
        self._set_state(STOPPED, 'DUNG KHAN CAP (xe + lift; M0 da gui)')
        return True, 'STOP commands published to drive and lift controller (M0)'

    # ==================================================================
    # Timers
    # ==================================================================
    def _tick(self):
        self._reap_detector()
        now = time.monotonic()
        if self._retrieval_mode and self._mode == 'pick' and self._state in (NAVIGATING, SETTLING):
            self._retrieval_pick_staging_tick(now)
            return
        if self._state == DETECTING and self._pick_start_pending:
            if self._detector_alive():
                return
            self._pick_start_pending = False
            ok, why = self._start_detector()
            if not ok:
                self._set_state(FAILED, why)
                return
            self.pub_detector_enable.publish(Bool(data=True))
        if self._state == DETECTING and self._det_proc is None:
            self._set_state(FAILED, 'Detector tu thoat bat ngo')
            return
        if self._mode == 'drop' and self._state in (NAVIGATING, SETTLING):
            self._drop_staging_tick(now)
            return
        if self._state in (NAVIGATING, HOMING) and self._run_pending_nav_retry(now):
            return
        if self._state == NAVIGATING:
            self._handoff_check()
        elif self._state == SETTLING:
            # lay mau map->odom trong luc cho on dinh (khong dung lai, chi de log)
            if now - self._settle_t0 >= self.p['settle_s']:
                self._begin_alignment()
        elif self._state in (ALIGNING, INSERTING, AUTO_RECOVERING, WAITING_FOR_SENSOR):
            self._control(now)
        elif self._state in (LIFTING, LOWERING):
            self._lift_control(now)
        elif self._state == BACKING:
            self._backoff_control(now)
        # HOMING: do callback cua Nav2 xu ly, khong can lam gi trong tick

    def _slow_tick(self):
        self._nav_results = [future for future in self._nav_results if not future.done()]
        self._stop_request_futures = [future for future in self._stop_request_futures if not future.done()]
        self._prewarm_pick_detector(time.monotonic())
        if self._state == DETECTING:
            tf = self._tf_pose(self.p['insertion_frame'], self.p['map_frame'])
            if tf is not None:
                self._tf_hist.append((time.monotonic(), tf[0], tf[1], tf[2]))
        self._publish_status()
        self._publish_markers()

    # ==================================================================
    # Markers
    # ==================================================================
    @staticmethod
    def _color(r, g, b, a=1.0):
        c = ColorRGBA()
        c.r, c.g, c.b, c.a = r, g, b, a
        return c

    def _publish_pose(self, pub, x, y, yaw):
        m = PoseStamped()
        m.header.frame_id = self.p['map_frame']
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        pub.publish(m)

    def _publish_markers(self):
        cur = None
        if self._result:
            cur = (self._result['x'], self._result['y'], self._result['yaw'])
        elif self._state == DETECTING and self._samples:
            s = self._samples[-1]
            if time.monotonic() - s[0] < 1.5:
                cur = (s[1], s[2], s[3])

        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        frame = self.p['map_frame']

        def base(ns, i, mtype):
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = now
            m.ns, m.id, m.type, m.action = ns, i, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        if cur is None:
            d = Marker()
            d.action = Marker.DELETEALL
            arr.markers.append(d)
            self.pub_markers.publish(arr)
            return

        x, y, yaw = cur
        z = 0.15
        col = self._color(1.0, 0.85, 0.0)

        m = base('pallet', 0, Marker.SPHERE)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.scale.x = m.scale.y = m.scale.z = 0.07
        m.color = col
        arr.markers.append(m)

        hw = self.p['face_width_m'] / 2.0
        nx, ny = -math.sin(yaw), math.cos(yaw)
        m = base('pallet_face', 1, Marker.LINE_STRIP)
        m.points = [Point(x=x - hw * nx, y=y - hw * ny, z=z),
                    Point(x=x + hw * nx, y=y + hw * ny, z=z)]
        m.scale.x = 0.04
        m.color = col
        arr.markers.append(m)

        m = base('pallet_dir', 2, Marker.ARROW)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x, m.scale.y, m.scale.z = 0.35, 0.05, 0.05
        m.color = col
        arr.markers.append(m)

        m = base('pallet_text', 3, Marker.TEXT_VIEW_FACING)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z + 0.25
        m.scale.z = 0.12
        m.color = self._color(1.0, 1.0, 1.0)
        m.text = f'pallet ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}deg)'
        arr.markers.append(m)

        if self._pre:
            px, py, pyaw = self._pre
            m = base('pre_pose', 4, Marker.ARROW)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = px, py, z
            m.pose.orientation.z = math.sin(pyaw / 2.0)
            m.pose.orientation.w = math.cos(pyaw / 2.0)
            m.scale.x, m.scale.y, m.scale.z = 0.35, 0.08, 0.08
            m.color = self._color(0.1, 0.9, 0.2)
            arr.markers.append(m)

        self.pub_markers.publish(arr)

    # ==================================================================
    def destroy_node(self):
        try:
            if self._state in (ALIGNING, INSERTING, AUTO_RECOVERING,
                               WAITING_FOR_SENSOR, BACKING):
                self._halt()
            if self._state in (LIFTING, LOWERING):
                self._lift_stop()
            if self._detector_alive():
                os.killpg(os.getpgid(self._det_proc.pid), signal.SIGINT)
                try:
                    self._det_proc.wait(timeout=3.0)
                except Exception:
                    os.killpg(os.getpgid(self._det_proc.pid), signal.SIGKILL)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PalletMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
