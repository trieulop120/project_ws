#!/usr/bin/env python3
import math
import os
import serial
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, BatteryState, Range
from std_msgs.msg import String, Int8MultiArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
import tf2_ros


class ESP32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        # --- PARAMETERS ---
        self.declare_parameter('port', '/dev/esp32')
        self.declare_parameter('baudrate', 921600)
        self.declare_parameter('wheel_radius', 0.0509)    
        self.declare_parameter('wheelbase', 0.4813)         
        self.declare_parameter('wheel_counts_per_rev', 3960.0)  # CPR hai bánh xe
        # Khớp firmware imu_3ecoder: 11 xung/vòng motor x 30:1 x quadrature x4.
        # Firmware cũng ghi cần xác nhận bằng một vòng trục ra thực tế.
        self.declare_parameter('lift_counts_per_rev', 1320.0)
        self.declare_parameter('lift_screw_pitch_mm', 4.0)
        self.declare_parameter('max_rpm', 110.0)           # Tốc độ tối đa 110 RPM
        # 0 disables the host-side drive deadman. The mux owns source timeouts;
        # this parameter remains available for deployments that want a second
        # hardware-bridge watchdog.
        self.declare_parameter('drive_command_timeout', 0.0)
        # 0 disables the host-side lift velocity deadman for manual M± control.
        # Explicit M0 / stop commands still stop the lift.
        self.declare_parameter('lift_velocity_timeout', 0.0)
        self.declare_parameter('gyro_scale_z', 0.977)
        # He so hieu chinh quang duong cho ODOMETRY (thuc/do, trung binh 11 lan chay = 1.054).
        # Chi ap len dc (tinh tien); KHONG dung cho lenh cmd_vel->RPM va KHONG dung cho yaw
        # (chua co bai test xoay de hieu chinh wheelbase).
        self.declare_parameter('odom_scale', 1.054)
        self.declare_parameter('publish_tf', False)
        # HC-SR04 (firmware gui cm, -1.0 khi khong co echo; timeout 6000us ~ 1.0 m)
        self.declare_parameter('ultrasonic_frame', 'ultrasonic_link')
        self.declare_parameter('ultrasonic_min_range', 0.02)
        self.declare_parameter('ultrasonic_max_range', 1.0)
        self.declare_parameter('ultrasonic_fov', 0.26)
        self.declare_parameter('shelf_topic', '/shelf/occupancy')
        self.declare_parameter('shelf_timeout', 1.0)     # s, khong co PKT -> bao mat lien lac
        self.declare_parameter('shelf_heartbeat', 1.0)
        # Loc nhieu cam bien ke (camera do sau chieu vao cam bien hong ngoai khi xe chay):
        # gia tri tho cua tung o phai DUNG YEN LIEN TUC chung nay giay moi duoc nhan.
        # Nhap nhay -> dem lai tu dau, giu gia tri da nhan truoc do.
        # Doi khi dang chay: ros2 param set /esp32_bridge shelf_stable_s 8.0
        self.declare_parameter('shelf_stable_s', 1.0)
        self.declare_parameter('joint_names', ['front_encoder_wheel_left_joint', 'front_encoder_wheel_right_joint', 'encoder_lift_joint'])
        # Sau khi ket noi ESP32 thanh cong, choi delay (s) roi gui lenh HOME
        # de ha lift ve vi tri gan nhat (0). Chi gui khi telemetry van moi.
        self.declare_parameter('startup_lift_home', True)
        self.declare_parameter('startup_lift_home_delay_s', 3.0)

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.startup_lift_home = bool(self.get_parameter('startup_lift_home').value)
        self.startup_lift_home_delay = max(0.5, float(self.get_parameter('startup_lift_home_delay_s').value))
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.wheel_cpr = float(self.get_parameter('wheel_counts_per_rev').value)
        self.lift_cpr = float(self.get_parameter('lift_counts_per_rev').value)
        self.lift_screw_pitch_mm = float(self.get_parameter('lift_screw_pitch_mm').value)
        if self.wheel_cpr <= 0.0 or self.lift_cpr <= 0.0 or self.lift_screw_pitch_mm <= 0.0:
            raise ValueError('Wheel/lift CPR and lift_screw_pitch_mm must be positive')
        self.max_rpm = float(self.get_parameter('max_rpm').value)
        self.drive_command_timeout = float(self.get_parameter('drive_command_timeout').value)
        self.lift_velocity_timeout = float(self.get_parameter('lift_velocity_timeout').value)
        self.gyro_scale_z = float(self.get_parameter('gyro_scale_z').value)
        self.odom_scale = float(self.get_parameter('odom_scale').value)
        self.publish_tf = self.get_parameter('publish_tf').value
        self.joint_names = self.get_parameter('joint_names').value
        self.us_frame = self.get_parameter('ultrasonic_frame').value
        self.us_min = float(self.get_parameter('ultrasonic_min_range').value)
        self.us_max = float(self.get_parameter('ultrasonic_max_range').value)
        self.us_fov = float(self.get_parameter('ultrasonic_fov').value)
        self.shelf_topic = self.get_parameter('shelf_topic').value
        self.shelf_timeout = float(self.get_parameter('shelf_timeout').value)
        self.shelf_heartbeat = float(self.get_parameter('shelf_heartbeat').value)
        self._warned_pkt_len = False

        # Biến lưu trữ dữ liệu phần cứng từ ESP32
        self.curr_el = 0
        self.curr_er = 0
        self.curr_em3 = 0
        self.curr_gz = 0.0
        self.curr_battery_percent = math.nan
        self._sonar_id = None
        self._legacy_range = None
        self._legacy_packet_ms = None
        self._legacy_publish_t = 0.0
        self.curr_shelf = None          # [1,0,0,0] hoac None neu NAN
        self.last_pkt_time = 0.0        # time.monotonic() cua PKT hop le gan nhat
        self.last_shelf_pub = 0.0
        self.last_shelf_sent = None
        # Bo loc on dinh cua 4 o ke
        self._sh_raw = [None] * 4       # gia tri tho gan nhat cua tung o
        self._sh_raw_t = [0.0] * 4      # thoi diem gia tri tho doi lan cuoi
        self._sh_acc = [None] * 4       # gia tri da duoc nhan (None = chua on dinh lan nao)
        self.data_lock = threading.Lock()
        # All host-to-controller writes must remain whole protocol commands.
        self.serial_tx_lock = threading.Lock()
        self.command_lock = threading.Lock()
        self.last_drive_command_time = 0.0
        self.last_lift_velocity_command_time = 0.0
        self.lift_velocity_active = False
        self._lift_stop_pending = False
        self._lift_stop_last_attempt = 0.0
        self._drive_timeout_reported = False

        self.ser = None
        self._startup_home_timer = None
        self._startup_home_sent = False
        if not self.connect_serial():
            self.get_logger().error('[FATAL] ESP32 Bridge startup FAILED. Serial not connected.')
            # Tiếp tục chạy để có thể debug, nhưng serial commands sẽ không hoạt động
        elif self.startup_lift_home:
            # Chờ ESP32 on dinh trong startup_lift_home_delay_s roi gui HOME
            # (ha lift ve 0), chi gui 1 lan neu telemetry van moi.
            self._startup_home_t0 = time.monotonic()
            self._startup_home_timer = self.create_timer(0.5, self._startup_home_tick)
            self.get_logger().info(
                f'Startup lift HOME scheduled after {self.startup_lift_home_delay:.1f}s')

        # Publishers
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom_raw', 10)
        self.pub_battery = self.create_publisher(BatteryState, '/battery_state', 10)
        self.pub_ultrasonic = self.create_publisher(Range, '/ultrasonic/range', 10)
        shelf_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_shelf = self.create_publisher(Int8MultiArray, self.shelf_topic, shelf_qos)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self) if self.publish_tf else None

        # Subscribers (ĐÃ SỬA: Lắng nghe /diff_drive/cmd_vel từ splitter)
        self.sub_drive = self.create_subscription(Twist, '/diff_drive/cmd_vel', self.drive_cb, 10)
        self.sub_lift = self.create_subscription(Twist, '/lift/cmd_vel', self.lift_cb, 10)
        self.sub_raw = self.create_subscription(String, '/esp32_cmd', self.raw_cb, 10)

        self.running = True
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_el = 0
        self.last_er = 0
        self.first_run = True
        self.last_time = self.get_clock().now()

        # Retain targets only while a fresh velocity command is arriving.
        self.last_rpm_left = 0.0
        self.last_rpm_right = 0.0

        # Luồng đọc Serial riêng biệt
        self.reader_thread = threading.Thread(target=self.read_loop, daemon=True)
        self.reader_thread.start()

        # Timer cố định 30Hz
        self.timer = self.create_timer(1.0 / 100.0, self.publish_loop_100hz)
        self.get_logger().info(f'ESP32 Bridge Started (Port: {self.port}, Publish TF: {self.publish_tf}) - 30Hz Active')

    def check_symlink_conflict(self):
        rplidar_port = '/dev/rplidar'
        try:
            esp32_real = os.path.realpath(self.port)
            rplidar_real = os.path.realpath(rplidar_port) if os.path.exists(rplidar_port) else "NOT_EXIST"

            self.get_logger().info(f'[USB Check] {self.port} -> {esp32_real}')
            self.get_logger().info(f'[USB Check] {rplidar_port} -> {rplidar_real}')

            if esp32_real != "N/A" and esp32_real != "NOT_EXIST" and esp32_real == rplidar_real:
                self.get_logger().error('[CRITICAL] Symlink /dev/esp32 và /dev/rplidar bị trùng cổng vật lý!')
                return False
        except Exception:
            pass
        return True

    def connect_serial(self):
        """Kết nối serial với ESP32, có retry và chờ ESP32 sẵn sàng."""
        max_retries = 2
        connected = False

        for attempt in range(max_retries + 1):
            try:
                # Kiểm tra symlink conflict
                if not self.check_symlink_conflict():
                    self.get_logger().error('[FATAL] Xung đột Symlink USB!')
                    return False

                if not os.path.exists(self.port):
                    self.get_logger().error(f'[ERROR] Không tìm thấy cổng {self.port}!')
                    return False

                self.get_logger().info(f'[Attempt {attempt + 1}] Connecting to serial: {self.port}')

                # (1) Giữ timeout=0.1, không dùng 0
                # (2) Tắt DTR/RTS TRƯỚC KHI open() để ESP32 không bị reset
                self.ser = serial.Serial()
                self.ser.port = self.port
                self.ser.baudrate = self.baudrate
                self.ser.timeout = 0.1
                self.ser.dtr = False
                self.ser.rts = False
                self.ser.open()

                self.get_logger().info('Serial port opened (DTR/RTS disabled)')

                # (3) Chờ ESP32 báo sẵn sàng bằng cách đợi PKT telemetry
                if self.wait_for_esp32_ready(timeout=10.0):
                    # Sync buffer sau khi ESP32 sẵn sàng
                    self._serial_write(b'L0\nR0\n')
                    time.sleep(0.2)
                    if self.ser.in_waiting > 0:
                        self.ser.read(self.ser.in_waiting)

                    self.get_logger().info('Serial connection established successfully.')
                    connected = True
                    break
                else:
                    # Hết timeout
                    if attempt < max_retries:
                        self.get_logger().warn(f'ESP32 timeout, retrying ({attempt + 1}/{max_retries})...')
                        self.ser.close()
                        time.sleep(1.0)
                    else:
                        self.get_logger().error(
                            '[FATAL] ESP32 không phản hồi sau 2 retries (20s total). '
                            'Kiểm tra: (1) ESP32 có đang chạy firmware đúng không, '
                            '(2) baudrate có khớp không (921600), '
                            '(3) TX/RX wiring có đúng không.'
                        )
                        self.ser.close()
                        self.ser = None
                        return False

            except serial.SerialException as e:
                if attempt < max_retries:
                    self.get_logger().warn(f'Serial error: {e}, retrying ({attempt + 1}/{max_retries})...')
                    time.sleep(1.0)
                else:
                    self.get_logger().error(f'[FATAL] Serial connection failed after {max_retries + 1} attempts: {e}')
                    self.ser = None
                    return False

        return connected

    def wait_for_esp32_ready(self, timeout=10.0):
        """
        (3) Chờ ESP32 gửi telemetry PKT,... làm tín hiệu sẵn sàng.
        Đảm bảo read_loop chưa chạy (hoặc đã có dữ liệu) trước khi proceed.
        """
        start = time.time()
        self.get_logger().info(f'Waiting for ESP32 ready signal (PKT,...) within {timeout}s...')

        while time.time() - start < timeout:
            if self.ser and self.ser.is_open and self.ser.in_waiting > 0:
                data = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                if 'PKT,' in data:
                    self.get_logger().info('ESP32 ready! Received telemetry PKT,')
                    self.ser.reset_input_buffer()
                    return True
            time.sleep(0.05)  # Poll every 50ms

        self.get_logger().warn('Timeout waiting for ESP32 PKT telemetry!')
        return False

    def drive_cb(self, msg: Twist):
        """(5) Chỉ lưu target RPM, KHÔNG gửi ngay.
        Commands sẽ được gửi liên tục trong publish_loop_30hz."""
        vx, wz = msg.linear.x, msg.angular.z
        if not math.isfinite(vx) or not math.isfinite(wz):
            self.get_logger().error('Rejecting non-finite drive command')
            return
        v_left = vx - wz * self.wheelbase / 2.0
        v_right = vx + wz * self.wheelbase / 2.0

        rpm_left = (v_left / (2.0 * math.pi * self.wheel_radius)) * 60.0
        rpm_right = (v_right / (2.0 * math.pi * self.wheel_radius)) * 60.0

        with self.command_lock:
            self.last_rpm_left = max(min(rpm_left, self.max_rpm), -self.max_rpm)
            self.last_rpm_right = max(min(rpm_right, self.max_rpm), -self.max_rpm)
            self.last_drive_command_time = time.monotonic()
            self._drive_timeout_reported = False

    def _serial_write(self, data: bytes) -> bool:
        """Write serial bytes atomically with respect to other ROS callbacks."""
        with self.serial_tx_lock:
            if not self.ser or not self.ser.is_open:
                return False
            try:
                return self.ser.write(data) == len(data)
            except Exception as e:
                self.get_logger().error(f'Serial TX failed: {e}')
                return False

    def _startup_home_tick(self):
        """One-shot: sau delay, gửi HOME (hạ lift về 0) nếu ESP32 vẫn ổn định.

        Chỉ gửi khi telemetry (last PKT) còn tươi trong 2s — tránh gửi khi
        ESP32 đã mất kết nối giữa chừng. Sau khi gửi (hoặc bỏ qua), hủy timer.
        """
        if self._startup_home_sent:
            self._startup_home_timer.cancel()
            return
        now = time.monotonic()
        if now - self._startup_home_t0 < self.startup_lift_home_delay:
            return
        with self.data_lock:
            last_pkt = self.last_pkt_time
        telemetry_fresh = last_pkt > 0.0 and (now - last_pkt) < 2.0
        if not telemetry_fresh:
            self.get_logger().warn(
                'Skipping startup lift HOME: ESP32 telemetry stale/lost since connect')
            self._startup_home_timer.cancel()
            return
        sent = self._serial_write(b'HOME\n')
        self._startup_home_sent = True
        self._startup_home_timer.cancel()
        if sent:
            self.get_logger().info('Startup: sent HOME (lower lift to home) to ESP32')

    def _send_drive_commands(self):
        """Gửi lệnh L/R liên tục mỗi 30Hz (từ publish_loop)."""
        now = time.monotonic()
        with self.command_lock:
            timed_out = (self.drive_command_timeout > 0.0 and
                         (self.last_drive_command_time == 0.0 or
                          now - self.last_drive_command_time > self.drive_command_timeout))
            if timed_out:
                motion_was_requested = (
                    abs(self.last_rpm_left) > 1e-3 or abs(self.last_rpm_right) > 1e-3)
                self.last_rpm_left = 0.0
                self.last_rpm_right = 0.0
                # A one-shot zero command on button release naturally expires
                # after the deadman interval. Keep the stop behavior, but only
                # warn when the watchdog actually cuts a nonzero drive target.
                if motion_was_requested and not self._drive_timeout_reported:
                    self.get_logger().warn('Drive command timeout: forcing both wheel RPMs to zero')
                self._drive_timeout_reported = True
            left, right = self.last_rpm_left, self.last_rpm_right
        self._serial_write(f'L{left:.2f}\nR{right:.2f}\n'.encode('utf-8'))

    def _track_lift_velocity_command(self, command: str) -> bool:
        """Track continuous M± commands; H<cm>/HOME are bounded target commands."""
        value = command.strip().upper()
        if not value.startswith('M'):
            return True
        try:
            speed = float(value[1:])
        except ValueError:
            return False
        if not math.isfinite(speed):
            return False
        with self.command_lock:
            self.lift_velocity_active = abs(speed) >= 1e-6
            self.last_lift_velocity_command_time = (
                time.monotonic() if self.lift_velocity_active else 0.0)
            if self.lift_velocity_active:
                self._lift_stop_pending = False
            else:
                self._lift_stop_pending = False
        return True

    def _enforce_lift_deadman(self) -> None:
        now = time.monotonic()
        with self.command_lock:
            expired = (self.lift_velocity_timeout > 0.0 and
                       self.lift_velocity_active and
                       now - self.last_lift_velocity_command_time > self.lift_velocity_timeout)
            if expired:
                self.lift_velocity_active = False
                self.last_lift_velocity_command_time = 0.0
                self._lift_stop_pending = True
            retry_stop = (self._lift_stop_pending and
                          now - self._lift_stop_last_attempt >= 0.25)
            if retry_stop:
                # Keep command_lock through the stop write so a new M± command
                # cannot be overwritten by a late timeout M0.
                self._lift_stop_last_attempt = now
                sent = self._serial_write(b'M0\n')
                if sent:
                    self._lift_stop_pending = False
        if expired:
            self.get_logger().error('Lift velocity command timeout: sending M0')

    def lift_cb(self, msg: Twist):
        try:
            if not math.isfinite(msg.angular.z) or not math.isfinite(msg.linear.z):
                self.get_logger().error('Rejecting non-finite lift command')
                return
            if abs(msg.angular.z) > 0.01:
                command = f'M{msg.angular.z:.1f}'
                self._track_lift_velocity_command(command)
                self._serial_write(f'{command}\n'.encode('utf-8'))
            elif abs(msg.linear.z) > 0.001:
                with self.command_lock:
                    self._lift_stop_pending = False
                self._serial_write(f'H{msg.linear.z * 100:.1f}\n'.encode('utf-8'))
        except Exception as e:
            self.get_logger().error(f'Failed to send lift cmd: {e}')

    def raw_cb(self, msg: String):
        command = msg.data.strip().upper()
        if not self._track_lift_velocity_command(command):
            self.get_logger().error(f'Rejecting invalid lift velocity command: {command!r}')
            return
        if command.startswith('H') or command == 'HOME':
            with self.command_lock:
                self._lift_stop_pending = False
        sent = self._serial_write((command + '\n').encode('utf-8'))
        if command == 'M0':
            with self.command_lock:
                self._lift_stop_pending = not sent
                self._lift_stop_last_attempt = time.monotonic()
        if sent:
            self.get_logger().info(f'Sent Serial Raw Command: {command}')

    def read_loop(self):
        buf = ""
        while self.running:
            if self.ser and self.ser.is_open:
                try:
                    if self.ser.in_waiting > 0:
                        buf += self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                        while '\n' in buf:
                            line, buf = buf.split('\n', 1)
                            self.parse_line(line.strip())
                except Exception:
                    pass
            time.sleep(0.002)

    @staticmethod
    def _parse_shelf(s):
        s = s.strip()
        if len(s) == 4 and all(c in '01' for c in s):
            return [int(c) for c in s]
        return None   # "NAN" hoac sai dinh dang

    def parse_line(self, line):
        if not line.startswith('PKT'):
            return
        p = line.split(',')
        if len(p) < 8:
            return
        try:
            el = int(p[1])
            er = int(p[2])
            em3 = int(p[3])

            # ESP32 gui "NAN" khi BNO055 loi/mat ket noi.
            if p[4].strip().upper() == 'NAN':
                gz = math.nan
            else:
                gz = float(p[4])

            battery_percent = float(p[6])

            # The extended firmware appends boot ID and physical sonar sample
            # sequence after shelf. Older controllers have no ping identifier.
            dist_cm = None
            shelf = None
            if len(p) in (8, 9, 11):
                if len(p) >= 9:
                    shelf = self._parse_shelf(p[8])
                if len(p) == 8 or shelf is not None or p[8].strip().upper() == 'NAN':
                    dist_cm = float(p[5])
            elif not self._warned_pkt_len:
                self._warned_pkt_len = True
                self.get_logger().warn(f'Unsupported PKT length {len(p)}; check ESP32 telemetry format')

            with self.data_lock:
                self.curr_el = el
                self.curr_er = er
                self.curr_em3 = em3
                self.curr_gz = gz
                self.curr_battery_percent = battery_percent
                self.curr_shelf = shelf
                self.last_pkt_time = time.monotonic()
            if dist_cm is not None:
                self._publish_sonar_packet(p, dist_cm)
        except Exception:
            pass

    def _publish_sonar_packet(self, fields, cm):
        packet_ms = int(fields[7])
        if not 0 <= packet_ms <= 0xffffffff:
            return
        if len(fields) == 11:
            boot, seq = int(fields[9]), int(fields[10])
            if not (0 <= boot <= 0xffffffff and 0 <= seq <= 0xffffffff):
                return
            if self._sonar_id is not None and boot == self._sonar_id[0]:
                delta = (seq - self._sonar_id[1]) & 0xffffffff
                if delta == 0 or delta >= 0x80000000:
                    return
            self._sonar_id = (boot, seq)
            self._legacy_packet_ms = None
        else:
            # Legacy telemetry repeats each ping between 60 ms acquisitions.
            # Forward changes immediately, pace identical values by both MCU
            # and host time so a serial burst cannot manufacture confirmations.
            now = time.monotonic()
            if self._legacy_packet_ms is not None:
                elapsed_ms = (packet_ms - self._legacy_packet_ms) & 0xffffffff
                if elapsed_ms == 0 or (cm == self._legacy_range and
                        (elapsed_ms < 80 or now - self._legacy_publish_t < 0.08)):
                    return
            self._legacy_packet_ms, self._legacy_range = packet_ms, cm
            self._legacy_publish_t = now
            self._sonar_id = None

        rng = Range()
        rng.header.stamp = self.get_clock().now().to_msg()
        rng.header.frame_id = self.us_frame
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = self.us_fov
        rng.min_range, rng.max_range = self.us_min, self.us_max
        rng.range = math.inf if cm == -1.0 else cm / 100.0
        self.pub_ultrasonic.publish(rng)

    def _publish_shelf(self, shelf, last_pkt):
        now_m = time.monotonic()
        if shelf is None or (now_m - last_pkt) > self.shelf_timeout:
            # mat lien lac: bo trang thai da nhan, phai on dinh lai tu dau
            self._sh_raw = [None] * 4
            self._sh_acc = [None] * 4
            state = [-1, -1, -1, -1]
        else:
            stable_s = float(self.get_parameter('shelf_stable_s').value)
            for i, v in enumerate(shelf):
                if v != self._sh_raw[i]:                 # doi (ke ca nhap nhay): dem lai
                    self._sh_raw[i] = v
                    self._sh_raw_t[i] = now_m
                elif v != self._sh_acc[i] and now_m - self._sh_raw_t[i] >= stable_s:
                    self._sh_acc[i] = v                  # dung yen du lau moi nhan
            # o chua tung on dinh -> -1 (supervisor coi la chua ro)
            state = [-1 if a is None else a for a in self._sh_acc]
        if state != self.last_shelf_sent or (now_m - self.last_shelf_pub) >= self.shelf_heartbeat:
            msg = Int8MultiArray()
            msg.data = state
            self.pub_shelf.publish(msg)
            self.last_shelf_sent = list(state)
            self.last_shelf_pub = now_m

    def publish_loop_100hz(self):
        now_time = self.get_clock().now()
        now = now_time.to_msg()

        dt_sec = (now_time - self.last_time).nanoseconds / 1e9
        if dt_sec <= 0:
            dt_sec = 0.01  # <-- ĐÃ SỬA THÀNH 0.01s (tương ứng 100 Hz)
        self.last_time = now_time

        # Gửi lệnh drive liên tục mỗi 100Hz
        self._send_drive_commands()
        self._enforce_lift_deadman()

        with self.data_lock:
            el = self.curr_el
            er = self.curr_er
            em3 = self.curr_em3
            gz = self.curr_gz
            battery_percent = self.curr_battery_percent
            shelf = self.curr_shelf
            last_pkt = self.last_pkt_time
        self._publish_shelf(shelf, last_pkt)
        if self.first_run:
            self.last_el = el
            self.last_er = er
            self.first_run = False
            return

        # 1. Publish IMU
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'

        if math.isnan(gz):
            # NOTE: gyro_z = NAN từ ESP32 -> không cung cấp angular velocity cho ROS/EKF.
            # Covariance[0] = -1 báo sensor_msgs/Imu rằng angular velocity không khả dụng.
            imu.angular_velocity_covariance[0] = -1.0
        else:
            imu.angular_velocity.z = gz * self.gyro_scale_z
            imu.angular_velocity_covariance = [
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.001
            ]

        self.pub_imu.publish(imu)

        # 2. Publish Joint States
        js = JointState()
        js.header.stamp = now
        js.name = self.joint_names
        js.position = [
            (el / self.wheel_cpr) * 2 * math.pi,
            (er / self.wheel_cpr) * 2 * math.pi,
            (em3 / self.lift_cpr) * (self.lift_screw_pitch_mm / 1000.0)
        ]
        self.pub_js.publish(js)

        # 3. Publish Odometry Raw
        wheel_circ = 2 * math.pi * self.wheel_radius
        dl = ((el - self.last_el) / self.wheel_cpr) * wheel_circ
        dr = ((er - self.last_er) / self.wheel_cpr) * wheel_circ
        dt = (dr - dl) / self.wheelbase           # yaw: giu nguyen, khong nhan odom_scale
        dc = ((dl + dr) / 2.0) * self.odom_scale  # tinh tien: da hieu chinh

        self.x += dc * math.cos(self.theta + dt / 2.0)
        self.y += dc * math.sin(self.theta + dt / 2.0)
        self.theta = (self.theta + dt) % (2 * math.pi)
        if self.theta > math.pi:
            self.theta -= 2 * math.pi

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        odom.pose.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   99.0,  0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   99.0,  0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   99.0,  0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.01
        ]

        odom.twist.twist.linear.x = dc / dt_sec
        odom.twist.twist.angular.z = dt / dt_sec
        odom.twist.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   99.0,  0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   99.0,  0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   99.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.005
        ]
        self.pub_odom.publish(odom)

        # 4. Publish Battery State
        battery = BatteryState()
        battery.header.stamp = now
        battery.header.frame_id = 'base_link'
        battery.percentage = battery_percent
        self.pub_battery.publish(battery)

        # 5. TF Broadcaster
        if self.publish_tf and self.tf_broadcaster:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_footprint'
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation.z = math.sin(self.theta / 2.0)
            t.transform.rotation.w = math.cos(self.theta / 2.0)
            self.tf_broadcaster.sendTransform(t)

        self.last_el = el
        self.last_er = er

    def destroy_node(self):
        self.running = False
        with self.serial_tx_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write(b'L0\nR0\nM0\n')
                    self.ser.close()
                except Exception:
                    pass
        if hasattr(self, 'reader_thread') and self.reader_thread.is_alive():
            self.reader_thread.join(timeout=0.5)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ESP32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
