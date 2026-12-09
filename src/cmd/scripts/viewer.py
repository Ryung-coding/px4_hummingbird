#!/usr/bin/env python3
import json
import math
import queue
import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from px4_msgs.msg import ActuatorMotors, ActuatorServos, HummingbirdStatus, ManualControlSetpoint
from px4_msgs.msg import TrajectorySetpoint6dof, VehicleAttitude, VehicleAttitudeSetpoint
from px4_msgs.msg import VehicleAngularVelocity, VehicleRatesSetpoint
from px4_msgs.msg import VehicleLocalPosition, VehicleLocalPositionSetpoint, VehicleStatus
from px4_msgs.msg import VehicleThrustSetpoint, VehicleTorqueSetpoint

try:
    from px4_msgs.msg import VehicleOdometry
except ImportError:
    VehicleOdometry = None

from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
try:
    from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.backends.backend_qtagg import NavigationToolbar2QT as NavigationToolbar
except ImportError:
    from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
    from matplotlib.backends.backend_qt5agg import NavigationToolbar2QT as NavigationToolbar
from matplotlib.figure import Figure

WINDOW_SEC = 10.0
MAX_SAMPLES = 20000
UPDATE_MS = 50
RAD2DEG = 180.0 / math.pi
R_DOWN = np.diag([1.0, -1.0, -1.0])
SITL_MAX_ROTOR_THRUST_N = 1961.04 * 9.80665e-3
# PX4 publishes NED/FRD vectors. Display them in a right-handed, z-up NWU
# frame so axis directions and positive roll/pitch/yaw rotations agree.
NED_TO_DISPLAY = np.diag([1.0, -1.0, -1.0])
FRAME_AXIS_LEN = 0.25
ATTITUDE_FRAME_AXIS_LEN = 0.60
REAL_3D_XY_LIMIT_M = 2.0
REAL_3D_Z_MIN_M = 0.0
REAL_3D_Z_MAX_M = 3.0
LOGGER_BATCH_RECORDS = 256
LOGGER_FLUSH_SEC = 0.5
LOGGER_QUEUE_RECORDS = 50000
TIMELINE_BAND_FRACTION = 0.14
TIMELINE_OPEN_SEGMENT_SEC = 86400.0
OPTI_HEALTH_UPDATE_SEC = 0.05
TRAJECTORY_SETPOINT_TOPIC = "/fmu/in/trajectory_setpoint6dof"
TRAJECTORY_SETPOINT_TIMEOUT_SEC = 0.5

C_R = "#e6194b"
C_G = "#3cb44b"
C_B = "#4363d8"
C_O = "#f58231"
C_P = "#911eb4"
C_C = "#00a3a3"
C3 = [C_R, C_G, C_B]
C4 = [C_R, C_G, C_B, C_O]

pg.setConfigOption("background", "w")
pg.setConfigOption("foreground", "k")


class Home3DToolbar(NavigationToolbar):
    def __init__(self, canvas, parent, home_callback):
        super().__init__(canvas, parent)
        self._home_callback = home_callback

    def home(self, *args):
        if self._home_callback is not None:
            self._home_callback()
            return
        super().home(*args)


class ManualRangeSlider(QtWidgets.QWidget):
    """Two-handle time-range selector used only by the replay controls."""

    valueChanged = QtCore.pyqtSignal(tuple)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._minimum = 0
        self._maximum = 1000
        self._low = 0
        self._high = 1000
        self._minimum_span = 1
        self._drag_mode = None
        self._press_x = 0
        self._press_low = 0
        self._press_high = 0
        self._padding = 10
        self._handle_width = 12
        self.setMinimumHeight(26)
        self.setMouseTracking(True)

    def setRange(self, minimum, maximum):
        self._minimum = int(min(minimum, maximum))
        self._maximum = int(max(minimum, maximum))
        self.setValue((self._low, self._high), emit=False)

    def setValue(self, values, emit=True):
        low, high = sorted((int(values[0]), int(values[1])))
        low = max(self._minimum, min(low, self._maximum))
        high = max(self._minimum, min(high, self._maximum))
        if high - low < self._minimum_span:
            high = min(self._maximum, low + self._minimum_span)
            low = max(self._minimum, high - self._minimum_span)
        changed = low != self._low or high != self._high
        self._low, self._high = low, high
        self.update()
        if emit and changed:
            self.valueChanged.emit((low, high))

    def value(self):
        return self._low, self._high

    def _track_width(self):
        return max(1, self.width() - 2 * self._padding)

    def _x_from_value(self, value):
        span = self._maximum - self._minimum
        ratio = 0.0 if span <= 0 else (value - self._minimum) / float(span)
        return int(round(self._padding + ratio * self._track_width()))

    def _value_from_x(self, x):
        ratio = (max(self._padding, min(int(x), self._padding + self._track_width())) - self._padding) / float(self._track_width())
        return int(round(self._minimum + ratio * (self._maximum - self._minimum)))

    def _geometry(self):
        center_y = self.height() // 2
        low_x = self._x_from_value(self._low)
        high_x = self._x_from_value(self._high)
        track = QtCore.QRect(self._padding, center_y - 4, self._track_width(), 8)
        selected = QtCore.QRect(low_x, center_y - 4, max(1, high_x - low_x), 8)
        low_handle = QtCore.QRect(low_x - self._handle_width // 2, center_y - 9, self._handle_width, 18)
        high_handle = QtCore.QRect(high_x - self._handle_width // 2, center_y - 9, self._handle_width, 18)
        return track, selected, low_handle, high_handle

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        track, selected, low_handle, high_handle = self._geometry()
        painter.setPen(QtCore.Qt.NoPen)
        painter.setBrush(QtGui.QColor("#d9d9d9"))
        painter.drawRoundedRect(track, 4, 4)
        painter.setBrush(QtGui.QColor("#1677ff"))
        painter.drawRoundedRect(selected, 4, 4)
        painter.setPen(QtGui.QPen(QtGui.QColor("#666666"), 1))
        painter.setBrush(QtGui.QColor("#ffffff"))
        painter.drawRoundedRect(low_handle, 3, 3)
        painter.drawRoundedRect(high_handle, 3, 3)

    def mousePressEvent(self, event):
        if event.button() != QtCore.Qt.LeftButton:
            return
        _, selected, low_handle, high_handle = self._geometry()
        pos = event.pos()
        if low_handle.adjusted(-8, -5, 8, 5).contains(pos):
            self._drag_mode = "low"
        elif high_handle.adjusted(-8, -5, 8, 5).contains(pos):
            self._drag_mode = "high"
        elif selected.contains(pos):
            self._drag_mode = "range"
        else:
            low_distance = abs(pos.x() - self._x_from_value(self._low))
            high_distance = abs(pos.x() - self._x_from_value(self._high))
            self._drag_mode = "low" if low_distance <= high_distance else "high"
        self._press_x = pos.x()
        self._press_low = self._low
        self._press_high = self._high
        event.accept()

    def mouseMoveEvent(self, event):
        if self._drag_mode is None:
            return
        value = self._value_from_x(event.pos().x())
        if self._drag_mode == "low":
            self.setValue((min(value, self._high - self._minimum_span), self._high))
        elif self._drag_mode == "high":
            self.setValue((self._low, max(value, self._low + self._minimum_span)))
        else:
            start_value = self._value_from_x(self._press_x)
            delta = value - start_value
            span = self._press_high - self._press_low
            low = max(self._minimum, min(self._press_low + delta, self._maximum - span))
            self.setValue((low, low + span))
        event.accept()

    def mouseReleaseEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            self._drag_mode = None
            event.accept()


class Ring:
    def __init__(self, cap, width):
        self._cap = cap
        self._buf = np.full((cap, width), np.nan, dtype=np.float64)
        self._idx = 0
        self._n = 0

    def push(self, row):
        self._buf[self._idx] = row
        self._idx = (self._idx + 1) % self._cap
        self._n = min(self._n + 1, self._cap)

    def get(self):
        if self._n == 0:
            return np.empty((0, self._buf.shape[1]), dtype=np.float64)
        if self._n < self._cap:
            return self._buf[:self._n].copy()
        return np.concatenate([self._buf[self._idx:], self._buf[:self._idx]], axis=0)


class JsonlLogger:
    def __init__(self, enabled, log_dir, log_filename, metadata):
        self.enabled = bool(enabled)
        self.path = ""
        self._fh = None
        self._queue = queue.Queue(maxsize=LOGGER_QUEUE_RECORDS)
        self._stop = threading.Event()
        self._thread = None
        self._count = 0
        self._dropped = 0
        self._start_monotonic = time.monotonic()

        if not self.enabled:
            return

        try:
            log_root = Path(log_dir).expanduser()
            log_root.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%m%d_%H%M")
            mode = metadata.get("viewer_mode", "viewer")
            filename = str(log_filename).format(timestamp=stamp, mode=mode)
            if not filename or Path(filename).name != filename:
                raise ValueError("log_filename must produce a plain file name")
            self.path = str(log_root / filename)
            self._fh = open(self.path, "a", encoding="utf-8", buffering=1024 * 1024)
            self._thread = threading.Thread(target=self._writer_loop, name="viewer-jsonl-writer", daemon=True)
            self._thread.start()
            self.write("viewer_meta", metadata)
        except (OSError, KeyError, ValueError):
            self.enabled = False
            self.path = ""
            self._fh = None

    def write(self, topic, data):
        if not self.enabled or self._fh is None:
            return

        record = {
            "wall_time": time.time(),
            "elapsed_time": time.monotonic() - self._start_monotonic,
            "topic": topic,
            "data": data,
        }

        try:
            self._queue.put_nowait(record)
        except queue.Full:
            self._dropped += 1

    def _writer_loop(self):
        last_flush = time.monotonic()
        try:
            while not self._stop.is_set() or not self._queue.empty():
                batch = []
                try:
                    batch.append(self._queue.get(timeout=0.1))
                except queue.Empty:
                    pass
                while len(batch) < LOGGER_BATCH_RECORDS:
                    try:
                        batch.append(self._queue.get_nowait())
                    except queue.Empty:
                        break
                lines = []
                for queued_record in batch:
                    try:
                        lines.append(json.dumps(queued_record, separators=(",", ":"), ensure_ascii=True) + "\n")
                    except (TypeError, ValueError):
                        self._dropped += 1
                if lines:
                    self._fh.write("".join(lines))
                    self._count += len(lines)
                now = time.monotonic()
                if now - last_flush >= LOGGER_FLUSH_SEC:
                    self._fh.flush()
                    last_flush = now
            stats_record = {
                "wall_time": time.time(),
                "elapsed_time": time.monotonic() - self._start_monotonic,
                "topic": "viewer_logger_stats",
                "data": {"written": self._count, "dropped": self._dropped},
            }
            self._fh.write(json.dumps(stats_record, separators=(",", ":"), ensure_ascii=True) + "\n")
            self._count += 1
        except OSError:
            self.enabled = False
        finally:
            try:
                self._fh.flush()
            except OSError:
                pass

    def close(self):
        if self._fh is None:
            return
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        try:
            self._fh.flush()
            self._fh.close()
        except OSError:
            pass
        self._fh = None


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


def normalize_quat(q_in):
    q = np.array(q_in, dtype=np.float64)
    n = np.linalg.norm(q)
    if not math.isfinite(float(n)) or n < 1.0e-9:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / n


def quat_to_rot(q_in):
    w, x, y, z = normalize_quat(q_in)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z),       2.0 * (x * y - w * z),       2.0 * (x * z + w * y)],
        [      2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z),       2.0 * (y * z - w * x)],
        [      2.0 * (x * z - w * y),       2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rot_to_quat(R):
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = np.array([
            0.25 * s,
            (R[2, 1] - R[1, 2]) / s,
            (R[0, 2] - R[2, 0]) / s,
            (R[1, 0] - R[0, 1]) / s,
        ], dtype=np.float64)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[0, 0] - R[1, 1] - R[2, 2], 0.0)) * 2.0
        q = np.array([
            (R[2, 1] - R[1, 2]) / s,
            0.25 * s,
            (R[0, 1] + R[1, 0]) / s,
            (R[0, 2] + R[2, 0]) / s,
        ], dtype=np.float64)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(max(1.0 + R[1, 1] - R[0, 0] - R[2, 2], 0.0)) * 2.0
        q = np.array([
            (R[0, 2] - R[2, 0]) / s,
            (R[0, 1] + R[1, 0]) / s,
            0.25 * s,
            (R[1, 2] + R[2, 1]) / s,
        ], dtype=np.float64)
    else:
        s = math.sqrt(max(1.0 + R[2, 2] - R[0, 0] - R[1, 1], 0.0)) * 2.0
        q = np.array([
            (R[1, 0] - R[0, 1]) / s,
            (R[0, 2] + R[2, 0]) / s,
            (R[1, 2] + R[2, 1]) / s,
            0.25 * s,
        ], dtype=np.float64)
    return normalize_quat(q)


def quat_to_rpy_deg(q_in):
    w, x, y, z = normalize_quat(q_in)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw], dtype=np.float64) * RAD2DEG


def yaw_to_quat(yaw):
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)], dtype=np.float64)


def mocap_pose_to_px4(opti_pos, opti_att, opti_origin):
    pos_px4 = R_DOWN @ (opti_pos - opti_origin)
    R_px4 = R_DOWN @ quat_to_rot(opti_att) @ R_DOWN
    return pos_px4, rot_to_quat(R_px4)


def finite_n(values, width):
    out = np.zeros(width, dtype=np.float64)
    vals = [] if values is None else list(values)
    for i, value in enumerate(vals[:width]):
        try:
            v = float(value)
        except (TypeError, ValueError):
            v = 0.0
        out[i] = 0.0 if not math.isfinite(v) else v
    return out


def finite4(values):
    return finite_n(values, 4)


def json_float(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def json_list(values, width=None):
    vals = list(values)
    if width is not None:
        vals = vals[:width]
    return [json_float(v) for v in vals]


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def cmd_source_label(value):
    return {0: "RC", 1: "DDS"}.get(int(value), "UNKNOWN")


def ctrl_mode_label(value):
    return {0: "CONV", 1: "FULLY"}.get(int(value), "UNKNOWN")


def nav_state_label(value):
    return {
        0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION",
        4: "LOITER", 5: "RTL", 6: "POS SLOW", 8: "ALT CRUISE",
        10: "ACRO", 12: "DESCEND", 13: "TERMINATE", 14: "OFFBOARD",
        15: "STAB", 17: "TAKEOFF", 18: "LAND", 19: "FOLLOW",
        20: "PRECLAND", 21: "ORBIT", 22: "VTOL TKOFF",
        23: "EXTERNAL1", 24: "EXTERNAL2", 25: "EXTERNAL3",
        26: "EXTERNAL4", 27: "EXTERNAL5", 28: "EXTERNAL6",
        29: "EXTERNAL7", 30: "EXTERNAL8",
    }.get(int(value), "UNKNOWN")


def arm_state_label(arming_state, disarming_reason, nav_state):
    if int(nav_state) == 13:
        return "TERMINATE"
    if int(arming_state) == 2:
        return "ARMED"
    if int(disarming_reason) == 9:
        return "KILL"
    return "DISARMED" if int(arming_state) == 1 else "UNKNOWN"


def vec_from_log(data, key, width):
    return finite_n(data.get(key, []), width)


class Px4ViewerNode(Node):
    def __init__(self):
        super().__init__("px4_multirotor_viewer")
        self.lock = threading.Lock()
        self.t0 = self.get_clock().now().nanoseconds * 1e-9
        self.viewer_subscriptions_ = []

        self.viewer_mode = str(self.declare_parameter("viewer_mode", "sim").value).strip().lower()
        if self.viewer_mode not in ("sim", "real", "chk"):
            self.get_logger().warning(f"Unknown viewer_mode='{self.viewer_mode}'. Falling back to sim.")
            self.viewer_mode = "sim"
        self.real_mode = self.viewer_mode in ("real", "chk")

        self.beta_limit_rad = self.declare_parameter("beta_limit_rad", math.pi).value
        self.alpha_limit_rad = self.declare_parameter("alpha_limit_rad", math.pi / 9.0).value
        self.max_rotor_thrust = self.declare_parameter("max_rotor_thrust", 24.0).value
        self.actuator_timeout_sec = max(0.001, float(self.declare_parameter("actuator_timeout_sec", 0.2).value))

        self.opti_topic = str(self.declare_parameter("opti_topic", "/opti_raw").value)
        self.fmu_odom_topic = str(self.declare_parameter("fmu_odom_topic", "/fmu/out/vehicle_odometry").value)
        self.target_body_name = str(self.declare_parameter("target_body_name", "Hummingbird").value)
        self.opti_delay_avg_sec = max(0.05, float(self.declare_parameter("opti_delay_avg_sec", 3.0).value))
        self.opti_rate_window_sec = max(0.1, float(self.declare_parameter("opti_rate_window_sec", 3.0).value))
        self.opti_lost_hz_threshold = max(0.0, float(self.declare_parameter("opti_lost_hz_threshold", 50.0).value))
        self.replay_log_path = str(self.declare_parameter("replay_log_path", "").value).strip()
        self.replay_enabled = bool(self.replay_log_path)
        self.replay_records = []
        self.replay_times = np.empty(0, dtype=np.float64)
        self.replay_duration = 0.0
        self.current_replay_time = 0.0
        opti_origin = list(self.declare_parameter("opti_origin", [-0.08, -0.524, 0.016]).value)
        if len(opti_origin) != 3:
            self.get_logger().warning("opti_origin must have 3 values. Falling back to [-0.08, -0.524, 0.016].")
            opti_origin = [-0.08, -0.524, 0.016]
        self.opti_origin = np.array(opti_origin, dtype=np.float64)

        log_enabled = bool(self.declare_parameter("log_enabled", True).value)
        if self.replay_enabled or self.viewer_mode == "chk":
            log_enabled = False
        log_dir = str(self.declare_parameter("log_dir", "~/Desktop/view_log").value)
        log_filename = str(self.declare_parameter("log_filename", "{timestamp}_.jsonl").value)
        self.log_dir = str(Path(log_dir).expanduser())
        self.logger = JsonlLogger(log_enabled, self.log_dir, log_filename, {
            "viewer_mode": self.viewer_mode,
            "window_sec": WINDOW_SEC,
            "max_samples": MAX_SAMPLES,
            "opti_topic": self.opti_topic,
            "fmu_odom_topic": self.fmu_odom_topic,
            "target_body_name": self.target_body_name,
            "actuator_timeout_sec": self.actuator_timeout_sec,
            "opti_delay_avg_sec": self.opti_delay_avg_sec,
            "opti_rate_window_sec": self.opti_rate_window_sec,
            "opti_lost_hz_threshold": self.opti_lost_hz_threshold,
            "opti_origin_z_up_m": json_list(self.opti_origin),
            "real_mode_extra_topics": self.real_mode,
            "replay_log_path": self.replay_log_path,
            "trajectory_setpoint_topic": TRAJECTORY_SETPOINT_TOPIC,
            "trajectory_setpoint_frames": "local NED position and FRD body attitude",
            "transform": "pos_px4 = R_down * (opti_pos - opti_origin), R_px4 = R_down * R_opti * R_down",
        })

        self.last_pos_sp = np.zeros(3, dtype=np.float64)
        self.last_att_sp_deg = np.zeros(3, dtype=np.float64)
        self.last_thrust_sp = np.zeros(3, dtype=np.float64)
        self.last_torque_sp = np.zeros(3, dtype=np.float64)
        self.last_motor_controls = np.zeros(4, dtype=np.float64)
        self.last_motor_forces = np.zeros(4, dtype=np.float64)
        self.last_servo_controls = np.zeros(6, dtype=np.float64)
        self.last_manual = np.zeros(4, dtype=np.float64)
        self.last_manual_valid = False
        self.last_manual_source = 0
        self.last_sticks_moving = False

        self.last_hb_cmd_source = -1
        self.last_hb_ctrl_mode = -1
        self.last_dds_enabled = False
        self.last_hummingbird_airframe = False
        self.last_hb_enabled = False

        self.last_nav_state = -1
        self.last_arming_state = -1
        self.last_disarming_reason = -1
        self.last_failsafe = False

        self.last_topic_rx = {}
        self.last_opti_pos = None
        self.last_opti_att = None
        self.last_fmu_pose_rx = None
        self.last_fmu_odom_rx = None
        self.last_fmu_pose_pos = None
        self.last_fmu_pose_att = None
        self.last_fmu_pose_source = "none"
        self.opti_delay_window = deque()
        self.opti_arrival_times = deque()
        self.last_opti_health_sample_t = -math.inf

        self.buf_pos = Ring(MAX_SAMPLES, 4)
        self.buf_pos_sp = Ring(MAX_SAMPLES, 4)
        self.buf_vel = Ring(MAX_SAMPLES, 4)
        self.buf_vel_sp = Ring(MAX_SAMPLES, 4)
        self.buf_rates = Ring(MAX_SAMPLES, 4)
        self.buf_rates_sp = Ring(MAX_SAMPLES, 4)
        self.buf_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_att_sp = Ring(MAX_SAMPLES, 4)
        self.buf_force = Ring(MAX_SAMPLES, 4)
        self.buf_torque = Ring(MAX_SAMPLES, 4)
        self.buf_motor = Ring(MAX_SAMPLES, 5)
        self.buf_beta = Ring(MAX_SAMPLES, 3)
        self.buf_alpha = Ring(MAX_SAMPLES, 5)
        self.buf_cmd_state = Ring(MAX_SAMPLES, 2)
        self.buf_flight_state = Ring(MAX_SAMPLES, 2)

        self.buf_opti_pos = Ring(MAX_SAMPLES, 4)
        self.buf_fmu_pose_pos = Ring(MAX_SAMPLES, 4)
        self.buf_opti_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_fmu_pose_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_pos_error = Ring(MAX_SAMPLES, 5)
        self.buf_opti_transport_delay = Ring(MAX_SAMPLES, 3)
        self.buf_opti_hz = Ring(MAX_SAMPLES, 2)
        self.buf_opti_lost = Ring(MAX_SAMPLES, 2)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.exploration = {}
        if self.viewer_mode == "sim" and not self.replay_enabled:
            world = Path.home() / "Desktop/PX4-Autopilot/Tools/simulation/gz/worlds/HB_dev_env.sdf"
            self.exploration_world = Path(self.declare_parameter("exploration_world", str(world)).value).expanduser()
        if self.replay_enabled:
            self._load_replay_records()
        else:
            self._subscribe(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._cb_pos, qos)
            self._subscribe(TrajectorySetpoint6dof, TRAJECTORY_SETPOINT_TOPIC, self._cb_trajectory_setpoint, qos)
            self._subscribe(VehicleLocalPositionSetpoint, "/fmu/out/vehicle_local_position_setpoint", self._cb_pos_sp, qos)
            self._subscribe(VehicleAngularVelocity, "/fmu/out/vehicle_angular_velocity", self._cb_angular_velocity, qos)
            self._subscribe(VehicleRatesSetpoint, "/fmu/out/vehicle_rates_setpoint", self._cb_rates_sp, qos)
            self._subscribe(VehicleAttitude, "/fmu/out/vehicle_attitude", self._cb_att, qos)
            self._subscribe(VehicleAttitudeSetpoint, "/fmu/out/vehicle_attitude_setpoint", self._cb_att_sp, qos)
            self._subscribe(VehicleThrustSetpoint, "/fmu/out/vehicle_thrust_setpoint", self._cb_thrust, qos)
            self._subscribe(VehicleTorqueSetpoint, "/fmu/out/vehicle_torque_setpoint", self._cb_torque, qos)
            self._subscribe(ManualControlSetpoint, "/fmu/out/manual_control_setpoint", self._cb_manual, qos)
            self._subscribe(ActuatorMotors, "/fmu/out/actuator_motors", self._cb_motors, qos)
            self._subscribe(ActuatorServos, "/fmu/out/actuator_servos", self._cb_servos, qos)
            self._subscribe(HummingbirdStatus, "/fmu/out/hummingbird_status", self._cb_status, qos)
            self._subscribe(VehicleStatus, "/fmu/out/vehicle_status", self._cb_vehicle_status, qos)

            if self.viewer_mode == "sim":
                latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                for key, msg_type, topic, profile in (
                    ("map", OccupancyGrid, "/exploration/free_grid", latched),
                    ("tree", MarkerArray, "/exploration/fnug_tree", latched),
                    ("planner", MarkerArray, "/cmd/planning_markers", latched),
                    ("state", String, "/exploration/status", latched),
                    ("pose", PoseStamped, "/localization/pose", qos),
                    ("setpoint", Odometry, "/cmd/setpoint", qos),
                    ("goal", PoseStamped, "/exploration/subgoal", qos),
                ):
                    self._subscribe(msg_type, topic, lambda msg, name=key: self.exploration.__setitem__(name, msg), profile)

            if self.real_mode:
                self._subscribe(PoseStamped, self.opti_topic, self._cb_opti, qos)
                if VehicleOdometry is not None:
                    self._subscribe(VehicleOdometry, self.fmu_odom_topic, self._cb_fmu_odom, qos)
                else:
                    self.get_logger().warning("px4_msgs/msg/VehicleOdometry is not available. Real tab will use vehicle_local_position fallback only.")
                    self.logger.write("viewer_warning", {"message": "VehicleOdometry import failed"})

        self.opti_health_timer = None
        if self.real_mode and not self.replay_enabled:
            self.opti_health_timer = self.create_timer(OPTI_HEALTH_UPDATE_SEC, self._opti_health_tick)

        self.get_logger().info(f"Viewer mode: {self.viewer_mode}")
        if self.replay_enabled:
            self.get_logger().info(f"Replaying viewer log: {self.replay_log_path}")
        if self.logger.enabled:
            self.get_logger().info(f"Logging viewer data to {self.logger.path}")

    def _subscribe(self, msg_type, topic, callback, qos):
        try:
            sub = self.create_subscription(msg_type, topic, callback, qos)
        except Exception as exc:
            self.get_logger().warning(f"Failed to subscribe {topic}: {exc}")
            self.logger.write("viewer_subscription_error", {"topic": topic, "error": str(exc)})
            return None

        self.viewer_subscriptions_.append(sub)
        self.logger.write("viewer_subscription", {"topic": topic, "type": getattr(msg_type, "__name__", str(msg_type))})
        return sub

    def _t(self):
        return self.get_clock().now().nanoseconds * 1e-9 - self.t0

    def _mark_rx_unlocked(self, key, t):
        self.last_topic_rx[key] = t

    def topic_age(self, key):
        now = self.current_replay_time if self.replay_enabled else self._t()
        with self.lock:
            last = self.last_topic_rx.get(key)
        return None if last is None else now - last

    def _cb_pos(self, msg):
        t = self._t()
        pos = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        vel = np.array([msg.vx, msg.vy, msg.vz], dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_local_position", {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "valid": {"xy": bool(msg.xy_valid), "z": bool(msg.z_valid), "v_xy": bool(msg.v_xy_valid), "v_z": bool(msg.v_z_valid)},
            "position": json_list(pos),
            "velocity": json_list([msg.vx, msg.vy, msg.vz]),
            "heading": json_float(msg.heading),
        })

        with self.lock:
            self._mark_rx_unlocked("vehicle_local_position", t)
            self.buf_pos.push([t, pos[0], pos[1], pos[2]])
            self.buf_vel.push([t, vel[0], vel[1], vel[2]])
            use_fallback = self.real_mode and (self.last_fmu_odom_rx is None or (t - self.last_fmu_odom_rx) > 1.0)

        if use_fallback:
            quat = yaw_to_quat(float(msg.heading)) if math.isfinite(float(msg.heading)) else np.array([1.0, 0.0, 0.0, 0.0])
            self._record_fmu_pose(t, pos, quat, "vehicle_local_position")

    def _trajectory_setpoint_active_unlocked(self, t):
        last = self.last_topic_rx.get(TRAJECTORY_SETPOINT_TOPIC)
        return last is not None and t - last <= TRAJECTORY_SETPOINT_TIMEOUT_SEC

    def _record_trajectory_setpoint(self, t, pos, vel, rpy):
        with self.lock:
            self._mark_rx_unlocked(TRAJECTORY_SETPOINT_TOPIC, t)
            self.last_pos_sp = pos
            self.last_att_sp_deg = rpy
            self.buf_pos_sp.push([t, *pos])
            self.buf_vel_sp.push([t, *vel])
            self.buf_att_sp.push([t, *rpy])

    def _cb_trajectory_setpoint(self, msg):
        t = self._t()
        pos = np.asarray(msg.position, dtype=np.float64)
        vel = np.asarray(msg.velocity, dtype=np.float64)
        rpy = quat_to_rpy_deg(msg.quaternion)
        self.logger.write(TRAJECTORY_SETPOINT_TOPIC, {
            "timestamp": int(msg.timestamp),
            "position": json_list(pos),
            "velocity": json_list(vel),
            "acceleration": json_list(msg.acceleration, 3),
            "q_d": json_list(msg.quaternion, 4),
            "rpy_d_deg": json_list(rpy),
            "angular_velocity": json_list(msg.angular_velocity, 3),
        })
        self._record_trajectory_setpoint(t, pos, vel, rpy)

    def _cb_pos_sp(self, msg):
        t = self._t()
        pos_sp = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        vel_sp = np.array([msg.vx, msg.vy, msg.vz], dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_local_position_setpoint", {
            "timestamp": int(msg.timestamp),
            "position": json_list(pos_sp),
            "velocity": json_list(vel_sp),
            "yaw": json_float(getattr(msg, "yaw", math.nan)),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_local_position_setpoint", t)
            if not self._trajectory_setpoint_active_unlocked(t):
                self.last_pos_sp = pos_sp
                self.buf_pos_sp.push([t, *pos_sp])
                self.buf_vel_sp.push([t, *vel_sp])

    def _cb_att(self, msg):
        t = self._t()
        rpy = quat_to_rpy_deg(msg.q)
        self.logger.write("/fmu/out/vehicle_attitude", {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "q": json_list(msg.q, 4),
            "rpy_deg": json_list(rpy),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_attitude", t)
            self.buf_rpy.push([t, rpy[0], rpy[1], rpy[2]])

    def _cb_att_sp(self, msg):
        t = self._t()
        rpy = quat_to_rpy_deg(msg.q_d)
        self.logger.write("/fmu/out/vehicle_attitude_setpoint", {
            "timestamp": int(msg.timestamp),
            "q_d": json_list(msg.q_d, 4),
            "rpy_d_deg": json_list(rpy),
            "thrust_body": json_list(getattr(msg, "thrust_body", [])),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_attitude_setpoint", t)
            if not self._trajectory_setpoint_active_unlocked(t):
                self.last_att_sp_deg = rpy
                self.buf_att_sp.push([t, *rpy])

    def _cb_angular_velocity(self, msg):
        t = self._t()
        rates = np.array(msg.xyz, dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_angular_velocity", {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "xyz": json_list(msg.xyz, 3),
            "xyz_derivative": json_list(msg.xyz_derivative, 3),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_angular_velocity", t)
            self.buf_rates.push([t, rates[0], rates[1], rates[2]])

    def _cb_rates_sp(self, msg):
        t = self._t()
        rates_sp = np.array([msg.roll, msg.pitch, msg.yaw], dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_rates_setpoint", {
            "timestamp": int(msg.timestamp),
            "xyz": json_list(rates_sp, 3),
            "thrust_body": json_list(msg.thrust_body, 3),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_rates_setpoint", t)
            self.buf_rates_sp.push([t, rates_sp[0], rates_sp[1], rates_sp[2]])

    def _cb_thrust(self, msg):
        t = self._t()
        self.last_thrust_sp = np.array(msg.xyz, dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_thrust_setpoint", {
            "timestamp": int(msg.timestamp),
            "xyz": json_list(msg.xyz, 3),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_thrust_setpoint", t)
            self.buf_force.push([t, self.last_thrust_sp[0], self.last_thrust_sp[1], self.last_thrust_sp[2]])

    def _cb_torque(self, msg):
        t = self._t()
        self.last_torque_sp = np.array(msg.xyz, dtype=np.float64)
        self.logger.write("/fmu/out/vehicle_torque_setpoint", {
            "timestamp": int(msg.timestamp),
            "xyz": json_list(msg.xyz, 3),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_torque_setpoint", t)
            self.buf_torque.push([t, self.last_torque_sp[0], self.last_torque_sp[1], self.last_torque_sp[2]])

    def _cb_motors(self, msg):
        t = self._t()
        controls = finite4(msg.control)
        clipped = np.clip(controls, 0.0, 1.0)
        force = clipped * SITL_MAX_ROTOR_THRUST_N if self.viewer_mode == "sim" else np.square(clipped) * self.max_rotor_thrust
        self.logger.write("/fmu/out/actuator_motors", {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "control": json_list(msg.control),
            "force_n_est": json_list(force, 4),
        })
        with self.lock:
            self._mark_rx_unlocked("actuator_motors", t)
            self.last_motor_controls = controls
            self.last_motor_forces = force
            self.buf_motor.push([t, force[0], force[1], force[2], force[3]])

    def _cb_manual(self, msg):
        t = self._t()
        manual = np.array([msg.roll, msg.pitch, msg.yaw, msg.throttle], dtype=np.float64)
        self.logger.write("/fmu/out/manual_control_setpoint", {
            "timestamp": int(msg.timestamp),
            "valid": bool(msg.valid),
            "data_source": int(msg.data_source),
            "sticks_moving": bool(msg.sticks_moving),
            "roll_pitch_yaw_throttle": json_list(manual),
        })
        with self.lock:
            self._mark_rx_unlocked("manual_control_setpoint", t)
            self.last_manual = manual
            self.last_manual_valid = bool(msg.valid)
            self.last_manual_source = int(msg.data_source)
            self.last_sticks_moving = bool(msg.sticks_moving)

    def _cb_servos(self, msg):
        t = self._t()
        controls = finite_n(msg.control, 6)
        beta = finite_n(msg.control[0:2], 2) * self.beta_limit_rad * RAD2DEG
        alpha = finite_n(msg.control[2:6], 4) * self.alpha_limit_rad * RAD2DEG
        self.logger.write("/fmu/out/actuator_servos", {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "control": json_list(msg.control),
            "beta_deg": json_list(beta, 2),
            "alpha_deg": json_list(alpha, 4),
        })
        with self.lock:
            self._mark_rx_unlocked("actuator_servos", t)
            self.last_servo_controls = controls
            self.buf_beta.push([t, beta[0], beta[1]])
            self.buf_alpha.push([t, alpha[0], alpha[1], alpha[2], alpha[3]])

    def _cb_status(self, msg):
        t = self._t()
        hb_enabled = getattr(
            msg,
            "hummingbird_control_enabled",
            getattr(msg, "fully_actuated_control_enabled", False),
        )
        airframe = bool(getattr(msg, "hummingbird_airframe", hb_enabled))
        self.logger.write("/fmu/out/hummingbird_status", {
            "timestamp": int(msg.timestamp),
            "hb_cmd_source": int(msg.hb_cmd_source),
            "hb_ctrl_mode": int(msg.hb_ctrl_mode),
            "hummingbird_airframe": bool(airframe),
            "dds_command_enabled": bool(msg.dds_command_enabled),
            "hummingbird_control_enabled": bool(hb_enabled),
        })
        with self.lock:
            self._mark_rx_unlocked("hummingbird_status", t)
            self.last_hb_cmd_source = int(msg.hb_cmd_source)
            self.buf_cmd_state.push([t, self.last_hb_cmd_source])
            self.last_hb_ctrl_mode = int(msg.hb_ctrl_mode)
            self.last_dds_enabled = bool(msg.dds_command_enabled)
            self.last_hummingbird_airframe = bool(airframe)
            self.last_hb_enabled = bool(hb_enabled)

    def _cb_vehicle_status(self, msg):
        t = self._t()
        self.logger.write("/fmu/out/vehicle_status", {
            "timestamp": int(msg.timestamp),
            "nav_state": int(msg.nav_state),
            "nav_state_user_intention": int(msg.nav_state_user_intention),
            "arming_state": int(msg.arming_state),
            "latest_disarming_reason": int(msg.latest_disarming_reason),
            "failsafe": bool(msg.failsafe),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_status", t)
            self.last_nav_state = int(msg.nav_state)
            self.buf_flight_state.push([t, self.last_nav_state])
            self.last_arming_state = int(msg.arming_state)
            self.last_disarming_reason = int(msg.latest_disarming_reason)
            self.last_failsafe = bool(msg.failsafe)

    def _record_opti_health_unlocked(self, t, force=False):
        cutoff = t - self.opti_rate_window_sec
        while self.opti_arrival_times and self.opti_arrival_times[0] < cutoff:
            self.opti_arrival_times.popleft()

        if not force and t - self.last_opti_health_sample_t < OPTI_HEALTH_UPDATE_SEC * 0.8:
            return

        rate_hz = len(self.opti_arrival_times) / self.opti_rate_window_sec
        lost = 1.0 if rate_hz < self.opti_lost_hz_threshold else 0.0
        self.buf_opti_hz.push([t, rate_hz])
        self.buf_opti_lost.push([t, lost])
        self.last_opti_health_sample_t = t

    def _record_opti_timing_unlocked(self, t, raw_delay_ms):
        self.opti_arrival_times.append(t)
        if math.isfinite(raw_delay_ms):
            self.opti_delay_window.append((t, raw_delay_ms))
            cutoff = t - self.opti_delay_avg_sec
            while self.opti_delay_window and self.opti_delay_window[0][0] < cutoff:
                self.opti_delay_window.popleft()
            mean_delay_ms = sum(value for _, value in self.opti_delay_window) / len(self.opti_delay_window)
            self.buf_opti_transport_delay.push([t, raw_delay_ms, mean_delay_ms])
        self._record_opti_health_unlocked(t)

    def _opti_health_tick(self):
        t = self._t()
        with self.lock:
            self._record_opti_health_unlocked(t)

    def _cb_opti(self, msg):
        if self.target_body_name and msg.header.frame_id != self.target_body_name:
            return

        receive_stamp = self.get_clock().now().nanoseconds * 1e-9
        t = receive_stamp - self.t0
        header_stamp = stamp_to_sec(msg.header.stamp)
        raw_delay_ms = (receive_stamp - header_stamp) * 1000.0 if header_stamp > 0.0 else math.nan
        opti_pos = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], dtype=np.float64)
        opti_att = np.array([msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z], dtype=np.float64)
        pos_px4, att_px4 = mocap_pose_to_px4(opti_pos, opti_att, self.opti_origin)
        rpy_px4 = quat_to_rpy_deg(att_px4)

        self.logger.write(self.opti_topic, {
            "header_stamp": header_stamp,
            "transport_delay_ms": json_float(raw_delay_ms),
            "frame_id": msg.header.frame_id,
            "opti_position_z_up": json_list(opti_pos),
            "opti_q_wxyz": json_list(opti_att, 4),
            "px4_position_ned": json_list(pos_px4),
            "px4_q_wxyz": json_list(att_px4, 4),
            "px4_rpy_deg": json_list(rpy_px4),
        })

        with self.lock:
            self._mark_rx_unlocked("opti_raw", t)
            self.last_opti_pos = pos_px4.copy()
            self.last_opti_att = att_px4.copy()
            self.buf_opti_pos.push([t, pos_px4[0], pos_px4[1], pos_px4[2]])
            self.buf_opti_rpy.push([t, rpy_px4[0], rpy_px4[1], rpy_px4[2]])
            self._record_opti_timing_unlocked(t, raw_delay_ms)

    def _cb_fmu_odom(self, msg):
        t = self._t()
        pos = np.array(msg.position, dtype=np.float64)
        quat = normalize_quat(msg.q)
        self.logger.write(self.fmu_odom_topic, {
            "timestamp": int(msg.timestamp),
            "timestamp_sample": int(msg.timestamp_sample),
            "pose_frame": int(msg.pose_frame),
            "position": json_list(msg.position, 3),
            "q_wxyz": json_list(msg.q, 4),
            "velocity_frame": int(msg.velocity_frame),
            "velocity": json_list(msg.velocity, 3),
            "angular_velocity": json_list(msg.angular_velocity, 3),
            "position_variance": json_list(msg.position_variance, 3),
            "orientation_variance": json_list(msg.orientation_variance, 3),
            "quality": int(msg.quality),
        })
        with self.lock:
            self._mark_rx_unlocked("vehicle_odometry", t)
            self.last_fmu_odom_rx = t
        self._record_fmu_pose(t, pos, quat, "vehicle_odometry")

    def _record_fmu_pose(self, t, pos, quat, source):
        if not np.all(np.isfinite(pos)):
            return

        rpy = quat_to_rpy_deg(quat)
        with self.lock:
            self.last_fmu_pose_source = source
            self.last_fmu_pose_rx = t
            self.last_fmu_pose_pos = pos.copy()
            self.last_fmu_pose_att = normalize_quat(quat).copy()
            self.buf_fmu_pose_pos.push([t, pos[0], pos[1], pos[2]])
            self.buf_fmu_pose_rpy.push([t, rpy[0], rpy[1], rpy[2]])

            if self.last_opti_pos is not None:
                err = pos - self.last_opti_pos
                err_norm = float(np.linalg.norm(err))
                self.buf_pos_error.push([t, err[0], err[1], err[2], err_norm])


    def _load_replay_records(self):
        path = Path(self.replay_log_path).expanduser()
        if not path.is_absolute() and path.parent == Path("."):
            path = Path(self.log_dir) / path
        records = []
        replay_times = []
        first_source_time = None
        try:
            with open(path, "r", encoding="utf-8") as fh:
                for line in fh:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        record = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    if record.get("topic") == "viewer_meta":
                        continue
                    source_time = json_float(record.get("elapsed_time"))
                    if source_time is None:
                        source_time = json_float(record.get("wall_time"))
                    if source_time is None:
                        continue
                    if first_source_time is None:
                        first_source_time = source_time
                    replay_time = max(0.0, source_time - first_source_time)
                    record["_replay_t"] = replay_time
                    records.append(record)
                    replay_times.append(replay_time)
        except OSError as exc:
            self.get_logger().warning(f"Failed to open replay log {path}: {exc}")

        self.replay_records = records
        self.replay_times = np.asarray(replay_times, dtype=np.float64)
        self.replay_duration = float(self.replay_times[-1]) if self.replay_times.size else 0.0
        self.current_replay_time = self.replay_duration
        self.get_logger().info(f"Loaded {len(records)} replay records from {path}")

    def apply_replay_range(self, start_time, end_time):
        if not self.replay_enabled or self.replay_times.size == 0:
            return

        start_time, end_time = sorted((float(start_time), float(end_time)))
        start_time = max(0.0, min(start_time, self.replay_duration))
        end_time = max(start_time, min(end_time, self.replay_duration))
        warmup_sec = max(self.opti_delay_avg_sec, self.opti_rate_window_sec)
        warmup_start = max(0.0, start_time - warmup_sec)
        warmup_lo = int(np.searchsorted(self.replay_times, warmup_start, side="left"))
        hi = int(np.searchsorted(self.replay_times, end_time, side="right"))

        with self.lock:
            self._reset_replay_view_state_unlocked()
            self.current_replay_time = end_time

        for record in self.replay_records[warmup_lo:hi]:
            self._ingest_replay_record(record)

        with self.lock:
            if self.real_mode:
                self._record_opti_health_unlocked(end_time, force=True)
            self.current_replay_time = end_time

    def _reset_replay_view_state_unlocked(self):
        self.last_pos_sp = np.zeros(3, dtype=np.float64)
        self.last_att_sp_deg = np.zeros(3, dtype=np.float64)
        self.last_thrust_sp = np.zeros(3, dtype=np.float64)
        self.last_torque_sp = np.zeros(3, dtype=np.float64)
        self.last_motor_controls = np.zeros(4, dtype=np.float64)
        self.last_motor_forces = np.zeros(4, dtype=np.float64)
        self.last_servo_controls = np.zeros(6, dtype=np.float64)
        self.last_manual = np.zeros(4, dtype=np.float64)
        self.last_manual_valid = False
        self.last_manual_source = 0
        self.last_sticks_moving = False
        self.last_hb_cmd_source = -1
        self.last_hb_ctrl_mode = -1
        self.last_dds_enabled = False
        self.last_hummingbird_airframe = False
        self.last_hb_enabled = False
        self.last_nav_state = -1
        self.last_arming_state = -1
        self.last_disarming_reason = -1
        self.last_failsafe = False
        self.last_topic_rx = {}
        self.last_opti_pos = None
        self.last_opti_att = None
        self.last_fmu_pose_rx = None
        self.last_fmu_odom_rx = None
        self.last_fmu_pose_pos = None
        self.last_fmu_pose_att = None
        self.last_fmu_pose_source = "none"
        self.opti_delay_window = deque()
        self.opti_arrival_times = deque()
        self.last_opti_health_sample_t = -math.inf
        self.buf_pos = Ring(MAX_SAMPLES, 4)
        self.buf_pos_sp = Ring(MAX_SAMPLES, 4)
        self.buf_vel = Ring(MAX_SAMPLES, 4)
        self.buf_vel_sp = Ring(MAX_SAMPLES, 4)
        self.buf_rates = Ring(MAX_SAMPLES, 4)
        self.buf_rates_sp = Ring(MAX_SAMPLES, 4)
        self.buf_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_att_sp = Ring(MAX_SAMPLES, 4)
        self.buf_force = Ring(MAX_SAMPLES, 4)
        self.buf_torque = Ring(MAX_SAMPLES, 4)
        self.buf_motor = Ring(MAX_SAMPLES, 5)
        self.buf_beta = Ring(MAX_SAMPLES, 3)
        self.buf_alpha = Ring(MAX_SAMPLES, 5)
        self.buf_cmd_state = Ring(MAX_SAMPLES, 2)
        self.buf_flight_state = Ring(MAX_SAMPLES, 2)
        self.buf_opti_pos = Ring(MAX_SAMPLES, 4)
        self.buf_fmu_pose_pos = Ring(MAX_SAMPLES, 4)
        self.buf_opti_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_fmu_pose_rpy = Ring(MAX_SAMPLES, 4)
        self.buf_pos_error = Ring(MAX_SAMPLES, 5)
        self.buf_opti_transport_delay = Ring(MAX_SAMPLES, 3)
        self.buf_opti_hz = Ring(MAX_SAMPLES, 2)
        self.buf_opti_lost = Ring(MAX_SAMPLES, 2)

    def _ingest_replay_record(self, record):
        topic = str(record.get("topic", ""))
        data = record.get("data", {})
        t = float(record.get("_replay_t", 0.0))

        if self.real_mode:
            with self.lock:
                self._record_opti_health_unlocked(t)

        if topic == "/fmu/out/vehicle_local_position":
            pos = vec_from_log(data, "position", 3)
            with self.lock:
                self._mark_rx_unlocked("vehicle_local_position", t)
                self.buf_pos.push([t, pos[0], pos[1], pos[2]])
                if "velocity" in data:
                    self.buf_vel.push([t, *data["velocity"][:3]])
            if self.real_mode:
                heading = json_float(data.get("heading"))
                quat = yaw_to_quat(heading) if heading is not None else np.array([1.0, 0.0, 0.0, 0.0])
                self._record_fmu_pose(t, pos, quat, "vehicle_local_position")
            return

        if topic == TRAJECTORY_SETPOINT_TOPIC:
            pos = vec_from_log(data, "position", 3)
            vel = vec_from_log(data, "velocity", 3)
            rpy = vec_from_log(data, "rpy_d_deg", 3) if "rpy_d_deg" in data else quat_to_rpy_deg(vec_from_log(data, "q_d", 4))
            self._record_trajectory_setpoint(t, pos, vel, rpy)
            return

        if topic == "/fmu/out/vehicle_local_position_setpoint":
            pos_sp = vec_from_log(data, "position", 3)
            with self.lock:
                self._mark_rx_unlocked("vehicle_local_position_setpoint", t)
                if not self._trajectory_setpoint_active_unlocked(t):
                    self.last_pos_sp = pos_sp
                    self.buf_pos_sp.push([t, *pos_sp])
                    if "velocity" in data:
                        self.buf_vel_sp.push([t, *vec_from_log(data, "velocity", 3)])
            return

        if topic == "/fmu/out/vehicle_angular_velocity":
            rates = np.asarray(data["xyz"], dtype=np.float64)
            with self.lock:
                self._mark_rx_unlocked("vehicle_angular_velocity", t)
                self.buf_rates.push([t, rates[0], rates[1], rates[2]])
            return

        if topic == "/fmu/out/vehicle_rates_setpoint":
            rates_sp = np.asarray(data["xyz"], dtype=np.float64)
            with self.lock:
                self._mark_rx_unlocked("vehicle_rates_setpoint", t)
                self.buf_rates_sp.push([t, rates_sp[0], rates_sp[1], rates_sp[2]])
            return

        if topic == "/fmu/out/vehicle_attitude":
            q = vec_from_log(data, "q", 4)
            rpy = vec_from_log(data, "rpy_deg", 3) if "rpy_deg" in data else quat_to_rpy_deg(q)
            with self.lock:
                self._mark_rx_unlocked("vehicle_attitude", t)
                self.buf_rpy.push([t, rpy[0], rpy[1], rpy[2]])
            return

        if topic == "/fmu/out/vehicle_attitude_setpoint":
            q = vec_from_log(data, "q_d", 4)
            rpy = vec_from_log(data, "rpy_d_deg", 3) if "rpy_d_deg" in data else quat_to_rpy_deg(q)
            with self.lock:
                self._mark_rx_unlocked("vehicle_attitude_setpoint", t)
                if not self._trajectory_setpoint_active_unlocked(t):
                    self.last_att_sp_deg = rpy
                    self.buf_att_sp.push([t, *rpy])
            return

        if topic == "/fmu/out/vehicle_thrust_setpoint":
            thrust = vec_from_log(data, "xyz", 3)
            with self.lock:
                self._mark_rx_unlocked("vehicle_thrust_setpoint", t)
                self.last_thrust_sp = thrust
                self.buf_force.push([t, thrust[0], thrust[1], thrust[2]])
            return

        if topic == "/fmu/out/vehicle_torque_setpoint":
            torque = vec_from_log(data, "xyz", 3)
            with self.lock:
                self._mark_rx_unlocked("vehicle_torque_setpoint", t)
                self.last_torque_sp = torque
                self.buf_torque.push([t, torque[0], torque[1], torque[2]])
            return

        if topic == "/fmu/out/actuator_motors":
            controls = vec_from_log(data, "control", 4)
            clipped = np.clip(controls, 0.0, 1.0)
            fallback_force = clipped * SITL_MAX_ROTOR_THRUST_N if self.viewer_mode == "sim" else np.square(clipped) * self.max_rotor_thrust
            force = vec_from_log(data, "force_n_est", 4) if "force_n_est" in data else fallback_force
            with self.lock:
                self._mark_rx_unlocked("actuator_motors", t)
                self.last_motor_controls = controls
                self.last_motor_forces = force
                self.buf_motor.push([t, force[0], force[1], force[2], force[3]])
            return

        if topic == "/fmu/out/manual_control_setpoint":
            manual = vec_from_log(data, "roll_pitch_yaw_throttle", 4)
            with self.lock:
                self._mark_rx_unlocked("manual_control_setpoint", t)
                self.last_manual = manual
                self.last_manual_valid = bool(data.get("valid", False))
                self.last_manual_source = int(data.get("data_source", 0))
                self.last_sticks_moving = bool(data.get("sticks_moving", False))
            return

        if topic == "/fmu/out/actuator_servos":
            controls = vec_from_log(data, "control", 6)
            beta = vec_from_log(data, "beta_deg", 2) if "beta_deg" in data else controls[0:2] * self.beta_limit_rad * RAD2DEG
            alpha = vec_from_log(data, "alpha_deg", 4) if "alpha_deg" in data else controls[2:6] * self.alpha_limit_rad * RAD2DEG
            with self.lock:
                self._mark_rx_unlocked("actuator_servos", t)
                self.last_servo_controls = controls
                self.buf_beta.push([t, beta[0], beta[1]])
                self.buf_alpha.push([t, alpha[0], alpha[1], alpha[2], alpha[3]])
            return

        if topic == "/fmu/out/hummingbird_status":
            with self.lock:
                self._mark_rx_unlocked("hummingbird_status", t)
                self.last_hb_cmd_source = int(data.get("hb_cmd_source", -1))
                self.buf_cmd_state.push([t, self.last_hb_cmd_source])
                self.last_hb_ctrl_mode = int(data.get("hb_ctrl_mode", -1))
                self.last_dds_enabled = bool(data.get("dds_command_enabled", False))
                self.last_hummingbird_airframe = bool(data.get("hummingbird_airframe", data.get("hummingbird_control_enabled", False)))
                self.last_hb_enabled = bool(data.get("hummingbird_control_enabled", False))
            return

        if topic == "/fmu/out/vehicle_status":
            with self.lock:
                self._mark_rx_unlocked("vehicle_status", t)
                self.last_nav_state = int(data.get("nav_state", -1))
                self.buf_flight_state.push([t, self.last_nav_state])
                self.last_arming_state = int(data.get("arming_state", -1))
                self.last_disarming_reason = int(data.get("latest_disarming_reason", -1))
                self.last_failsafe = bool(data.get("failsafe", False))
            return

        if "px4_position_ned" in data:
            pos = vec_from_log(data, "px4_position_ned", 3)
            q = vec_from_log(data, "px4_q_wxyz", 4)
            rpy = vec_from_log(data, "px4_rpy_deg", 3) if "px4_rpy_deg" in data else quat_to_rpy_deg(q)
            raw_delay_ms = json_float(data.get("transport_delay_ms"))
            if raw_delay_ms is None:
                wall_time = json_float(record.get("wall_time"))
                header_stamp = json_float(data.get("header_stamp"))
                raw_delay_ms = (wall_time - header_stamp) * 1000.0 if wall_time is not None and header_stamp is not None and header_stamp > 0.0 else math.nan
            with self.lock:
                self._mark_rx_unlocked("opti_raw", t)
                self.last_opti_pos = pos.copy()
                self.last_opti_att = normalize_quat(q).copy()
                self.buf_opti_pos.push([t, pos[0], pos[1], pos[2]])
                self.buf_opti_rpy.push([t, rpy[0], rpy[1], rpy[2]])
                self._record_opti_timing_unlocked(t, raw_delay_ms)
            return

        if topic == self.fmu_odom_topic or topic == "/fmu/out/vehicle_odometry":
            pos = vec_from_log(data, "position", 3)
            q = vec_from_log(data, "q_wxyz", 4)
            with self.lock:
                self._mark_rx_unlocked("vehicle_odometry", t)
                self.last_fmu_odom_rx = t
            self._record_fmu_pose(t, pos, q, "vehicle_odometry")

    def close_logger(self):
        self.logger.close()


def _pen(color, width=3):
    return pg.mkPen(color=color, width=width, style=QtCore.Qt.SolidLine)


def _cmd_pen(width=3):
    return pg.mkPen(color="k", width=width, style=QtCore.Qt.DashLine)


def _style_plot(plot, ylabel, xlabel=None):
    plot.showGrid(x=True, y=True, alpha=0.3)
    plot.setLabel("left", ylabel)
    if xlabel is not None:
        plot.setLabel("bottom", xlabel)
    plot.getAxis("left").enableAutoSIPrefix(False)
    plot.getAxis("bottom").enableAutoSIPrefix(False)
    for axis in ("bottom", "left"):
        plot.getAxis(axis).setPen(pg.mkPen("k"))
        plot.getAxis(axis).setTextPen(pg.mkPen("k"))
    plot.addLegend(offset=(-10, 5))
    return plot


def _mkplot(glw, row, col, title, ylabel, rowspan=1, colspan=1):
    plot = glw.addPlot(row=row, col=col, rowspan=rowspan, colspan=colspan, title=title)
    return _style_plot(plot, ylabel)


def _mk_plot_widget(title, ylabel, xlabel=None):
    return _style_plot(pg.PlotWidget(title=title), ylabel, xlabel)


def _front(curve):
    curve.setZValue(5)
    return curve


class ExplorationTab(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.last_map = None
        self.last_tree = None
        self.last_planner = None

        layout = QtWidgets.QVBoxLayout(self)
        self.status = QtWidgets.QLabel("Waiting for exploration topics")
        self.status.setTextFormat(QtCore.Qt.PlainText)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.heading = QtWidgets.QLabel()
        layout.addWidget(self.heading)
        layout.addWidget(QtWidgets.QLabel("Gray: observed free   |   Red: blocked / clearance   |   Dim outlines: Gazebo reference"))

        plot = pg.PlotWidget()
        plot.setRange(xRange=(-4.0, 11.0), yRange=(-4.0, 4.0), padding=0.0)
        plot.setMouseEnabled(x=False, y=False)
        plot.getPlotItem().setMenuEnabled(False)
        plot.getPlotItem().hideButtons()
        plot.showGrid(x=True, y=True, alpha=0.20)
        plot.setLabel("bottom", "Gazebo X", units="m")
        plot.setLabel("left", "Gazebo Y", units="m")
        plot.addLegend()
        splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        splitter.addWidget(plot)
        self.branch_list = QtWidgets.QTreeWidget()
        self.branch_list.setHeaderLabels(["FNUG node", "Status", "X, Y, Z [m]"])
        self.branch_list.setAlternatingRowColors(True)
        self.branch_list.header().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        splitter.addWidget(self.branch_list)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([900, 320])
        layout.addWidget(splitter, 1)

        self.observed = pg.ImageItem(axisOrder="row-major")
        plot.addItem(self.observed)
        self.tree = pg.GraphItem()
        plot.addItem(self.tree)
        self.labels = []
        self.plot = plot
        self._draw_world_reference(node.exploration_world)
        self.trajectory = plot.plot(pen=pg.mkPen("#f58231", width=2), name="Planned trajectory")
        self.goal = plot.plot(pen=None, symbol="o", symbolBrush="#ffd92f", name="Sub-goal")
        self.actual_arrow = plot.plot(pen=pg.mkPen("#56b4e9", width=3), symbol="t2", symbolSize=6, name="Actual heading")
        self.command_arrow = plot.plot(pen=pg.mkPen("#e78ac3", width=2), name="Command heading")

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)

    def _draw_world_reference(self, path):
        try:
            world = ET.parse(path).getroot()
        except (OSError, ET.ParseError) as exc:
            self.node.get_logger().warning(f"Exploration world reference unavailable: {exc}")
            return

        segments = []
        for model in world.findall("./world/model"):
            if model.get("name") == "ground_plane":
                continue
            model_pose = np.fromstring(model.findtext("pose", "0 0 0 0 0 0"), sep=" ")
            for link in model.findall("link"):
                link_pose = np.fromstring(link.findtext("pose", "0 0 0 0 0 0"), sep=" ")
                for box in link.findall("collision"):
                    size_text = box.findtext("geometry/box/size")
                    if size_text is None:
                        continue
                    size = np.fromstring(size_text, sep=" ")
                    pose = np.fromstring(box.findtext("pose", "0 0 0 0 0 0"), sep=" ")
                    # Draw oriented box outlines in plan view; the live raster supplies the observed occupancy.
                    outline = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0], [-1, -1, 0]]) * size / 2.0
                    for x, y, z, roll, pitch, yaw in (pose, link_pose, model_pose):
                        cr, cp, cy = np.cos([roll, pitch, yaw])
                        sr, sp, sy = np.sin([roll, pitch, yaw])
                        rotation = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                                             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                                             [-sp, cp * sr, cp * cr]])
                        outline = outline @ rotation.T + [x, y, z]
                    segments.extend(outline[:, :2])
                    segments.append((np.nan, np.nan))
        if segments:
            xy = np.asarray(segments)
            reference = self.plot.plot(xy[:, 0], xy[:, 1], pen=pg.mkPen("#6b7482"), connect="finite")
            reference.setZValue(-1)

    def refresh(self):
        if not self.isVisible():
            return
        messages = self.node.exploration.copy()
        grid = messages.get("map")
        if grid is not None and grid is not self.last_map:
            self.last_map = grid
            info = grid.info
            values = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
            rows, cols = np.nonzero(values >= 0)
            if rows.size:
                row0, row1 = rows.min(), rows.max() + 1
                col0, col1 = cols.min(), cols.max() + 1
                visible = values[row0:row1, col0:col1]
                palette = np.array([[0, 0, 0, 0], [210, 220, 228, 160], [235, 95, 82, 230]], dtype=np.uint8)
                self.observed.setImage(palette[np.where(visible < 0, 0, np.where(visible >= 100, 2, 1))], autoLevels=False)
                origin = info.origin.position
                self.observed.setRect(QtCore.QRectF(origin.x + col0 * info.resolution, origin.y + row0 * info.resolution,
                                                    (col1 - col0) * info.resolution, (row1 - row0) * info.resolution))
            else:
                self.observed.clear()

        tree = messages.get("tree")
        if tree is not None and tree is not self.last_tree:
            self.last_tree = tree
            nodes = sorted((m for m in tree.markers if m.type in (Marker.SPHERE, Marker.CUBE) and m.action == Marker.ADD and m.text),
                           key=lambda marker: marker.id)
            points = np.asarray([(m.pose.position.x, m.pose.position.y) for m in nodes]).reshape(-1, 2)
            indices = {m.id: i for i, m in enumerate(nodes)}
            metadata = [m.text.split(maxsplit=1) for m in nodes]
            edges = [(indices[int(fields[0])], i) for i, fields in enumerate(metadata) if int(fields[0]) in indices]
            colors = [QtGui.QColor.fromRgbF(m.color.r, m.color.g, m.color.b) for m in nodes]
            self.tree.setData(pos=points, adj=np.asarray(edges, dtype=int).reshape(-1, 2), pen=pg.mkPen("#788399", width=1),
                              symbol="o", size=9, symbolBrush=[pg.mkBrush(c) for c in colors], symbolPen=None, pxMode=True)
            for label in self.labels:
                self.plot.removeItem(label)
            self.labels = []
            items = {}
            self.branch_list.clear()
            for marker, point, fields, color in zip(nodes, points, metadata, colors):
                label = pg.TextItem(str(marker.id), color="w", anchor=(-0.25, 0.5))
                label.setPos(*point)
                self.plot.addItem(label, ignoreBounds=True)
                self.labels.append(label)
                parent_id, *status = fields
                p = marker.pose.position
                item = QtWidgets.QTreeWidgetItem([f"#{marker.id}", status[0] if status else "", f"{p.x:.2f}, {p.y:.2f}, {p.z:.2f}"])
                item.setForeground(1, QtGui.QBrush(color))
                parent = items.get(int(parent_id))
                if parent is None:
                    self.branch_list.addTopLevelItem(item)
                else:
                    parent.addChild(item)
                items[marker.id] = item
            self.branch_list.expandAll()

        planner = messages.get("planner")
        if planner is not None and planner is not self.last_planner:
            self.last_planner = planner
            path = next((m for m in planner.markers if m.type == Marker.LINE_STRIP and m.action == Marker.ADD), None)
            if path is not None:
                self.trajectory.setData([p.x for p in path.points], [p.y for p in path.points])
            else:
                self.trajectory.clear()
        label = next((m.text for m in planner.markers if m.type == Marker.TEXT_VIEW_FACING), "") if planner else ""
        state = messages.get("state")
        self.status.setText(label or (state.data if state else "Waiting for exploration topics"))

        goal = messages.get("goal")
        if goal is not None:
            self.goal.setData([goal.pose.position.x], [goal.pose.position.y])
        headings = []
        for key, title, item in (("pose", "Actual", self.actual_arrow), ("setpoint", "Command", self.command_arrow), ("goal", "Sub-goal", None)):
            msg = messages.get(key)
            if msg is None:
                continue
            pose = msg.pose.pose if key == "setpoint" else msg.pose
            q = pose.orientation
            yaw = quat_to_rpy_deg([q.w, q.x, q.y, q.z])[2]
            headings.append(f"{title} yaw {yaw:+.1f}°")
            if item is not None and math.isfinite(yaw):
                angle = math.radians(yaw)
                x, y = pose.position.x, pose.position.y
                item.setData([x, x + 0.45 * math.cos(angle)], [y, y + 0.45 * math.sin(angle)])
        self.heading.setText("  |  ".join(headings))


class ViewerWindow(QtWidgets.QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle(f"PX4 HummingBird DDS Viewer ({node.viewer_mode})")
        self.resize(1800, 1050)

        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)
        self.setCentralWidget(central)

        self.status_widget = QtWidgets.QWidget()
        status_layout = QtWidgets.QHBoxLayout(self.status_widget)
        status_layout.setContentsMargins(6, 2, 6, 2)
        status_layout.setSpacing(8)

        title = QtWidgets.QLabel("HummingBird Status")
        title.setStyleSheet("font-size: 15pt; font-weight: 700; color: #111;")
        status_layout.addWidget(title)

        self.badge_mode = QtWidgets.QLabel()
        self.badge_log = QtWidgets.QLabel()
        self.badge_flight = QtWidgets.QLabel()
        self.badge_dds = QtWidgets.QLabel()
        self.badge_manual = QtWidgets.QLabel()
        self.badge_cmd = QtWidgets.QLabel()
        self.badge_ctrl = QtWidgets.QLabel()
        self.badge_opti = QtWidgets.QLabel()
        self.badge_fmu = QtWidgets.QLabel()

        badges = [
            self.badge_mode,
            self.badge_log,
            self.badge_flight,
            self.badge_dds,
            self.badge_manual,
            self.badge_cmd,
            self.badge_ctrl,
        ]
        if node.real_mode:
            badges.extend([self.badge_opti, self.badge_fmu])

        for badge in badges:
            badge.setAlignment(QtCore.Qt.AlignCenter)
            badge.setMinimumWidth(104)
            badge.setMinimumHeight(32)
            status_layout.addWidget(badge)

        status_layout.addStretch(1)
        root.addWidget(self.status_widget)
        self.timeline_legend = QtWidgets.QLabel(
            "Timeline background: "
            "<span style='background:#90caf9; padding:2px 7px;'>top · CMD DDS</span> "
            "<span style='background:#a5d6a7; padding:2px 7px;'>bottom · OFFBOARD</span> "
            "<span style='background:#ef9a9a; padding:2px 7px;'>full · ACTUATOR DDS TIMEOUT GAP</span>"
        )
        self.timeline_legend.setTextFormat(QtCore.Qt.RichText)
        self.timeline_legend.setStyleSheet("padding:2px 8px; color:#333333; font-size:10pt;")
        root.addWidget(self.timeline_legend)

        tabs = QtWidgets.QTabWidget()
        root.addWidget(tabs, 1)

        self.cv = {}
        self.state_plots = []
        self.velocity_plots = []
        self.act_plots = []
        self.real_plots = []
        self.real_time_plots = []
        self.real_bottom_time_plots = []
        self._state_background_items = []
        self._state_background_signature = None
        self._actuator_timeout_items = []
        self._actuator_timeout_signature = None
        self.window_sec = WINDOW_SEC
        self.replay_range_slider = None
        self.replay_range_label = None
        self._pending_replay_range = None
        self._replay_apply_timer = QtCore.QTimer(self)
        self._replay_apply_timer.setSingleShot(True)
        self._replay_apply_timer.timeout.connect(self._apply_pending_replay_range)
        self.real_3d_enabled = False
        self.real_3d_path_canvas = None
        self.real_3d_path_ax = None
        self.real_3d_att_canvas = None
        self.real_3d_att_ax = None
        self.real_3d_path_toolbar = None
        self.real_3d_att_toolbar = None
        self.real_3d_view_initialized = False
        self.real_3d_interacting = False
        self.real_3d_last_draw_t = 0.0

        self.state_glw = pg.GraphicsLayoutWidget()
        self.velocity_glw = pg.GraphicsLayoutWidget()
        self.act_glw = pg.GraphicsLayoutWidget()
        tabs.addTab(self.state_glw, "State")
        tabs.addTab(self.velocity_glw, "Velocity")
        tabs.addTab(self.act_glw, "Actuator")
        self._build_state_tab()
        self._build_velocity_tab()
        self._build_act_tab()
        if node.viewer_mode == "sim" and not node.replay_enabled:
            tabs.addTab(ExplorationTab(node), "Exploration")

        if node.real_mode:
            self.real_tab = QtWidgets.QWidget()
            self.real_layout = QtWidgets.QGridLayout(self.real_tab)
            self.real_layout.setContentsMargins(0, 0, 0, 0)
            self.real_layout.setSpacing(6)
            for col in range(4):
                self.real_layout.setColumnStretch(col, 1)
            for row in range(4):
                self.real_layout.setRowStretch(row, 1)
            tabs.addTab(self.real_tab, "Real Opti")
            self._build_real_tab()
            self.real_3d_tab = self._build_real_3d_tab()
            tabs.addTab(self.real_3d_tab, "Real 3D v2")

        if node.replay_enabled:
            root.addWidget(self._build_replay_controls())
            self._on_replay_controls_changed()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._update)
        self.timer.start(UPDATE_MS)

    def _build_replay_controls(self):
        widget = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(widget)
        layout.setContentsMargins(6, 2, 6, 2)
        layout.setHorizontalSpacing(10)
        layout.setVerticalSpacing(2)

        self.replay_range_label = QtWidgets.QLabel()
        self.replay_range_slider = ManualRangeSlider()
        duration_ms = max(1, int(round(self.node.replay_duration * 1000.0)))
        start_ms = max(0, duration_ms - int(round(WINDOW_SEC * 1000.0)))
        self.replay_range_slider.setRange(0, duration_ms)
        self.replay_range_slider.setValue((start_ms, duration_ms), emit=False)
        self.replay_range_slider.valueChanged.connect(self._on_replay_controls_changed)

        layout.addWidget(QtWidgets.QLabel("Log range"), 0, 0)
        layout.addWidget(self.replay_range_slider, 0, 1)
        layout.addWidget(self.replay_range_label, 0, 2)
        layout.setColumnStretch(1, 1)
        return widget

    def _on_replay_controls_changed(self, values=None):
        if not self.node.replay_enabled or self.replay_range_slider is None:
            return
        low_ms, high_ms = self.replay_range_slider.value() if values is None else values
        self._pending_replay_range = (int(low_ms), int(high_ms))
        self._replay_apply_timer.start(30)

    def _apply_pending_replay_range(self):
        if self._pending_replay_range is None:
            return
        low_ms, high_ms = self._pending_replay_range
        self._pending_replay_range = None
        start_time = float(low_ms) / 1000.0
        end_time = float(high_ms) / 1000.0
        self.window_sec = max(0.001, end_time - start_time)
        self.node.apply_replay_range(start_time, end_time)
        if self.replay_range_label is not None:
            self.replay_range_label.setText(f"{start_time:.3f} - {end_time:.3f} s  ({self.window_sec:.3f} s)")
        self._update()

    @staticmethod
    def _set_bool_badge(label, name, enabled):
        bg = "#2e7d32" if enabled else "#c62828"
        state = "ON" if enabled else "OFF"
        label.setText(f"{name}: {state}")
        label.setStyleSheet(
            f"background:{bg}; color:white; border-radius:6px; "
            "padding:5px 10px; font-size:11pt; font-weight:700;"
        )

    @staticmethod
    def _set_value_badge(label, name, value, bg="#424242"):
        label.setText(f"{name}: {value}")
        label.setStyleSheet(
            f"background:{bg}; color:white; border-radius:6px; "
            "padding:5px 10px; font-size:11pt; font-weight:700;"
        )

    @staticmethod
    def _set_age_badge(label, name, age):
        if age is None:
            state = "NO DATA"
            bg = "#ef6c00"
        elif age < 0.5:
            state = "OK"
            bg = "#2e7d32"
        elif age < 2.0:
            state = "STALE"
            bg = "#ef6c00"
        else:
            state = "LOST"
            bg = "#c62828"
        ViewerWindow._set_value_badge(label, name, state, bg)

    def _update_status_bar(self):
        nd = self.node
        with nd.lock:
            dds = nd.last_dds_enabled
            manual = nd.last_manual_valid
            cmd = nd.last_hb_cmd_source
            ctrl = nd.last_hb_ctrl_mode
            nav_state = nd.last_nav_state
            failsafe = nd.last_failsafe
            source = nd.last_fmu_pose_source

        view_value = "REPLAY" if nd.replay_enabled else nd.viewer_mode.upper()
        self._set_value_badge(self.badge_mode, "VIEW", view_value, "#6a1b9a" if nd.replay_enabled else "#1565c0" if nd.real_mode else "#455a64")
        self.badge_mode.setToolTip("viewer_mode: sim=Gazebo/SITL, real=onboard Wi-Fi + OptiTrack, chk=real without logging, replay=JSONL playback")

        log_value = "REPLAY" if nd.replay_enabled else "ON" if nd.logger.enabled else "OFF"
        log_bg = "#6a1b9a" if nd.replay_enabled else "#2e7d32" if nd.logger.enabled else "#757575"
        self._set_value_badge(self.badge_log, "LOG", log_value, log_bg)
        self.badge_log.setToolTip(nd.replay_log_path if nd.replay_enabled else nd.logger.path if nd.logger.path else "logging disabled")

        flight_label = nav_state_label(nav_state)
        flight_bg = "#c62828" if nav_state == 13 or failsafe else "#1565c0" if flight_label != "UNKNOWN" else "#757575"
        self._set_value_badge(self.badge_flight, "FLIGHT", flight_label, flight_bg)
        self.badge_flight.setToolTip("vehicle_status.nav_state (active PX4 flight mode)")

        self._set_bool_badge(self.badge_dds, "DDS IN", dds)
        self.badge_dds.setToolTip("hummingbird_status.dds_command_enabled")
        self._set_bool_badge(self.badge_manual, "RC IN", manual)
        self.badge_manual.setToolTip("manual_control_setpoint.valid")

        cmd_label = cmd_source_label(cmd)
        cmd_bg = "#1565c0" if cmd_label == "DDS" else "#455a64" if cmd_label == "RC" else "#757575"
        self._set_value_badge(self.badge_cmd, "CMD", cmd_label, cmd_bg)
        self.badge_cmd.setToolTip("HB_CMD_SOURCE: RC=0, DDS=1")

        ctrl_label = ctrl_mode_label(ctrl)
        ctrl_bg = "#2e7d32" if ctrl_label == "FULLY" else "#455a64" if ctrl_label == "CONV" else "#757575"
        self._set_value_badge(self.badge_ctrl, "CTRL", ctrl_label, ctrl_bg)
        self.badge_ctrl.setToolTip("HB_CTRL_MODE: CONV=0, FULLY=1")

        if nd.real_mode:
            odom_age = nd.topic_age("vehicle_odometry")
            local_age = nd.topic_age("vehicle_local_position")
            fmu_age = odom_age if odom_age is not None and odom_age < 1.0 else local_age if local_age is not None else odom_age
            self._set_age_badge(self.badge_opti, "OPTI", nd.topic_age("opti_raw"))
            self.badge_opti.setToolTip(f"raw mocap topic: {nd.opti_topic}, frame_id={nd.target_body_name}")
            self._set_age_badge(self.badge_fmu, "FMU", fmu_age)
            self.badge_fmu.setToolTip(f"preferred={nd.fmu_odom_topic}, fallback=/fmu/out/vehicle_local_position, current={source}")

    def _build_state_tab(self):
        pos_lbl = ["x", "y", "z"]
        rpy_lbl = ["roll", "pitch", "yaw"]
        trq_lbl = ["Mx", "My", "Mz"]
        frc_lbl = ["Fx", "Fy", "Fz"]

        for i in range(3):
            p = _mkplot(self.state_glw, 0, i, f"{pos_lbl[i]} / sp", f"{pos_lbl[i]} [m]")
            self.cv[f"pos{i}"] = p.plot(pen=_pen(C3[i]), name=pos_lbl[i])
            self.cv[f"pos_sp{i}"] = _front(p.plot(pen=_cmd_pen(), name="sp"))
            self.state_plots.append(p)

        for i in range(3):
            p = _mkplot(self.state_glw, 1, i, f"{rpy_lbl[i]} / sp", f"{rpy_lbl[i]} [deg]")
            self.cv[f"rpy{i}"] = p.plot(pen=_pen(C3[i]), name=rpy_lbl[i])
            self.cv[f"att_sp{i}"] = _front(p.plot(pen=_cmd_pen(), name="sp"))
            self.state_plots.append(p)

        for i in range(3):
            p = _mkplot(self.state_glw, 2, i, trq_lbl[i], "norm")
            self.cv[f"torque{i}"] = p.plot(pen=_pen(C3[i]), name=trq_lbl[i])
            self.state_plots.append(p)

        for i in range(3):
            p = _mkplot(self.state_glw, 3, i, f"Body thrust {frc_lbl[i]}", "norm")
            self.cv[f"force{i}"] = p.plot(pen=_pen(C3[i]), name=frc_lbl[i])
            self.state_plots.append(p)

        for p in self.state_plots[1:]:
            p.setXLink(self.state_plots[0])

        for p in self.state_plots:
            p.showAxis("bottom")
            p.setLabel("bottom", "time [s]")

    def _build_velocity_tab(self):
        groups = (
            (0, ("Vx", "Vy", "Vz"), "vel", "m/s"),
            (1, ("p", "q", "r"), "rates", "rad/s"),
        )
        for row, labels, key, unit in groups:
            for i, label in enumerate(labels):
                p = _mkplot(self.velocity_glw, row, i, f"{label} / des", f"{label} [{unit}]")
                self.cv[f"{key}{i}"] = p.plot(pen=_pen(C3[i]), name="state")
                self.cv[f"{key}_sp{i}"] = _front(p.plot(pen=_cmd_pen(), name="des"))
                self.velocity_plots.append(p)

        for p in self.velocity_plots[1:]:
            p.setXLink(self.velocity_plots[0])

        for p in self.velocity_plots:
            p.showAxis("bottom")
            p.setLabel("bottom", "time [s]")

    def _add_angle_plot(self, row, col, title, cmd_key, color, y_min, y_max):
        p = _mkplot(self.act_glw, row, col, title, "angle [deg]")
        self.cv[cmd_key] = p.plot(pen=_pen(color), name="cmd")
        p.setYRange(y_min, y_max, padding=0.03)
        self.act_plots.append(p)
        return p

    def _build_act_tab(self):
        self._add_angle_plot(0, 0, "beta1 cmd", "beta0", C_R, -190.0, 190.0)
        self._add_angle_plot(0, 1, "beta2 cmd", "beta1", C_G, -190.0, 190.0)

        p_force = _mkplot(self.act_glw, 0, 2, "Rotor thrust f1-f4", "force [N]", colspan=2)
        for i, color in enumerate(C4):
            self.cv[f"motor_all{i}"] = p_force.plot(pen=_pen(color), name=f"f{i + 1}")
        self.act_plots.append(p_force)

        for i, color in enumerate(C4):
            self._add_angle_plot(
                1, i,
                f"alpha{i + 1} cmd",
                f"alpha{i}",
                color,
                -35.0,
                35.0,
            )

        for p in self.act_plots[1:]:
            p.setXLink(self.act_plots[0])

        for p in self.act_plots:
            p.showAxis("bottom")
            p.setLabel("bottom", "time [s]")

    def _build_real_tab(self):
        p_xy = _mk_plot_widget("Opti / FMU XY", "y [m]", "x [m]")
        p_xy.setAspectLocked(True, ratio=1)
        self.cv["opti_xy"] = p_xy.plot(pen=_pen(C_G), name="opti")
        self.cv["fmu_xy"] = p_xy.plot(pen=_pen(C_B), name="fmu")
        self.real_layout.addWidget(p_xy, 0, 0, 1, 4)
        self.real_plots.append(p_xy)

        pos_lbl = ["x", "y", "z"]
        for i, label in enumerate(pos_lbl):
            p = _mk_plot_widget(f"{label}: opti / fmu", f"{label} [m]")
            self.cv[f"opti_pos{i}"] = p.plot(pen=_pen(C_G), name="opti")
            self.cv[f"fmu_pos{i}"] = p.plot(pen=_pen(C_B), name="fmu")
            self.real_layout.addWidget(p, 1, i)
            self.real_plots.append(p)
            self.real_time_plots.append(p)

        p_delay = _mk_plot_widget("Opti transport delay", "delay [ms]")
        self.cv["opti_delay_raw"] = p_delay.plot(pen=_pen(C_O), name="raw")
        self.cv["opti_delay_avg"] = p_delay.plot(
            pen=_pen(C_P), name=f"{self.node.opti_delay_avg_sec:g}s avg")
        self.real_layout.addWidget(p_delay, 1, 3)
        self.real_plots.append(p_delay)
        self.real_time_plots.append(p_delay)

        rpy_lbl = ["roll", "pitch", "yaw"]
        for i, label in enumerate(rpy_lbl):
            p = _mk_plot_widget(f"{label}: opti / fmu", f"{label} [deg]")
            self.cv[f"opti_rpy{i}"] = p.plot(pen=_pen(C_G), name="opti")
            self.cv[f"fmu_rpy{i}"] = p.plot(pen=_pen(C_B), name="fmu")
            self.real_layout.addWidget(p, 2, i)
            self.real_plots.append(p)
            self.real_time_plots.append(p)

        p_error = _mk_plot_widget("Position error", "error [m]")
        self.cv["err_norm"] = p_error.plot(pen=_pen(C_R), name="live norm")
        self.real_layout.addWidget(p_error, 2, 3)
        self.real_plots.append(p_error)
        self.real_time_plots.append(p_error)

        threshold = self.node.opti_lost_hz_threshold
        p_hz = _mk_plot_widget(f"Opti receive rate (LOST < {threshold:g} Hz)", "rate [Hz]")
        self.cv["opti_hz"] = p_hz.plot(pen=_pen(C_C), name="Opti Hz")
        p_hz.addLine(y=threshold, pen=pg.mkPen(C_R, width=2, style=QtCore.Qt.DashLine))
        self.real_layout.addWidget(p_hz, 3, 0, 1, 2)
        self.real_plots.append(p_hz)
        self.real_time_plots.append(p_hz)

        p_lost = _mk_plot_widget("Opti rigid-body lost", "lost [0/1]")
        self.cv["opti_lost"] = p_lost.plot(pen=_pen(C_R), name="0=OK, 1=LOST")
        p_lost.setYRange(-0.05, 1.05, padding=0)
        p_lost.getAxis("left").setTicks([[(0.0, "0"), (1.0, "1")]])
        self.real_layout.addWidget(p_lost, 3, 2, 1, 2)
        self.real_plots.append(p_lost)
        self.real_time_plots.append(p_lost)

        for p in self.real_time_plots[1:]:
            p.setXLink(self.real_time_plots[0])

        for p in self.real_time_plots:
            p.showAxis("bottom")
            p.setLabel("bottom", "time [s]")

    def _build_real_3d_tab(self):
        tab = QtWidgets.QWidget()
        layout = QtWidgets.QHBoxLayout(tab)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(8)

        path_panel, self.real_3d_path_canvas, self.real_3d_path_ax, self.real_3d_path_toolbar = self._make_3d_panel(
            "3D position: Opti / FMU", self._home_real_3d_path)
        att_panel, self.real_3d_att_canvas, self.real_3d_att_ax, self.real_3d_att_toolbar = self._make_3d_panel(
            "Attitude frames: Opti / FMU", self._home_real_3d_att)
        layout.addWidget(path_panel, 1)
        layout.addWidget(att_panel, 1)

        for canvas in (self.real_3d_path_canvas, self.real_3d_att_canvas):
            canvas.mpl_connect("button_press_event", self._on_real_3d_mouse_press)
            canvas.mpl_connect("button_release_event", self._on_real_3d_mouse_release)

        self.real_3d_enabled = True
        self._redraw_real_3d(np.empty((0, 4)), np.empty((0, 4)))
        return tab

    @staticmethod
    def _make_3d_canvas(title):
        fig = Figure(figsize=(8.0, 7.0), dpi=100)
        fig.patch.set_facecolor("white")
        canvas = FigureCanvas(fig)
        ax = fig.add_subplot(111, projection="3d")
        ax.set_title(title, fontsize=12, fontweight="bold")
        return canvas, ax

    @staticmethod
    def _make_3d_panel(title, home_callback):
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)
        canvas, ax = ViewerWindow._make_3d_canvas(title)
        toolbar = Home3DToolbar(canvas, panel, home_callback)
        layout.addWidget(toolbar)
        layout.addWidget(canvas, 1)
        return panel, canvas, ax, toolbar

    def _on_real_3d_mouse_press(self, _event):
        self.real_3d_interacting = True

    def _on_real_3d_mouse_release(self, _event):
        self.real_3d_interacting = False
        self.real_3d_last_draw_t = 0.0

    def _home_real_3d_path(self):
        if self.real_3d_path_ax is None:
            return
        self._restore_3d_axis_view(self.real_3d_path_ax, self._default_position_3d_view())
        self.real_3d_path_canvas.draw_idle()

    def _home_real_3d_att(self):
        if self.real_3d_att_ax is None:
            return
        self._restore_3d_axis_view(self.real_3d_att_ax, self._default_attitude_3d_view())
        self.real_3d_att_canvas.draw_idle()

    @staticmethod
    def _state_segments(samples):
        if not samples.shape[0]:
            return []

        transitions = []
        for row in samples:
            t = float(row[0])
            state = int(row[1])
            if not transitions or state != transitions[-1][1]:
                transitions.append((t, state))

        segments = []
        for index, (start, state) in enumerate(transitions):
            end = transitions[index + 1][0] if index + 1 < len(transitions) else start + TIMELINE_OPEN_SEGMENT_SEC
            segments.append((start, end, state))
        return segments

    @staticmethod
    def _cmd_band_color(_state):
        return QtGui.QColor(33, 150, 243, 70)

    @staticmethod
    def _flight_band_color(_state):
        return QtGui.QColor(46, 125, 50, 65)

    def _clear_state_backgrounds(self):
        for plot, item, _, _, _ in self._state_background_items:
            plot.removeItem(item)
        self._state_background_items = []

    def _add_state_band(self, plot, start, end, band, state):
        color = self._cmd_band_color(state) if band == "cmd" else self._flight_band_color(state)
        label = cmd_source_label(state) if band == "cmd" else nav_state_label(state)
        item = QtWidgets.QGraphicsRectItem()
        item.setPen(pg.mkPen(color))
        item.setBrush(pg.mkBrush(color))
        item.setZValue(-20)
        item.setToolTip(
            f"{'CMD' if band == 'cmd' else 'FLIGHT'}: {label}\n"
            f"{start:.3f} - {end:.3f} s"
        )
        plot.addItem(item, ignoreBounds=True)
        self._state_background_items.append((plot, item, band, start, end))

    def _update_state_backgrounds(self, cmd_samples, flight_samples):
        cmd_segments = [
            segment for segment in self._state_segments(cmd_samples)
            if segment[2] == HummingbirdStatus.HB_CMD_SOURCE_DDS
        ]
        flight_segments = [
            segment for segment in self._state_segments(flight_samples)
            if segment[2] == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ]
        signature = (
            tuple((round(start, 6), state) for start, _, state in cmd_segments),
            tuple((round(start, 6), state) for start, _, state in flight_segments),
        )

        if signature != self._state_background_signature:
            self._clear_state_backgrounds()
            plots = self.state_plots + self.velocity_plots + self.act_plots + self.real_time_plots
            for plot in plots:
                for start, end, state in cmd_segments:
                    self._add_state_band(plot, start, end, "cmd", state)
                for start, end, state in flight_segments:
                    self._add_state_band(plot, start, end, "flight", state)
            self._state_background_signature = signature

        for plot, item, band, start, end in self._state_background_items:
            y_min, y_max = plot.viewRange()[1]
            span = y_max - y_min
            if not math.isfinite(span) or span <= 0.0:
                continue
            height = span * TIMELINE_BAND_FRACTION
            y = y_max - height if band == "cmd" else y_min
            item.setRect(QtCore.QRectF(start, y, max(0.0, end - start), height))


    @staticmethod
    def _actuator_timeout_segments(samples, end_time, timeout_sec):
        if not samples.shape[0]:
            return []

        segments = []
        previous = float(samples[0, 0])

        for row in samples[1:]:
            current = float(row[0])
            if not math.isfinite(current):
                continue
            if current < previous:
                previous = current
                continue

            timeout_start = previous + timeout_sec
            if current >= timeout_start:
                segments.append((previous, current))
            previous = current

        timeout_start = previous + timeout_sec
        if end_time >= timeout_start:
            segments.append((previous, end_time))

        return segments

    def _clear_actuator_timeout_backgrounds(self):
        for plot, item in self._actuator_timeout_items:
            plot.removeItem(item)
        self._actuator_timeout_items = []

    def _update_actuator_timeout_backgrounds(self, segments):
        signature = tuple((round(start, 3), round(end, 3)) for start, end in segments)

        if signature != self._actuator_timeout_signature:
            self._clear_actuator_timeout_backgrounds()
            color = QtGui.QColor(244, 67, 54, 55)

            for plot in self.act_plots:
                for start, end in segments:
                    item = QtWidgets.QGraphicsRectItem()
                    item.setPen(pg.mkPen(color))
                    item.setBrush(pg.mkBrush(color))
                    item.setZValue(-30)
                    item.setRect(QtCore.QRectF(start, 0.0, max(0.0, end - start), 1.0))
                    item.setToolTip(
                        f"ACTUATOR DDS RECEIVE TIMEOUT\n"
                        f"{start:.3f} - {end:.3f} s "
                        f"(threshold {self.node.actuator_timeout_sec:.3f} s)"
                    )
                    plot.addItem(item, ignoreBounds=True)
                    self._actuator_timeout_items.append((plot, item))

            self._actuator_timeout_signature = signature

        for plot, item in self._actuator_timeout_items:
            y_min, y_max = plot.viewRange()[1]
            span = y_max - y_min
            if not math.isfinite(span) or span <= 0.0:
                continue
            rect = item.rect()
            item.setRect(QtCore.QRectF(rect.x(), y_min, rect.width(), span))

    def _update(self):
        nd = self.node

        with nd.lock:
            data = {
                "pos": nd.buf_pos.get(),
                "pos_sp": nd.buf_pos_sp.get(),
                "vel": nd.buf_vel.get(),
                "vel_sp": nd.buf_vel_sp.get(),
                "rates": nd.buf_rates.get(),
                "rates_sp": nd.buf_rates_sp.get(),
                "rpy": nd.buf_rpy.get(),
                "att_sp": nd.buf_att_sp.get(),
                "force": nd.buf_force.get(),
                "torque": nd.buf_torque.get(),
                "motor": nd.buf_motor.get(),
                "beta": nd.buf_beta.get(),
                "alpha": nd.buf_alpha.get(),
                "cmd_state": nd.buf_cmd_state.get(),
                "flight_state": nd.buf_flight_state.get(),
            }
            if nd.real_mode:
                data.update({
                    "opti_pos": nd.buf_opti_pos.get(),
                    "fmu_pose_pos": nd.buf_fmu_pose_pos.get(),
                    "opti_rpy": nd.buf_opti_rpy.get(),
                    "fmu_pose_rpy": nd.buf_fmu_pose_rpy.get(),
                    "opti_transport_delay": nd.buf_opti_transport_delay.get(),
                    "opti_hz": nd.buf_opti_hz.get(),
                    "opti_lost": nd.buf_opti_lost.get(),
                    "pos_error": nd.buf_pos_error.get(),
                })

        tn = 0.0
        for arr in data.values():
            if arr.shape[0]:
                tn = max(tn, arr[-1, 0])

        if nd.replay_enabled:
            tn = nd.current_replay_time
            tl = max(0.0, tn - self.window_sec)
        else:
            tn = max(tn, nd._t())
            if tn <= 0.0:
                self._update_status_bar()
                return
            tl = tn - self.window_sec

        actuator_timeout_segments = self._actuator_timeout_segments(
            data["beta"], tn, nd.actuator_timeout_sec)
        actuator_timeout_segments = [
            (max(start, tl), min(end, tn))
            for start, end in actuator_timeout_segments
            if end >= tl and start <= tn
        ]

        self._update_status_bar()

        def trim(arr):
            return arr[arr[:, 0] >= tl] if arr.shape[0] else arr

        for key in data.keys() - {"cmd_state", "flight_state"}:
            data[key] = trim(data[key])

        for i in range(3):
            self._set3(data["pos"], f"pos{i}", i)
            self._set3(data["pos_sp"], f"pos_sp{i}", i)
            self._set3(data["rpy"], f"rpy{i}", i)
            self._set3(data["att_sp"], f"att_sp{i}", i)
            self._set3(data["force"], f"force{i}", i)
            self._set3(data["torque"], f"torque{i}", i)

        for key in ("vel", "vel_sp", "rates", "rates_sp"):
            for i in range(3):
                name = f"{key}{i}"
                if data[key].shape[0]:
                    self._set3(data[key], name, i)
                else:
                    self.cv[name].setData([], [])

        for i in range(4):
            self._set4(data["motor"], f"motor_all{i}", i)
            self._set4(data["alpha"], f"alpha{i}", i)

        for i in range(2):
            self._set3(data["beta"], f"beta{i}", i)

        if nd.real_mode:
            self._update_real_tab(data)

        if self.state_plots:
            self.state_plots[0].setXRange(tl, tn, padding=0)
        if self.velocity_plots:
            self.velocity_plots[0].setXRange(tl, tn, padding=0)
        if self.act_plots:
            self.act_plots[0].setXRange(tl, tn, padding=0)
        if self.real_time_plots:
            self.real_time_plots[0].setXRange(tl, tn, padding=0)

        self._update_state_backgrounds(data["cmd_state"], data["flight_state"])
        self._update_actuator_timeout_backgrounds(actuator_timeout_segments)

    def _update_real_tab(self, data):
        opti_pos = data["opti_pos"]
        fmu_pos = data["fmu_pose_pos"]
        opti_transport_delay = data["opti_transport_delay"]
        pos_error = data["pos_error"]

        if opti_pos.shape[0] and "opti_xy" in self.cv:
            self.cv["opti_xy"].setData(opti_pos[:, 1], opti_pos[:, 2])
        if fmu_pos.shape[0] and "fmu_xy" in self.cv:
            self.cv["fmu_xy"].setData(fmu_pos[:, 1], fmu_pos[:, 2])

        self._update_real_3d(opti_pos, fmu_pos)

        for i in range(3):
            self._set3(opti_pos, f"opti_pos{i}", i)
            self._set3(fmu_pos, f"fmu_pos{i}", i)
            self._set3(data["opti_rpy"], f"opti_rpy{i}", i)
            self._set3(data["fmu_pose_rpy"], f"fmu_rpy{i}", i)

        self._set_col(opti_transport_delay, "opti_delay_raw", 1)
        self._set_col(opti_transport_delay, "opti_delay_avg", 2)
        self._set_col(data["opti_hz"], "opti_hz", 1)
        self._set_col(data["opti_lost"], "opti_lost", 1)
        self._set_col(pos_error, "err_norm", 4)

    def _update_real_3d(self, opti_pos, fmu_pos):
        if not self.real_3d_enabled or self.real_3d_interacting:
            return

        now = time.monotonic()
        if now - self.real_3d_last_draw_t < 0.10:
            return
        self.real_3d_last_draw_t = now
        self._redraw_real_3d(opti_pos, fmu_pos)

    def _redraw_real_3d(self, opti_pos, fmu_pos):
        if self.real_3d_path_ax is None or self.real_3d_att_ax is None:
            return

        with self.node.lock:
            opti_att = None if self.node.last_opti_att is None else self.node.last_opti_att.copy()
            fmu_att = None if self.node.last_fmu_pose_att is None else self.node.last_fmu_pose_att.copy()

        path_ax = self.real_3d_path_ax
        att_ax = self.real_3d_att_ax
        path_view = self._capture_3d_axis_view(path_ax) if self.real_3d_view_initialized else None
        att_view = self._capture_3d_axis_view(att_ax) if self.real_3d_view_initialized else None
        self._setup_position_3d_axis(path_ax, path_view)
        self._setup_attitude_3d_axis(att_ax, att_view)

        has_path = False
        if opti_pos.shape[0]:
            points = self._to_3d_display(opti_pos)
            path_ax.plot(points[:, 0], points[:, 1], points[:, 2], color=C_G, linewidth=4.5, label="Opti")
            path_ax.scatter(points[-1, 0], points[-1, 1], points[-1, 2], color=C_G, s=90, depthshade=False)
            if opti_att is not None:
                self._draw_body_frame(path_ax, points[-1], opti_att, "O", FRAME_AXIS_LEN)
            has_path = True

        if fmu_pos.shape[0]:
            points = self._to_3d_display(fmu_pos)
            path_ax.plot(points[:, 0], points[:, 1], points[:, 2], color=C_B, linewidth=4.5, label="FMU")
            path_ax.scatter(points[-1, 0], points[-1, 1], points[-1, 2], color=C_B, s=90, marker="^", depthshade=False)
            if fmu_att is not None:
                self._draw_body_frame(path_ax, points[-1], fmu_att, "F", FRAME_AXIS_LEN)
            has_path = True

        if has_path:
            path_ax.legend(loc="upper left")

        frame_center = np.zeros(3, dtype=np.float64)
        att_ax.scatter([0.0], [0.0], [0.0], color="black", s=35, depthshade=False)
        att_ax.text(-1.15, -0.78, 0.72, "Opti: outer axes", color=C_G, fontsize=11, fontweight="bold")
        att_ax.text(-1.15, -0.78, 0.55, "FMU: inner axes", color=C_B, fontsize=11, fontweight="bold")
        if opti_att is not None:
            self._draw_body_frame(att_ax, frame_center, opti_att, "O", ATTITUDE_FRAME_AXIS_LEN, 3.4)
        if fmu_att is not None:
            self._draw_body_frame(att_ax, frame_center, fmu_att, "F", ATTITUDE_FRAME_AXIS_LEN * 0.70, 2.5)

        self.real_3d_view_initialized = True
        self.real_3d_path_canvas.draw_idle()
        self.real_3d_att_canvas.draw_idle()

    @staticmethod
    def _to_3d_display(arr):
        return (NED_TO_DISPLAY @ np.asarray(arr[:, 1:4], dtype=np.float64).T).T

    @staticmethod
    def _ned_vec_to_display(v):
        return NED_TO_DISPLAY @ np.asarray(v, dtype=np.float64)

    @staticmethod
    def _default_position_3d_view():
        return {
            "xlim": (-REAL_3D_XY_LIMIT_M, REAL_3D_XY_LIMIT_M),
            "ylim": (-REAL_3D_XY_LIMIT_M, REAL_3D_XY_LIMIT_M),
            "zlim": (REAL_3D_Z_MIN_M, REAL_3D_Z_MAX_M),
            "elev": 24.0,
            "azim": -55.0,
            "roll": 0.0,
        }

    @staticmethod
    def _default_attitude_3d_view():
        return {
            "xlim": (-1.25, 1.25),
            "ylim": (-0.9, 0.9),
            "zlim": (-0.9, 0.9),
            "elev": 22.0,
            "azim": -55.0,
            "roll": 0.0,
        }

    @staticmethod
    def _capture_3d_axis_view(ax):
        return {
            "xlim": tuple(ax.get_xlim()),
            "ylim": tuple(ax.get_ylim()),
            "zlim": tuple(ax.get_zlim()),
            "elev": float(ax.elev),
            "azim": float(ax.azim),
            "roll": float(getattr(ax, "roll", 0.0)),
        }

    @staticmethod
    def _restore_3d_axis_view(ax, view):
        ax.set_xlim(*view["xlim"])
        ax.set_ylim(*view["ylim"])
        ax.set_zlim(*view["zlim"])
        try:
            ax.view_init(elev=view["elev"], azim=view["azim"], roll=view["roll"])
        except TypeError:
            ax.view_init(elev=view["elev"], azim=view["azim"])

    @staticmethod
    def _setup_position_3d_axis(ax, view=None):
        ax.clear()
        ax.set_title("3D position: Opti / FMU", fontsize=12, fontweight="bold")
        ax.set_xlabel("x [N] [m]")
        ax.set_ylabel("y [-E] [m]")
        ax.set_zlabel("z [-D] [m]")
        ax.grid(True)
        try:
            ax.set_box_aspect((4.0, 4.0, 3.0))
        except Exception:
            pass
        ViewerWindow._restore_3d_axis_view(ax, view if view is not None else ViewerWindow._default_position_3d_view())

    @staticmethod
    def _setup_attitude_3d_axis(ax, view=None):
        ax.clear()
        ax.set_title("Attitude frames (right-handed NWU)", fontsize=12, fontweight="bold")
        ax.set_xlabel("world x [N]")
        ax.set_ylabel("world y [-E]")
        ax.set_zlabel("world z [-D]")
        ax.grid(True)
        try:
            ax.set_box_aspect((2.5, 1.8, 1.8))
        except Exception:
            pass
        ViewerWindow._restore_3d_axis_view(ax, view if view is not None else ViewerWindow._default_attitude_3d_view())

    def _draw_body_frame(self, ax, pos_display, q_wxyz, prefix, axis_len, linewidth=3.2):
        R = quat_to_rot(q_wxyz)
        colors = ["#d32f2f", "#2e7d32", "#1565c0"]
        names = ["x", "y", "z"]
        for i, color in enumerate(colors):
            v = self._ned_vec_to_display(R[:, i]) * axis_len
            ax.quiver(
                pos_display[0], pos_display[1], pos_display[2],
                v[0], v[1], v[2],
                color=color, linewidth=linewidth, arrow_length_ratio=0.25, normalize=False,
            )
            ax.text(
                pos_display[0] + v[0] * 1.15,
                pos_display[1] + v[1] * 1.15,
                pos_display[2] + v[2] * 1.15,
                f"{prefix}{names[i]}",
                color=color, fontsize=10, fontweight="bold",
            )

    def _set3(self, arr, name, idx):
        if arr.shape[0] and name in self.cv:
            self.cv[name].setData(arr[:, 0], arr[:, 1 + idx])

    def _set4(self, arr, name, idx):
        if arr.shape[0] and name in self.cv:
            self.cv[name].setData(arr[:, 0], arr[:, 1 + idx])

    def _set_col(self, arr, name, col):
        if arr.shape[0] and name in self.cv:
            self.cv[name].setData(arr[:, 0], arr[:, col])


def main():
    rclpy.init()
    node = Px4ViewerNode()

    def spin_node():
        try:
            rclpy.spin(node)
        except (rclpy.executors.ExternalShutdownException, KeyboardInterrupt):
            pass

    spin_thread = threading.Thread(target=spin_node, daemon=True)
    spin_thread.start()
    app = QtWidgets.QApplication(sys.argv)
    win = ViewerWindow(node)
    win.show()

    previous_sigint_handler = signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT, lambda _signum, _frame: app.quit())
    try:
        code = app.exec_()
    finally:
        signal.signal(signal.SIGINT, previous_sigint_handler)
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        node.close_logger()
        node.destroy_node()
    sys.exit(code)


if __name__ == "__main__":
    main()
