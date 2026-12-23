#!/usr/bin/env python3
"""Bridge ROS 2 body and INS-world velocity commands and the sentry swerve controller over USB CDC."""

import json
import math
from pathlib import Path
import sys
import struct
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
try:
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
except ImportError:
    DurabilityPolicy = QoSProfile = ReliabilityPolicy = None
import serial
from serial.tools import list_ports
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sentry_vision_transport import SharedVisionTransport, RELEASE
from std_msgs import msg as std_msgs
from std_msgs.msg import Bool, Float64MultiArray, String


MAGIC = b"\xa5\x5a"
PROTOCOL_VERSION = 1
COMMAND_TYPE = 0x01
GIMBAL_COMMAND_TYPE = 0x02
FEED_COMMAND_TYPE = 0x03
FEED_FLAG_ENABLE = 0x01
FEED_FLAG_ROLLERS_ON = 0x08
FEED_FLAG_CLEAR_FAULT = 0x10
FEED_MODES = ("stop", "speed", "step")
FEED_MODE_CODES = {"stop": 0, "speed": 1, "step": 2}
TELEMETRY_TYPE = 0x81
HEAD_TELEMETRY_TYPE = 0x82
HEALTH_TELEMETRY_TYPE = 0x83
# See HEALTH_TELEMETRY_TYPE in application/sentry/sentry_steer_nav2.c.
HEALTH_BODY = struct.Struct("<2sBBHBBBBBhhhhBBBBBHB")
REFEREE_BODY = struct.Struct("<2sBBHBBHHHHHBBBHHh")
REFEREE_INS_ONLINE = 0x02
CHASSIS_STATES = ("motor_offline", "no_command", "stabilizing", "holding", "moving")
PITCH_STATES = ("off", "idle", "arming", "active", "fault")
PITCH_FAULTS = ("none", "no_feedback", "out_of_range", "feedback_lost", "can_id_conflict", "register")
WHEELS = ("LF", "RF", "LB", "RB")
COMMAND_ENABLE = 0x01
COMMAND_WORLD_FRAME = 0x02
COMMAND_POWER_BOOST = 0x04
COMMAND_SPIN_PRIORITY = 0x08
STATUS_HEAD_YAW_ONLINE = 0x04
STATUS_HEAD_YAW_FEEDBACK_SUPPORTED = 0x40
STATUS_HEAD_YAW_RIGHT_LIMIT = 0x80
COMMAND_BODY = struct.Struct("<2sBBHhhhB")
TELEMETRY_BODY = struct.Struct("<2sBBHI4H4hB")
HEAD_TELEMETRY_BODY = struct.Struct("<2sBBHIHfffhB")
CRC = struct.Struct("<H")
COMMAND_FRAME_SIZE = COMMAND_BODY.size + CRC.size
TELEMETRY_FRAME_SIZE = TELEMETRY_BODY.size + CRC.size

MOTOR_COUNT = 4
ECD_FULL_RANGE = 8192
WHEEL_RADIUS_M = 0.060
WHEEL_REDUCTION_RATIO = 19.0
STEER_ZERO_ECD = (6141, 6814, 4081, 1358)
STEER_DIRECTION_SIGN = (1, 1, 1, 1)
DRIVE_FEEDBACK_SIGN = (-1, 1, -1, 1)
# Encoder order LF, RF, LR, RR, expressed in the measured W-forward frame.
MODULE_X_M = (0.150, -0.150, 0.150, -0.150)
MODULE_Y_M = (-0.175, -0.175, 0.175, 0.175)


def crc16_ccitt(data: bytes) -> int:
    """Return CRC-16/CCITT-FALSE for the firmware wire protocol."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def decode_referee(body: bytes, stamp_s: float) -> dict:
    """Decode a CRC-checked 0x84 body into the shared referee state schema."""
    (_, _, _, _, flags, robot_id, stage_time, hp, max_hp, limit, power_dw,
     energy, hurt, count, heat, heat_limit, yaw_cdeg) = REFEREE_BODY.unpack(body)
    ins_online = bool(flags & REFEREE_INS_ONLINE) and -18000 <= yaw_cdeg <= 18000
    return {
        "stamp_s": stamp_s,
        "referee_online": bool(flags & 1),
        "ins_online": ins_online,
        "power_limit_active": bool(flags & 4),
        "team": ("blue" if flags & 8 else "red") if robot_id else "unknown",
        "robot_id": robot_id,
        "game_progress": flags >> 4,
        "stage_remain_time_s": stage_time,
        "current_hp": hp,
        "max_hp": max_hp,
        "chassis_power_limit_w": limit,
        "chassis_power_w": power_dw / 10.0,
        "buffer_energy_j": energy,
        "hurt_armor_id": hurt & 0x0F,
        "hurt_type": hurt >> 4,
        "hurt_counter": count,
        "barrel_heat": heat,
        "barrel_heat_limit": heat_limit,
        "mcu_yaw_rad": math.radians(yaw_cdeg * 0.01) if ins_online else 0.0,
    }


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def choose_port(requested: str, allow_any_acm: bool = False) -> str:
    if requested:
        return requested

    udev_alias = Path("/dev/sentry-controller")
    if udev_alias.exists():
        return str(udev_alias)

    ports = list(list_ports.comports())
    nyush_ports = [
        port.device
        for port in ports
        if port.vid == 0x0483 and port.pid == 0x00CA
    ]
    if len(nyush_ports) == 1:
        return nyush_ports[0]
    if len(nyush_ports) > 1:
        raise RuntimeError(
            f"Multiple NYUSH USB controllers found (0483:00ca): {', '.join(nyush_ports)}; "
            "set the 'port' parameter."
        )

    acm_ports = [port for port in ports if "ttyACM" in port.device]
    if allow_any_acm and len(acm_ports) == 1:
        return acm_ports[0].device
    if acm_ports:
        details = ", ".join(
            f"{p.device} ({p.vid or 0:04x}:{p.pid or 0:04x} {p.description})"
            for p in acm_ports
        )
        raise RuntimeError(
            "No NYUSH STM32 controller (VID:PID 0483:00ca or /dev/sentry-controller) found. "
            f"Refusing to open unrelated CDC device(s): {details}. "
            "Pass 'port' or 'allow_any_acm:=true' to override."
        )
    raise RuntimeError(
        "No NYUSH USB CDC controller (0483:00ca) found; connect the controller or set 'port'."
    )


class SentryNav2Bridge(Node):
    """Translate continuous ROS body twists and swerve telemetry."""

    def __init__(self) -> None:
        super().__init__("sentry_nav2_bridge")
        self.declare_parameter("port", "")
        self.declare_parameter("allow_any_acm", False)
        self.declare_parameter("vision_pty", "/tmp/nyush-rm-sentry-vision")
        self.declare_parameter("command_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/wheel/odom")
        self.declare_parameter("command_rate_hz", 50.0)
        self.declare_parameter("command_timeout_s", 0.25)
        self.declare_parameter("serial_reconnect_delay_s", 0.5)
        self.declare_parameter("telemetry_reconnect_timeout_s", 1.5)
        self.declare_parameter("max_translation_m_s", 0.80)
        self.declare_parameter("max_angular_rad_s", 2.40)

        self._requested_port = str(self.get_parameter("port").value)
        self._allow_any_acm = bool(self.get_parameter("allow_any_acm").value)
        command_topic = str(self.get_parameter("command_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        command_rate_hz = float(self.get_parameter("command_rate_hz").value)
        if command_rate_hz <= 0.0:
            raise ValueError("command_rate_hz must be positive")
        reconnect_delay = float(self.get_parameter("serial_reconnect_delay_s").value)
        reconnect_timeout = float(
            self.get_parameter("telemetry_reconnect_timeout_s").value
        )
        if reconnect_delay <= 0.0:
            raise ValueError("serial_reconnect_delay_s must be positive")
        if reconnect_timeout <= 0.25:
            raise ValueError("telemetry_reconnect_timeout_s must exceed 0.25 seconds")

        self._serial: serial.Serial | None = None
        self._serial_port: str | None = None
        self._connected_monotonic: float | None = None
        self._next_reconnect_monotonic = 0.0
        self._last_connection_warning = 0.0
        self._rx_buffer = bytearray()
        self._vision = SharedVisionTransport(str(self.get_parameter("vision_pty").value))
        self._rx_bytes_total = 0
        self._valid_frame_count = 0
        self._crc_error_count = 0
        self._discarded_byte_count = 0
        self._last_wrong_firmware_warning = 0.0
        self._last_motor_status: int | None = None
        self._command_sequence = 0
        self._latest_twist = Twist()
        self._world_frame = False
        self._control_flags = 0
        self._last_flags_monotonic: float | None = None
        self._last_twist_monotonic: float | None = None
        self._emergency_stop = False
        self._estop_latched = False
        self._estop_volatile = False
        self._latest_gimbal = Vector3()
        self._last_gimbal_monotonic: float | None = None
        self._latest_feed: dict | None = None
        self._last_feed_monotonic: float | None = None
        self._feed_active_on_wire = False
        self._feed_stop_burst = 0
        self._last_telemetry_monotonic: float | None = None
        self._last_mcu_time_ms: int | None = None
        self._last_stale_warning = 0.0
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0

        self._odom_publisher = self.create_publisher(Odometry, odom_topic, 20)
        self._referee_publisher = self.create_publisher(String, "/referee/state", 10)
        self._imu_yaw_publisher = self.create_publisher(std_msgs.Float64, "/sentry/mcu_imu_yaw", 10)
        self._head_yaw_online_publisher = self.create_publisher(
            Bool, "/sentry/head_yaw_online", 10
        )
        self._head_yaw_right_limit_publisher = self.create_publisher(
            Bool, "/sentry/head_yaw_right_limit", 10
        )
        self._head_yaw_left_limit_publisher = self.create_publisher(
            Bool, "/sentry/head_yaw_left_limit", 10
        )
        self._head_yaw_feedback_publisher = self.create_publisher(
            Float64MultiArray, "/sentry/head_yaw_feedback", 10
        )
        self.create_subscription(Twist, command_topic, self._twist_callback, 1)
        self.create_subscription(
            Twist, "/cmd_vel_world", lambda msg: self._twist_callback(msg, world_frame=True), 1
        )
        self.create_subscription(std_msgs.UInt8, "/sentry/control_flags", self._flags_callback, 10)
        # Subscribe with BOTH VOLATILE (CLI/tests/teleop) and TRANSIENT_LOCAL (latched operator Stop).
        # Track each source independently so a stale volatile False cannot clear an active latched True.
        self.create_subscription(
            Bool, "/emergency_stop",
            lambda msg: self._set_estop_source("volatile", bool(msg.data)), 10,
        )
        if QoSProfile is not None:
            estop_qos = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.create_subscription(
                Bool, "/emergency_stop",
                lambda msg: self._set_estop_source("latched", bool(msg.data)), estop_qos,
            )
        self.create_subscription(Vector3, "/sentry/gimbal_manual", self._gimbal_callback, 20)
        self.create_subscription(String, "/sentry/feed_command", self._feed_callback, 10)
        self.create_timer(1.0 / command_rate_hz, self._send_command)
        self.create_timer(0.01, self._read_telemetry)
        self.create_timer(0.5, self._check_telemetry)
        # Robot health for the operator console (JSON): MCU 0x83 frame plus link state.
        self._health_publisher = self.create_publisher(String, "/sentry/health", 10)
        self._health: dict | None = None
        self._health_monotonic: float | None = None
        self._usb_disconnects = 0
        self._usb_last_disconnect = ""
        self.create_timer(0.2, self._publish_health)
        self.get_logger().info(
            f"USB bridge ready: {command_topic} -> controller, telemetry -> {odom_topic}"
        )
        self._connect_serial()

    def _connect_serial(self) -> bool:
        now = time.monotonic()
        if self._serial is not None:
            return True
        if now < self._next_reconnect_monotonic:
            return False

        reconnect_delay = float(self.get_parameter("serial_reconnect_delay_s").value)
        try:
            port = choose_port(self._requested_port, self._allow_any_acm)
            connection = serial.Serial(
                port=port,
                baudrate=115200,
                timeout=0,
                write_timeout=0,
                exclusive=True,
            )
        except (RuntimeError, OSError, serial.SerialException) as error:
            self._next_reconnect_monotonic = now + reconnect_delay
            if now - self._last_connection_warning >= 2.0:
                self.get_logger().warning(f"Waiting for USB controller: {error}")
                self._last_connection_warning = now
            return False

        try:
            self._vision.reset(now)
        except OSError as error:
            connection.close()
            raise RuntimeError(f"Cannot create vision PTY: {error}") from error
        self._last_twist_monotonic = None
        self._last_gimbal_monotonic = None
        self._latest_feed = None
        self._last_feed_monotonic = None
        self._feed_active_on_wire = False
        self._feed_stop_burst = 4 if self._emergency_stop else max(self._feed_stop_burst, 0)
        self._serial = connection
        self._serial_port = port
        self._connected_monotonic = now
        self._next_reconnect_monotonic = 0.0
        self._rx_buffer.clear()
        self._last_telemetry_monotonic = None
        self._last_mcu_time_ms = None
        self._last_motor_status = None
        self.get_logger().info(f"USB controller connected on {port}")
        return True

    def _disconnect_serial(self, reason: str) -> None:
        self._usb_disconnects += 1
        self._usb_last_disconnect = reason
        self._vision.close()
        self._vision.tx.clear()
        self._vision.output.clear()
        self._vision.active = False
        self._last_twist_monotonic = None
        self._last_gimbal_monotonic = None
        self._latest_feed = None
        self._last_feed_monotonic = None
        if self._feed_active_on_wire or self._emergency_stop:
            self._feed_stop_burst = max(self._feed_stop_burst, 4)
        self._feed_active_on_wire = False
        connection = self._serial
        port = self._serial_port
        self._serial = None
        self._serial_port = None
        self._connected_monotonic = None
        self._last_telemetry_monotonic = None
        self._last_mcu_time_ms = None
        self._rx_buffer.clear()
        self._next_reconnect_monotonic = time.monotonic() + float(
            self.get_parameter("serial_reconnect_delay_s").value
        )
        if connection is not None:
            try:
                connection.close()
            except (OSError, serial.SerialException):
                pass
        self.get_logger().warning(
            f"USB controller disconnected from {port or 'unknown port'}: {reason}; "
            "automatic reconnect enabled"
        )

    def _flags_callback(self, message) -> None:
        self._control_flags = message.data & (COMMAND_POWER_BOOST | COMMAND_SPIN_PRIORITY)
        self._last_flags_monotonic = time.monotonic()

    def _twist_callback(self, message: Twist, *, world_frame: bool = False) -> None:
        if not self._emergency_stop:
            self._latest_twist = message
            self._world_frame = world_frame
            self._last_twist_monotonic = time.monotonic()

    def _set_estop_source(self, source: str, stopped: bool) -> None:
        if source == "latched":
            self._estop_latched = stopped
        else:
            self._estop_volatile = stopped
        combined = bool(getattr(self, "_estop_latched", False)) or bool(getattr(self, "_estop_volatile", False))
        SentryNav2Bridge._apply_emergency_stop(self, combined)

    def _emergency_stop_callback(self, message: Bool) -> None:
        stopped = bool(message.data)
        self._estop_volatile = stopped
        combined = bool(getattr(self, "_estop_latched", False)) or self._estop_volatile
        SentryNav2Bridge._apply_emergency_stop(self, combined)

    def _apply_emergency_stop(self, stopped: bool) -> None:
        if stopped == self._emergency_stop:
            return
        self._emergency_stop = stopped
        self._last_twist_monotonic = None
        self._last_gimbal_monotonic = None
        self._latest_feed = None
        self._last_feed_monotonic = None
        now = time.monotonic()
        if not hasattr(self, "_vision"):
            self._vision = SharedVisionTransport(None)
        if not self._emergency_stop:
            # Drain any pre-resume vision bytes before re-enabling normal polling.
            self._vision.poll(now, inhibit=True)
            return
        self._feed_stop_burst = max(getattr(self, "_feed_stop_burst", 0), 4)
        if self._serial is not None:
            # Invalidate any half-written frame tail (guaranteed bad CRC on MCU) and drop all
            # unsent frames before enqueueing vision RELEASE + zero stop frames (Codex P0-2!).
            self._vision.tx.abort_in_flight()
            self._vision.active = False
            self._vision.tx.put(RELEASE, now, "vision")
            self._vision.poll(now, inhibit=True)
            self._send_command(chassis_only=False)

    def _gimbal_callback(self, message: Vector3) -> None:
        if self._emergency_stop:
            return
        self._latest_gimbal = message
        self._last_gimbal_monotonic = time.monotonic()

    @staticmethod
    def _validate_feed_payload(payload: object) -> dict | None:
        if not isinstance(payload, dict):
            return None
        enabled = payload.get("enabled", False)
        rollers_on = payload.get("rollers_on", False)
        clear_fault = payload.get("clear_fault", False)
        if not (isinstance(enabled, bool) and isinstance(rollers_on, bool) and isinstance(clear_fault, bool)):
            return None
        indexer_mode = payload.get("indexer_mode", "stop")
        if not isinstance(indexer_mode, str) or indexer_mode not in FEED_MODE_CODES:
            return None
        roller_rpm = payload.get("roller_rpm", 0.0)
        indexer_rpm = payload.get("indexer_rpm", 0.0)
        if isinstance(roller_rpm, bool) or not isinstance(roller_rpm, (int, float)):
            return None
        if isinstance(indexer_rpm, bool) or not isinstance(indexer_rpm, (int, float)):
            return None
        try:
            roller_rpm_f = float(roller_rpm)
            indexer_rpm_f = float(indexer_rpm)
        except (OverflowError, ValueError):
            return None
        if (not math.isfinite(roller_rpm_f) or not math.isfinite(indexer_rpm_f)
                or abs(roller_rpm_f) > 100000.0 or abs(indexer_rpm_f) > 10000.0):
            return None
        step_request = payload.get("step_request", 0)
        if isinstance(step_request, bool) or not isinstance(step_request, int) or not (0 <= step_request <= 255):
            return None
        return {
            "enabled": enabled,
            "rollers_on": rollers_on,
            "clear_fault": clear_fault,
            "roller_rpm": roller_rpm_f,
            "indexer_mode": indexer_mode,
            "indexer_rpm": indexer_rpm_f,
            "step_request": step_request,
        }

    def _feed_callback(self, message: String) -> None:
        if self._emergency_stop:
            return
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            # Fail safe on malformed JSON: clear any active feed command and emit stop burst (Codex P1).
            self._latest_feed = None
            self._last_feed_monotonic = None
            self._feed_stop_burst = max(getattr(self, "_feed_stop_burst", 0), 4)
            return
        validated = self._validate_feed_payload(payload)
        if validated is None:
            self._latest_feed = None
            self._last_feed_monotonic = None
            self._feed_stop_burst = max(getattr(self, "_feed_stop_burst", 0), 4)
            return
        if not validated["enabled"]:
            self._latest_feed = None
            self._last_feed_monotonic = None
            self._feed_stop_burst = max(getattr(self, "_feed_stop_burst", 0), 4)
            return
        self._latest_feed = validated
        self._last_feed_monotonic = time.monotonic()

    def _pack_feed_frame(self, enabled: bool, rollers_on: bool, roller_rpm: float,
                         indexer_mode: str, indexer_rpm: float, step_request: int,
                         clear_fault: bool = False) -> bytes:
        if not enabled:
            body = COMMAND_BODY.pack(
                MAGIC, PROTOCOL_VERSION, FEED_COMMAND_TYPE,
                self._command_sequence, 0, 0, 0, 0,
            )
            return body + CRC.pack(crc16_ccitt(body))
        mode_code = FEED_MODE_CODES.get(str(indexer_mode), 0)
        irpm = float(indexer_rpm) if math.isfinite(float(indexer_rpm)) else 0.0
        rrpm = float(roller_rpm) if math.isfinite(float(roller_rpm)) else 0.0
        irpm = max(-180.0, min(180.0, irpm))
        rrpm = max(-9000.0, min(9000.0, rrpm))
        step = int(step_request) & 0xFF
        flags = (
            FEED_FLAG_ENABLE
            | ((mode_code & 0x03) << 1)
            | (FEED_FLAG_ROLLERS_ON if rollers_on else 0)
            | (FEED_FLAG_CLEAR_FAULT if clear_fault else 0)
        )
        body = COMMAND_BODY.pack(
            MAGIC, PROTOCOL_VERSION, FEED_COMMAND_TYPE,
            self._command_sequence, round(irpm * 10.0), round(rrpm), step, flags,
        )
        return body + CRC.pack(crc16_ccitt(body))

    def _send_feed_stop_now(self) -> None:
        connection = self._serial
        if connection is None:
            return
        now = time.monotonic()
        try:
            frame = SentryNav2Bridge._pack_feed_frame(self, False, False, 0.0, "stop", 0.0, 0)
            self._vision.tx.put(frame, now, "feed")
            self._vision.tx.flush(connection.write, now)
        except (OSError, serial.SerialException, BufferError, TimeoutError):
            pass

    def _send_command(self, *, chassis_only: bool = False) -> None:
        if not hasattr(self, "_vision"):
            # Keep offline diagnostic callers independent of a real PTY.
            self._vision = SharedVisionTransport(None)
        if self._serial is None and not self._connect_serial():
            return

        now = time.monotonic()
        raw_timeout = float(self.get_parameter("command_timeout_s").value)
        timeout = max(0.05, min(1.0, raw_timeout)) if math.isfinite(raw_timeout) else 0.3
        enabled = (
            not self._emergency_stop
            and self._last_twist_monotonic is not None
            and now - self._last_twist_monotonic <= timeout
        )

        vx = float(self._latest_twist.linear.x) if enabled else 0.0
        vy = float(self._latest_twist.linear.y) if enabled else 0.0
        wz = float(self._latest_twist.angular.z) if enabled else 0.0
        if not all(math.isfinite(value) for value in (vx, vy, wz)):
            vx = vy = wz = 0.0
            enabled = False
        max_translation = float(self.get_parameter("max_translation_m_s").value)
        max_angular = float(self.get_parameter("max_angular_rad_s").value)
        translation = math.hypot(vx, vy)
        if translation > max_translation > 0.0:
            scale = max_translation / translation
            vx *= scale
            vy *= scale
        wz = max(-max_angular, min(max_angular, wz))

        flags = 0
        if enabled:
            last_flags_t = getattr(self, "_last_flags_monotonic", None)
            flags_fresh = last_flags_t is None or (now - last_flags_t <= timeout)
            flags = COMMAND_ENABLE | (getattr(self, "_control_flags", 0) if flags_fresh else 0)
            if getattr(self, "_world_frame", False):
                flags |= COMMAND_WORLD_FRAME
        body = COMMAND_BODY.pack(
            MAGIC,
            PROTOCOL_VERSION,
            COMMAND_TYPE,
            self._command_sequence,
            round(vx * 1000.0),
            round(vy * 1000.0),
            round(wz * 1000.0),
            flags,
        )
        self._command_sequence = (self._command_sequence + 1) & 0xFFFF
        frame = body + CRC.pack(crc16_ccitt(body))
        connection = self._serial
        if connection is None:
            return
        try:
            if self._emergency_stop and self._vision.active:
                self._vision.release(now)
            self._vision.tx.put(frame, now, "nav")
            if not chassis_only:
                gimbal_fresh = (
                    not self._emergency_stop
                    and self._last_gimbal_monotonic is not None
                    and now - self._last_gimbal_monotonic <= timeout
                )
                gimbal = self._latest_gimbal
                yaw_rate = float(gimbal.x) if gimbal_fresh else 0.0
                pitch_rate = float(gimbal.y) if gimbal_fresh else 0.0
                if not math.isfinite(yaw_rate) or not math.isfinite(pitch_rate):
                    yaw_rate = pitch_rate = 0.0
                    gimbal_fresh = False
                spin = gimbal_fresh and gimbal.z >= 0.5
                gimbal_body = COMMAND_BODY.pack(
                    MAGIC, PROTOCOL_VERSION, GIMBAL_COMMAND_TYPE,
                    self._command_sequence, round(max(-0.60, min(0.60, yaw_rate)) * 1000),
                    round(max(-0.20, min(0.20, pitch_rate)) * 1000), 0,
                    (COMMAND_ENABLE if gimbal_fresh else 0) | (0x02 if spin else 0),
                )
                gimbal_frame = gimbal_body + CRC.pack(crc16_ccitt(gimbal_body))
                self._vision.tx.put(gimbal_frame, now, "manual")

                latest_feed = getattr(self, "_latest_feed", None)
                last_feed_t = getattr(self, "_last_feed_monotonic", None)
                feed_fresh = (
                    not self._emergency_stop
                    and latest_feed is not None
                    and last_feed_t is not None
                    and now - last_feed_t <= timeout
                    and latest_feed.get("enabled") is True
                )
                if feed_fresh:
                    self._feed_active_on_wire = True
                    self._feed_stop_burst = 4
                    feed_frame = SentryNav2Bridge._pack_feed_frame(
                        self,
                        True,
                        latest_feed["rollers_on"],
                        latest_feed["roller_rpm"],
                        latest_feed["indexer_mode"],
                        latest_feed["indexer_rpm"],
                        latest_feed["step_request"],
                        clear_fault=latest_feed.get("clear_fault", False),
                    )
                    self._vision.tx.put(feed_frame, now, "feed")
                elif (self._emergency_stop or getattr(self, "_feed_active_on_wire", False)
                      or getattr(self, "_feed_stop_burst", 0) > 0):
                    feed_frame = SentryNav2Bridge._pack_feed_frame(self, False, False, 0.0, "stop", 0.0, 0)
                    self._vision.tx.put(feed_frame, now, "feed")
                    self._feed_stop_burst = max(0, getattr(self, "_feed_stop_burst", 1) - 1)
                    if self._feed_stop_burst == 0:
                        self._feed_active_on_wire = False
            for _ in range(8):
                self._vision.tx.flush(connection.write, now)
        except (OSError, serial.SerialException, BufferError, TimeoutError) as error:
            self._disconnect_serial(f"command write failed: {error}")

    def _read_telemetry(self) -> None:
        if not hasattr(self, "_vision"):
            # Keep offline diagnostic callers independent of a real PTY.
            self._vision = SharedVisionTransport(None)
        connection = self._serial
        if connection is None:
            return
        now = time.monotonic()
        try:
            self._vision.poll(now, inhibit=bool(getattr(self, "_emergency_stop", False)))
            waiting = min(connection.in_waiting, 4096)
            received = connection.read(waiting) if waiting else b""
            self._rx_bytes_total += len(received)
            frames = self._vision.feed_usb(received, now)
            for _ in range(4):
                self._vision.tx.flush(connection.write, now)
        except (OSError, serial.SerialException, BufferError, TimeoutError) as error:
            self._disconnect_serial(f"shared serial transport failed: {error}")
            return
        self._crc_error_count = self._vision.parser.crc_errors
        self._discarded_byte_count = self._vision.parser.discarded
        for kind, frame in frames:
            body = frame[:-CRC.size]
            if kind == "referee":
                state = decode_referee(body, self.get_clock().now().nanoseconds * 1e-9)
                self._valid_frame_count += 1
                self._referee_publisher.publish(String(data=json.dumps(state, allow_nan=False)))
                if state["ins_online"]:
                    self._imu_yaw_publisher.publish(std_msgs.Float64(data=state["mcu_yaw_rad"]))
                continue
            if body[3] == HEALTH_TELEMETRY_TYPE:
                self._valid_frame_count += 1
                self._handle_health(body)
                continue
            if body[3] == HEAD_TELEMETRY_TYPE:
                fields = HEAD_TELEMETRY_BODY.unpack(body)
                # Do not refresh online or limit feedback from malformed data.
                if (fields[5] >= ECD_FULL_RANGE or
                        (fields[10] & 0xE0 and not fields[10] & 0x10) or
                        not all(math.isfinite(value) for value in fields[6:9])):
                    self._discarded_byte_count += TELEMETRY_FRAME_SIZE
                    continue
                self._valid_frame_count += 1
                self._handle_head_telemetry(fields)
                continue

            fields = TELEMETRY_BODY.unpack(body)
            self._valid_frame_count += 1
            mcu_time_ms = int(fields[4])
            steer_ecd = tuple(int(value) for value in fields[5:9])
            drive_rpm = tuple(int(value) for value in fields[9:13])
            motor_status = int(fields[13])
            head_feedback_supported = bool(
                motor_status & STATUS_HEAD_YAW_FEEDBACK_SUPPORTED
            )
            if head_feedback_supported:
                # Directional limits require the dedicated two-edge frame.
                # Older firmware may report online, but cannot permit motion.
                head_yaw_online = Bool()
                head_yaw_online.data = bool(motor_status & STATUS_HEAD_YAW_ONLINE)
                self._head_yaw_online_publisher.publish(head_yaw_online)
            if motor_status != self._last_motor_status:
                self._last_motor_status = motor_status
                online = lambda bit: "yes" if motor_status & bit else "no"
                head_yaw_status = (
                    online(STATUS_HEAD_YAW_ONLINE) if head_feedback_supported else "unknown"
                )
                self.get_logger().info(
                    f"controller: chassis={online(0x01)} head_yaw_online={head_yaw_status} "
                    f"head_yaw_right_limit={online(STATUS_HEAD_YAW_RIGHT_LIMIT)} "
                    f"lower_yaw_online={online(0x08)} "
                    f"lower_yaw_enabled={online(0x10)} spin_request={online(0x20)}"
                )
            self._handle_telemetry(mcu_time_ms, steer_ecd, drive_rpm)

    def _handle_health(self, body: bytes) -> None:
        # f: magic, version, type, seq, [6] online, [7] chassis, [8] feed, [9] pitch
        # state/fault, [10] pitch flags, [11..18] four int16 mrad, [19..21] TEC, [22] bus flags,
        # [23] feed runtime flags, [24..25] feed steps_done, [26] roller avg abs RPM / 40.
        (_, _, _, _, online, chassis, feed, pitch_sf, pitch_flags,
         position, target, soft_upper, soft_lower, tec1, tec2, tec3, bus_flags,
         feed_flags, feed_steps, roller_rpm_40) = HEALTH_BODY.unpack(body)
        steer, drive = online & 0x0F, online >> 4
        pick = lambda names, i: names[i] if i < len(names) else f"unknown_{i}"
        mrad = lambda value: round(value * 0.001, 3)
        self._health = {
            "steer_online": {w: bool(steer >> i & 1) for i, w in enumerate(WHEELS)},
            "drive_online": {w: bool(drive >> i & 1) for i, w in enumerate(WHEELS)},
            "chassis_state": pick(CHASSIS_STATES, chassis),
            # None = not built into this firmware.
            "feed": {name: (bool(feed >> i & 1) if feed >> (4 + i) & 1 else None)
                     for i, name in enumerate(("indexer", "roller_left", "roller_right"))},
            "feed_state": {
                "usb_supported": bool(feed_flags & 0x80),
                "active": bool(feed_flags & 0x01),
                "rollers_on": bool(feed_flags & 0x02),
                "indexer_on": bool(feed_flags & 0x04),
                "stalled": bool(feed_flags & 0x08),
                "mode": pick(FEED_MODES, (feed_flags >> 4) & 0x03),
                "inhibited": bool(feed_flags & 0x40),
                "steps_done": int(feed_steps),
                "roller_rpm": int(roller_rpm_40) * 40,
            },
            "pitch": {
                "state": pick(PITCH_STATES, pitch_sf & 0x0F),
                "fault": pick(PITCH_FAULTS, pitch_sf >> 4),
                "upper_limit": bool(pitch_flags & 1), "lower_limit": bool(pitch_flags & 2),
                "online": bool(pitch_flags & 4),
                # DaMiao frame: upward is decreasing.
                "position_rad": mrad(position), "target_rad": mrad(target),
                "soft_upper_rad": mrad(soft_upper), "soft_lower_rad": mrad(soft_lower),
            },
            "can": [{"bus": i + 1, "tec": tec, "bus_off": bool(bus_flags >> i & 1),
                     "error_passive": bool(bus_flags >> (3 + i) & 1)}
                    for i, tec in enumerate((tec1, tec2, tec3))],
        }
        self._health_monotonic = time.monotonic()

    def _publish_health(self) -> None:
        now = time.monotonic()
        fresh = self._health_monotonic is not None and now - self._health_monotonic <= 0.5
        message = {
            "usb": {"connected": self._serial is not None, "port": self._serial_port,
                    "telemetry_fresh": self._last_telemetry_monotonic is not None
                    and now - self._last_telemetry_monotonic <= 0.5,
                    "disconnects": self._usb_disconnects,
                    "last_disconnect": self._usb_last_disconnect},
            "mcu": self._health if fresh else None,
        }
        self._health_publisher.publish(String(data=json.dumps(message, separators=(",", ":"))))

    def _handle_head_telemetry(self, fields: tuple) -> None:
        flags = int(fields[10])
        left_limit = Bool()
        left_limit.data = bool(flags & 0x02)
        self._head_yaw_left_limit_publisher.publish(left_limit)
        right_limit = Bool()
        right_limit.data = bool(flags & 0x04)
        self._head_yaw_right_limit_publisher.publish(right_limit)
        online = Bool()
        online.data = bool(flags & 0x01)
        self._head_yaw_online_publisher.publish(online)
        feedback = Float64MultiArray()
        # Encoder, actual angle, target angle, speed, output, flags, MCU time.
        feedback.data = [float(value) for value in (*fields[5:11], fields[4])]
        self._head_yaw_feedback_publisher.publish(feedback)

    def _handle_telemetry(
        self,
        mcu_time_ms: int,
        steer_ecd: tuple[int, ...],
        drive_rpm: tuple[int, ...],
    ) -> None:
        now_monotonic = time.monotonic()
        telemetry_was_stale = (
            self._last_telemetry_monotonic is None
            or now_monotonic - self._last_telemetry_monotonic > 0.25
        )
        dt = 0.0
        if self._last_mcu_time_ms is not None:
            elapsed_ms = (mcu_time_ms - self._last_mcu_time_ms) & 0xFFFFFFFF
            if 0 < elapsed_ms <= 250:
                dt = elapsed_ms * 0.001
        self._last_mcu_time_ms = mcu_time_ms
        self._last_telemetry_monotonic = now_monotonic
        if telemetry_was_stale:
            self.get_logger().info(
                f"Controller telemetry active on {self._serial_port}: "
                f"valid={self._valid_frame_count}, crc_errors={self._crc_error_count}"
            )

        wheel_vx: list[float] = []
        wheel_vy: list[float] = []
        for index in range(MOTOR_COUNT):
            ecd_delta = (steer_ecd[index] - STEER_ZERO_ECD[index] + ECD_FULL_RANGE // 2)
            ecd_delta = ecd_delta % ECD_FULL_RANGE - ECD_FULL_RANGE // 2
            hardware_angle = (
                ecd_delta
                * STEER_DIRECTION_SIGN[index]
                * 2.0
                * math.pi
                / ECD_FULL_RANGE
            )
            ros_angle = -hardware_angle
            logical_rpm = drive_rpm[index] * DRIVE_FEEDBACK_SIGN[index]
            wheel_speed = (
                logical_rpm
                / WHEEL_REDUCTION_RATIO
                * 2.0
                * math.pi
                * WHEEL_RADIUS_M
                / 60.0
            )
            wheel_vx.append(wheel_speed * math.cos(ros_angle))
            wheel_vy.append(wheel_speed * math.sin(ros_angle))

        vx = sum(wheel_vx) / MOTOR_COUNT
        vy = sum(wheel_vy) / MOTOR_COUNT
        rotation_denominator = sum(
            x_pos * x_pos + y_pos * y_pos
            for x_pos, y_pos in zip(MODULE_X_M, MODULE_Y_M)
        )
        wz = sum(
            -MODULE_Y_M[index] * wheel_vx[index]
            + MODULE_X_M[index] * wheel_vy[index]
            for index in range(MOTOR_COUNT)
        ) / rotation_denominator

        if dt > 0.0:
            cos_yaw = math.cos(self._yaw)
            sin_yaw = math.sin(self._yaw)
            self._x += (vx * cos_yaw - vy * sin_yaw) * dt
            self._y += (vx * sin_yaw + vy * cos_yaw) * dt
            self._yaw = wrap_angle(self._yaw + wz * dt)

        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.child_frame_id = "base_link"
        message.pose.pose.position.x = self._x
        message.pose.pose.position.y = self._y
        message.pose.pose.orientation.z = math.sin(0.5 * self._yaw)
        message.pose.pose.orientation.w = math.cos(0.5 * self._yaw)
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = vy
        message.twist.twist.angular.z = wz
        message.pose.covariance[0] = 0.02
        message.pose.covariance[7] = 0.02
        message.pose.covariance[35] = 0.04
        message.twist.covariance[0] = 0.03
        message.twist.covariance[7] = 0.03
        message.twist.covariance[35] = 0.05
        self._odom_publisher.publish(message)

    def _check_telemetry(self) -> None:
        now = time.monotonic()
        if self._serial is None:
            self._connect_serial()
            return

        reference_time = self._last_telemetry_monotonic
        if reference_time is None:
            reference_time = self._connected_monotonic
        if reference_time is None:
            return

        telemetry_age = now - reference_time
        if telemetry_age > 0.25:
            if now - self._last_stale_warning > 2.0:
                self.get_logger().warning(
                    "No fresh controller telemetry; /wheel/odom is stale "
                    f"(age={telemetry_age:.2f}s, rx_bytes={self._rx_bytes_total}, "
                    f"valid={self._valid_frame_count}, crc_errors={self._crc_error_count}, "
                    f"discarded={self._discarded_byte_count})"
                )
                self._last_stale_warning = now

        reconnect_timeout = float(
            self.get_parameter("telemetry_reconnect_timeout_s").value
        )
        if telemetry_age >= reconnect_timeout:
            self._disconnect_serial(
                f"telemetry remained stale for {telemetry_age:.2f} seconds"
            )

    def destroy_node(self) -> bool:
        self._vision.close()
        connection = self._serial
        try:
            if connection is not None:
                zero_body = COMMAND_BODY.pack(
                    MAGIC,
                    PROTOCOL_VERSION,
                    COMMAND_TYPE,
                    self._command_sequence,
                    0,
                    0,
                    0,
                    0,
                )
                zero_frame = zero_body + CRC.pack(crc16_ccitt(zero_body))
                gimbal_zero_body = COMMAND_BODY.pack(
                    MAGIC,
                    PROTOCOL_VERSION,
                    GIMBAL_COMMAND_TYPE,
                    self._command_sequence,
                    0,
                    0,
                    0,
                    0,
                )
                gimbal_zero_frame = gimbal_zero_body + CRC.pack(crc16_ccitt(gimbal_zero_body))
                feed_zero_frame = self._pack_feed_frame(False, False, 0.0, "stop", 0.0, 0)
                now = time.monotonic()
                self._vision.tx.cancel_unsent()
                self._vision.tx.put(RELEASE, now, "vision")
                self._vision.tx.put(zero_frame, now, "nav")
                self._vision.tx.put(gimbal_zero_frame, now, "manual")
                self._vision.tx.put(feed_zero_frame, now, "feed")
                for _ in range(128):
                    if not self._vision.tx.pending or time.monotonic() - now > .05:
                        break
                    self._vision.tx.flush(connection.write, time.monotonic())
        except (OSError, serial.SerialException, BufferError, TimeoutError):
            pass
        finally:
            if connection is not None:
                try:
                    connection.close()
                except (OSError, serial.SerialException):
                    pass
        self._serial = None
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: SentryNav2Bridge | None = None
    try:
        node = SentryNav2Bridge()
        rclpy.spin(node)
    except (RuntimeError, OSError, serial.SerialException, ValueError) as error:
        if node is not None:
            node.get_logger().fatal(str(error))
        else:
            print(f"sentry_nav2_bridge: {error}")
        raise SystemExit(1) from error
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
