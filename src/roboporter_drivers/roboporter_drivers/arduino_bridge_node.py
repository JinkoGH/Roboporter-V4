"""
Arduino Hardware Serial Bridge Node for Roboporter V4.

Acts as the translation layer between high-level ROS 2 velocity commands and the
 low-level Arduino Mega 2560 R3 microcontroller over USB serial:
  1. Subscribes to `/cmd_vel` (geometry_msgs/msg/Twist) from `cmd_vel_mux`.
  2. Converts body-frame linear (vx) and angular (wz) velocities into normalized
      differential-drive left/right motor commands in the range [-1.0, 1.0].
  3. Transmits framed ASCII packets `<L_speed,R_speed>\n` at 25 Hz (115200 baud).
  4. Reads incoming `<L_ticks,R_ticks,battery_v>` telemetry frames and publishes
      `/odom` and `/battery_status`.

Matching firmware: firmware/arduino_mega_control/arduino_mega_control.ino
 (prints `<READY>` after ESC arming, then `<L,R,V>` telemetry every 40 ms).

Encoder resolution: the AMT102-V encoders are mounted at their factory DIP
preset of 2048 PPR; 4x quadrature decoding yields 8192 counts per revolution
(`counts_per_rev` default below).

Bench mode (hardware bring-up only): the firmware also accepts `<BENCH,1>`,
`<BENCH,0>`, `<BENCH,P>` and `<BENCH,P,L|R>` packets (same checksum framing)
for manual pulse-width control. This node does not send them; use a serial
terminal or a small script on the bench. Firmware replies `<BENCH_ON>`,
`<BENCH_OFF>`, `<BENCH_SET,L,R>`, `<BENCH_REJECT>`, `<BENCH_ERR>` or
`<BENCH_TIMEOUT>`.

IMPORTANT - "talk only while the Arduino is talking" handshake
--------------------------------------------------------------
Opening the USB serial port toggles DTR, which RESETS the Arduino Mega. After a
 reset the Mega 2560 runs its STK500v2 bootloader. If ANY byte arrives during the
 bootloader window, the bootloader enters programming mode and only leaves it
 after ~1 s of complete silence on the line. Streaming packets immediately after
 opening the port therefore traps the board in the bootloader: the sketch never
 starts and pins 9/10 produce no servo pulses.

This node therefore sends NOTHING until it has received a valid frame from the
 running sketch (`<READY>` or a telemetry frame). If telemetry stops for longer
 than `link_timeout_sec` (Arduino reset by a brown-out, cable glitch, etc.) it
 stops transmitting again so the bootloader can time out and the sketch restarts.

Compatibility notes (ROS 2 Lyrical / Python 3.14):
 - Logger uses `.warning()`; the deprecated `.warn()` alias no longer exists.
 - Ctrl-C may surface as `ExternalShutdownException` rather than KeyboardInterrupt.
"""

import glob
import math
import os
from typing import Optional, Tuple

import rclpy
import serial
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger

MAX_FRAME_LEN = 128  # bytes; longer "frames" are treated as line noise

# Best-effort QoS for the command input: MUST match the publisher in cmd_vel_mux
# (which publishes /cmd_vel as BEST_EFFORT). A RELIABLE subscriber is QoS-
# incompatible with a BEST_EFFORT publisher and would silently receive no
# messages at all, leaving the motors unresponsive.
CMD_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)


def clamp(val: float, low: float, high: float) -> float:
    """Constrain `val` within `[low, high]` so PWM commands never overflow."""
    return max(low, min(high, val))


def extract_frames(buf: bytearray) -> list[str]:
    """
    Pull every complete `<...>` frame out of `buf` (modified in place).

    Bytes outside frames (CR/LF, partial lines, bootloader noise) are discarded.
    An unfinished frame at the end is kept for the next call. Oversized
    garbage is dropped so the buffer can never grow without bound.
    """
    frames = []
    while True:
        start = buf.find(b'<')
        if start < 0:
            buf.clear()
            break
        end = buf.find(b'>', start + 1)
        if end < 0:
            del buf[:start]                 # keep only the partial frame
            if len(buf) > MAX_FRAME_LEN:    # no valid frame is this long -> garbage
                buf.clear()
            break
        # If another '<' appears before '>', the earlier frame was truncated.
        inner_start = buf.rfind(b'<', start, end)
        frames.append(bytes(buf[inner_start + 1:end]).decode('ascii', errors='ignore'))
        del buf[:end + 1]
    return frames


def format_command(left: float, right: float) -> bytes:
    """
    Build the `<L,R,CK>\\n` packet the firmware's readSerialStream() expects.

    `CK` is the additive checksum (sum of all body bytes, mod 256) that the
    firmware validates before acting on a packet; corrupted packets are
    discarded and answered with `<CK_ERR>`.
    """
    body = f'{left:.3f},{right:.3f}'
    ck = sum(body.encode('ascii')) & 0xFF
    return f'<{body},{ck}>\n'.encode('ascii')


def format_cal_command(action: str) -> bytes:
    """Build a `<CAL,1,CK>` / `<CAL,0,CK>` calibration packet with checksum."""
    body = f'CAL,{action}'
    ck = sum(body.encode('ascii')) & 0xFF
    return f'<{body},{ck}>\n'.encode('ascii')


def format_pid_command(enable: bool) -> bytes:
    """Build a `<PID,1,CK>` / `<PID,0,CK>` closed-loop toggle packet with checksum."""
    body = f'PID,{1 if enable else 0}'
    ck = sum(body.encode('ascii')) & 0xFF
    return f'<{body},{ck}>\n'.encode('ascii')


def format_gain_command(kp: float, ki: float, kd: float) -> bytes:
    """Build a `<GAIN,kp,ki,kd,CK>` live-gain-update packet with checksum."""
    body = f'GAIN,{kp:.3f},{ki:.3f},{kd:.3f}'
    ck = sum(body.encode('ascii')) & 0xFF
    return f'<{body},{ck}>\n'.encode('ascii')


class ArduinoBridgeNode(Node):
    """Bridges /cmd_vel to the Arduino Mega over USB serial and publishes telemetry."""

    def __init__(self):
        super().__init__('arduino_bridge_node')

        # 1. Declare & Load ROS 2 Parameters (overridable via CLI or YAML).
        #    Numeric parameters use dynamic typing so `-p tx_rate_hz:=25` (an int)
        #    does not crash the node with InvalidParameterTypeException.
        def num():
            return ParameterDescriptor(dynamic_typing=True)   # fresh object per parameter

        self.declare_parameter('serial_port', '/dev/ttyACM1')           # Arduino port (or a /dev/serial/by-id path)
        self.declare_parameter('auto_detect_port', True)                # Fall back to first Arduino if serial_port missing
        self.declare_parameter('baud_rate', 115200, num())              # Must match Serial.begin(115200) in firmware
        self.declare_parameter('tx_rate_hz', 25.0, num())               # Serial packet transmit frequency (40 ms period)
        self.declare_parameter('wheel_separation_m', 0.45, num())       # Track width W between left & right wheels (m)
        self.declare_parameter('max_linear_speed_mps', 0.50, num())     # Speed corresponding to full +/-1.0 motor command
        self.declare_parameter('cmd_timeout_sec', 0.25, num())          # Send zero if /cmd_vel stalls for this long
        self.declare_parameter('link_timeout_sec', 0.5, num())          # Stop TX if no frames from Arduino for this long
        self.declare_parameter('reconnect_period_sec', 1.0, num())      # How often to retry opening the port
        
        # Closed-loop velocity PID (task 4.2d). The firmware defaults to open-loop
        # on boot; these values are sent via <PID,...>/<GAIN,...> packets when the
        # corresponding services are called (or at startup if pid_enable is true).
        self.declare_parameter('pid_enable', False)     # Send <PID,1> once the link is up
        self.declare_parameter('pid_kp', 0.60, num())   # Proportional gain (tuning start point)
        self.declare_parameter('pid_ki', 0.00, num())   # Integral gain (tuning start point)
        self.declare_parameter('pid_kd', 0.00, num())   # Derivative gain (tuning start point)

        # 2. Internal State Variables
        self.port_param = str(self.get_parameter('serial_port').value)
        self.auto_detect = bool(self.get_parameter('auto_detect_port').value)
        self.baud = int(self.get_parameter('baud_rate').value)
        self.tx_rate = float(self.get_parameter('tx_rate_hz').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation_m').value)
        self.max_speed = float(self.get_parameter('max_linear_speed_mps').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.link_timeout = float(self.get_parameter('link_timeout_sec').value)
        self.reconnect_period = float(self.get_parameter('reconnect_period_sec').value)

        if self.tx_rate <= 0.0:
            raise ValueError('tx_rate_hz must be > 0')
        if self.max_speed <= 0.0:
            raise ValueError('max_linear_speed_mps must be > 0')
        # A link timeout shorter than ~3 telemetry periods would flap on normal jitter.
        min_link = 3.0 / self.tx_rate
        if self.link_timeout < min_link:
            self.get_logger().warning(
                f'link_timeout_sec={self.link_timeout} is too short; using {min_link:.2f} s')
            self.link_timeout = min_link

        self.ser = None
        self.port = self.port_param
        self.rx_buf = bytearray()
        self.last_cmd = Twist()
        self.last_cmd_time = None
        self.last_rx_time = None        # last time a valid frame arrived from the sketch
        self.link_up = False            # True only while the sketch is talking to us
        self.open_time = None
        self.last_connect_attempt = None
        self.last_wait_warn = None
        self.boot_count = 0             # number of <READY> banners seen (Arduino boots)
        self.left_ticks = 0
        self.right_ticks = 0
        self.calibrating = False        # True while the sketch is running its calibration spin
        self.calibrate_start = None     # when the last <CAL_START> arrived
        self.calib_counts = None        # ticks-per-rev computed from the last <CAL_DONE>
        self._pending_cal = None        # 'CAL,1'/'CAL,0' queued for the next TX cycle
        self._pending_ctrl = None       # '<PID,...>'/'<GAIN,...>' bytes queued for the next TX cycle
        self.pid_enabled = False        # True once the sketch confirmed <PID_ON>
        self.pid_stall = False          # True while the sketch reports a latched stall
        self._pid_startup_sent = False  # guard: send startup <PID>/<GAIN> packets only once

        # 3. Subscribers, Publishers & Services
        #    /cmd_vel uses best-effort QoS to stay compatible with cmd_vel_mux's
        #    best-effort publisher (see CMD_QOS above).
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, CMD_QOS)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.batt_pub = self.create_publisher(Float32, '/battery_status', 10)
        self.create_service(Trigger, '/reset_odometry', self._reset_odom_cb)
        self.create_service(SetBool, '/calibrate_encoders', self._calibrate_cb)
        self.create_service(SetBool, '/set_pid_enable', self._set_pid_enable_cb)
        self.create_service(SetBool, '/set_pid_gains', self._set_pid_gains_cb)

        # 4. Serial Connection & Periodic I/O Loop
        self._connect_serial()
        self.create_timer(1.0 / self.tx_rate, self._io_timer_cb)

        # 5. Encoder resolution & wheel geometry for odometry kinematics.
        # AMT102-V factory preset: 2048 PPR * 4x quadrature = 8192 CPR.
        self.declare_parameter('counts_per_rev', 8192.0)
        self.declare_parameter('wheel_radius_m', 0.130)
        self.cpr = float(self.get_parameter('counts_per_rev').value)
        self.wheel_r = float(self.get_parameter('wheel_radius_m').value)
        if self.cpr <= 0.0:
            raise ValueError('counts_per_rev must be > 0')
        if self.wheel_r <= 0.0:
            raise ValueError('wheel_radius_m must be > 0')
        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.last_odom_time = None
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

    # ------------------------------------------------------------------ helpers
    def _age_sec(self, now: Time, stamp: Time) -> float:
        """Seconds elapsed between ROS Time `stamp` and `now`."""
        return (now - stamp).nanoseconds * 1e-9

    # ------------------------------------------------------------------- serial
    def _resolve_port(self) -> str:
        """Return the configured port, or an auto-detected Arduino if it is missing."""
        if os.path.exists(self.port_param) or not self.auto_detect:
            return self.port_param
        candidates = sorted(glob.glob('/dev/serial/by-id/*Arduino*')) + sorted(glob.glob('/dev/ttyACM*'))
        if candidates:
            self.get_logger().warning(
                f'{self.port_param} does not exist; trying auto-detected port {candidates[0]}. '
                'Set the serial_port parameter to silence this.',
                throttle_duration_sec=10.0)
            return candidates[0]
        return self.port_param

    def _connect_serial(self) -> None:
        """
        Open the USB serial port to the Arduino Mega.

        Opening the port resets the Mega (DTR). That is expected: we stay SILENT
         until the sketch reports in, so the bootloader can exit normally.
        """
        self.last_connect_attempt = self.get_clock().now()
        self.port = self._resolve_port()
        try:
            # exclusive=True: refuse to share the port with another process
            # (e.g. a second copy of this node or the Arduino Serial Monitor).
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.05,
                                     exclusive=True)
            self.ser.reset_input_buffer()
            self.rx_buf.clear()
            self.link_up = False
            self.last_rx_time = None
            self.open_time = self.get_clock().now()
            self.last_wait_warn = self.open_time
            self.get_logger().info(
                f'Opened {self.port} @ {self.baud} baud - waiting for Arduino to boot '
                '(bootloader + 2.5 s ESC arming). No commands are sent until it reports in.')
        except (serial.SerialException, OSError, ValueError) as exc:
            self.ser = None
            self.get_logger().warning(
                f'Serial port {self.port} unavailable ({exc}); retrying every '
                f'{self.reconnect_period:.1f} s...',
                throttle_duration_sec=5.0)

    def _close_serial(self) -> None:
        """Close the port (if open) and mark the link as down."""
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.link_up = False

    # ---------------------------------------------------------------- callbacks
    def _cmd_cb(self, msg: Twist):
        """Topic callback for `/cmd_vel`: caches the latest velocity command and timestamp."""
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def _reset_odom_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Service callback for `/reset_odometry`: zeroes stored encoder tick counters."""
        self.left_ticks = 0
        self.right_ticks = 0
        response.success = True
        response.message = 'Odometry tick counters reset to 0.'
        return response

    def _calibrate_cb(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        """
        Service callback for `/calibrate_encoders` (std_srvs/SetBool).

        `data=True` asks the sketch to spin both wheels slowly for a fixed window
         and report the tick counts it accumulated (counts-per-rev calibration).
        `data=False` aborts an in-progress calibration early.

        The actual work happens on the firmware side; this callback only queues
         the `<CAL,1>` / `<CAL,0>` packet for the next TX cycle (the node must
         not write to the port before the sketch reports READY).
        """
        if self.ser is None or not self.ser.is_open or not self.link_up:
            response.success = False
            response.message = 'Arduino link is down; cannot start calibration. ' \
                               'Wait until the sketch reports READY, then retry.'
            return response

        if request.data:
            self.calibrating = True
            self.calibrate_start = self.get_clock().now()
            self.calib_counts = None
            self._pending_cal = 'CAL,1'
            response.success = True
            response.message = 'Calibration requested; the sketch will spin both wheels ' \
                               'slowly for ~3 s and report tick counts.'
        else:
            self.calibrating = False
            self._pending_cal = 'CAL,0'
            response.success = True
            response.message = 'Calibration abort requested.'
        return response

    def _queue_ctrl(self, packet: bytes) -> None:
        """Queue a PID/GAIN packet for the next TX cycle (never before <READY>)."""
        self._pending_ctrl = packet

    def _set_pid_enable_cb(self, request: SetBool.Request,
                           response: SetBool.Response) -> SetBool.Response:
        """
        Service callback for `/set_pid_enable` (std_srvs/SetBool).

        `data=True` enables the firmware's closed-loop velocity PID
         (`<PID,1>`); `data=False` reverts to pure open-loop (`<PID,0>`).
         The packet is queued for the next TX cycle and only sent once the
         sketch has reported READY (the node must not write before then).
        """
        if self.ser is None or not self.ser.is_open or not self.link_up:
            response.success = False
            response.message = 'Arduino link is down; cannot toggle PID. ' \
                               'Wait until the sketch reports READY, then retry.'
            return response
        self._queue_ctrl(format_pid_command(request.data))
        response.success = True
        response.message = ('Closed-loop PID enable requested.' if request.data
                            else 'Open-loop revert requested.')
        return response

    def _set_pid_gains_cb(self, request: SetBool.Request,
                          response: SetBool.Response) -> SetBool.Response:
        """
        Service callback for `/set_pid_gains` (std_srvs/SetBool).

        Sends the current `pid_kp`/`pid_ki`/`pid_kd` node parameters as a
         `<GAIN,kp,ki,kd>` packet so gains can be live-updated during Foxglove
         step-response tuning. Change the parameters first (e.g.
         `ros2 param set /arduino_bridge_node pid_kp 0.8`), then call this
         service. `data=False` is a no-op confirmation.
        """
        if self.ser is None or not self.ser.is_open or not self.link_up:
            response.success = False
            response.message = 'Arduino link is down; cannot update gains. ' \
                               'Wait until the sketch reports READY, then retry.'
            return response
        if not request.data:
            response.success = True
            response.message = 'No gain update requested (data=False).'
            return response
        kp = float(self.get_parameter('pid_kp').value)
        ki = float(self.get_parameter('pid_ki').value)
        kd = float(self.get_parameter('pid_kd').value)
        self._queue_ctrl(format_gain_command(kp, ki, kd))
        response.success = True
        response.message = f'Gain update queued: kp={kp}, ki={ki}, kd={kd}.'
        return response

    def _send_startup_pid(self, now: Time) -> None:
        """
        One-shot startup sequence: once the link is up, send the configured
         `<GAIN,...>` packet followed by `<PID,1>` if `pid_enable` is true.
         Sent only after the first <READY> so the bootloader window is safe.
        """
        if self._pid_startup_sent or self.boot_count == 0:
            return
        self._pid_startup_sent = True
        kp = float(self.get_parameter('pid_kp').value)
        ki = float(self.get_parameter('pid_ki').value)
        kd = float(self.get_parameter('pid_kd').value)
        self._queue_ctrl(format_gain_command(kp, ki, kd))
        if bool(self.get_parameter('pid_enable').value):
            self._queue_ctrl(format_pid_command(True))

    def _calib_watchdog(self, now: Time) -> None:
        """
        Safety net for the calibration flow: if the sketch never reports
         <CAL_START>/<CAL_DONE> (e.g. it rebooted mid-calibration), clear the
         node-side state so a later service call is not blocked.
        """
        if self.calibrating and self.calibrate_start is not None and \
                self._age_sec(now, self.calibrate_start) > 15.0:
            self.calibrating = False
            self.get_logger().warning(
                'Calibration timed out with no <CAL_DONE> from the sketch; state cleared.')

    def _compute_differential(self, now: Time) -> Tuple[float, float]:
        """
        Convert body-frame `(linear.x, angular.z)` into normalized `(left, right)` in [-1, 1].

            v_left  = (vx - wz * (W / 2)) / v_max
            v_right = (vx + wz * (W / 2)) / v_max
        """
        if self.last_cmd_time is None or self._age_sec(now, self.last_cmd_time) > self.cmd_timeout:
            return 0.0, 0.0

        vx = self.last_cmd.linear.x
        wz = self.last_cmd.angular.z
        v_left = (vx - (wz * self.wheel_sep * 0.5)) / self.max_speed
        v_right = (vx + (wz * self.wheel_sep * 0.5)) / self.max_speed
        return clamp(v_left, -1.0, 1.0), clamp(v_right, -1.0, 1.0)

    def _handle_frame(self, frame: str, now: Time) -> None:
        """Parse one frame from the Arduino. Bad frames are skipped, never fatal."""
        frame = frame.strip()
        if frame == 'READY':
            self.boot_count += 1
            if self.boot_count == 1:
                self.get_logger().info('Arduino sketch reports READY (ESCs armed).')
            else:
                self.get_logger().warning(
                    f'Arduino REBOOTED (boot #{self.boot_count}). If this happens while driving, '
                    'the Mega is browning out: check its 5 V supply and common ground with the ESCs.')
            self.last_rx_time = now
            return
        if frame == 'CAL_START':
            self.calibrating = True
            self.calibrate_start = now
            self.get_logger().info('Encoder calibration started (sketch spinning wheels slowly).')
            self.last_rx_time = now
            return
        if frame.startswith('CAL_DONE'):
            self.calibrating = False
            parts = frame.split(',')
            if len(parts) >= 3:
                try:
                    l_ticks = int(parts[1])
                    r_ticks = int(parts[2])
                    self.calib_counts = (l_ticks, r_ticks)
                    self.get_logger().info(
                        f'Encoder calibration done: left={l_ticks} ticks, right={r_ticks} ticks '
                        f'over the spin window. Use these to compute counts_per_rev.')
                except ValueError:
                    self.get_logger().warning(f'Malformed CAL_DONE frame: {frame!r}')
            else:
                self.get_logger().warning(f'Malformed CAL_DONE frame: {frame!r}')
            self.last_rx_time = now
            return
        if frame == 'CAL_ABORT':
            self.calibrating = False
            self.get_logger().info('Encoder calibration aborted by sketch.')
            self.last_rx_time = now
            return
        if frame == 'CK_ERR':
            self.get_logger().warning(
                'Arduino rejected a packet (checksum mismatch) - possible EMI '
                'or power glitch on the serial line.', throttle_duration_sec=2.0)
            self.last_rx_time = now
            return
        if frame.startswith('BENCH'):
            # Bench-mode status frames (only produced by manual bench packets,
            # never by this node). Log for visibility; no state change needed.
            self.get_logger().info(f'Bench mode frame from sketch: <{frame}>')
            self.last_rx_time = now
            return
        if frame == 'PID_ON':
            self.pid_enabled = True
            self.pid_stall = False
            self.get_logger().info('Closed-loop velocity PID ENABLED on the sketch.')
            self.last_rx_time = now
            return
        if frame == 'PID_OFF':
            self.pid_enabled = False
            self.pid_stall = False
            self.get_logger().info('Closed-loop velocity PID disabled; sketch is open-loop.')
            self.last_rx_time = now
            return
        if frame == 'PID_ERR':
            self.get_logger().warning(
                'Sketch rejected a PID/GAIN packet (malformed or out-of-range gains).')
            self.last_rx_time = now
            return
        if frame.startswith('GAIN_SET'):
            self.get_logger().info(f'PID gains updated on the sketch: <{frame}>')
            self.last_rx_time = now
            return
        if frame.startswith('STALL'):
            self.pid_stall = True
            wheel = frame[-1] if len(frame) > 5 else '?'
            self.get_logger().warning(
                f'STALL detected on wheel {wheel}: commanded motion with zero encoder ticks. '
                'Sketch has snapped to neutral and latched until the command is cleared.')
            self.last_rx_time = now
            return
        parts = frame.split(',')
        if len(parts) < 2:
            return
        try:
            left = int(parts[0])
            right = int(parts[1])
            batt = float(parts[2]) if len(parts) >= 3 else None
        except ValueError:
            self.get_logger().debug(f'Ignoring malformed telemetry frame: {frame!r}')
            return
        self.left_ticks = left
        self.right_ticks = right
        self.last_rx_time = now
        if batt is not None:
            msg = Float32()
            msg.data = batt
            self.batt_pub.publish(msg)

    def _io_timer_cb(self) -> None:
        """Periodic timer callback (25 Hz): read telemetry, then send a command only if the link is up."""
        now = self.get_clock().now()

        if self.ser is None or not self.ser.is_open:
            # Reconnect (rate-limited) instead of hammering the port every 40 ms
            if self.last_connect_attempt is None or \
                    self._age_sec(now, self.last_connect_attempt) >= self.reconnect_period:
                self._connect_serial()
        else:
            self._serial_io(now)

        self._calib_watchdog(now)
        self._send_startup_pid(now)
        self._publish_odom(now)

    def _serial_io(self, now: Time) -> None:
        """Read all pending telemetry, update link state and (if up) send one command."""
        try:
            # 1. Read everything waiting and extract complete <...> frames
            waiting = self.ser.in_waiting
            if waiting:
                self.rx_buf.extend(self.ser.read(waiting))
                for frame in extract_frames(self.rx_buf):
                    self._handle_frame(frame, now)
        except (serial.SerialException, OSError) as exc:
            # Real I/O failure (cable unplugged etc.). Malformed data never gets here.
            self.get_logger().error(f'Serial read error on {self.port}: {exc} - reconnecting')
            self._close_serial()
            return

        # 2. Is the sketch alive?
        alive = self.last_rx_time is not None and \
            self._age_sec(now, self.last_rx_time) <= self.link_timeout
        if alive and not self.link_up:
            self.get_logger().info('Arduino link UP - streaming motor commands.')
        elif not alive and self.link_up:
            self.get_logger().warning(
                'Arduino telemetry lost - pausing TX so the board can reboot cleanly '
                '(possible reset / brown-out).')
        self.link_up = alive

        if not alive:
            # Silence is measured from the last frame (or from opening the port if
            # nothing has arrived yet). A normal boot takes ~3-4 s, so only warn
            # after 6 s, then at most every 5 s.
            silent_since = self.last_rx_time if self.last_rx_time is not None else self.open_time
            silent_for = self._age_sec(now, silent_since)
            if silent_for > 6.0 and self._age_sec(now, self.last_wait_warn) > 5.0:
                self.last_wait_warn = now
                self.get_logger().warning(
                    f'No frames from Arduino on {self.port} for {silent_for:.0f} s. Check: correct port, '
                    'baud 115200, updated firmware flashed, nothing else (Serial Monitor) has the port open.')
            return

        # 3. Transmit motor command packet (ONLY while the sketch is running)
        #    A queued calibration request (<CAL,1>/<CAL,0>) takes priority over
        #    the drive command for one cycle; the sketch ignores drive packets
        #    while calibrating anyway. A queued PID/GAIN control packet takes
        #    priority over everything (one packet per TX cycle).
        if self._pending_ctrl is not None:
            packet = self._pending_ctrl
            self._pending_ctrl = None
        elif self._pending_cal is not None:
            packet = format_cal_command(self._pending_cal[-1])
            self._pending_cal = None
        else:
            left_cmd, right_cmd = self._compute_differential(now)
            packet = format_command(left_cmd, right_cmd)
        try:
            self.ser.write(packet)
        except serial.SerialTimeoutException:
            # Device momentarily not accepting data: drop this packet but keep the
            # port open (closing/reopening would reset the Arduino).
            self.get_logger().warning('Serial write timed out; dropping one packet.',
                                      throttle_duration_sec=2.0)
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'Serial write error on {self.port}: {exc} - reconnecting')
            self._close_serial()

    def _publish_odom(self, now: Time) -> None:
        """Publish Odometry header frame (`odom` -> `base_link`) for downstream TF/Foxglove consumers."""
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Convert incoming encoder ticks into linear velocity and integrated pose.
        # counts_per_rev = 8192 (AMT102-V factory 2048 PPR * 4x quadrature).
        if self.prev_left_ticks is not None and self.last_odom_time is not None:
            dt = (now - self.last_odom_time).nanoseconds * 1e-9
            if dt > 1e-4:
                d_left = (2.0 * math.pi * self.wheel_r) * ((self.left_ticks - self.prev_left_ticks) / self.cpr)
                d_right = (2.0 * math.pi * self.wheel_r) * ((self.right_ticks - self.prev_right_ticks) / self.cpr)
                d_center = 0.5 * (d_left + d_right)
                d_theta = (d_right - d_left) / self.wheel_sep

                self.x += d_center * math.cos(self.theta + 0.5 * d_theta)
                self.y += d_center * math.sin(self.theta + 0.5 * d_theta)
                self.theta += d_theta

                odom.pose.pose.position.x = self.x
                odom.pose.pose.position.y = self.y
                odom.pose.pose.orientation.z = math.sin(self.theta * 0.5)
                odom.pose.pose.orientation.w = math.cos(self.theta * 0.5)
                odom.twist.twist.linear.x = d_center / dt
                odom.twist.twist.angular.z = d_theta / dt

        self.prev_left_ticks = self.left_ticks
        self.prev_right_ticks = self.right_ticks
        self.last_odom_time = now

        self.odom_pub.publish(odom)

    def shutdown_serial(self) -> None:
        """Send a best-effort neutral command (only if the sketch is running), then close the port."""
        if self.ser is not None and self.ser.is_open and self.link_up:
            try:
                self.ser.write(format_command(0.0, 0.0))
                self.ser.flush()
            except Exception:
                pass
        self._close_serial()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArduinoBridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown_serial()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
