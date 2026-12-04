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

IMPORTANT - "talk only while the Arduino is talking" handshake
--------------------------------------------------------------
Opening the USB serial port toggles DTR, which RESETS the Arduino Mega. After a
 reset the Mega 2560 runs its STK500v2 bootloader. If ANY byte arrives during the
 bootloader window, the bootloader enters programming mode and only leaves it
 after ~1 s of complete silence on the line. The old version of this node started
 streaming packets every 40 ms immediately after opening the port, so the
 bootloader never saw 1 s of silence, the sketch never started, and pins 9/10
 stopped producing servo pulses ("the pin turns off").

This node therefore sends NOTHING until it has received a valid frame from the
 running sketch (`<READY>` or a telemetry frame). If telemetry stops for longer
 than `link_timeout_sec` (Arduino reset by a brown-out, cable glitch, etc.) it
 stops transmitting again so the bootloader can time out and the sketch restarts.
"""

import glob
import os

import rclpy
import serial
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import SetBool, Trigger


def clamp(val: float, low: float, high: float) -> float:
    """Constrain `val` within `[low, high]` so PWM commands never overflow."""
    return max(low, min(high, val))


def extract_frames(buf: bytearray) -> list:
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
            del buf[:start]          # keep the partial frame only
            if len(buf) > 128:       # no frame is this long -> garbage
                buf.clear()
            break
        # If another '<' appears before '>', the earlier frame was truncated.
        inner_start = buf.rfind(b'<', start, end)
        frames.append(bytes(buf[inner_start + 1:end]).decode('ascii', errors='ignore'))
        del buf[:end + 1]
    return frames


class ArduinoBridgeNode(Node):
    def __init__(self):
        super().__init__('arduino_bridge_node')

        # 1. Declare & Load ROS 2 Parameters (overridable via CLI or YAML)
        self.declare_parameter('serial_port', '/dev/ttyACM1')     # Set to your Arduino port (or a /dev/serial/by-id path)
        self.declare_parameter('auto_detect_port', True)          # Fall back to the first Arduino found if serial_port is missing
        self.declare_parameter('baud_rate', 115200)               # Must match Serial.begin(115200) in firmware
        self.declare_parameter('tx_rate_hz', 25.0)                # Serial packet transmit frequency (40 ms period)
        self.declare_parameter('wheel_separation_m', 0.45)        # Track width W between left & right wheels (m)
        self.declare_parameter('max_linear_speed_mps', 0.50)      # Speed corresponding to full +/-1.0 motor command
        self.declare_parameter('cmd_timeout_sec', 0.25)           # Local failsafe timeout if /cmd_vel stalls (250 ms)
        self.declare_parameter('link_timeout_sec', 0.5)           # Stop TX if no telemetry from Arduino for this long
        self.declare_parameter('reconnect_period_sec', 1.0)       # How often to retry opening the port

        # 2. Internal State Variables
        self.port_param = self.get_parameter('serial_port').value
        self.auto_detect = self.get_parameter('auto_detect_port').value
        self.baud = int(self.get_parameter('baud_rate').value)
        self.tx_rate = float(self.get_parameter('tx_rate_hz').value)
        self.wheel_sep = float(self.get_parameter('wheel_separation_m').value)
        self.max_speed = float(self.get_parameter('max_linear_speed_mps').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout_sec').value)
        self.link_timeout = float(self.get_parameter('link_timeout_sec').value)
        self.reconnect_period = float(self.get_parameter('reconnect_period_sec').value)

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
        self.left_ticks = 0
        self.right_ticks = 0

        # 3. Subscribers, Publishers & Services
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.batt_pub = self.create_publisher(Float32, '/battery_status', 10)
        self.create_service(Trigger, '/reset_odometry', self._reset_odom_cb)
        self.create_service(SetBool, '/calibrate_encoders', self._calibrate_cb)

        # 4. Serial Connection & Periodic I/O Loop
        self._connect_serial()
        self.create_timer(1.0 / self.tx_rate, self._io_timer_cb)

        # 5. Convert incoming 1024 CDR ticks into linear velocity and integrated pose
        # self.declare_parameter('counts_per_rev', 1024.0)   # 256 PPR * 4x quadrature
        # self.declare_parameter('wheel_radius_m', 130)
        # self.cpr = self.get_parameter('counts_per_rev').value
        # self.wheel_r = self.get_parameter('wheel_radius_m').value
        # self.prev_left_ticks = None
        # self.prev_right_ticks = None
        # self.last_odom_time = None
        # self.x = 0.0
        # self.y = 0.0
        # self.theta = 0.0

    # ------------------------------------------------------------------ serial
    def _resolve_port(self) -> str:
        """Return the configured port, or an auto-detected Arduino if it is missing."""
        if os.path.exists(self.port_param) or not self.auto_detect:
            return self.port_param
        candidates = sorted(glob.glob('/dev/serial/by-id/*Arduino*')) + sorted(glob.glob('/dev/ttyACM*'))
        if candidates:
            self.get_logger().warn(
                f'{self.port_param} does not exist; auto-detected Arduino at {candidates[0]}. '
                'Set the serial_port parameter to silence this.')
            return candidates[0]
        return self.port_param

    def _connect_serial(self):
        """
        Open the USB serial port to the Arduino Mega.

        Opening the port resets the Mega (DTR). That is expected: we stay SILENT
         until the sketch reports in, so the bootloader can exit normally.
        """
        self.last_connect_attempt = self.get_clock().now()
        self.port = self._resolve_port()
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.05)
            self.ser.reset_input_buffer()
            self.rx_buf.clear()
            self.link_up = False
            self.last_rx_time = None
            self.open_time = self.get_clock().now()
            self.last_wait_warn = self.open_time
            self.get_logger().info(
                f'Opened {self.port} @ {self.baud} baud - waiting for Arduino to boot '
                '(bootloader + 2.5 s ESC arming). No commands are sent until it reports in.')
        except (serial.SerialException, OSError) as exc:
            self.ser = None
            self.get_logger().warn(f'Serial port {self.port} unavailable ({exc}); will retry...',
                                   throttle_duration_sec=5.0)

    def _close_serial(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.link_up = False

    # --------------------------------------------------------------- callbacks
    def _cmd_cb(self, msg: Twist):
        """Topic callback for `/cmd_vel`: caches the latest velocity command and timestamp."""
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def _reset_odom_cb(self, _request, response):
        """Service callback for `/reset_odometry`: zeroes stored encoder tick counters."""
        self.left_ticks = 0
        self.right_ticks = 0
        response.success = True
        response.message = 'Odometry tick counters reset to 0.'
        return response

    def _calibrate_cb(self, request, response):
        """Service callback for `/calibrate_encoders`: toggles encoder calibration state."""
        response.success = True
        response.message = f'Encoder calibration flag set to {request.data}.'
        return response

    def _compute_differential(self) -> tuple:
        """
        Convert body-frame `(linear.x, angular.z)` into normalized `(left, right)` in [-1, 1].

            v_left  = (vx - wz * (W / 2)) / v_max
            v_right = (vx + wz * (W / 2)) / v_max
        """
        now = self.get_clock().now()
        if self.last_cmd_time is None or ((now - self.last_cmd_time).nanoseconds * 1e-9) > self.cmd_timeout:
            return 0.0, 0.0

        vx = self.last_cmd.linear.x
        wz = self.last_cmd.angular.z
        v_left = (vx - (wz * self.wheel_sep * 0.5)) / self.max_speed
        v_right = (vx + (wz * self.wheel_sep * 0.5)) / self.max_speed
        return clamp(v_left, -1.0, 1.0), clamp(v_right, -1.0, 1.0)

    def _handle_frame(self, frame: str, now) -> None:
        """Parse one frame from the Arduino. Bad frames are skipped, never fatal."""
        if frame == 'READY':
            self.get_logger().info('Arduino sketch reports READY (ESCs armed).')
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

    def _io_timer_cb(self):
        """Periodic timer callback (25 Hz): read telemetry, then send a command only if the link is up."""
        now = self.get_clock().now()

        # Reconnect (rate-limited) instead of hammering the port every 40 ms
        if self.ser is None or not self.ser.is_open:
            if self.last_connect_attempt is None or \
                    (now - self.last_connect_attempt).nanoseconds * 1e-9 >= self.reconnect_period:
                self._connect_serial()
            return

        try:
            # 1. Read everything waiting and extract complete <...> frames
            waiting = self.ser.in_waiting
            if waiting:
                self.rx_buf.extend(self.ser.read(waiting))
                for frame in extract_frames(self.rx_buf):
                    self._handle_frame(frame, now)

            # 2. Is the sketch alive?
            alive = self.last_rx_time is not None and \
                (now - self.last_rx_time).nanoseconds * 1e-9 <= self.link_timeout
            if alive and not self.link_up:
                self.get_logger().info('Arduino link UP - streaming motor commands.')
            elif not alive and self.link_up:
                self.get_logger().warn(
                    'Arduino telemetry lost - pausing TX so the board can reboot cleanly '
                    '(possible reset / brown-out).')
            self.link_up = alive

            if not alive:
                since_open = (now - self.open_time).nanoseconds * 1e-9
                if since_open > 6.0 and (now - self.last_wait_warn).nanoseconds * 1e-9 > 5.0:
                    self.last_wait_warn = now
                    self.get_logger().warn(
                        f'No frames from Arduino on {self.port} for {since_open:.0f} s. Check: correct port, '
                        'baud 115200, updated firmware flashed, nothing else (Serial Monitor) has the port open.')
            else:
                # 3. Transmit motor command packet (ONLY while the sketch is running)
                left_cmd, right_cmd = self._compute_differential()
                packet = f'<{left_cmd:.3f},{right_cmd:.3f}>\n'
                self.ser.write(packet.encode('ascii'))

        except (serial.SerialException, OSError) as exc:
            # Real I/O failure (cable unplugged etc.). Malformed data never gets here.
            self.get_logger().error(f'Serial I/O error on {self.port}: {exc}')
            self._close_serial()

        # 4. Publish Odometry header frame (`odom` -> `base_link`)
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # 5. Convert incoming 1024 CDR ticks into linear velocity and integrated pose
        # if self.prev_left_ticks is not None and self.last_odom_time is not None:
        #     dt = (now - self.last_odom_time).nanoseconds * 1e-9
        #     if dt > 1e-4:
        #         d_left = (2.0 * math.pi * self.wheel_r) * ((self.left_ticks - self.prev_left_ticks) / self.cpr)
        #         d_right = (2.0 * math.pi * self.wheel_r) * ((self.right_ticks - self.prev_right_ticks) / self.cpr)
        #         d_center = 0.5 * (d_left + d_right)
        #         d_theta = (d_right - d_left) / self.wheel_sep
        #
        #         self.x += d_center * math.cos(self.theta + 0.5 * d_theta)
        #         self.y += d_center * math.sin(self.theta + 0.5 * d_theta)
        #         self.theta += d_theta
        #
        #         odom.pose.pose.position.x = self.x
        #         odom.pose.pose.position.y = self.y
        #         odom.pose.pose.orientation.z = math.sin(self.theta * 0.5)
        #         odom.pose.pose.orientation.w = math.cos(self.theta * 0.5)
        #         odom.twist.twist.linear.x = d_center / dt
        #         odom.twist.twist.angular.z = d_theta / dt
        #
        # self.prev_left_ticks = self.left_ticks
        # self.prev_right_ticks = self.right_ticks
        # self.last_odom_time = now

        # 6. Publish data to Foxglove Studio & ROS CLI
        self.odom_pub.publish(odom)

    def send_stop(self):
        """Best-effort neutral command on shutdown (only if the sketch is running)."""
        if self.ser is not None and self.ser.is_open and self.link_up:
            try:
                self.ser.write(b'<0.000,0.000>\n')
                self.ser.flush()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_stop()
        node._close_serial()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
