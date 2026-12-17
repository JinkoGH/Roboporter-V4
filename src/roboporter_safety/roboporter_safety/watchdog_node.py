"""
Safety Watchdog Node for Roboporter V4.
- Monitors incoming command heartbeats (/teleop_cmd_vel and /nav_cmd_vel) and
    battery voltage (/battery_status).
- If no command arrives within `comms_timeout_sec` (default 250 ms) or a
    low-voltage fault occurs, this node publishes a zero-velocity Twist command
    to /failsafe_cmd_vel so `cmd_vel_mux` immediately halts the robot.
- A heartbeat is considered valid from either the teleop or nav channel, so the
    watchdog does not falsely halt the robot during Phase 2 autonomous driving.
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger

# Best-effort QoS for command heartbeat subscriptions: MUST match the publisher
# reliability used by teleop/mux (cmd_vel_mux publishes /cmd_vel as BEST_EFFORT).
# A RELIABLE subscriber silently receives nothing from a BEST_EFFORT publisher,
# which would lock the robot in failsafe if a future teleop or Nav2 node
# switches its output to best-effort.
CMD_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)


class WatchdogNode(Node):
    """Supervises communication health and asserts high-priority stop commands."""

    def __init__(self):
        """Declare parameters, wire subscriptions/publishers, and start the check timer."""
        super().__init__('watchdog_node')

        # 1. Declare & Load ROS 2 Parameters (overridable via cmd_vel_mux.yaml)
        self.declare_parameter('comms_timeout_sec', 0.25)           # Max allowed gap between command msgs (250 ms)
        self.declare_parameter('publish_rate_hz', 25.0)             # Watchdog check loop frequency (25 Hz = 40 ms)
        self.declare_parameter('min_battery_voltage', 10.5)         # Minimum safe 12V battery threshold (V)
        self.declare_parameter('enable_battery_check', False)       # Disabled until voltage divider hardware is wired
        self.declare_parameter('auto_clear_comms_timeout', True)    # Automatically resume when valid commands resume
        self.declare_parameter('clear_debounce_sec', 1.0)           # Require sustained heartbeat before clearing latch

        self.comms_timeout = float(self.get_parameter('comms_timeout_sec').value)
        self.rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.min_batt = float(self.get_parameter('min_battery_voltage').value)
        self.check_batt = bool(self.get_parameter('enable_battery_check').value)
        self.auto_clear = bool(self.get_parameter('auto_clear_comms_timeout').value)
        self.debounce = float(self.get_parameter('clear_debounce_sec').value)

        if self.rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')
        if self.comms_timeout <= 0.0:
            raise ValueError('comms_timeout_sec must be > 0')

        # 2. Internal State Variables
        self.last_cmd_time = None      # ROS Time of the last valid command (teleop or nav)
        self.last_clear_time = None    # When the heartbeat first became continuously fresh
        self.battery_fault = False     # True if battery voltage drops below `min_batt`
        self.latched_fault = False     # Remains True until cleared by /reset_failsafe or auto-clear
        self.failsafe_active = True    # Start in safe/halted state until the first valid command frame arrives

        # 3. Subscribers (Inputs)
        #    Both teleop and nav channels feed the same heartbeat timestamp so the
        #    watchdog stays clear while the robot is being driven autonomously.
        #    Note: callbacks are passed as function references so ROS 2 invokes
        #    them automatically whenever new messages arrive.
        #    BEST_EFFORT QoS matches cmd_vel_mux/teleop publishers (see CMD_QOS).
        self.create_subscription(Twist, '/teleop_cmd_vel', self._cmd_cb, CMD_QOS)
        self.create_subscription(Twist, '/nav_cmd_vel', self._cmd_cb, CMD_QOS)
        self.create_subscription(Float32, '/battery_status', self._battery_cb, 10)

        # 4. Publishers & Services (Outputs & Operator Controls)
        self.failsafe_pub = self.create_publisher(Twist, '/failsafe_cmd_vel', 10)
        self.health_pub = self.create_publisher(Bool, '/sys_health', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_service(Trigger, '/reset_failsafe', self._reset_cb)

        # 5. Periodic Execution Timer
        #    Calls `_timer_cb` every (1 / 25.0) = 0.04 seconds (40 ms).
        self.create_timer(1.0 / self.rate_hz, self._timer_cb)
        self.get_logger().info(
            f'Watchdog active (timeout={self.comms_timeout * 1000:.0f} ms, '
            f'rate={self.rate_hz:.0f} Hz, debounce={self.debounce:.1f} s)'
        )

    def _cmd_cb(self, _msg: Twist):
        """
        Topic callback for /teleop_cmd_vel and /nav_cmd_vel.
        - Updates the heartbeat timestamp whenever a command is received from
            either source (proving the link is alive), not its velocity values.
        - If auto-clear is enabled and there is no battery fault, the timeout
            latch is only cleared after the heartbeat has been continuously
            fresh for `clear_debounce_sec` (hysteresis against link chatter).
        """
        self.last_cmd_time = self.get_clock().now()
        if self.last_clear_time is None:
            self.last_clear_time = self.last_cmd_time

    def _battery_cb(self, msg: Float32):
        """
        Topic callback for /battery_status.
        - Latches a failsafe fault if battery monitoring is enabled and voltage
            drops below `min_battery_voltage` (ignoring 0.0 V unconnected readings).
        """
        if self.check_batt and msg.data > 0.1 and msg.data < self.min_batt:
            if not self.battery_fault:
                self.get_logger().error(f'Low battery fault: {msg.data:.2f} V < {self.min_batt:.2f} V')
            self.battery_fault = True
            self.latched_fault = True

    def _reset_cb(self, _request, response):
        """
        Service callback for /reset_failsafe (std_srvs/srv/Trigger).
        - Clears active battery/latched faults when requested via CLI or Foxglove UI.
        """
        self.battery_fault = False
        self.latched_fault = False
        self.last_clear_time = None
        response.success = True
        response.message = 'Failsafe state cleared.'
        self.get_logger().info('Manual /reset_failsafe service triggered.')
        return response

    def _timer_cb(self):
        """
        Periodic timer callback running at `publish_rate_hz` (25 Hz).
        - Evaluates elapsed time since the last command message, publishes
            /sys_health, and continuously broadcasts zero-velocity Twist messages
            whenever a failsafe condition is active.
        """
        now = self.get_clock().now()

        comms_timed_out = True                                              # Default until one command msg is received
        if self.last_cmd_time is not None:
            elapsed = (now - self.last_cmd_time).nanoseconds * 1e-9         # ROS 2 Time in nanoseconds; convert to seconds
            comms_timed_out = elapsed > self.comms_timeout

        # Debounce: only treat the heartbeat as recovered after it has been
        # continuously fresh for `debounce` seconds, preventing chatter between
        # halt and drive on a flaky link.
        if comms_timed_out:
            self.last_clear_time = None
            # Latch the fault on timeout (but never before the first command has
            # ever arrived, so normal boot stays unlatched). This makes the
            # `clear_debounce_sec` hysteresis real: recovery requires the
            # heartbeat to stay continuously fresh for the debounce window.
            if self.last_cmd_time is not None and not self.latched_fault:
                self.latched_fault = True
        elif self.last_clear_time is not None:
            clear_elapsed = (now - self.last_clear_time).nanoseconds * 1e-9
            if self.auto_clear and not self.battery_fault and clear_elapsed >= self.debounce:
                self.latched_fault = False

        new_failsafe = comms_timed_out or self.battery_fault or self.latched_fault  # Engage failsafe if any condition triggers
        if new_failsafe != self.failsafe_active:
            state = 'ENGAGED (0 m/s halt)' if new_failsafe else 'CLEARED (command link active)'
            self.get_logger().info(f'Watchdog state -> {state}')
        self.failsafe_active = new_failsafe

        # Log only on state transitions so the console is not flooded
        health_msg = Bool()
        health_msg.data = not self.failsafe_active
        self.health_pub.publish(health_msg)

        self._publish_diagnostics(now, comms_timed_out)

        if self.failsafe_active:                                            # While failsafe is active, publish a default all-zero Twist() (linear=0, angular=0)
            self.failsafe_pub.publish(Twist())

    def _publish_diagnostics(self, now, comms_timed_out: bool):
        """
        Publish a DiagnosticArray on /diagnostics so Foxglove (and `ros2 topic echo`)
          - comms_timed_out: no fresh command heartbeat within `comms_timeout_sec`
          - battery_fault: voltage below `min_battery_voltage` (when enabled)
          - latched_fault: hysteresis latch awaiting debounce-window recovery
        Level mapping: OK when healthy, WARN on comms timeout, ERROR on battery
        fault or an unresolved latch.
        """
        diag = DiagnosticArray()
        diag.header.stamp = now.to_msg()

        status = DiagnosticStatus()
        status.name = 'watchdog_node'
        status.hardware_id = 'roboporter_safety'
        if self.battery_fault:
            status.level = DiagnosticStatus.ERROR
            status.message = 'Battery fault: voltage below threshold'
        elif comms_timed_out:
            status.level = DiagnosticStatus.WARN
            status.message = 'Comms timeout: no fresh command heartbeat'
        elif self.latched_fault:
            status.level = DiagnosticStatus.ERROR
            status.message = 'Failsafe latched: awaiting debounce-window recovery'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'Command link healthy'

        last_cmd_age = -1.0
        if self.last_cmd_time is not None:
            last_cmd_age = (now - self.last_cmd_time).nanoseconds * 1e-9
        status.values = [
            KeyValue(key='comms_timed_out', value=str(comms_timed_out)),
            KeyValue(key='battery_fault', value=str(self.battery_fault)),
            KeyValue(key='latched_fault', value=str(self.latched_fault)),
            KeyValue(key='failsafe_active', value=str(self.failsafe_active)),
            KeyValue(key='last_cmd_age_sec', value=f'{last_cmd_age:.3f}'),
        ]
        diag.status.append(status)
        self.diag_pub.publish(diag)


def main(args=None):
    """Entry point: initialise rclpy, run the watchdog until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = WatchdogNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()