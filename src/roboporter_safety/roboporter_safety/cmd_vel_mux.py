"""
Velocity Command Multiplexer Node for Roboporter V4.

Acts as the single gatekeeper writing to `/cmd_vel`, arbitrating between
 multiple velocity command sources based on strict priority and message freshness:
    1. `/failsafe_cmd_vel` (Priority 1 - Highest: Watchdog zero-velocity halt)
    2. `/teleop_cmd_vel`   (Priority 2 - Manual operator gamepad commands)
    3. `/nav_cmd_vel`      (Priority 3 - Autonomous Nav2 commands, Phase 2)

If all sources are stale (older than `source_timeout_sec`) or manual mode is
 disabled via `/set_operation_mode`, the multiplexer outputs a safe zero-velocity
 `Twist` so the motors never coast on an outdated command.
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_srvs.srv import SetBool

# Best-effort QoS for the command chain: stale commands must never queue up and
# be replayed to a lagging subscriber. Volatile history keeps only the latest.
CMD_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)


class CmdVelMux(Node):
    """Arbitrates multiple Twist command streams into a single safe `/cmd_vel` output."""

    def __init__(self):
        """Declare parameters, wire channels, and start the arbitration timer."""
        super().__init__('cmd_vel_mux')

        # 1. Declare & Load ROS 2 Parameters (overridable via cmd_vel_mux.yaml)
        self.declare_parameter('publish_rate_hz', 25.0)         # Output loop rate to /cmd_vel (25 Hz = 40 ms)
        self.declare_parameter('source_timeout_sec', 0.25)      # Max age before an input channel expires (250 ms)

        self.rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.timeout = float(self.get_parameter('source_timeout_sec').value)

        if self.rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')
        if self.timeout <= 0.0:
            raise ValueError('source_timeout_sec must be > 0')

        # 2. Internal State & Channel Cache
        self.manual_enabled = True      # False forces a software failsafe lockout via /set_operation_mode
        self.active_channel = 'NONE'    # Tracks currently selected source to log transitions
        self.channels = {               # Store timestamps
            'failsafe': {'msg': Twist(), 'stamp': None},
            'teleop': {'msg': Twist(), 'stamp': None},
            'nav': {'msg': Twist(), 'stamp': None},
        }

        # 3. Subscribers (Command Input Channels)
        #    Inline `lambda` wrappers route all three topics into the single
        #    `_update(channel_name, msg)` helper method to avoid duplicate code
        self.create_subscription(Twist, '/failsafe_cmd_vel', lambda m: self._update('failsafe', m), CMD_QOS)
        self.create_subscription(Twist, '/teleop_cmd_vel', lambda m: self._update('teleop', m), CMD_QOS)
        self.create_subscription(Twist, '/nav_cmd_vel', lambda m: self._update('nav', m), CMD_QOS)

        # 4. Publishers & Services
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', CMD_QOS)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_service(SetBool, '/set_operation_mode', self._mode_cb)

        # 5. Periodic Arbitration Timer
        #    Evaluates channel priorities and publishes `/cmd_vel` every 40 ms (25 Hz).
        self.create_timer(1.0 / self.rate_hz, self._timer_cb)
        self.get_logger().info('cmd_vel_mux ready (Priority: failsafe > teleop > nav)')

    def _update(self, name: str, msg: Twist):
        """
        Shared topic callback that caches the latest `Twist` message and arrival
         timestamp for the given input channel ('failsafe', 'teleop', or 'nav').
        """
        self.channels[name]['msg'] = msg
        self.channels[name]['stamp'] = self.get_clock().now()

    def _is_fresh(self, name: str, now) -> bool:
        """
        Returns True if the named channel has received at least one message and
         its age (`now - stamp`) is within `source_timeout_sec`
        """
        stamp = self.channels[name]['stamp']
        if stamp is None:
            return False
        return ((now - stamp).nanoseconds * 1e-9) <= self.timeout   # Convert ROS 2 Duration nanoseconds to seconds

    def _mode_cb(self, request, response):
        """
        Service callback for /set_operation_mode (std_srvs/srv/SetBool).
        - `true` enables manual teleop; `false` engages a software failsafe
            lockout that forces zero velocity regardless of input channels.
        """
        self.manual_enabled = bool(request.data)
        mode_str = 'Manual Teleop Enabled' if self.manual_enabled else 'Failsafe Lockout'
        response.success = True
        response.message = mode_str
        self.get_logger().info(f'Operation mode changed: {mode_str}')
        return response

    def _timer_cb(self):
        """
        Periodic arbitration callback: selects the highest-priority fresh
        command channel and publishes it to /cmd_vel (zero if all stale).
        """
        now = self.get_clock().now()

        # Force zero twist when any of the conditions are triggered
        if not self.manual_enabled:             # Operator lockout engaged via /set_operation_mode
            selected = 'lockout'
            out_twist = Twist()
        elif self._is_fresh('failsafe', now):   # Priority 1: Watchdog failsafe active
            selected = 'failsafe'
            out_twist = Twist()
        elif self._is_fresh('teleop', now):     # Priority 2: Fresh manual gamepad velocity command
            selected = 'teleop'
            out_twist = self.channels['teleop']['msg']
        elif self._is_fresh('nav', now):        # Priority 3: Fresh autonomous navigation command (reserved for Phase 2 Nav2)
            selected = 'nav'
            out_twist = self.channels['nav']['msg']
        else:                                   # Fallback: All channels stale/silent -> publish safe zero Twist
            selected = 'idle_zero'
            out_twist = Twist()

        if selected != self.active_channel:     # Log only on state transitions so the console is not flooded
            self.active_channel = selected
            self.get_logger().info(f'Mux active source -> {self.active_channel}')

        self.cmd_pub.publish(out_twist)
        self._publish_diagnostics(now, selected, out_twist)

    def _publish_diagnostics(self, now, selected: str, out_twist: Twist):
        """
        Publish a DiagnosticArray on /diagnostics so Foxglove (and `ros2 topic echo`)
         can show WHICH arbitration condition is currently active:
          - active_source: which channel the mux is forwarding (or failsafe/idle_zero)
          - manual_enabled: operator lockout state from /set_operation_mode
          - failsafe_active / teleop_fresh / nav_fresh: per-channel freshness
        """
        diag = DiagnosticArray()
        diag.header.stamp = now.to_msg()

        status = DiagnosticStatus()
        status.name = 'cmd_vel_mux'
        status.hardware_id = 'roboporter_safety'
        # Level mapping: normal operation (including the safe idle_zero fallback)
        # is OK; a watchdog failsafe channel is WARN (the mux cannot tell a comms
        # timeout from a battery fault - both arrive as /failsafe_cmd_vel, so the
        # watchdog's own /diagnostics entry carries the detail); an operator
        # lockout is ERROR.
        if selected == 'lockout':
            status.level = DiagnosticStatus.ERROR
        elif selected == 'failsafe':
            status.level = DiagnosticStatus.WARN
        else:
            status.level = DiagnosticStatus.OK
        status.message = f'Active source: {selected}'
        status.values = [
            KeyValue(key='active_source', value=str(selected)),
            KeyValue(key='manual_enabled', value=str(self.manual_enabled)),
            KeyValue(key='failsafe_active', value=str(self._is_fresh('failsafe', now))),
            KeyValue(key='teleop_fresh', value=str(self._is_fresh('teleop', now))),
            KeyValue(key='nav_fresh', value=str(self._is_fresh('nav', now))),
            KeyValue(key='out_linear_x', value=f'{out_twist.linear.x:.3f}'),
        ]
        diag.status.append(status)
        self.diag_pub.publish(diag)


def main(args=None):
    """Entry point: initialise rclpy, run the multiplexer until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = CmdVelMux()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()