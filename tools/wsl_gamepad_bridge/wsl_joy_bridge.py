import json, socket, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

class WinJoyBridge(Node):
    def __init__(self):
        super().__init__('joy_node')
        self.pub = self.create_publisher(Joy, '/joy', 10)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', 5005))
        self.sock.setblocking(False)
        self.connected = False
        self.create_timer(0.02, self.poll)

    def poll(self):
        try:
            data, addr = self.sock.recvfrom(4096)
            if not self.connected:
                self.get_logger().info(f'Receiving gamepad stream from {addr[0]}')
                self.connected = True
            state = json.loads(data.decode())
            msg = Joy()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.axes = [float(a) for a in state['axes']]
            msg.buttons = [int(b) for b in state['buttons']]
            self.pub.publish(msg)
        except BlockingIOError:
            pass

rclpy.init()
rclpy.spin(WinJoyBridge())
