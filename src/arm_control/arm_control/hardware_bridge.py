import math
import time

import rclpy
import serial
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


def rad_to_servo(rad):
    """Radians -> servo degrees. 0 rad = 90 deg (center), clamped to 0..180."""
    deg = 90.0 + math.degrees(rad)
    return int(max(0, min(180, round(deg))))


class HardwareBridge(Node):
    def __init__(self):
        super().__init__('hardware_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        self.ser = serial.Serial(port, baud, timeout=0.1)
        time.sleep(2.0)  # the Uno resets when the port is opened

        self.servo_joints = ['joint1', 'joint2']  # pin 9, pin 10
        self.create_subscription(
            JointTrajectory, '/arm_controller/joint_trajectory',
            self.on_trajectory, 10)
        self.get_logger().info(f'Bridge ready on {port} @ {baud}')

    def on_trajectory(self, msg):
        if not msg.points:
            return
        target = msg.points[-1].positions  # final target of the trajectory
        angles = []
        for name in self.servo_joints:
            if name not in msg.joint_names:
                self.get_logger().warn(f'{name} not in message')
                return
            angles.append(rad_to_servo(target[msg.joint_names.index(name)]))

        line = f'{angles[0]},{angles[1]}\n'
        self.ser.write(line.encode())
        self.get_logger().info(f'Sent to Arduino: {line.strip()}')

    def destroy_node(self):
        self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
