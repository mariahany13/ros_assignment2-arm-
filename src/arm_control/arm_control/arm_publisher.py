import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmPublisher(Node):
    def __init__(self):
        super().__init__('arm_publisher')
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)

        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.poses = [
            [0.0, 0.0, 0.0, 0.0],
            [0.8, 0.5, 0.5, 0.3],
        ]
        self.index = 0
        self.timer = self.create_timer(4.0, self.send_pose)

    def send_pose(self):
        point = JointTrajectoryPoint()
        point.positions = self.poses[self.index]
        point.time_from_start = Duration(sec=2)

        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        msg.points = [point]
        self.pub.publish(msg)

        self.get_logger().info(f'Sent pose: {point.positions}')
        self.index = (self.index + 1) % len(self.poses)


def main(args=None):
    rclpy.init(args=args)
    node = ArmPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
