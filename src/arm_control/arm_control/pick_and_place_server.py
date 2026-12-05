import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace
# أطوال من الـ URDF بالمتر
H = 0.20    # ارتفاع joint2 عن الأرض (0.08 + 0.12)
L2 = 0.15   # من joint2 لـ joint3
L3 = 0.09   # من joint3 لـ joint4 (الـ end effector)


def fk(q1, q2, q3, q4):
    a2 = q2
    a3 = q2 + q3
    r = L2 * math.sin(a2) + L3 * math.sin(a3)
    z = H + L2 * math.cos(a2) + L3 * math.cos(a3)
    x = r * math.cos(q1)
    y = r * math.sin(q1)
    return x, y, z
    
LIMIT = 1.5708
TOL_MM = 15


def ik(x, y, z):
    q1 = math.atan2(y, x)
    r = math.hypot(x, y)
    zz = z - H
    c3 = (r * r + zz * zz - L2 ** 2 - L3 ** 2) / (2 * L2 * L3)
    if abs(c3) > 1:
        return None
    for sign in (1, -1):
        q3 = sign * math.acos(c3)
        q2 = math.atan2(r, zz) - math.atan2(
            L3 * math.sin(q3), L2 + L3 * math.cos(q3))
        if abs(q2) <= LIMIT and abs(q3) <= LIMIT:
            return q1, q2, q3, 0.0
    return None

class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.cb_group = ReentrantCallbackGroup()
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current = [0.0, 0.0, 0.0, 0.0]

        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.gripper_pub = self.create_publisher(
            JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.create_subscription(
            JointState, '/joint_states', self.joint_cb, 10,
            callback_group=self.cb_group)
        self.server = ActionServer(
            self, PickAndPlace, 'pick_and_place', self.execute_cb,
            callback_group=self.cb_group)
        self.get_logger().info('Pick and place server ready')

    def joint_cb(self, msg):
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                self.current[i] = msg.position[msg.name.index(name)]
    
    def send_joints(self, q, secs=3):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.time_from_start = Duration(sec=secs)
        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        msg.points = [point]
        self.pub.publish(msg)

    def dist_mm(self, p):
        x, y, z = fk(*self.current)
        d = math.sqrt((x - p.x) ** 2 + (y - p.y) ** 2 + (z - p.z) ** 2)
        return int(d * 1000)

    def move_to(self, goal_handle, pose, status, q):
        self.send_joints(q)
        fb = PickAndPlace.Feedback()
        fb.status = status
        for _ in range(100):
            fb.distance = self.dist_mm(pose.position)
            goal_handle.publish_feedback(fb)
            if fb.distance < TOL_MM:
                return True
            time.sleep(0.2)
        return False

    def gripper(self, goal_handle, status, text):
        self.get_logger().info(text)
        pos = 0.025 if status == 1 else 0.0
        point = JointTrajectoryPoint()
        point.positions = [pos, pos]
        point.time_from_start = Duration(sec=1)
        msg = JointTrajectory()
        msg.joint_names = ['finger_left_joint', 'finger_right_joint']
        msg.points = [point]
        self.gripper_pub.publish(msg)
        fb = PickAndPlace.Feedback()
        fb.status = status
        fb.distance = 0
        goal_handle.publish_feedback(fb)
        time.sleep(1.5)

    def execute_cb(self, goal_handle):
        goal = goal_handle.request
        pick = goal.pick_pose.position
        drop = goal.drop_pose.position
        q_pick = ik(pick.x, pick.y, pick.z)
        q_drop = ik(drop.x, drop.y, drop.z)
        result = PickAndPlace.Result()

        if q_pick is None or q_drop is None:
            self.get_logger().error('Target unreachable')
            goal_handle.abort()
            result.success = False
            return result

        if not self.move_to(goal_handle, goal.pick_pose, 0, q_pick):
            self.get_logger().error('Timeout reaching pick pose')
            goal_handle.abort()
            result.success = False
            return result

        self.gripper(goal_handle, 1, 'Gripper closing')

        if not self.move_to(goal_handle, goal.drop_pose, 2, q_drop):
            self.get_logger().error('Timeout reaching drop pose')
            goal_handle.abort()
            result.success = False
            return result

        self.gripper(goal_handle, 3, 'Gripper opening')

        goal_handle.succeed()
        result.success = True
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    
    
