import tkinter as tk

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
LIMIT = 1.5708  # +-90 degrees, matches the servo range (0..180)


class ArmGui(Node):
    def __init__(self):
        super().__init__('arm_gui')
        self.pub = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10)

        self.root = tk.Tk()
        self.root.title('Arm Control')
        self.sliders = []
        for name in JOINTS:
            slider = tk.Scale(
                self.root, from_=-LIMIT, to=LIMIT, resolution=0.01,
                orient=tk.HORIZONTAL, length=400, label=f'{name} (rad)',
                command=self.on_change)
            slider.pack(padx=10, pady=5)
            self.sliders.append(slider)
        tk.Button(self.root, text='Reset', command=self.reset).pack(pady=8)

        self.root.after(20, self.spin)

    def on_change(self, _value):
        if len(self.sliders) < len(JOINTS):
            return  # still building the window
        point = JointTrajectoryPoint()
        point.positions = [float(s.get()) for s in self.sliders]
        point.time_from_start = Duration(sec=0, nanosec=200_000_000)

        msg = JointTrajectory()
        msg.joint_names = JOINTS
        msg.points = [point]
        self.pub.publish(msg)

    def reset(self):
        for slider in self.sliders:
            slider.set(0.0)

    def spin(self):
        rclpy.spin_once(self, timeout_sec=0)
        self.root.after(20, self.spin)


def main(args=None):
    rclpy.init(args=args)
    gui = ArmGui()
    try:
        gui.root.mainloop()
    except KeyboardInterrupt:
        pass
    gui.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
