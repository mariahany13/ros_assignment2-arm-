# Lab 3: Autonomous Pick-and-Place Action Server

## Overview
A ROS 2 action server (`/pick_and_place`) that moves a 4-DOF arm through
pick -> grip -> move -> drop using analytical IK, with FK used for feedback
and arrival detection.

## Robot dimensions (taken from our URDF)
| Joint | Axis | Offset from parent |
|-------|------|--------------------|
| joint1 | Z (base rotation) | 8 cm above base |
| joint2 | Y (shoulder) | 12 cm above joint1 |
| joint3 | Y (elbow) | 15 cm above joint2 (L2) |
| joint4 | Y (wrist) | 9 cm above joint3 (L3) |

Constants used in code: H = 0.20 m (joint2 height), L2 = 0.15 m, L3 = 0.09 m.
Note: these differ from the schematic in the assignment PDF because Gazebo
runs on our URDF, so FK must match it.

## Forward Kinematics
All motion of joints 2-4 happens in one vertical plane, so the chain is
planar after joint1 rotates that plane around Z. Angles are measured from
the vertical Z axis.

- r = L2 sin(q2) + L3 sin(q2 + q3)
- z = H + L2 cos(q2) + L3 cos(q2 + q3)
- x = r cos(q1), y = r sin(q1)

joint4 only tilts the end-effector, so it does not change the tip position.
Check: all joints = 0 gives (0, 0, 0.44), the arm pointing straight up.

## DH parameters (Craig convention, as in the assignment PDF)
Frame i is fixed to link i. Joint 1 rotates about Z; joints 2, 3 and 4
rotate about the horizontal Y axis, so frame 2 is twisted by -90 degrees.
Frame 1 is placed at joint2 height (0.08 + 0.12 = 0.20 m) because the
axes of joint1 and joint2 intersect there.

| i | a(i-1) | alpha(i-1) | d(i) | theta(i) |
|---|--------|------------|------|----------|
| 1 | 0 | 0 | 0.20 | q1 |
| 2 | 0 | -90 deg | 0 | q2 - 90 deg |
| 3 | 0.15 | 0 | 0 | q3 |
| 4 | 0.09 | 0 | 0 | q4 |

The -90 deg offset in theta2 is because at q2 = 0 the link points straight
up, while the x axis of frame 2 starts pointing horizontally.

Each transform is T(i-1,i) = Rx(alpha) * Tx(a) * Rz(theta) * Tz(d), and
T_total = T01 * T12 * T23 * T34.
Multiplying these gives the same planar formulas as the section above.
Check: all q = 0 gives (0, 0, 0.44).

## Inverse Kinematics (geometric)
1. q1 = atan2(y, x)
2. r = sqrt(x^2 + y^2), zz = z - H
3. cos(q3) = (r^2 + zz^2 - L2^2 - L3^2) / (2 L2 L3)
4. q3 = +/- acos(cos(q3)) (elbow up or down)
5. q2 = atan2(r, zz) - atan2(L3 sin(q3), L2 + L3 cos(q3))
6. q4 = 0

- If |cos(q3)| > 1 the target is out of reach, so the goal is aborted
  with success = false.
- Each elbow solution is checked against the joint limits (+/- 1.5708 rad)
  and the first valid one is used.
- Verified: IK(0.15, 0, 0.3) gives (0, 0.46, 1.50, 0) and FK of that
  returns (0.15, 0, 0.3).

## State machine
| status | phase |
|--------|-------|
| 0 | moving to pick pose |
| 1 | gripping |
| 2 | moving to drop pose |
| 3 | dropping |

Feedback distance is the FK distance (mm) between the current
end-effector and the target. Arrival tolerance is 15 mm.

## Limitations
- Our arm has no physical gripper servo, so the gripper exists in
  simulation only (see the Gripper section).
- Only joint1 and joint2 are wired to real servos (Arduino Uno, pins 9
  and 10); joint3 and joint4 move in Gazebo only.
- Orientation in the goal pose is ignored.

## Gripper (simulation)
We added two prismatic fingers (finger_left_joint, finger_right_joint) on
the end_effector in the URDF, each moving 0 to 25 mm. A separate
JointTrajectoryController named gripper_controller drives them, so
arm_controller and the hardware bridge are unchanged.

- status 1 (gripping): fingers are commanded to 0.025 m (closed)
- status 3 (dropping): fingers are commanded to 0.0 m (open)

The command is published on /gripper_controller/joint_trajectory and the
server waits 1.5 s for the fingers to move. The physical arm has no gripper
servo, so this part is visible in Gazebo only.

## Build (required after cloning)
```bash
cd <repo root>
colcon build
source install/setup.bash
```
Always build and source in every new terminal before running. The gripper
fingers (red) and gripper_controller only exist after building the updated
arm_description package. Close any old Gazebo window first
(`pkill -9 -f gz-sim`), otherwise the new world will fail to start.
Use `ros2 launch arm_description gazebo.launch.py` (not bringup).

## How to run
```bash
ros2 launch arm_description gazebo.launch.py
ros2 run arm_control hardware_bridge
ros2 run arm_control pick_and_place_server
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.15, y: 0.0, z: 0.3}}, drop_pose: {position: {x: 0.15, y: 0.1, z: 0.25}}}" --feedback
```
