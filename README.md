# 4-DOF Robotic Arm: ROS 2 + Gazebo + Arduino

A 4-joint arm modeled in URDF, simulated in Gazebo and RViz2, controlled through
`JointTrajectory` messages. The first two joints are mirrored on real servos driven
by an Arduino Uno.

## Environment

- Ubuntu 26.04, ROS 2 Lyrical Luth, Gazebo Sim 10.5
- (The assignment targets ROS 2 Jazzy; this project was developed on Lyrical.)

## Packages

| Package | Contents |
|---|---|
| `arm_description` | URDF, ros2_control config, launch files, RViz config |
| `arm_control` | `arm_publisher` (demo), `arm_gui` (sliders), `hardware_bridge` (serial to Arduino) |

`firmware/servo_bridge/servo_bridge.ino` is the Arduino sketch.

## Dependencies

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-ros2-control \
  ros-lyrical-ros2-controllers ros-lyrical-gz-ros2-control \
  ros-lyrical-joint-state-publisher-gui python3-serial python3-tk
```

Arduino IDE is needed to upload the firmware. Serial access requires:
`sudo usermod -aG dialout $USER` (then log out and in).

## Build

```bash
git clone <this-repo-url> arm_ws
cd arm_ws
colcon build
source install/setup.bash
```

## Run

One command starts Gazebo, RViz2, the slider GUI and the hardware bridge:

```bash
ros2 launch arm_description bringup.launch.py
```

Options: `hardware:=false` (no Arduino connected), `port:=/dev/ttyACM1`.

Moving a slider moves the arm in Gazebo, RViz2 and the real servos together.
If Gazebo was closed badly, run `pkill -9 -f gz-sim` before launching again.

## Arm model

`base_link` (8 cm) -> `joint1` -> `L1` (12 cm) -> `joint2` -> `L2` (15 cm) ->
`joint3` -> `L3` (9 cm) -> `joint4` -> `end_effector` (6 cm).
4 revolute joints. The controller is `arm_controller`
(`joint_trajectory_controller`), command topic `/arm_controller/joint_trajectory`.

## Hardware

Arduino Uno, 2x SG90 servos, external 5 V supply for the servos, common GND with the Arduino.

| Joint | Servo signal pin |
|---|---|
| `joint1` | D9 |
| `joint2` | D10 |

`joint3` and `joint4` exist in simulation only.

## Communication protocol

- Transport: USB serial, 115200 baud, 8N1.
- ROS to Arduino: ASCII line `<joint1_deg>,<joint2_deg>\n`, for example `90,45`.
- Arduino to ROS: `OK <a1>,<a2>\n` after each command.
- Conversion in `hardware_bridge`: `servo_deg = 90 + degrees(rad)`, clamped to 0..180
  (0 rad = servo center). Only the last point of each trajectory is sent.
- The Arduino clamps angles to 0..180 again before writing to the servos.
