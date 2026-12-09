# 4-Joint Robotic Arm (ROS 2 Humble)

URDF model, Gazebo and RViz2 simulation, slider GUI and a pick-and-place action server.

The course handout targets Jazzy; this project was built on ROS 2 Humble (Ubuntu 22.04).

## Packages
- `robotic_arm_description`: URDF, launch files, controllers, GUI, publisher, kinematics, action server, hardware bridge
- `arm_interfaces`: `PickAndPlace.action`
- `robotic_arm_moveit`: MoveIt 2 configuration (bonus)

## Build
```bash
cd ~/robotic_arm_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## Run
Run `source /opt/ros/humble/setup.bash && source ~/robotic_arm_ws/install/setup.bash` in each new terminal.

| Task | Command |
|---|---|
| Gazebo (wait about 30 s) | `ros2 launch robotic_arm_description gazebo.launch.py` |
| RViz2 | `rviz2` (Fixed Frame `base_link`, add RobotModel, topic `/robot_description`) |
| Slider GUI | `ros2 run robotic_arm_description arm_gui.py` |
| Test trajectory | `ros2 run robotic_arm_description trajectory_publisher.py` |
| Action server | `ros2 run robotic_arm_description pick_and_place_server.py` |

Send a goal:
```bash
ros2 action send_goal /pick_and_place arm_interfaces/action/PickAndPlace "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05}}}" --feedback
```
Positions are in metres in the `base_link` frame, which is 3.55 cm above the ground. Orientation is ignored.

## MoveIt 2 (bonus)
With Gazebo running:
```bash
ros2 launch robotic_arm_moveit moveit.launch.py
```
In the MotionPlanning panel, open the Planning tab, set Goal State to `ready` and click Plan & Execute. MoveIt is used on its own here; the action server uses the custom kinematics below.

## DH parameters (standard convention)
| i | theta | d (m) | a (m) | alpha |
|---|---|---|---|---|
| 1 | q1 | 0.1355 | 0 | -90° |
| 2 | q2 - 90° | 0 | 0.128 | 0 |
| 3 | q3 | 0 | 0.07 | 0 |
| 4 | q4 | 0 | 0.11 | 0 |

`d1` is measured from `base_link` to joint 2 (0.0355 + 0.10). The last length is joint 4 to the fingertip (0.06 + 0.05).
Each transform is `Rz(theta) Tz(d) Tx(a) Rx(alpha)`, and `T = T1 T2 T3 T4`.

## Forward kinematics
With angles measured from vertical:

    r = 0.128 sin(q2) + 0.07 sin(q2+q3) + 0.11 sin(q2+q3+q4)
    z = 0.1355 + 0.128 cos(q2) + 0.07 cos(q2+q3) + 0.11 cos(q2+q3+q4)
    x = r cos(q1),  y = r sin(q1)

## Inverse kinematics
1. `q1 = atan2(y, x)` (the arm can also face backwards and reach over).
2. Choose the tool angle `phi = q2+q3+q4`, starting at 180° (pointing down) and decreasing by 1° until a solution fits.
3. Find the wrist: `wr = r - 0.11 sin(phi)`, `wz = z - 0.1355 - 0.11 cos(phi)`.
4. Law of cosines: `D = (wr² + wz² - 0.128² - 0.07²) / (2·0.128·0.07)`. If `|D| > 1` this `phi` cannot reach; otherwise `q3 = ±acos(D)`.
5. `q2 = atan2(wr, wz) - atan2(0.07 sin(q3), 0.128 + 0.07 cos(q3))`
6. `q4 = phi - q2 - q3`
7. Keep the first solution inside the joint limits. If none exists, the goal is aborted.

Because several joint combinations can reach one point, IK(FK(q)) gives the same position but not always the same angles.

## Hardware
Transport: USB serial (pyserial), 115200 baud. Firmware: `firmware/arm_servos/arm_servos.ino` (Arduino IDE; ESP32 also needs the ESP32Servo library). Tested on an Arduino Uno with 2 SG90 servos (joint1 on pin 3, joint2 on pin 5), powered from the Arduino 5V pin. Only these two servos were connected; the other pins are defined in the firmware for a full arm.

Message format, one line per command:
- `A,j1,j2,j3,j4,ms`: arm angles in degrees and move time
- `G,angle,ms`: gripper angle and move time

Servo degrees = joint degrees + 90, clamped to 0-180. The GUI limits joint 1 to ±90° to match the servo range; other commands beyond it are clamped on the real servo.

| Servo | Arduino pin | ESP32 pin |
|---|---|---|
| joint1 (base) | 3 | 13 |
| joint2 | 5 | 14 |
| joint3 | 6 | 27 |
| joint4 | 9 | 26 |
| gripper | 10 | 25 |

Power the servos from a suitable external supply and connect its ground to the board ground.

Run the bridge (without a board it prints the lines only):
```bash
ros2 run robotic_arm_description hardware_bridge.py --ros-args -p port:=/dev/ttyUSB0
```
An Arduino Uno often appears as `/dev/ttyACM0`.
## Demo video
[Watch the Lab 3 demo](https://drive.google.com/file/d/1wPt1zJqvSndHdkrmBVygALKI5AsD9Iy7/view?usp=drivesdk)
