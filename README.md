# Smorphi Single with ROS 2 (micro-ROS)

Drive one or several **Smorphi Single** mecanum robots from **ROS 2 Humble** over **Wi-Fi**. There is no Raspberry Pi on
the robot: its ESP32 runs this firmware and talks to your PC through [micro-ROS](https://micro.vulcanexus.org/).

![Figure-8 in simulation: Gazebo (left) and RViz (right, orange = planned path, blue = driven path)](docs/media/sim_figure8.gif)

*A figure-8 in the simulation (2× speed). The real robot runs the same nodes.*

> Community project, **not affiliated with or endorsed by Wefaa Robotics**, the maker of Smorphi.

## What you get

- **Standard ROS 2 topics**: send `cmd_vel`, get `odom`. Works with teleop, RViz and your own nodes.
- **Precise driving**: a speed controller per wheel, smooth speed changes, slow driving, adjustable limits.
- **Safe stops**: the robot stops when commands or the connection are lost, and on `/<name>/stop` or `/stop_all`.
- **Several robots**: each has its own name; one command starts them all and shows who is online.
- **Updates over Wi-Fi**: new firmware for all robots with one command, protected by a password.
- **Ready-made motions**: go to a point, follow a path, drive shapes. A camera or LiDAR can correct the position.
- **Simulation**: Gazebo with the same topics, and a digital twin that mirrors the real robot.

**Tested with** Smorphi Single, master board **V2.8**, Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, two robots at once.
Other boards, Smorphi² shape-changing, LiDAR and IMU are not supported by the firmware. If you try another setup,
please open an issue and tell us what worked.

## Quick start

No robot yet? Do steps 1 and 2, then run `ros2 launch smorphi_gazebo sim.launch.py`.

1. **Install** ROS 2 Humble, PlatformIO and the micro-ROS agent: [docs/setup.md](docs/setup.md), steps 2, 3 and 5.
2. **Build the ROS packages:**
   ```bash
   mkdir -p ~/smorphi_ws/src && cd ~/smorphi_ws/src
   git clone https://github.com/deshan0/smorphi_single_microros.git
   cd ~/smorphi_ws && colcon build --symlink-install && source install/setup.bash
   ```
3. **Enter your Wi-Fi and PC address:** copy `secrets.h.example` to `secrets.h` in
   `firmware/smorphi_microros/include/` and edit it.
4. **Flash the robot by USB.** Hold **BOOT** at "Connecting...", and press **EN** after "SUCCESS":
   ```bash
   cd ~/smorphi_ws/src/smorphi_single_microros/firmware/smorphi_microros && pio run -t upload
   ```
5. **Drive.** Lift the wheels for the first test, and use two terminals:
   ```bash
   ros2 launch smorphi_bringup real.launch.py          # agent + RViz
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/real/cmd_vel -p speed:=0.15
   ```

**Front-left wheel too fast?** Its encoder is plugged into another port. The fix is one command, see
[setup.md, step 7](docs/setup.md#7-first-run-wheels-lifted).

## Update over Wi-Fi

After the first USB flash you don't need the cable for new firmware.

1. **Set a password once per robot** (at least 8 characters). Connect USB, run `pio device monitor --echo` in
   `firmware/smorphi_microros`, and type:
   ```
   ota MyUpdatePassword
   reboot
   ```
2. **Update one or more robots** from the repository folder. The script asks for the password:
   ```bash
   firmware/update_wifi.sh 192.168.1.50 192.168.1.51
   ```

Updates are off until you set a password. The wheels stop during an update. Details, all other settings (name, Wi-Fi,
speed limits ...) and what to do if you forget the password: [docs/settings.md](docs/settings.md).

## Common commands

`real` is the default robot name, `sim` the simulated robot.

| Goal | Command |
|------|---------|
| Real robot + RViz | `ros2 launch smorphi_bringup real.launch.py` (`namespace:=smorphi1` for a renamed robot) |
| Several robots | `ros2 launch smorphi_bringup fleet.launch.py robots:=smorphi1,smorphi2` |
| Simulation | `ros2 launch smorphi_gazebo sim.launch.py` |
| Digital twin | `ros2 launch smorphi_twin twin.launch.py` |
| Start the motion nodes | `ros2 launch smorphi_motion motion.launch.py robot_ns:=real` (included in `fleet.launch.py`) |
| Go to a point | RViz **2D Goal Pose**, or publish on `/real/goal_pose` |
| Drive a shape | `ros2 run smorphi_motion shape_publisher --ros-args -r __ns:=/real -p shape:=square -p size:=0.4` |
| **Stop** (stays stopped) | `ros2 topic pub --once /real/stop std_msgs/msg/Bool "{data: true}"`; all robots: `/stop_all`; release with `false` |
| Check the Wi-Fi link | `ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real -p duration:=60` |

## Topics

| Topic | Type | Meaning |
|-------|------|---------|
| `/<name>/cmd_vel` | `geometry_msgs/Twist` | drive: vx, vy, wz in the robot's frame. Repeat it several times per second, the robot stops after 0.5 s without it |
| `/<name>/stop`, `/stop_all` | `std_msgs/Bool` | `true` stops and stays stopped, `false` releases |
| `/<name>/odom` | `nav_msgs/Odometry` | position and speed from the wheels, ~19 Hz |
| `/<name>/wheel_vel` | `std_msgs/Float32MultiArray` | target ×4, measured ×4 (rad/s), PWM ×4; wheels front-left, front-right, rear-right, rear-left |
| `/<name>/status` | `diagnostic_msgs/DiagnosticStatus` | 1 Hz, best effort: firmware version, stop, motor errors, Wi-Fi signal |
| `/<name>/goal_pose`, `/<name>/path` | `PoseStamped`, `Path` | tasks for the motion nodes, in any TF frame |
| `/<name>/goal_reached`, `/<name>/path_done` | `std_msgs/Bool` | the task is finished |
| `/fleet/status` | `diagnostic_msgs/DiagnosticArray` | all robots: online or not, position, status |

## Documentation

| Page | Read it to |
|------|------------|
| [setup.md](docs/setup.md) | install everything and drive for the first time |
| [settings.md](docs/settings.md) | change the name, Wi-Fi, limits or password, and update over Wi-Fi |
| [multi_robot.md](docs/multi_robot.md) | run several robots, or add a camera for their positions |
| [calibration.md](docs/calibration.md) | check the wiring and make your robot more accurate |
| [troubleshooting.md](docs/troubleshooting.md) | fix common problems |

## What is where

| Folder | Content |
|--------|---------|
| `firmware/smorphi_microros` | the robot's firmware (PlatformIO) |
| `firmware/update_wifi.sh` | firmware update over Wi-Fi |
| `firmware/tests` | motor and encoder test tool, PC tests |
| `smorphi_bringup` | start real robots: agent, TF, RViz, fleet status, link check |
| `smorphi_motion` | go to a point, follow a path, shapes, odometry test |
| `smorphi_gazebo`, `smorphi_description` | simulation and robot model |
| `smorphi_twin` | digital twin |

## How accurate is it?

Measured on one robot on a tiled floor, without a gyro (firmware 0.1.0):

| Test | Result |
|------|--------|
| 1 m straight | distance within about 1 %, drifts 3.7 cm to the left on average |
| 360° turn on the spot | turns about 3 % too far |

Position comes from the wheels only, so slip and small heading errors add up over time. For longer runs or robots
working close together, add a [camera or other position source](docs/multi_robot.md#4-use-an-external-position-source).

## Safety

- Run first tests with the wheels off the ground.
- The motors stop 0.5 s after the last `cmd_vel`. Goals and paths are cancelled, and not resumed, when the odometry is
  lost, the position jumps, or something else publishes on `cmd_vel` (pressing `k` in teleop does this).
- The stop topics need a working Wi-Fi link, so they don't replace the power switch.
- The robots can't see people, obstacles or each other.

## Licence

[Apache-2.0](LICENSE). This project contains no code from the Wefaa Smorphi library or the roarLab examples; they were
only used as a reference for pin numbers and kinematics.
