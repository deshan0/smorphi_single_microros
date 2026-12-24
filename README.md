# smorphi_single_microros

Drive a **Smorphi Single** mecanum robot from **ROS 2 Humble** over **micro-ROS on Wi-Fi**: no Raspberry Pi on
the robot. The ESP32 runs new firmware with encoder odometry, per-wheel speed control and a safety timeout. On the
PC there is a Gazebo simulation with the same interface, a digital twin that mirrors the real robot, and simple
motion behaviours (go to a point, follow a path, drive shapes).

> Community project. **Not affiliated with or endorsed by Wefaa Robotics**, the maker of Smorphi.

![Figure-8 in simulation: Gazebo (left) and RViz (right, orange = planned path, blue = driven path)](docs/media/sim_figure8.gif)

*Figure-8 path following in the simulation (2× speed). Left: Gazebo. Right: RViz, where orange is the planned path
and blue is the odometry. The real robot runs the same nodes.*

**Tested on:** Smorphi Single with master board V2.8 (ESP32 + Adafruit Motor Shield V2), Ubuntu 22.04,
ROS 2 Humble, Gazebo Fortress. Other board revisions, Smorphi² shape-changing, LiDAR or IMU are **not supported
yet**. If you try another setup, please open an issue with what worked.

## Features

| Part | What it does |
|------|--------------|
| `firmware/smorphi_microros` | ESP32 firmware (PlatformIO): `cmd_vel` → mecanum inverse kinematics → per-wheel PI control; encoder odometry at 20 Hz; motors stop 0.5 s after the last command or when the agent is lost; status topic; optional update over Wi-Fi |
| `firmware/tests/motor_calibration` | Serial tool to check encoder wiring and measure deadband, speed curve and counts per revolution |
| `smorphi_description` | URDF/xacro model and Gazebo plugins |
| `smorphi_bringup` | Real robot: micro-ROS agent, TF, model, RViz; `link_check` for the Wi-Fi link |
| `smorphi_gazebo` | Gazebo Fortress simulation with the same topics, under `/sim` |
| `smorphi_twin` | Digital twin: the simulated robot follows the real one, both shown in one RViz |
| `smorphi_motion` | `goto_point`, `path_follower`, `shape_publisher` (line, square, circle, figure-8), `odom_test` |

```
 PC (Ubuntu 22.04, ROS 2 Humble)                         Smorphi Single (ESP32)
 ┌───────────────────────────────────────┐   Wi-Fi     ┌──────────────────────────────┐
 │ motion nodes ─ /real/cmd_vel ─┐       │   UDP 8888  │ micro-ROS client             │
 │ RViz ◄─ TF ◄─ /real/odom ◄────┼ agent ◄────────────►│ control task 50 Hz:          │
 │ Gazebo /sim/* (optional twin) │       │             │ IK → wheel PI → motors       │
 └───────────────────────────────┴───────┘             │ encoders → odometry          │
                                                       └──────────────────────────────┘
```

## Quick start

Full instructions: [docs/setup.md](docs/setup.md).

1. **Install** ROS 2 Humble, `ros-humble-ros-gz`, `ros-humble-xacro`, `ros-humble-teleop-twist-keyboard`,
   PlatformIO, and the micro-ROS agent (from source or Docker).
2. **Build the ROS packages:**
   ```bash
   mkdir -p ~/smorphi_ws/src && cd ~/smorphi_ws/src
   git clone <this repository> smorphi_single_microros
   cd ~/smorphi_ws && colcon build --symlink-install && source install/setup.bash
   ```
3. **Flash the firmware.** Copy `firmware/smorphi_microros/include/secrets.h.example` to `secrets.h`, then enter
   your 2.4 GHz Wi-Fi and your PC's IP address. Then:
   ```bash
   cd firmware/smorphi_microros && pio run -t upload   # hold BOOT at "Connecting...", press EN afterwards
   ```
4. **Run it.** Lift the wheels for the first test.
   ```bash
   ros2 launch smorphi_bringup real.launch.py          # agent + TF + RViz
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/real/cmd_vel -p speed:=0.15
   ```

Several robots? Each one gets its own name, and one command starts them all: [docs/multi_robot.md](docs/multi_robot.md).
An overhead camera or LiDAR localisation can correct the positions, also during a drive:
[external position source](docs/multi_robot.md#use-an-external-position-source).

No robot? Run the simulation: `ros2 launch smorphi_gazebo sim.launch.py`.

## Common commands

| Goal | Command |
|------|---------|
| Real robot + RViz | `ros2 launch smorphi_bringup real.launch.py` (`agent:=false` if the agent runs elsewhere) |
| Several robots | `ros2 launch smorphi_bringup fleet.launch.py robots:=smorphi1,smorphi2` |
| Simulation | `ros2 launch smorphi_gazebo sim.launch.py` (`gui:=false rviz:=false` headless) |
| Digital twin | `ros2 launch smorphi_twin twin.launch.py` |
| Motion nodes | `ros2 launch smorphi_motion motion.launch.py robot_ns:=real` (or `sim`) |
| Go to a point | RViz **2D Goal Pose**, or publish `geometry_msgs/PoseStamped` on `/real/goal_pose` |
| Drive a shape | `ros2 run smorphi_motion shape_publisher --ros-args -r __ns:=/real -p shape:=square -p size:=0.4` |
| **Stop a robot** (stays stopped) | `ros2 topic pub --once /real/stop std_msgs/msg/Bool "{data: true}"`; all robots: `/stop_all`; release with `false` |
| Cancel a goal or path | press `k` in teleop, or `ros2 topic pub --once /real/path nav_msgs/msg/Path "{}"` |
| Odometry test | `ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=straight -p distance:=1.0` |
| Link check | `ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real -p duration:=60` |

## ROS interface

| Topic | Type | Direction |
|-------|------|-----------|
| `/real/cmd_vel` | `geometry_msgs/Twist` (vx, vy, wz in the body frame) | PC → robot |
| `/real/odom` | `nav_msgs/Odometry`, frame `real/odom` → `real/base_link`, ~19 Hz | robot → PC |
| `/real/wheel_vel` | `std_msgs/Float32MultiArray`: target ×4, measured ×4 (rad/s), PWM ×4 | robot → PC |
| `/real/status` | `diagnostic_msgs/DiagnosticStatus`, 1 Hz, best effort: OK or WARN, firmware version, stop, motor errors, Wi-Fi signal, uptime | robot → PC |
| `/real/stop`, `/stop_all` | `std_msgs/Bool`: `true` stops and stays stopped, `false` releases | PC → robot |
| `/<ns>/goal_pose`, `/<ns>/path` | `PoseStamped`, `Path` (any TF frame) | → motion nodes |
| `/fleet/status` | `diagnostic_msgs/DiagnosticArray`: which robots are online, and their pose | `fleet.launch.py` → |
| `/<ns>/goal_reached`, `/<ns>/path_done` | `std_msgs/Bool` | motion nodes → |

`real` is the default robot name; a robot can be given its own ([docs/multi_robot.md](docs/multi_robot.md)).
The simulation uses the same names under `/sim`. Wheel order everywhere: W1 front-left, W2 front-right,
W3 rear-right, W4 rear-left.

## Measured performance (one robot, tiled floor, no gyro)

| Test | Result |
|------|--------|
| Wi-Fi link (robot still) | odometry 18.9 Hz, max gap 69 ms, no dropouts, message age 8 ms median |
| 1 m straight (3 runs) | distance within ~1 %; drifts left 3.7 cm on average (±1.6 cm) because of an unseen heading change of about 4° |
| 360° turn on the spot (3 runs) | turns about 3 % more than odometry reports (≈ 11° per turn) |
| Shapes (square, circle, figure-8) | odometry tracking error ≤ 2.3 cm max; the real robot returns close to the start, slightly rotated |

Odometry comes from the wheels only. Slip, and heading errors in particular, add up over time, and there is no
absolute localisation built in; you can [add your own](docs/multi_robot.md#use-an-external-position-source). A gyro or an
overhead camera are the planned next steps. How to measure your own robot:
[docs/calibration.md](docs/calibration.md).

## Documentation

- [docs/setup.md](docs/setup.md): installation, Wi-Fi, flashing, first run
- [docs/multi_robot.md](docs/multi_robot.md): naming robots and running several at once
- [docs/calibration.md](docs/calibration.md): calibrating your own robot
- [docs/troubleshooting.md](docs/troubleshooting.md): common problems

## Safety

- The motors stop 0.5 s after the last `cmd_vel`, and when the agent connection is lost.
- Speed limits are applied in the firmware and in the motion nodes. The firmware caps each robot at 0.30 m/s and
  3 rad/s by default (10 rad/s per wheel) and limits acceleration; stops and timeouts act at once.
- `/<ns>/stop` and `/stop_all` stop the robot and keep it stopped until released. They need a working Wi-Fi link, so
  they don't replace the power switch.
- Goals and paths are cancelled, and not resumed, when odometry is lost for 0.5 s, when the pose jumps (robot
  restarted), when an external position source makes a large jump, or when something else publishes on `cmd_vel`.
  Pressing `k` in teleop therefore ends a running goal.
- Run first tests with the wheels off the ground.

## Licence

[Apache-2.0](LICENSE). This project contains no code from the Wefaa Smorphi library or the roarLab examples.
Those were only used as a reference for pin numbers and kinematics.
