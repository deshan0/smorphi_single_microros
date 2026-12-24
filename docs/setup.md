# Setup

From a fresh Ubuntu 22.04 PC to a Smorphi Single driven from ROS 2. Expect about an hour, most of it spent
downloading.

## 1. What you need

- Smorphi Single with master board **V2.8** (ESP32 + Adafruit Motor Shield V2) and a charged battery
- USB cable for the ESP32 (for the first flash and the settings; the robot runs over Wi-Fi)
- A **2.4 GHz** Wi-Fi network shared by the PC and the robot (the ESP32 can't use 5 GHz)
- Ubuntu 22.04 PC

## 2. ROS 2 and packages

Install ROS 2 Humble (desktop) as described in the [official guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html), then:

```bash
sudo apt install ros-humble-ros-gz ros-humble-xacro ros-humble-robot-state-publisher \
                 ros-humble-teleop-twist-keyboard python3-colcon-common-extensions
```

`ros-humble-ros-gz` brings Gazebo Fortress, which is only needed for the simulation and the twin.

## 3. micro-ROS agent

The agent runs on the PC and relays between the robot (UDP) and ROS 2. Pick one option.

**A. Build from source** (what `real.launch.py` starts by default):
```bash
mkdir -p ~/microros_ws/src && cd ~/microros_ws
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
source /opt/ros/humble/setup.bash
sudo rosdep init 2>/dev/null; rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh && ros2 run micro_ros_setup build_agent.sh
```
In every terminal that launches the robot, run `source ~/microros_ws/install/local_setup.bash`.

**B. Docker** (nothing to build; start it yourself and launch with `agent:=false`):
```bash
sudo apt install -y docker.io && sudo usermod -aG docker $USER   # once; then log out and back in
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888
```
In a second terminal: `ros2 launch smorphi_bringup real.launch.py agent:=false`. `--net=host` is required so the
robot can reach the agent on UDP 8888. Tested: odometry arrives on the PC at ~18 Hz, the same as with option A.

## 4. This repository

```bash
mkdir -p ~/smorphi_ws/src && cd ~/smorphi_ws/src
git clone https://github.com/deshan0/smorphi_single_microros.git
cd ~/smorphi_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install
```
Each new terminal needs:
```bash
source /opt/ros/humble/setup.bash
source ~/microros_ws/install/local_setup.bash   # option A only
source ~/smorphi_ws/install/setup.bash
```

## 5. PlatformIO

Install PlatformIO Core (`pio`), either with the VS Code PlatformIO extension or by running:
```bash
curl -fsSL -o /tmp/get-platformio.py https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py
python3 /tmp/get-platformio.py      # pio is then ~/.platformio/penv/bin/pio
```
Allow your user to access the serial port: `sudo usermod -aG dialout $USER`, then log out and back in.

## 6. Configure and flash the firmware

```bash
cd ~/smorphi_ws/src/smorphi_single_microros/firmware/smorphi_microros
cp include/secrets.h.example include/secrets.h
```
Edit `include/secrets.h`:
```c
#define WIFI_SSID      "your-ssid"
#define WIFI_PASSWORD  "your-password"
#define AGENT_IP       192, 168, 1, 100   // your PC's IP: COMMAS, not dots
#define AGENT_PORT     8888
```
Find the PC's IP with `ip -4 addr` (on the interface connected to the same Wi-Fi). `secrets.h` is git-ignored.

These values are only defaults. You can also leave `secrets.h` out and set everything on the robot over USB
(see [settings.md](settings.md)); values saved on the robot win over `secrets.h`.

Before the first flash, check the wiring with the calibration tool ([calibration.md](calibration.md)). Then:
```bash
pio run -t upload
```
- If the upload stalls at `Connecting...`, **hold the BOOT button** until it starts writing.
- After `SUCCESS`, **press EN** (reset). Auto-reset is not reliable on this board.
- The first build downloads and compiles micro-ROS. This takes several minutes.
- Later updates can go over Wi-Fi, without cable or buttons: set a password once with `ota <password>`, see
  [settings.md](settings.md#update-over-wi-fi).

Check the serial output (`pio device monitor`, 115200 baud; close it before the next upload):
```
Smorphi micro-ROS firmware 0.2.0, robot 'real' (type 'help' for settings)
Wi-Fi connected (192.168.1.50), waiting for micro-ROS agent...
Agent connected: /real/cmd_vel, /real/odom, /real/wheel_vel
```

## 7. First run (wheels lifted)

```bash
ros2 launch smorphi_bringup real.launch.py
```
RViz shows the model at `real/odom`. In a second terminal:
```bash
ros2 topic hz /real/odom          # ~19 Hz
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/real/cmd_vel -p speed:=0.15 -p turn:=0.8
```
Hold `i`: all four wheels should turn forward. Hold `j`: the robot turns left (anticlockwise). With Shift (`J`, `L`)
it moves sideways. If one wheel turns the wrong way, or the model in RViz moves the wrong way, go to
[calibration.md](calibration.md).

**If the front-left wheel spins faster than the others**, its encoder is probably plugged into SENSOR 1 (both of our
robots are wired like this). No rewiring needed: connect USB, open `pio device monitor --echo`, and type
`enc 1 4 5 -1`, then `reboot`. The robot remembers it.

Then put the robot on the floor and try the motion nodes:
```bash
ros2 launch smorphi_motion motion.launch.py robot_ns:=real
ros2 run smorphi_motion shape_publisher --ros-args -r __ns:=/real -p shape:=square -p size:=0.4
```

## 8. Simulation and digital twin

```bash
ros2 launch smorphi_gazebo sim.launch.py                 # simulated robot under /sim
ros2 launch smorphi_motion motion.launch.py robot_ns:=sim
ros2 launch smorphi_twin twin.launch.py                  # real robot + a simulated copy that follows it
```
In twin mode, don't command `/sim/cmd_vel` yourself, because `twin_node` owns it. The twin follows the real robot's
odometry, so slip on the real floor is not reproduced in the simulation.

## 9. Several robots or a shared network

- Several robots: [multi_robot.md](multi_robot.md).
- To keep your ROS traffic separate from others on the same network, set the same `ROS_DOMAIN_ID` in all your
  terminals. The ESP32 ↔ agent link uses UDP port `AGENT_PORT` and is not affected.
