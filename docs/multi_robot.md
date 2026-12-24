# Several robots

All robots run the **same firmware**. Each stores its own name, Wi-Fi and calibration in its flash, where they survive
re-flashing. With a single robot you can skip this page: it is called `real` by default.

## 1. Name each robot

Flash the firmware ([setup.md](setup.md)), then connect one robot at a time over USB and open the serial monitor:
```bash
cd firmware/smorphi_microros && pio device monitor --echo      # 115200 baud, press Enter after each command
```
```
name smorphi1
ssid MyWifi
pass MyPassword
agent 192.168.1.100 8888
show
reboot
```
- `ssid`, `pass` and `agent` are only needed if they are not in `secrets.h`. All robots use the same agent address.
- Names use `a-z`, `0-9` and `_`, start with a letter, and must be **different on every robot**. Two robots with the
  same name obey the same commands and drive together. Put a label with the name on each robot.
- `help` lists all commands, `factory` forgets the saved settings.

Then check the encoder wiring on **every** robot ([calibration.md](calibration.md), step 1). Cabling can differ.

Reserve the PC's IP address in your router, so the robots always find the agent.

## 2. Start them

List the robots and where they stand in `smorphi_bringup/config/fleet.yaml`, or in your own copy:
```yaml
robots:
  smorphi1: {x: 0.0, y: 0.0, yaw: 0.0}     # metres, degrees
  smorphi2: {x: 0.0, y: 0.5, yaw: 0.0}
```
Place each robot on its mark, press **EN**, then:
```bash
ros2 launch smorphi_bringup fleet.launch.py                              # all robots in fleet.yaml
ros2 launch smorphi_bringup fleet.launch.py robots:=smorphi1,smorphi2    # some of them
ros2 launch smorphi_bringup fleet.launch.py config:=/path/to/my_fleet.yaml
```
One agent serves all robots on one port. Options: `agent:=false`, `motion:=false`, `rviz:=false`.

## 3. Talk to them

Every topic starts with the robot's name, so your program always knows who is speaking:

| Topic | Meaning |
|-------|---------|
| `/smorphi1/cmd_vel`, `/smorphi1/odom`, `/smorphi1/wheel_vel` | drive it, where it thinks it is, wheel data |
| `/smorphi1/goal_pose`, `/smorphi1/path` | send it somewhere (in frame `world`, `smorphi1/odom`, ...) |
| `/smorphi1/goal_reached`, `/smorphi1/path_done` | it arrived |
| `/smorphi1/stop` | stop this robot (`true`), release it (`false`) |
| `/smorphi1/status` | once per second: health of the robot (firmware version, stop, motor errors, Wi-Fi signal) |
| `/stop_all` | the same for every robot |
| `/fleet/status` | once per second: every robot's name, online or offline, position and speed |

TF: `world` → `smorphi1/odom` → `smorphi1/base_link`, so one lookup gives the position of one robot relative to another.

```bash
ros2 topic pub --once /smorphi2/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 0.5, y: 0.5}, orientation: {w: 1.0}}}"
ros2 topic pub --once /stop_all std_msgs/msg/Bool "{data: true}"
```
In RViz, **2D Goal Pose** goes to the first robot. Choose another one in the *Tool Properties* panel (topic).

## 4. Update over Wi-Fi

Once set up, new firmware goes to the robots without a cable. It is off until a robot has a password. Flash it by USB
once ([setup.md](setup.md)), then in the serial monitor of each robot (8 to 64 characters):
```
ota MyUpdatePassword
reboot
```
From the PC, on the same network, with the robots' IP addresses (serial line `Update over Wi-Fi ready at ...`, or your
router's list):
```bash
firmware/update_wifi.sh 192.168.1.50 192.168.1.51      # builds, asks for the password, one robot after the other
```
The password can also come from `SMORPHI_OTA_PASSWORD`. No micro-ROS agent is needed. The robot connects back to the
PC for the transfer, so the PC's firewall must allow incoming TCP connections from the robots.

- **The wheels stop** as soon as an update starts and stay stopped. The robot then restarts with the new firmware.
  If the update fails, the serial monitor says why and the old firmware carries on.
- The password check is **not encryption**: the firmware is sent in the clear, and someone listening can try to guess
  the password. Use it only on a network you trust. `ota off` and `reboot` switch it off.
- A new firmware that crashes or can't join Wi-Fi can't be repaired over Wi-Fi: connect USB and run
  `pio run -t upload` (hold **BOOT**, then press **EN**). Saved settings are kept.

## Limits

- **The robots don't see each other.** There is no collision avoidance: plan paths that keep them apart.
- Positions in `world` are only as good as the start poses plus wheel odometry, and the error grows while driving.
  Robots that must work close together need an external position source, for example an overhead camera with markers.
- If a robot restarts, its odometry starts at zero again. Put it back on its start mark.
