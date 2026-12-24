# Troubleshooting

## Flashing

| Symptom | Fix |
|---------|-----|
| Upload stalls at `Connecting.....` | Hold **BOOT** until writing starts. The board's auto-reset is unreliable. |
| Upload finished, but the robot does nothing | Press **EN** (reset) after every upload. |
| `could not open port /dev/ttyUSB0` | A serial monitor is still open: close `pio device monitor` (or any other program using the port). Check that your user is in the `dialout` group. |
| Build fails in the micro-ROS library step | Keep the pinned versions in `platformio.ini`: `espressif32@6.9.0`. Newer platform versions break the `micro_ros_platformio` build script. Delete `.pio/` and build again. |
| Wi-Fi update: `No response from the ESP` | Updates are off (`show` prints `ota (off)`), the address is wrong, or the robot is on another network. See [settings.md](settings.md#update-over-wi-fi). |
| Wi-Fi update: `Authentication Failed` | Wrong password. Set a new one over USB with `ota <password>`, then `reboot`. |
| Wi-Fi update: `No response from device` after `Authenticating...OK` | The PC's firewall blocks the robot's incoming connection. |

## Robot doesn't connect

Check the serial output (`pio device monitor`, 115200 baud).

| Serial output | Cause / fix |
|---------------|-------------|
| `Wi-Fi '...' not connected, trying again` | Wrong SSID or password, or a 5 GHz network. The ESP32 only works on **2.4 GHz**. |
| `Wi-Fi connected, waiting for micro-ROS agent...` forever | The agent isn't running, or `AGENT_IP` is wrong. It must be your PC's current IP, **comma-separated** (`192, 168, 1, 100`). Check `AGENT_PORT` against the agent's `--port`, and check that the firewall allows UDP 8888. |
| `ERROR: motor shield (PCA9685 @ 0x60) not found` | The motor shield isn't detected on I2C: check that it is seated and powered. |
| `No Wi-Fi configured` | Set `ssid`, `pass` and `agent` over serial, then `reboot` ([multi_robot.md](multi_robot.md)). |
| `WARNING: ... failed motor writes (I2C)` | The motor board didn't answer. The firmware keeps retrying. Check the battery and the board connectors. |
| `Agent lost: motors stopped` | Wi-Fi dropped or the agent stopped. The robot reconnects by itself when the agent is back. |

The PC's IP can change (DHCP). If it does, send `agent <new ip>` and `reboot` over USB serial, or better, reserve the IP in your router.

## ROS side

| Symptom | Fix |
|---------|-----|
| `permission denied ... docker.sock` | Your user was just added to the `docker` group: log out and back in (or run `newgrp docker`). |
| `micro_ros_agent` package not found | Source the agent workspace: `source ~/microros_ws/install/local_setup.bash`. Or use the Docker agent and `agent:=false`. |
| Topics appear slowly, or `ros2 topic list` differs between calls | Slow DDS discovery over Wi-Fi. Use `ros2 topic list --no-daemon`; give nodes a few seconds. Setting `ROS_LOCALHOST_ONLY=1` in all PC terminals may help (the robot link isn't affected; not yet tested). |
| `/real/odom` exists but no data | Odometry is a reliable publisher; use the default QoS (`ros2 topic echo /real/odom`). Check that the firmware printed `Agent connected`. |
| Robot jerks or stops while using teleop | `teleop_twist_keyboard` sends one message per key press, and the firmware stops 0.5 s after the last one. **Hold** the key. `xset r rate 250 30` makes key repeat start faster. |
| Simulation nodes appear under `/real` | You are mixing launch files: use the provided launch files, which keep each namespace separate. |
| Twin: the simulated robot doesn't follow | Don't publish to `/sim/cmd_vel` yourself while `twin.launch.py` runs. |

## Motion and odometry

| Symptom | Cause / fix |
|---------|-------------|
| One wheel spins faster than the others, its speed in `/<ns>/wheel_vel` stays 0 | Its encoder isn't read. Front-left wheel: the cable is probably on SENSOR 1. Type `enc 1 4 5 -1`, then `reboot`, in the serial monitor. Other wheels: check the cable, then [calibration.md](calibration.md) step 1. |
| The model in RViz moves differently from the real robot | Encoder sign or wiring: see [calibration.md](calibration.md) step 1. |
| The robot drifts sideways on long straight runs | Unseen heading change (one side's wheels slip or grip differently). See calibration.md step 4; a gyro is the real fix. |
| Shapes end slightly rotated | The robot turns a few % more or less than odometry reports. See calibration.md, *Turn rate*. |
| A goal or path is cancelled | Read the `Cancelled: ...` line of the motion launch: odometry was lost, the robot restarted, something else published on `cmd_vel`, or a stop is active. Send the goal again. |
| Goals are ignored (`Stop is active`) | Release it: publish `false` on `/<ns>/stop` or `/stop_all`, whichever was used. |
| Robot doesn't react to `cmd_vel`, but odometry works | A stop is still active on the robot: release it as above, or press EN. |
| Two robots drive together | They have the same name. `/fleet/status` reports it; see [multi_robot.md](multi_robot.md). |
| Robot position resets | Odometry starts at zero when the firmware starts (power-on or EN). Moving the robot by hand isn't detected. |
| A wheel doesn't start at low speed | Raise `MOTOR_PWM_START` in `config.h` (calibration step 2). A low battery makes this worse. |
| Robot doesn't move in Gazebo after a while | `cmd_vel_watchdog` applies the same 0.5 s timeout as the firmware: send commands continuously. |
