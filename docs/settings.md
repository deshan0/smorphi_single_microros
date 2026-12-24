# Robot settings and Wi-Fi updates

Every robot stores its own settings. They survive re-flashing, so all robots can run the same firmware.

## Change a setting

Connect the robot by USB and open the serial monitor (close it with Ctrl+C before you flash):
```bash
cd firmware/smorphi_microros && pio device monitor --echo     # 115200 baud
```
Type a command, press Enter, then type `reboot` to apply it. `show` prints the current settings, `help` the list.

| Command | Meaning | Default |
|---------|---------|---------|
| `name smorphi1` | robot name, used in all topics: `/smorphi1/cmd_vel` ... (`a-z 0-9 _`) | `real` |
| `ssid MyWifi`, `pass MyPassword` | 2.4 GHz Wi-Fi | from `secrets.h` |
| `agent 192.168.1.100 8888` | IP address and port of the PC running the micro-ROS agent | from `secrets.h` |
| `ota MyUpdatePassword` | allow updates over Wi-Fi with this password (8 to 64 characters); `ota off` | off |
| `enc 1 4 5 -1` | encoder pins and sign of a wheel (1 FL, 2 FR, 3 RR, 4 RL), see [calibration.md](calibration.md) | Wefaa wiring |
| `speed 0.30` | top speed, 0.05 to 0.40 m/s | 0.30 |
| `turn 3.0` | top turn rate, 0.2 to 4.0 rad/s | 3.0 |
| `accel 0.6` | acceleration limit, 0.1 to 5 m/s²; slowing down may use twice this | 0.6 |
| `counts`, `trim`, `track` | calibration of distance, drift and turning, see [calibration.md](calibration.md) | 1093, 0, 0.100 |
| `factory` | forget all saved settings | |

## Update over Wi-Fi

After the first flash by USB, new firmware can go to the robot without a cable or buttons.

**1. Set a password, once per robot.** Updates are off until you do. In the serial monitor:
```
ota MyUpdatePassword
reboot
```
The robot then prints its address: `Update over Wi-Fi ready at 192.168.1.50`.

**2. Upload from the PC**, on the same network, with one or more addresses:
```bash
firmware/update_wifi.sh 192.168.1.50 192.168.1.51
```
It builds the firmware, asks for the password and updates the robots one after the other (about 15 s each). No
micro-ROS agent is needed. For scripts, the password can come from the variable `SMORPHI_OTA_PASSWORD`.

**Good to know**
- **The wheels stop** as soon as an update starts. Afterwards the robot restarts by itself and keeps its settings.
- With a wrong password nothing happens. If the upload is cut off, the old firmware carries on.
- To change the password, set a new one with `ota`. Forgotten it? Do the same; USB access is all you need.
- The password check is **not encryption**: the firmware is sent in the clear, and someone listening can try to guess
  the password. Choose a long one, and use this only on a network you trust.
- The robot connects back to the PC, so the PC's firewall must allow incoming TCP connections from it.
- A new firmware that crashes or can't join the Wi-Fi has to be repaired by USB: `pio run -t upload`
  ([setup.md](setup.md), step 6).
