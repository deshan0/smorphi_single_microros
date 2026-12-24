# Calibrating your Smorphi Single

All robots of the same model and board revision (V2.8) use the same motors, gearboxes, encoders and dimensions, so
the values in `firmware/smorphi_microros/include/config.h` are a good start. Cabling and motor wear differ,
though. Do step 1 on every robot; the other steps are optional.

| Step | Needed? | Time |
|------|---------|------|
| 1. Encoder wiring and wheel directions | **Yes** | 5 min |
| 2. Deadband and speed curve | Recommended | 5 min |
| 3. Counts per revolution | Only if distances are off | 10 min |
| 4. Floor tests: distance, drift, turn rate | Recommended | 20 min |

## The calibration tool

`firmware/tests/motor_calibration` is a separate PlatformIO project. It has a serial menu and no Wi-Fi. It reads
the same `config.h` and the settings saved on the robot, so whatever it confirms is what the main firmware uses.

```bash
cd firmware/tests/motor_calibration
pio run -t upload            # hold BOOT at "Connecting...", press EN after SUCCESS
pio device monitor           # 115200 baud; type a command + Enter
```
**Lift the robot so all four wheels spin freely.** Any key aborts a running test and stops the motors.

| Command | Test |
|---------|------|
| `e` | live encoder counts; turn the wheels by hand |
| `d` | each wheel forward at PWM 80 for 1 s, in order W1 → W4 |
| `b` | deadband: PWM ramp up and down, all wheels, both directions |
| `c` | speed curve: PWM 30 → 255, CSV output |
| `r1` … `r4` | 10-revolution test for one wheel |
| `a` | `d`, `b` and `c` in a row |
| `s` | stop all motors |

Wheel order everywhere: **W1 front-left, W2 front-right, W3 rear-right, W4 rear-left** (motor ports 1–4).

## 1. Encoder wiring and wheel directions

1. Run `e`, then turn each wheel by hand in its **forward** direction (the direction that would drive the robot
   forward). Only that wheel's count should change, and it should **increase**.
   - Another wheel's count changes: the encoder cables are swapped. Swap the cables, or save this robot's pins:
     `enc <wheel 1-4> <A> <B> <sign>`, then `reboot`. If `enc` warns that a pin is used twice, the motors stay off until it is fixed.
   - The count decreases: flip that wheel's sign (the last number of the `enc` command).
   - Nothing changes: check the cable. `show` lists the pins in use. The default is Wefaa's
     wiring, with the front-left encoder on UART2 (GPIO 16/17). If yours is on SENSOR 1 (GPIO 4/5): `enc 1 4 5 -1`.
2. Run `d`. Each wheel should spin **forward** in turn, W1 → W4, and its count should increase.
   - Wrong wheel: fix `MOTOR_PORT`.
   - Spins backward: swap that motor's two wires on the motor shield. The firmware has no motor sign setting, so
     encoder and motor directions are fixed separately.

## 2. Deadband and speed curve

Run `b` and `c` with a charged battery, then copy the output for reference (see `docs/calibration/` for ours).
Compare with `config.h`:

| Value | Ours | Meaning |
|-------|------|---------|
| `MOTOR_PWM_START` | 70 | lowest PWM that starts **every** wheel from rest (take the largest start value + a little) |
| `MOTOR_PWM_MIN_RUN` | 26 | lowest PWM that keeps every wheel turning |
| `MOTOR_PWM_PER_RAD`, `MOTOR_PWM_OFFSET` | 23.0, 11 | straight-line fit: PWM ≈ slope · ω + offset (feed-forward) |
| `MAX_WHEEL_RAD_S` | 10.0 | a little below the speed at PWM 255 |

Small differences (a few %) don't matter, because the per-wheel PI controller corrects them. Only change the
values if yours are clearly different, for example a wheel that doesn't start at PWM 70.

## 3. Counts per revolution

`COUNTS_PER_REV` = 1093 (4× quadrature of the 273-line encoder). To check: mark a wheel, run `r1` (or `r2` …),
and see whether the wheel turned exactly 10 times. If not, save the better value for this robot:
`counts <value>`, then `reboot`. Only needed if step 4 shows a distance error of more than a few %.

## 4. Floor tests

Flash the main firmware, start `real.launch.py`, and use `odom_test`. It drives a move using odometry, then prints
what odometry thinks happened. You measure what really happened with tape marks on the floor.

```bash
ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=straight -p distance:=1.0 \
     -p log_file:=~/smorphi_test.csv -p note:="run 1"
ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=rotate -p angle_deg:=360
ros2 run smorphi_motion odom_test --ros-args -r __ns:=/real -p test:=strafe -p distance:=0.5
```
Do 3 runs of each and use the average. A tiled or uneven floor adds random slip, which no setting removes.

**Distance (straight).** If the robot really covers D_real while odometry says D_odom, scale `WHEEL_RADIUS` by
D_real / D_odom. Ours: within 1 %, no change.

**Left/right drift (straight).** If the robot ends up offset sideways by y over a length L, its heading changed by
about **2·y / L** rad without odometry seeing it. One side's wheels cover more ground than the other's. Ours:
3.7 cm left per metre (≈ 4°), so the right side covers about 1.4 % more. To correct it, connect over USB serial and set
`trim` = 0.1 · 2 · y / L² (metres, y positive to the left; for ours 0.1 · 2 · 0.037 / 1.0² ≈ `trim 0.0074`), then `reboot` and
repeat the test. It only corrects the steady part; a gyro fixes it properly.

**Turn rate (rotate).** Lay tape along the robot's side, run a 360° turn, and measure the real angle θ_real, for
example from how far the front and rear wheels end up from the tape. Then the effective value of
`HALF_LX + HALF_LY` is (0.035 + 0.065) · θ_odom / θ_real. Ours turned about 3 % too far, which gives ≈ 0.097 m
instead of 0.100 m. To apply it: `track 0.097`, then `reboot`.

**Speed and acceleration limits.** The firmware limits every `cmd_vel`. Change them per robot over serial, then
`reboot`: `speed <m/s>` (default 0.30, 0.05–0.40), `turn <rad/s>` (default 3.0, 0.2–4.0) and `accel <m/s^2>`
(default 0.6, 0.1–5; slowing down may use twice this). Lower `accel` if wheels slip when starting. Stops, a lost agent
and the 0.5 s timeout are never ramped. Below 0.7 rad/s (about 2 cm/s) a wheel can't turn steadily, so it moves in
short bursts that give the right average speed.

**Link.** `ros2 run smorphi_bringup link_check --ros-args -r __ns:=/real -p duration:=60` reports the odometry rate,
gaps and message age. Add `-p probe:=true`, with the wheels lifted, to measure command latency and check the 0.5 s
stop.
