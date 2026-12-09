# Driving Bob with a PS4 controller

`rl/ps4_teleop.py` turns a DualShock 4 (a PS5 DualSense works too) into walker commands. It sends the same two topics on the real robot and in Webots, so you can practise in the sim first:

- `/cmd_vel` (`geometry_msgs/Twist`): forward and sideways speed in m/s, turn rate in rad/s. This is what the walking policy follows.
- `/bob_mode` (`std_msgs/String`): `walk`, `sit` or `estop`. `rl/posture.py` acts on it, in `ros_policy_node.py` (real robot) and in the Webots bridge.

## Controls

Nothing moves until you press **X** once.

| | |
| --- | --- |
| left stick | walk forward / back (0.18 / 0.12 m/s), sidestep (0.10 m/s) |
| right stick, left-right | turn (up to 1 rad/s) |
| R2, squeezed | run: the forward top speed rises to 0.35 m/s (`--run-max`) |
| **X** | stand up and walk: the sticks go live. Also leaves sit and e-stop |
| **O** | stop: he stands still and the sticks do nothing until X |
| **triangle** | sit: eases down into a crouch over 1.5 s. X stands him up again |
| **PS button** | **e-stop**: every joint freezes where it is, mid-stride or not. Only X or triangle leave it |
| options | print the pad and the current state |

The speeds are what the walkers were trained on (`env.py` `COMMAND_MIX`). For a first try on the real robot, use `--scale 0.5` to halve them all.

**When the pad goes away:** if the controller switches off, runs flat or goes out of range, or the script dies, the robot gets no more `/cmd_vel`. Both `ros_policy_node.py` and the Webots bridge treat 1 s of silence as "stop" and stand still. A mode stays as it was, so an e-stop stays an e-stop.

**When the sticks are let go:** the script sends zeros for 0.3 s and then goes quiet. In navigation mode that hands control back to the navigator a second later.

**Sit is a crouch, not lying down:** the body drops from 18.3 cm to 14.5 cm. In MuJoCo the 5.2 kg EGO Bob couldn't push himself back up off his belly by any route tried: the servos stalled at 2.45 N·m and he ended 3 to 5 cm short of standing. From the crouch he rises with 1.9 N·m at most (1.4 N·m for the LiPo Bob).

**What the e-stop does:** it freezes the joints, which is the most the software can do. The Servo 2040 keeps holding its last pulses, so the servos stay powered. To cut power, use the switch.

## Pairing the controller with the Pi (once)

On the Pi itself (over ssh is fine), not in the container:

```bash
sudo bluetoothctl
power on
agent on
default-agent
scan on
```

Hold **Share** and **PS** together for about 3 seconds, until the light bar flashes white in double blinks. A line like `[NEW] Device A4:AE:12:34:56:78 Wireless Controller` appears. Then, using that address:

```text
pair A4:AE:12:34:56:78
trust A4:AE:12:34:56:78
connect A4:AE:12:34:56:78
scan off
quit
```

`trust` is the important one: from now on, pressing **PS** wakes the pad and it reconnects to the Pi by itself, with no `bluetoothctl`.

Check it's there:

```bash
grep -A4 'Wireless Controller' /proc/bus/input/devices    # three entries: the pad, its motion sensors, its touchpad
```

If pairing keeps failing, plug the pad into the Pi with a USB cable once, unplug it, and try again. A USB cable also works for driving as it is: the script finds the pad either way.

## On the robot

Sync the code and run the walker and the controller side by side (two ssh windows):

```bash
scripts/pi_setup.sh --sync                     # on your computer: copies rl/*.py to the Pi
scripts/pi_run.sh python3 rl/ros_policy_node.py rl/policies/rocky_walk_ego.npz --open-loop
scripts/pi_run.sh python3 rl/ps4_teleop.py --scale 0.5
```

The container sees the pad because `pi_run.sh` passes `/dev` through. Outside the container, run `python3 rl/ps4_teleop.py --test` to see what the pad sends, with no ROS and no robot. If it says it has no permission, add yourself to the `input` group (`sudo usermod -aG input $USER`, then log in again).

The walker also needs the IMU node and the servo bridge running. The next section covers them.

## Bringing up the real robot

Two more programs connect ROS to the hardware:

- **`rl/imu_node.py`**: reads the BNO085 on I2C (Pi pins 3 and 5, bus 1, address 0x4A) and publishes `/imu` at 100 Hz.
- **`rl/servo2040_bridge.py`**: takes the walker's 12 joint targets and drives the Servo 2040.
  - Leg to channel: front-right is SERVO 1-3, front-left 4-6, rear-left 7-9, rear-right 10-12.
  - Pulse: 1500 µs at 0, 1000 µs per 90°.
  - It also applies each servo's direction and trim, and publishes `/joint_states`.
  - The first move after start-up runs at 0.8 rad/s, and so does the first after a pause. After that it allows up to 8 rad/s.

Rebuild the image once so it has their libraries (`scripts/pi_setup.sh`). Turn on I2C on the Pi: `sudo raspi-config` > Interface Options > I2C. Stop the slider page, because only one program can use the board at a time: `sudo systemctl stop bob-servo-ui`.

**1. IMU check.** Run `scripts/pi_run.sh python3 rl/imu_node.py --print` and tip the robot by hand:

- level: gravity reads about `0 0 -1`;
- nose down: gravity x goes positive;
- left side down: gravity y goes positive;
- turning left: gyro z goes positive.

If an axis is wrong, the chip is turned on its shelf. Say where its axes point with `--mount` (e.g. `--mount -y,x,z`, explained in the script's header).

**2. Servo directions and trims.** Do this with Bob held up off the ground, or resting on a box under his belly so the feet hang free. At power-up every servo centres, which puts the legs straight out and level.

```bash
scripts/pi_run.sh python3 rl/servo2040_bridge.py --write-calib servo_calib.json   # in ~/bob on the Pi: a file to fill in
scripts/pi_run.sh python3 rl/servo2040_bridge.py --calib servo_calib.json          # leave running
```

In a second window, send poses with `scripts/pi_run.sh ros2 topic pub --once /leg_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [...]}"`. The 12 numbers are in the walker's order: rear-right, rear-left, front-left, front-right, each hip yaw, hip pitch, knee.

- **All zeros:** every leg should be straight out and level. If one sits a little off, enter that joint's error in `trims_deg` (degrees), and restart the bridge.
- **One joint at 0.3, the rest 0:**
  - a hip pitch or a knee should swing that part of the leg *down*;
  - a hip yaw should swing the leg *counter-clockwise* seen from above.
  - If it goes the other way, set that joint's entry in `signs` to `-1`.
  - The file's `order` list says which entry is which servo.
- **The standing pose** (`[0, 0.75, 1.05]` four times): all four feet should be under him, matching the sim.

**3. Walk it**, with Bob still held up first, then on the floor. Use four windows:

```bash
scripts/pi_run.sh python3 rl/imu_node.py
scripts/pi_run.sh python3 rl/servo2040_bridge.py --calib servo_calib.json
scripts/pi_run.sh python3 rl/ros_policy_node.py rl/policies/rocky_walk_ego.npz --open-loop
scripts/pi_run.sh python3 rl/ps4_teleop.py --scale 0.5
```

Start the walker with Bob **standing, or held up**. From power-up his legs are straight out and he's on his belly, and the sim says he can't push himself up from there. The bridge moves him into the standing pose slowly, at 0.8 rad/s, which takes about 1.3 s.

## In the sim

The pad connects to your computer, and a relay in the sim container passes its commands into ROS:

```bash
scripts/start_sim.sh --policy rl/policies/rocky_walk_ego.npz --detach
scripts/sim_ros.sh python3 rl/ps4_teleop.py --relay      # leave it running
pip install pygame                                        # once
python3 rl/ps4_teleop.py --udp localhost                  # in another terminal
```

On a Mac, pair the pad in System Settings > Bluetooth (hold Share + PS until it flashes). On Windows, use Settings > Bluetooth. The relay's UDP port 8767 is published by `docker/compose.yaml`. If the container was started before this change, restart it with `scripts/start_sim.sh --stop` and start it again.

## Testing without a controller

```bash
.venv/bin/python test_ps4_teleop.py
```

The test sends fake pad events (the DS4's own button codes and axis ranges) through a pipe and checks the button logic. Then it drives both walkers in MuJoCo the way `ros_policy_node.py` drives the robot: walk, sit, stand up and walk on, then e-stop mid-stride. Last run:

| walker | walks 4 s | sits to | stands back to | walks on | e-stop |
| --- | --- | --- | --- | --- | --- |
| `rocky_walk_ego.npz` (EGO, 5.2 kg) | 0.68 m | 14.4 cm | 18.1 cm | 0.71 m | frozen, 2 cm drift |
| `rocky_walk.npz` (LiPo) | 1.22 m | 14.5 cm | 18.3 cm | 1.21 m | frozen, 1 cm drift |

He never tilted past 11°.
