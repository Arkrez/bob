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

**Still missing on the real robot:** two links between ROS and the hardware. Until they exist, the walker has nothing to read and nothing to drive, with or without the controller:

1. an IMU node publishing the BNO085 on `/imu`;
2. a servo bridge that turns `/leg_position_controller/commands` into `P` lines for the Servo 2040, with each servo's direction and trim (like `leg_mirror.py`'s `--signs` and `--offsets`, but for all 12).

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
