# Bob

Bob is a general-purpose autonomous robot: one **central identity** (his skills, memory and way of getting things done) that can be loaded into different robot bodies to complete tasks. **Rocky-Bob** is the first body, a four-legged walker. This repository holds that body, its simulators and the learned skills that drive it, built on ROS 2 Humble, MuJoCo and Webots.

[![Support Bob on Patreon](https://img.shields.io/badge/Patreon-Support%20Bob-F96854?logo=patreon&logoColor=white)](https://www.patreon.com/c/DevonBuilds)

![Rocky-Bob walking in MuJoCo](docs/images/walk.gif)

**Follow the build on Patreon: [patreon.com/c/DevonBuilds](https://www.patreon.com/c/DevonBuilds).** Build logs, renders, sim clips and the
printable files as they change.

## Where he is now (December 2026)

- **The real robot is built.** All the parts have arrived, the shell and legs are printed and all
  12 servos are wired to the Servo 2040 and calibrated on the robot (pin map and signs in `rl/servo_calib.json`,
  servo test page `rl/servo_ui.py`). The rear-left hip-yaw servo died and a replacement is on order.
- **First moves on the real legs:** `rl/sim_to_real.py` walks Bob in MuJoCo on a computer and plays the sim's
  joint targets on the real servos live (`rl/real_mirror.py` on the Pi), and the Webots bridge can do the same
  (`--mirror-all`). The full on-robot stack (IMU node, servo bridge, walker and PS4 pad) starts with one command,
  `scripts/pi_walk.sh`. A learned policy hasn't walked him on the floor yet.
- **PS4 controller:** walk, run, turn, sit and e-stop from a DualShock 4, in the sim and on the robot
  ([`rl/PS4_CONTROLLER.md`](rl/PS4_CONTROLLER.md)).
- **Stronger hip-yaw joint:** a small finite-element stress test (`cad/rocky_bob/fea/`) found the stock coxa
  cracking point (15 MPa every step, 45 MPa in a fall). Coxa v2 drops that to about 2 / 6 MPa and fits the
  original hip pod; it is now the coxa in `cad/rocky_bob/stl/`. Two stronger hip-pitch (knee-side) options are
  designed and waiting for a pick ([`cad/rocky_bob/variants/`](cad/rocky_bob/variants/README.md)).
- **Strafing and walking backward:** a new walker (`rl/policies/strafe_w5_140M.npz`) beats the default on every
  movement test (backward 138%, crab left/right 137% / 103% of command). It's being compared before it becomes the
  default.
- **Power:** a 3S 2200 mAh LiPo in the shell. Running him off an EGO 56 V tool pack is on hold
  ([`cad/rocky_bob/docs/EGO_POWER.md`](cad/rocky_bob/docs/EGO_POWER.md)).

## Rocky-Bob

A low-poly boulder on four 3-joint legs, styled after Rocky from *Project Hail Mary*, with a lidar "top hat" and a mustache to match. The top lifts off like a crab's shell to reach the electronics.

| Part | What it is |
| --- | --- |
| Brain | Raspberry Pi 5 |
| Servo driver | Pimoroni Servo 2040 |
| Joints | 12 HobbyPark 25 kg coreless servos (3 per leg) |
| Sensors | Camera, lidar, floor ToF imager, IMU, four foot force sensors; see [Sensors](#sensors) |

## Sensors

Everything Bob can sense on the real robot. All of it has arrived (`cad/rocky_bob/PARTS.md`).

| Sensor | Part | Where | Connects to | What uses it | In the sim |
| --- | --- | --- | --- | --- | --- |
| Camera | Raspberry Pi Camera Module 3 | Nose, behind a flat window, 70 mm up | Pi 5 camera port (22-to-15 pin cable) | Finding targets (`rl/camera_target_node.py`), motorcycle spotting (`vision/`) | MuJoCo camera model (`rl/camera.py`), Webots camera |
| Lidar | Slamtec RPLIDAR C1, 360° | Top of the lid ("top hat"), scan plane ~36 cm off the floor when standing | Pi 5 USB, through its USB adapter | Navigator obstacle avoidance and safety layer | MuJoCo `lidar` site, Webots `Lidar` |
| Floor depth | SparkFun Qwiic Mini ToF Imager, VL53L5CX, 8 × 8 zones | Chamfer under the nose, tilted 24° down | Pi 5 I²C (Qwiic cable) | Planner step and ledge detection; one experimental walker | MuJoCo 64 rays (`rl/tof.py`), Webots `RangeFinder` |
| IMU | BNO085, 9-axis (gyro, accelerometer, magnetometer) | Shelf on the divider beside the Servo 2040 | Pi 5 I²C | Walking policy balance (gravity direction and gyro); undoing body tilt for the floor sensor | MuJoCo `imu` site: orientation, gyro, accelerometer |
| Foot force | FSR402, one under each TPU foot (4) | Feet | Servo 2040 sensor headers, each through a 10 kΩ divider | Nothing yet | Webots `legN_foot` touch sensors only; not in MuJoCo or any policy |
| Servo power | Servo 2040's built-in current and voltage monitoring | Servo 2040 | Built in | Nothing yet | Not simulated |

**What he can't sense:**

- **Joint angles.** The 25 kg PWM servos take a target angle but never report where they are. The sim's walking policy reads all 12 joint angles anyway, so on the real robot `rl/ros_policy_node.py --open-loop` feeds back its own last commands instead. Getting real angles means feedback servos or a sensor per joint.
- **Battery level.** The LiPo voltage alarm only beeps; nothing reports it to the Pi.

## Printed parts

![Printed parts](docs/images/parts_sheet.jpg)

The CAD is in `cad/rocky_bob/` (CadQuery: `build.py` regenerates the STL/STEP files, the URDF and the Webots robot).
The printable files are in [`cad/rocky_bob/stl/`](cad/rocky_bob/stl): the four `rock_base_*` pieces, `rock_lid` and
`mustache` once each, and `hip_pod`, `coxa` (v2), `femur`, `tibia` and `foot` (TPU) four times each. Screws never
thread into plastic: every bolt goes into a nut or a heat-set insert. See
[`cad/rocky_bob/README.md`](cad/rocky_bob/README.md) and the parts list, [`PARTS.md`](cad/rocky_bob/PARTS.md).
`cad/rocky_bob/render_studio.py` redraws the part renders.

### What he can do (in simulation)

- **Walk, turn and run** with a learned walking policy: about 0.3 m/s, turning on the spot at about 0.8 rad/s.
- **Climb stairs** of 2-5 cm (88% of the stair test). He's training on 6-10 cm steps and 12-30 cm ledges, but can't do those yet.
- **Get back up** after falling on his back or side (83% of falls), gently on the lidar.
- **Navigate** to a target he spots with his camera, round walls and boxes with the lidar, searching when it's out of sight.
- **Chase mode**: a second Bob collects prizes while the first hunts him.

| Webots arena | Climbing the 3 cm stairs | At the 10 cm stairs (still learning) |
| --- | --- | --- |
| ![Webots arena](docs/images/webots_arena.jpg) | ![Stairs](docs/images/webots_stairs.jpg) | ![Tall stairs](docs/images/webots_tall_stairs.jpg) |

The skills are trained with reinforcement learning (PPO) in MuJoCo, on rough terrain, stairs and ledges like this:

| Rough training terrain | A flight of 4 cm stairs |
| --- | --- |
| ![MuJoCo rough terrain](docs/images/mujoco_rough.jpg) | ![MuJoCo stairs](docs/images/mujoco_stairs.jpg) |

How the training works and the scores are in [`rl/README.md`](rl/README.md); the policies in use are listed in
[`rl/policies/README.md`](rl/policies/README.md). `rl/patreon_shots.py` and `rl/cinematic.py` render the MuJoCo
stills and clips.

## Bob's vision

Recognition belongs to Bob rather than to one body, so it lives in [`vision/`](vision/README.md): any
body with a camera hands it frames. So far he spots **motorcycles** and guesses their **brand**,
including how likely each one is to be a **Kawasaki** (right about 3 times in 4 so far). Finding the chain
and sprockets comes next, trained on photos of real bikes.

## Quick start: simulation

You need Docker Desktop and Webots R2025a. Then, from the repo root:

```bash
scripts/start_sim.sh --nav planner
```

The script starts Docker if needed, opens Webots with the Rocky-Bob world, builds and starts the `bob-sim` ROS 2 container (the first run takes a while), and connects the bridge to the 12 motors. With `--nav planner` Bob walks to the orange target post: drag it around in Webots.

**Demos:** click the Webots 3D view and press **1** tour, **2** stairs, **3** flip, **4** walls, **5** tall stairs, **6** ledge, **0** all, **S** stop. Or run `scripts/demo.sh`.

Other options:

- `--world chase` opens chase mode (a second Bob), then press **7**.
- `--policy rl/policies/rocky_walk.npz` runs just the walker: drive it with `/cmd_vel`.
- `--stop` shuts the container down.

ROS commands run inside the container with `scripts/sim_ros.sh`, for example `scripts/sim_ros.sh ros2 topic echo /nav/status`. To train more on this machine: `scripts/train_more.sh --hours 3` (`--status` to check, `--stop` to finish early).

The Docker setup lives in `docker/`. The colcon build is kept in a Docker volume, so the repo's `build/` and `install/` folders are left alone.

Images: `cad/rocky_bob/render_studio.py` redraws the part renders and `rl/patreon_shots.py` the MuJoCo stills and clips. The Webots ones come from the bridge's `/screenshot` topic (`path;eye x,y,z;look-at x,y,z`).

## Running on Windows

Everything runs on Windows 10/11 too: Webots and MuJoCo natively, ROS 2 in Docker Desktop. Docker runs the x86 sim image natively there, where the Mac emulates it. In PowerShell:

```powershell
git clone https://github.com/Arkrez/bob.git
cd bob
powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1
```

`setup_windows.ps1` installs Git, Python 3.12, Docker Desktop and Webots R2025a with `winget` if they're missing. It then sets up `rl\.venv` from `rl/requirements.txt` and builds the sim container. If Docker Desktop asks you to enable WSL 2, restart or sign in, do that and run the script again. If Windows Firewall asks about Webots, allow it on private networks: the container connects to it.

Then use the PowerShell twins of the Mac scripts (run each with `powershell -ExecutionPolicy Bypass -File`, or allow local scripts once with `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`):

| | macOS / Linux | Windows |
| --- | --- | --- |
| start the sim (planner navigation) | `scripts/start_sim.sh --nav planner` | `scripts\start_sim.ps1 -Nav planner` |
| stop it | `scripts/start_sim.sh --stop` | `scripts\start_sim.ps1 -Stop` |
| ROS commands in the container | `scripts/sim_ros.sh ros2 topic list` | `scripts\sim_ros.ps1 ros2 topic list` |
| demos | `scripts/demo.sh` | `scripts\demo.ps1` |
| train more | `scripts/train_more.sh --hours 3` | `scripts\train_more.ps1 -Hours 3` |
| MuJoCo viewer | `rl/.venv/bin/mjpython rl/watch.py ...` | `rl\.venv\Scripts\python rl\watch.py ...` |

On a fresh clone, training starts from the walkers in `rl/policies/`. The training state (`rl/runs/`, champions and checkpoints) stays on the machine that made it.

## Repository map

| Folder | What's in it |
| --- | --- |
| `cad/rocky_bob/` | CadQuery CAD, printable STL/STEP, parts list, FEA stress test, joint variants, print queue for the printers |
| `rl/` | MuJoCo environment, training, policies, the ROS policy node, PS4 teleop, IMU node, Servo 2040 bridge, sim-to-real mirror |
| `firmware/servo2040/` | MicroPython for the Servo 2040 (12 servos, pins 1–12 as printed on the board) |
| `scripts/` | Start the sim (Mac/Linux and Windows), demos, training, and Pi setup / walking |
| `docker/` | The ROS 2 Humble sim container |
| `webots_quadruped/controllers/` | The Webots ↔ ROS 2 bridge that runs the policies in Webots |
| `src/` | ROS 2 packages the sim container builds (`quadruped_control` and `bob_description`) |
| `vision/` | Bob's recognition skills (camera) |

## Support the project

Bob is a one-person project. If you'd like to see him walk off the bench, you can back him on
[Patreon](https://www.patreon.com/c/DevonBuilds).
