# Robot Room Go2 simulation

The game server sends goals and named actions. A physical Go2 would execute those through its Jetson. This folder implements a local virtual counterpart. It drives 12 actuators from the same velocity and action inputs, and gets its actual motion from MuJoCo's free base and foot contacts.

## Start on Linux or Windows with WSL 2

The simulator runs on Ubuntu 24.04 with ROS 2 Jazzy. For the Windows viewer, open this checkout in Pivot and use MuJoCo 4.1.0 in the project `.venv`. The model setup below fetches the pinned MuJoCo Menagerie Go2, including its meshes and license. It also accepts an existing complete `.go2-assets` directory.

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) first. The simulator also uses `python3-pip`, `ros-jazzy-sensor-msgs-py` and `libgl1`. From the repository root on Ubuntu or WSL, run the following commands.

```bash
bash simulation/go2/fetch-model.sh
python3 -m pip install --target "$HOME/.cache/pivot-go2-reality-deps" -r requirements.txt
python3 -m pip install --target "$HOME/.cache/pivot-go2-physics-deps" -r simulation/go2/requirements.txt
bash simulation/go2/run.sh direct
```

Open `http://127.0.0.1:8769/dashboard/?simulation=1&port=65442`.

In Robot Room, click just to the right of **Home**, choose **Queue target**, select **Wave / Hello** then **Queue motion**, and repeat for **Heart**. Select **Run sequence**. The turquoise dot is the pose estimate, the smaller lavender dot is physics ground truth, and the trail shows the traveled route. **Show mapped cells** shows occupancy inferred from simulated lidar. **Test localization recovery** injects a bad pose into the server-side estimate. **Reset virtual robot** returns the simulator to its start state.

In Pivot on Windows, open `pivot_go2.py` in the editor. Press **Ctrl+Shift+P**, choose **Run in Embedded Viewer with arguments**, and enter `["--port","65442"]`. Use the same API port as the dashboard's `port=` parameter. Launching the script with `python` in a terminal opens MuJoCo's separate window. The command palette launches it inside Pivot. Press **Ctrl+3** to show the Simulation panel, then choose **Follow robot root** in **Simulation options**.

Plot **Go2/foot contacts**, **Go2/front left knee**, **Go2/front left knee target**, and **Go2/actual speed** under Debug. Pass `["--standalone"]` in the same command palette dialog to run the physical controller inside Pivot without WSL. Edit `simulation/go2/demo.json` or pass `--plan` to change the standalone mission. If the Visual Editor shows **Editor unavailable**, switch the editor profile to bundled LazyVim and open the script there. The previous kinematic reference is still available by omitting `physics` from the WSL command and choosing a different port/domain if running both.

## Existing ROS 2 planner

With Jazzy and `python3-colcon-common-extensions` installed, fetch the public planner source pinned to the revision used by the Go2 preview. Run this from the RealityAPIServer checkout.

```bash
git clone https://github.com/jizhang-cmu/autonomy_stack_go2.git ../autonomy_stack_go2
git -C ../autonomy_stack_go2 checkout --detach 43d5f54b389b251713f0097893c30fa76c870d54
bash build-go2-planner.sh ../autonomy_stack_go2
bash simulation/go2/run.sh planner
```

Open the dashboard with `port=65443` and use the same port in Pivot. The build patches the local copy of the ROS follower's speed ramp so each acceleration step stops at the requested speed. Rerun the build before restarting planner mode if you already built the workspace. Set `GO2_API_PORT`, `GO2_HTTP_PORT`, and `PIVOT_GO2_DOMAIN` before launch to run isolated instances side by side. The real Unitree sport transport is outside this simulator.

| Topic | Type and frame | Use |
|---|---|---|
| `/way_point` | `geometry_msgs/PointStamped`, `map` | Room-scale target in the blockout's drawn X/Z, expressed as ROS X/Y |
| `/cmd_vel` | `geometry_msgs/TwistStamped`, `vehicle` | Body-frame velocity from the existing path follower |
| `/state_estimation` | `nav_msgs/Odometry`, `map` → `vehicle` | Integrated relative odometry corrected against the static map with simulated dog-height lidar |
| `/registered_scan`, `/terrain_map` | `sensor_msgs/PointCloud2`, `map` | Sensor-derived returns registered using the estimated pose and passed to the planner |
| `/reality_go2/ground_truth` | `nav_msgs/Odometry`, `map` → `ground_truth_vehicle` | Physics pose for replay and scoring |
| `/reality_go2/imu`, `/reality_go2/joint_states` | `sensor_msgs/Imu` and `JointState`, `vehicle` | Simulated orientation, angular rate, vertical acceleration, encoders and effort |

The estimator runs on the server and reuses Reality API's `WallGrid`, branch-and-bound recovery, and occupancy grid with a fixed room frame. `--go2-localizer amcl` selects the existing adaptive Monte Carlo particle filter for tracking. Both modes use dog-height rays and match against the static blockout. The live dog has a separate `Dog` pipeline that slices incoming 3D clouds, accumulates them with ICP, and aligns them to room walls through `StaticLocalizer`. The simulator publishes its own estimated odometry for the ROS planner and maintains a separate observed grid. New room discovery, loop closure, and simulated Point-LIO are separate experiments.

Run **Occlude simulated lidar** under **Test the connection** to check stale localization and the motion gate. Add `--go2-lidar-noise`, `--go2-lidar-dropout`, and `--go2-lidar-latency` after the launcher mode to simulate imperfect measurements. Seeded noise makes replay inputs reproducible.

## Commands and fidelity

Use the localhost WebSocket JSON actions `go2_goal`, `go2_action`, `go2_plan`, and `go2_cancel`. A plan is an ordered list of `{"kind":"goal","x":2.15,"y":14}` and `{"kind":"action","name":"wave"}` steps. The endpoint also accepts `{"action":"go2_action","sport_id":1036}` for Heart. Supported actions and matching Unitree sport IDs are in `commands.py`. Wave and Heart use authored trajectories.

The default `demo` preset has a 4 ms physics step and 120 lidar rays at 5 Hz. `--go2-preset high-fidelity` uses 2 ms and 360 rays at 10 Hz. Both use 50 Hz gait targets and 20 Hz ROS odometry. The trot adjusts the foot trajectory when a descending paw makes loaded contact. Wave and Heart shift the base into the three-foot support region before lifting, and Pose keeps all four feet planted. The Menagerie foot geometry has friction coefficients of 0.8, 0.02 and 0.01. A detected fall stops the sequence and leaves the robot damped until reset.

In Pivot, **Go2/commanded speed** is the accepted planner or direct request, and **Go2/gait command speed** is the filtered speed used to compute the foot targets. **Go2/actual speed** comes from the odometry stream in server mode and the current body velocity in standalone mode. **Go2/actual speed (stride average)** uses planar displacement over roughly 0.45 seconds of simulated time, which makes sustained speed easier to compare across steps.

Use `--go2-terrain ramp` to add an uphill/downhill test lane and `--go2-fixed-clearance` to compare it against fixed swing height. Two downward rays drive the adaptive lift separately from the room planner. Use flat terrain for the normal room mission.

## Pretrained policies

From the repository root in WSL, install ONNX Runtime, fetch the pinned weights, then launch the simulator in ONNX mode.

```bash
python3 -m pip install --target "$HOME/.cache/pivot-go2-physics-deps" -r simulation/go2/policy-requirements.txt
python3 -m simulation.go2.policy_assets
bash simulation/go2/run.sh planner --go2-policy onnx --go2-localizer amcl
```

The dashboard uses the same commands. The Motion menu adds **Backflip (learned)** and **Handstand walk (learned)**. To try both, queue a target near `(2.1, 14.0)`, then queue Backflip and Handstand walk. The stunts require a settled stance on clear, flat floor. Handstand walks forward along the current heading for its scripted segment and returns to standing. Use `["--port","65443"]` to mirror this launch in Pivot. For Pivot-only runs, install `policy-requirements.txt` in the Windows project `.venv` and use `["--standalone","--policy","onnx"]`. Standalone reads the same downloaded weights and accepts either learned action in `--plan` JSON.

ONNX mode uses a 2 ms solver and one calibrated damping and friction configuration for the full run. The published checkpoints are for the bare Go2. The EDU Plus with the D1‑550, extra lidar and mount still needs its own mass, inertia and validation. The game server continues to send waypoints and named actions. The learned action names have no hardware sport IDs assigned by this simulator.

The walking checkpoint comes from [FERBIN12](https://github.com/FERBIN12/go2-quadruped-locomotion-mujoco), backflip from [Robot-Nav](https://github.com/Robot-Nav/GO2_backflip), and handstand walking from [Sang-SC](https://github.com/Sang-SC/go2_quad2hand). The stunt adapters follow the published [Syswonder MuJoCo implementation](https://github.com/syswonder/robot-unitree-go2-mujoco/blob/d6e54647541fb7b048db5d9817457ee11d0e2cf9/sim/native/named_actions.py). `policy_assets.py` holds the exact revisions and SHA-256 digests. [Controller adapter license notices](POLICY-LICENSES.txt)

## First run on the 5090

On a Windows 5090 workstation, use Ubuntu 24.04 under WSL 2 for the ROS 2 simulator and the first headless training test. Install it from an administrator PowerShell with `wsl --install -d Ubuntu-24.04` if needed. Use the [Windows NVIDIA driver for CUDA in WSL](https://docs.nvidia.com/cuda/wsl-user-guide/index.html). Keep the training checkout and logs inside the Ubuntu filesystem, for example under `~/src`. Pivot can run on Windows and connect to the WSL simulator over `127.0.0.1`.

Start with [Unitree RL MJLab](https://github.com/unitreerobotics/unitree_rl_mjlab/tree/f954f6e28d214153a340e43e475853cbcc16df88) in a separate Python environment inside Ubuntu. Use a CUDA-enabled PyTorch build that supports the RTX 5090. Follow the installation instructions at that revision, then run a short GPU smoke test from the Unitree checkout. [MJLab documents preliminary WSL support](https://mujocolab.github.io/mjlab/v1.6.0/source/faq.html#does-it-work-on-windows). Use the test below before starting a longer run. If CUDA PyTorch works but MuJoCo Warp fails, native Linux is the MJLab fallback and [native Windows Isaac Lab](https://isaac-sim.github.io/IsaacLab/v2.3.1/source/setup/installation/index.html) is the alternative on this workstation.

```bash
nvidia-smi
python -c 'import torch; print(torch.cuda.get_device_name(0), torch.ones(1, device="cuda"))'
python scripts/list_envs.py
python scripts/train.py Unitree-GO2-Flat --env.scene.num-envs=256 --agent.max-iterations=50
```

The stock task is a bare-Go2 training smoke test. Save the checkpoint and exported ONNX together with the environment and deployment configuration. The Reality API adapter for the current public ONNX file expects that file's joint order, observations, action scaling and gains. Compare the exported model's contract before loading a newly trained policy. The loaded EDU Plus training task still needs the mounted D1-550, lidar, bracket and compute payload modeled.

Play the most recent stock Go2 checkpoint from the Unitree checkout.

```bash
checkpoint="$(find logs/rsl_rl/go2_velocity -type f -name 'model_*.pt' -printf '%T@ %p\n' | sort -rn | sed -n '1s/^[^ ]* //p')"
test -n "$checkpoint" && python scripts/play.py Unitree-GO2-Flat \
  --checkpoint-file "$checkpoint" --num-envs=1 --viewer=viser
```

Open the localhost address printed by Viser on the workstation. In each run, `params/env.yaml` and `params/agent.yaml` capture the effective configuration. Unitree's public Go2 MJLab tasks cover flat and rough terrain velocity tracking. The [Go2 Sport SDK](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/go2/sport/sport_client.hpp) exposes named actions such as Hello, Heart and BackFlip. The public Go2 MJLab tasks and Sport SDK do not provide the training recipes for those firmware motions.

## Reproduce the checks

```bash
export PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps:$HOME/.cache/pivot-go2-physics-deps"
python3 testing/check_go2_sim.py --port 65442
python3 testing/check_go2_physics.py --port 65443 --detour --capture saved_scans/go2-physics/planner-demo.mcap
```

The physics test records full state, confirms moving joints and changing contacts, checks Wave and Heart in an ordered plan and verifies that Forward jump leaves the ground and lands. It injects a bad initial estimate, verifies stopping, and exercises the ROS planner around a pillar. Use Pivot's Debug export to record an embedded-viewer run. The MCAP written by the test carries `go2/state` JSON frames with joint targets, measured positions, torques, slip and contacts.

With the ONNX server running, `python testing/check_go2_policies.py --port 65443 --capture saved_scans/go2-physics/onnx-mission.mcap` checks a queued waypoint, backflip and handstand walk and records their metrics.

Replay the recording in Pivot using `["--replay","saved_scans/go2-physics/planner-demo.mcap"]` as the embedded script arguments. The replay loads the Lab scene and follows the same physics positions, including the individual joints.

On the measured host, the CPU headless crawl was about 54× real time in Demo and 26× in High Fidelity before the ROS and visualization layers. Physics averaged 0.31 and 0.52 ms per 20 ms controller interval, respectively. Lidar scans averaged 0.58 and 1.32 ms. The local runtime exposed Intel graphics, and Isaac Sim was missing from the inspected Isaac Lab environment, so RTX 5090 usage, photorealistic sensor rendering and Isaac Lab rollouts are unmeasured. On the ramp, adaptive lift improved progress from 2.17 to 2.90 m in nine seconds and reduced mean stance-slip proxy from 0.60 to 0.56 m/s in the sampled lane. Both runs stayed upright.
