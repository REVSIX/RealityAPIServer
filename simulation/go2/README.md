# Robot Room Go2 simulation

The game server sends goals and named actions. A physical Go2 would execute those through its Jetson. This folder implements a local virtual counterpart. It drives 12 actuators from the same velocity and action inputs, and gets its actual motion from MuJoCo's free base and foot contacts.

## Start on Windows and WSL 2

Open the repository in Pivot Latest Preview. The checked model is the MuJoCo Menagerie `unitree_go2` directory at revision `526cc497b73413ecd990200b926be9357c6e6b26`. Make that directory available as `.go2-assets` at the repository root, including its meshes. The viewer should use Pivot's MuJoCo 4.1.0 Python.

In Ubuntu 24.04 with ROS 2 Jazzy, run from the repository root:

```bash
python3 -m pip install --target "$HOME/.cache/pivot-go2-reality-deps" -r requirements.txt
python3 -m pip install --target "$HOME/.cache/pivot-go2-physics-deps" -r simulation/go2/requirements.txt
bash simulation/go2/run.sh direct
```

Open `http://127.0.0.1:8769/dashboard/?simulation=1&port=65442`.

In Robot Room, click just to the right of **Home**, choose **Queue target**, select **Wave / Hello** then **Queue motion**, and repeat for **Heart**. Select **Run sequence**. The turquoise dot is the pose estimate, the smaller lavender dot is physics ground truth, and the trail shows the traveled route. **Show mapped cells** shows occupancy inferred from simulated lidar. **Test localization recovery** injects a bad pose into the server-side estimate. **Reset virtual robot** returns the simulator to its start state.

For Pivot, open `pivot_go2.py` in the editor, choose **Run in Embedded Viewer with arguments**, and enter `["--port","65442"]`. In **Simulation options**, choose **Follow robot root**. Plot **Go2/foot contacts**, **Go2/front left knee**, **Go2/front left knee target**, and **Go2/actual speed** under Debug. Enter `["--standalone"]` to run the physical controller inside Pivot without WSL. Edit `simulation/go2/demo.json` or pass `--plan` to change the standalone mission. If the Visual Editor shows **Editor unavailable**, switch the editor profile to bundled LazyVim and open the script there. The previous kinematic reference is still available by omitting `physics` from the WSL command and choosing a different port/domain if running both.

## Existing ROS 2 planner

```bash
bash build-go2-planner.sh /mnt/c/Users/rauna/Documents/autonomy_stack_go2
bash simulation/go2/run.sh planner
```

Open the dashboard with `port=65443` and use the same port in Pivot. The launch uses the upstream planner and follower with simulation actuation. Set `GO2_API_PORT`, `GO2_HTTP_PORT`, and `PIVOT_GO2_DOMAIN` before launch to run isolated instances side by side. The real Unitree sport transport is outside this simulator.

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

Use the localhost WebSocket JSON actions `go2_goal`, `go2_action`, `go2_plan`, and `go2_cancel`. A plan is an ordered list of `{"kind":"goal","x":2.15,"y":14}` and `{"kind":"action","name":"wave"}` steps. The endpoint also accepts `{"action":"go2_action","sport_id":1036}` for Heart. Supported actions and matching Unitree sport IDs are in `commands.py`. Gesture trajectories are authored for this simulator, with torque and range clamped to the Menagerie model. Handstand, handstand walking, and flips require separate controllers and validated landings.

The default `demo` preset has a 4 ms physics step and 120 lidar rays at 5 Hz. `--go2-preset high-fidelity` uses 2 ms and 360 rays at 10 Hz. Both use 50 Hz gait targets and 20 Hz ROS odometry. The deterministic trot uses diagonal legs, inverse kinematics with 0.213 m links, joint-space PD, and per-joint motor limits from the MJCF. The Menagerie foot geometry has friction coefficients of 0.8, 0.02 and 0.01. A detected fall stops the sequence and leaves the robot damped until reset.

Use `--go2-terrain ramp` to add an uphill/downhill test lane and `--go2-fixed-clearance` to compare it against fixed swing height. Two downward rays drive the adaptive lift separately from the room planner. Use flat terrain for the normal room mission.

## Reproduce the checks

```bash
export PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps:$HOME/.cache/pivot-go2-physics-deps"
python3 testing/check_go2_sim.py --port 65442
python3 testing/check_go2_physics.py --port 65443 --detour --capture saved_scans/go2-physics/planner-demo.mcap
```

The physics test records full state, confirms moving joints and changing contacts, checks Wave and Heart in an ordered plan and verifies that Forward jump leaves the ground and lands. It injects a bad initial estimate, verifies stopping, and exercises the ROS planner around a pillar. Use Pivot's Debug export to record an embedded-viewer run. The MCAP written by the test carries `go2/state` JSON frames with joint targets, measured positions, torques, slip and contacts.

Replay the recording in Pivot using `["--replay","saved_scans/go2-physics/planner-demo.mcap"]` as the embedded script arguments. The replay loads the Lab scene and follows the same physics positions, including the individual joints.

On the measured host, the CPU headless crawl was about 54× real time in Demo and 26× in High Fidelity before the ROS and visualization layers. Physics averaged 0.31 and 0.52 ms per 20 ms controller interval, respectively. Lidar scans averaged 0.58 and 1.32 ms. The local runtime exposed Intel graphics, and Isaac Sim was missing from the inspected Isaac Lab environment, so RTX 5090 usage, photorealistic sensor rendering and Isaac Lab rollouts are unmeasured. On the ramp, adaptive lift improved progress from 2.17 to 2.90 m in nine seconds and reduced mean stance-slip proxy from 0.60 to 0.56 m/s in the sampled lane. Both runs stayed upright.
