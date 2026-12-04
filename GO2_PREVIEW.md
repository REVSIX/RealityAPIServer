# Go2 simulation handoff

For the articulated MuJoCo simulator, waypoint sequences and Pivot standalone mode, see
[Robot Room Go2 simulation](simulation/go2/README.md). The steps below remain the kinematic reference.

Use the Reality API preview checkout at `C:\Users\rauna\Documents\RealityAPI-Go2-Preview`. The dashboard, ROS bridge, kinematic simulator, and Windows-side Pivot adapter are in this checkout. The ROS bridge and planner run in Ubuntu 24.04 under WSL 2. The Pivot adapter runs with Pivot’s Windows Python.

## Review order

1. [Pivot PR #20](https://github.com/REVSIX/Pivot/pull/20) covers Explorer context menus and folder selection. Open `model/Coach.java`, select `service`, and use **Command palette → New Folder**. Enter a new name such as `review-tests`. Confirm the folder appears under `service` and `Coach.java` stays open. Right-click the file and folder to check their distinct menus.
2. [Pivot PR #21](https://github.com/REVSIX/Pivot/pull/21) adds the follow camera. Run `pivot_go2.py` in Latest Preview. In **Simulation options**, choose **Follow robot root**. Enable the four `Go2/` channels with **Select channels**.
3. [Pivot PR #22](https://github.com/REVSIX/Pivot/pull/22) upgrades the dependencies. Verify MuJoCo reports 4.1.0 in the Go2 run and that Export MCAP works. The Preview capture was read back with indexed MCAP and contained all five Go2 signals, including the connection flag.

The installed release and Latest Preview use distinct launchers and profiles. Review in **Pivot Latest Preview**. Keep the 0.5.0 version bump, tag, and release for after the user's approval.

## Start the quick demo

Windows can open [the local dashboard](http://127.0.0.1:8769/dashboard/?simulation=1&port=65442) when both services are running. Run these in two Ubuntu-24.04 WSL terminals. The Windows host connects through WSL’s localhost forwarding.

```bash
cd /mnt/c/Users/rauna/Documents/RealityAPI-Go2-Preview
/usr/bin/python3 -m pip install --target "$HOME/.cache/pivot-go2-reality-deps" -r requirements.txt
bash run-go2-preview.sh direct 65442
```

```bash
cd /mnt/c/Users/rauna/Documents/RealityAPI-Go2-Preview
/usr/bin/python3 -m http.server 8769 --bind 127.0.0.1
```

1. Click or drag the target on clear floor near Home and select **Send goal**. The path comes from ROS odometry. Confirm the dog moves and eventually reports **arrived** for a clear straight path.
2. Select **Home** and send it, or enter `go home` in **Text goal**. Both use the same waypoint flow. Pick a point farther away to test **Cancel** while the dog is moving.
3. Expand **Test the connection**. During motion, pause the pose feed and confirm **stale pose**. Resume it and send a fresh goal. Disconnect the controller during motion, reconnect, and confirm **controller disconnected** and zero commanded speed before sending another goal.
4. Compare map position and heading with the Go2 in Pivot. Commanded speed, actual speed, distance to goal, and pose age are in **Debug → Telemetry**. The adapter polls read-only `GET /go2/state`.

The local Menagerie model is in `.go2-assets`. If the junction is missing, restore the public `unitree_go2` directory, including its `assets` subdirectory, so `.go2-assets/scene.xml` is readable. The tested Menagerie revision is **526cc497b73413ecd990200b926be9357c6e6b26**. Launch the Python script from a normal Windows terminal to use the detailed native MuJoCo viewer. Pivot’s 3D view renders the compiled primitive shapes and lab outlines. The Go2 uses the model's standing pose and mirrors kinematic odometry.

```bash
PYTHONPATH="$HOME/.cache/pivot-go2-reality-deps" /usr/bin/python3 testing/check_go2_sim.py --port 65442
```

## Exercise the existing ROS planner

Use a clean build of `localPlanner` and `pathFollower` from `autonomy_stack_go2`. Build from Linux storage. The build script archives the committed package sources, extracts the needed Jazzy packages, and updates the removed TF2 include in the build copy.

```bash
cd /mnt/c/Users/rauna/Documents/RealityAPI-Go2-Preview
bash build-go2-planner.sh /mnt/c/Users/rauna/Documents/autonomy_stack_go2
bash run-go2-planner.sh
```

In a separate WSL terminal, start `bash run-go2-preview.sh planner 65443`. Both processes use ROS domain 78 by default and localhost-only discovery. The direct demo uses domain 77. The planner launch passes `autonomyMode:=true` and `is_real_robot:=false`.

Open the [planner dashboard](http://127.0.0.1:8769/dashboard/?simulation=1&port=65443). To mirror it in Pivot, open `pivot_go2.py`, choose **Run in Embedded Viewer with arguments** from the command palette, and enter `["--port", "65443"]`. The bridge publishes `/way_point`. The simulator publishes `/state_estimation`, `/terrain_map`, and `/registered_scan`, and uses the planner’s `TwistStamped` from `/cmd_vel`. Run `testing/check_go2_sim.py --port 65443` with the same Python dependency path.

For a planner acceptance run, verify a clear route first. Then choose a goal behind a mapped obstacle and inspect the path and minimum clearance. Planner cancellation is enforced at the simulator's command gate. Record an arrival, stop, and stale-pose trial separately.

## Regression results

Both the direct simulation and the actual Jazzy planner passed arrival, cancellation, stale-pose, and disconnect checks. The planner also took the route from approximately (1.32, 13.99) to (4.60, 10.80), arrived within 0.32 m, and kept its center 0.21 m from pillar B at the closest sampled position. The maximum deviation from the direct line was 0.95 m. These are kinematic simulation measurements. The existing Reality API suite has two failures reproduced on its original branch. 	esting/test_dog.py imports the removed DOG_START constant, and 	est_occupancy_grid_per_device_type receives an empty grid. The other 64 tests passed when the failing dog test module was excluded.

## Release handoff

Keep the harness in simulation. Speech recognition, actual Quest tracking and physics-based walking need separate integrations. For a physical Go2, validate DDS connectivity and use a motion watchdog on the directly connected host. The simulation route only runs with its own ROS domain and localhost discovery.

Before cutting 0.5.0, verify these previews, the Windows installer and upgrade, and the physical-board PlatformIO upload, reconnect and telemetry flow from PR #19. Have the user approve the release. Then align the npm version, Windows assembly version and manifest, add release notes, merge the release PR, and tag the release commit `v0.5.0` so the existing workflow can create the draft.
