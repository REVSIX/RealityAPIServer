"""Run the virtual Go2 in Pivot, or mirror its state from the localhost server."""
import argparse
import json
import math
import time
from contextlib import nullcontext
from pathlib import Path
from urllib.request import ProxyHandler, build_opener

import mujoco
import mujoco.viewer

from simulation.go2.commands import resolve_action
from simulation.go2.drive import approach
from simulation.go2.physics import Go2Physics, JOINT_NAMES, SCENE, model_for_room

ROOT = Path(__file__).resolve().parent


def report(telemetry, state, timestamp):
    if telemetry is None:
        return
    pose = state.get("pose") or {}
    physics = state.get("physics") or {}
    maneuver = physics.get("maneuver") or {}
    channels = [
        ("commanded speed", state.get("commanded_mps"), "m/s"),
        ("gait command speed", physics.get("gait_command_mps"), "m/s"),
        ("actual speed", pose.get("speed"), "m/s"),
        ("actual speed (stride average)", physics.get("stride_speed_mps"), "m/s"),
        ("distance to goal", state.get("distance_m"), "m"),
        ("pose age", state.get("pose_age_s"), "s"),
        ("connected", int(bool(state)), ""),
        ("foot contacts", sum(physics["contacts"]) if physics else None, ""),
        ("swing touchdowns", physics.get("touchdowns"), ""),
        ("stance slip", physics.get("slip_mps"), "m/s"),
        ("roll", physics.get("roll_rad"), "rad"),
        ("pitch", physics.get("pitch_rad"), "rad"),
        ("backflip rotation", maneuver.get("rotation_rad") if maneuver.get("name") == "backflip" else None, "rad"),
        ("handstand travel", maneuver.get("handstand_travel_m") if maneuver.get("name") == "handstand_walk" else None, "m"),
        ("localization error", state.get("position_error_m"), "m"),
    ]
    if physics:
        channels.extend([
            ("front left knee", physics["joints_rad"][2], "rad"),
            ("front left knee target", physics["targets_rad"][2], "rad"),
            ("front left knee torque", physics["torque_nm"][2], "N·m"),
        ])
    for name, value, unit in channels:
        if value is not None:
            telemetry.log("Go2/" + name, value, unit=unit, timestamp=timestamp)


def run_local(args, telemetry):
    physics = Go2Physics((1., 14.), scene=args.model, preset=args.preset, terrain=args.terrain, policy=args.policy)
    steps = json.loads(args.plan.read_text(encoding="utf-8"))
    if not isinstance(steps, list) or not steps:
        raise ValueError("Expected a JSON list of waypoint and action steps.")
    with mujoco.viewer.launch_passive(physics.model, physics.data) as viewer:
        for step in steps:
            if not viewer.is_running() or physics.fallen:
                break
            elapsed = 0.
            stand_until = None
            distance = None
            name = resolve_action(step["name"]) if step["kind"] == "action" else None
            motion = physics.motion(name) if name else None
            goal = (float(step["x"]), float(step["y"])) if step["kind"] == "goal" else None
            if name is None and (goal is None or not all(math.isfinite(axis) for axis in goal)):
                raise ValueError("Each step must name an action or give finite waypoint coordinates.")
            print(f"Go2: {name or goal}", flush=True)
            while viewer.is_running() and not physics.fallen:
                cycle = time.monotonic()
                if getattr(viewer, "paused", False):
                    viewer.sync()
                    time.sleep(0.04)
                    continue
                state = physics.snapshot()
                command, targets = (0., 0., 0.), None
                if name:
                    if physics.motion_finished(name, motion, elapsed):
                        if not getattr(motion, "performed", True):
                            print(f"Go2 {name} failed: {getattr(motion, 'detail', 'unstable support')}.", flush=True)
                            return
                        break
                    targets = motion
                else:
                    distance = math.dist(state["qpos"][:2], goal)
                    if stand_until is not None:
                        if elapsed >= stand_until:
                            break
                    elif elapsed >= 30.0:
                        print("Waypoint timed out.", flush=True)
                        return
                    elif distance < 0.25:
                        stand_until = elapsed + 0.6
                    else:
                        command = approach((*state["qpos"][:2], state["yaw"]), goal)
                with viewer.lock():
                    physics.advance(0.04, command, targets)
                state = physics.snapshot()
                elapsed += 0.04
                report(telemetry, {"physics": state, "commanded_mps": math.hypot(*command[:2]),
                                   "pose": {"speed": math.hypot(*state["linear_mps"][:2])},
                                   "distance_m": distance}, state["time_s"])
                viewer.sync()
                time.sleep(max(0.0, 0.04 - (time.monotonic() - cycle)))
        print("Virtual Go2 fell." if physics.fallen else "Go2 sequence finished.", flush=True)
        while viewer.is_running():
            viewer.sync()
            time.sleep(0.05)


def set_frame(model, data, state, timestamp, velocities, motors):
    physics = state.get("physics")
    pose = state.get("pose")
    if physics:
        data.qpos[:] = physics["qpos"]
        data.qvel[velocities] = physics["joint_velocity_radps"]
        data.ctrl[motors] = physics["torque_nm"]
    elif pose and not state["stale"]:
        yaw = pose["yaw"]
        data.qpos[:2] = pose["x"], pose["y"]
        data.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
    else:
        return
    data.time = timestamp
    mujoco.mj_forward(model, data)


def joint_indices(model):
    velocities = [model.joint(name).dofadr[0] for name in JOINT_NAMES]
    motors = [model.actuator(name.removesuffix("_joint")).id for name in JOINT_NAMES]
    return velocities, motors


def run_replay(args, telemetry):
    from mcap.reader import make_reader

    with args.replay.open("rb") as recording:
        frames = make_reader(recording).iter_messages(topics=["go2/state"])
        first = next(frames, None)
        if first is None:
            raise ValueError("The replay does not contain a go2/state channel.")
        initial = json.loads(first[2].data)
        model = model_for_room(args.model, terrain=initial["physics"]["terrain"],
                               preset=initial["physics"]["preset"], policy=initial["physics"].get("policy", "trot"))
        data = mujoco.MjData(model)
        indices = joint_indices(model)
        set_frame(model, data, initial, 0., *indices)
        with mujoco.viewer.launch_passive(model, data) as viewer:
            previous = first[2].log_time
            playback_time = 0.
            for _, _, message in frames:
                if not viewer.is_running():
                    return
                while viewer.is_running() and getattr(viewer, "paused", False):
                    viewer.sync()
                    time.sleep(0.04)
                interval = min(0.2, (message.log_time - previous) / 1e9)
                time.sleep(interval)
                previous = message.log_time
                playback_time += interval
                state = json.loads(message.data)
                with viewer.lock() if hasattr(viewer, "lock") else nullcontext():
                    set_frame(model, data, state, playback_time, *indices)
                report(telemetry, state, playback_time)
                viewer.sync()
            print(f"Replay finished: {args.replay}", flush=True)
            while viewer.is_running():
                viewer.sync()
                time.sleep(0.05)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", type=Path, default=SCENE)
    cli.add_argument("--port", type=int, default=65442)
    cli.add_argument("--check", action="store_true", help="Compile the scene without launching a viewer.")
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--standalone", action="store_true", help="Run local physics and the JSON plan inside Pivot.")
    mode.add_argument("--replay", type=Path, help="Play a Go2 MCAP capture without starting Reality API.")
    cli.add_argument("--plan", type=Path, default=ROOT / "simulation" / "go2" / "demo.json")
    cli.add_argument("--preset", choices=("demo", "high-fidelity"), default="demo")
    cli.add_argument("--policy", choices=("trot", "onnx"), default="trot", help="Select standalone locomotion.")
    cli.add_argument("--terrain", choices=("flat", "ramp"), default="flat")
    args = cli.parse_args()
    try:
        import ide_telem
    except ModuleNotFoundError:
        ide_telem = None
    if args.standalone and not args.check:
        run_local(args, ide_telem)
        return
    if args.replay and not args.check:
        run_replay(args, ide_telem)
        return
    opener = build_opener(ProxyHandler({}))
    url = f"http://127.0.0.1:{args.port}/go2/state"
    initial = {}
    if not args.check:
        try:
            with opener.open(url, timeout=0.5) as response:
                initial = json.load(response)
        except (OSError, ValueError):
            pass
    physics = initial.get("physics") or {}
    policy = physics.get("policy", args.policy if args.standalone or args.check else "trot")
    preset = "high-fidelity" if policy == "onnx" else physics.get("preset", args.preset)
    model = model_for_room(args.model, physical=bool(physics) or args.standalone,
                           terrain=physics.get("terrain", args.terrain), preset=preset, policy=policy)
    print(f"Go2 scene loaded with MuJoCo {mujoco.__version__}, {model.nbody} bodies and {model.ngeom} geoms.", flush=True)
    if args.check:
        return
    data = mujoco.MjData(model)
    indices = joint_indices(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    started = time.monotonic()
    disconnected = False
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            cycle = time.monotonic()
            try:
                with opener.open(url, timeout=0.4) as response:
                    state = json.load(response)
                if disconnected:
                    print("Reconnected to the Reality API simulation.", flush=True)
                disconnected = False
            except (OSError, ValueError):
                if not disconnected:
                    print("Waiting for Reality API at " + url, flush=True)
                disconnected = True
                state = {}
            if not getattr(viewer, "paused", False):
                with viewer.lock() if hasattr(viewer, "lock") else nullcontext():
                    set_frame(model, data, state, cycle - started, *indices)
            report(ide_telem, state, cycle - started)
            viewer.sync()
            time.sleep(max(0.0, 0.05 - (time.monotonic() - cycle)))


if __name__ == "__main__":
    main()
