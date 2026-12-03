"""Mirror the Reality API simulation in Pivot or the native MuJoCo viewer."""
import argparse
import json
import math
import time
from pathlib import Path
from urllib.request import ProxyHandler, build_opener

import mujoco
import mujoco.viewer

ROOT = Path(__file__).resolve().parent


def make_model(scene):
    spec = mujoco.MjSpec.from_file(str(scene))
    layout = json.loads((ROOT / "assets/blockout.json").read_text(encoding="utf-8"))
    polygons = [layout["room"], *(item["polygon"] for item in layout["obstacles"])]
    for polygon in polygons:
        for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
            angle = math.atan2(by - ay, bx - ax)
            spec.worldbody.add_geom(
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=(math.hypot(bx - ax, by - ay) / 2, 0.035, 0.09),
                pos=((ax + bx) / 2, (ay + by) / 2, 0.09),
                quat=(math.cos(angle / 2), 0, 0, math.sin(angle / 2)),
                rgba=(0.25, 0.55, 0.6, 1), contype=0, conaffinity=0,
            )
    return spec.compile()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--model", type=Path, default=ROOT / ".go2-assets" / "scene.xml")
    cli.add_argument("--port", type=int, default=65442)
    cli.add_argument("--check", action="store_true", help="Compile the scene without launching a viewer.")
    args = cli.parse_args()
    model = make_model(args.model)
    print(f"Go2 scene loaded with MuJoCo {mujoco.__version__}, {model.nbody} bodies and {model.ngeom} geoms.", flush=True)
    if args.check:
        return

    from contextlib import nullcontext
    try:
        import ide_telem
    except ModuleNotFoundError:
        ide_telem = None
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    opener = build_opener(ProxyHandler({}))
    url = f"http://127.0.0.1:{args.port}/go2/state"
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
            pose = state.get("pose")
            if pose and not state["stale"] and not getattr(viewer, "paused", False):
                yaw = pose["yaw"]
                with viewer.lock() if hasattr(viewer, "lock") else nullcontext():
                    data.qpos[:2] = pose["x"], pose["y"]
                    data.qpos[3:7] = math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
                    data.time = cycle - started
                    mujoco.mj_forward(model, data)
            if ide_telem is not None:
                channels = [
                    ("Go2/commanded speed", state.get("commanded_mps"), "m/s"),
                    ("Go2/actual speed", pose["speed"] if pose and not state["stale"] else None, "m/s"),
                    ("Go2/distance to goal", state.get("distance_m"), "m"),
                    ("Go2/pose age", state.get("pose_age_s"), "s"),
                    ("Go2/connected", 0 if disconnected else 1, ""),
                ]
                for name, value, unit in channels:
                    if value is not None:
                        ide_telem.log(name, value, unit=unit, timestamp=cycle - started)
            viewer.sync()
            time.sleep(max(0.0, 0.05 - (time.monotonic() - cycle)))


if __name__ == "__main__":
    main()
