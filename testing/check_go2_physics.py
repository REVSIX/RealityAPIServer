"""Record a localhost physics demo and verify mapping, recovery, and motion steps."""
import argparse
import asyncio
import json
import math
from pathlib import Path
from time import monotonic, time_ns

from mcap.reader import make_reader
from mcap.writer import Writer
from websockets.asyncio.client import connect


async def check(port, capture, detour):
    url = f"ws://127.0.0.1:{port}"
    capture.parent.mkdir(parents=True, exist_ok=True)
    with capture.open("wb") as recording:
        writer = Writer(recording)
        writer.start(profile="robot-room", library="Reality API")
        channel = writer.register_channel("go2/state", "json", 0)
        contact_patterns = set()
        observed = []
        gesture_samples = {"wave": [], "heart": [], "pose": []}
        max_knee_motion = 0.
        latest = None

        async with connect(url, max_size=4 * 1024 * 1024) as conn:
            async def request(name, **fields):
                await conn.send(json.dumps({"action": "go2_" + name, **fields}))
                answer = json.loads(await conn.recv())
                assert answer["ok"], answer
                return answer

            async def wait(predicate, timeout=36):
                nonlocal max_knee_motion, latest
                deadline = monotonic() + timeout
                while monotonic() < deadline:
                    latest = (await request("state"))["state"]
                    state = latest["physics"]
                    if state:
                        stamp = time_ns()
                        writer.add_message(channel, stamp, json.dumps(latest).encode(), stamp)
                        assert not state["fallen"], (latest["status"], state)
                        contact_patterns.add(tuple(state["contacts"]))
                        max_knee_motion = max(max_knee_motion,
                                              max(abs(1.58 + q) for q in state["joints_rad"][2::3]))
                    active = latest["active"]
                    if active and active not in observed:
                        observed.append(active)
                    if state and active and active.get("name") in gesture_samples:
                        gesture_samples[active["name"]].append(state)
                    if predicate(latest):
                        return latest
                    await asyncio.sleep(0.075)
                raise AssertionError({key: latest[key] for key in
                                      ("status", "goal", "pose", "distance_m", "active", "position_error_m")})

            await request("reset")
            await wait(lambda s: not s["stale"])
            await asyncio.sleep(0.6)
            await request("plan", steps=[{"kind": "goal", "x": 2.15, "y": 14.},
                                         {"kind": "action", "name": "wave"},
                                         {"kind": "action", "name": 1036},
                                         {"kind": "action", "name": "pose"}])
            complete = await wait(lambda s: s["status"] == "pose completed")
            assert any(step.get("name") == "wave" for step in observed), observed
            assert complete["physics"]["touchdowns"] > 0
            for gesture, samples in gesture_samples.items():
                assert samples, gesture
                roll = max(abs(math.degrees(sample["roll_rad"])) for sample in samples)
                assert roll < 10., (gesture, roll)
                paw = {"wave": 0, "heart": 1}.get(gesture)
                if paw is None:
                    assert all(all(sample["contacts"]) for sample in samples)
                else:
                    support = [foot for foot in range(4) if foot != paw]
                    supported_lift = [sample for sample in samples if not sample["contacts"][paw]
                                      and all(sample["contacts"][foot] for foot in support)]
                    assert supported_lift, gesture
                print(f"{gesture.capitalize()} peak roll {roll:.1f} degrees")
            assert len(contact_patterns) > 3 and max_knee_motion > 0.25
            assert math.dist(complete["physics"]["qpos"][:2], (2.15, 14.)) < 0.45, complete["pose"]
            await request("action", sport_id=1031)
            await wait(lambda s: s["physics"]["qpos"][2] > 0.38 and not any(s["physics"]["contacts"]))
            landed = await wait(lambda s: s["status"] == "jump completed")
            assert all(landed["physics"]["contacts"]), landed["physics"]
            grid = (await request("map"))["map"]
            assert len(grid["cells"]) > 30, grid
            await request("relocalize")
            recovered = await wait(lambda s: not s["stale"] and not s["recovering"])
            assert recovered["position_error_m"] < 0.25, recovered["position_error_m"]
            await request("goal", x=1.0, y=14.0)
            turning_yaw = recovered["physics"]["yaw"]
            await wait(lambda s: abs(math.remainder(s["physics"]["yaw"] - turning_yaw, 2 * math.pi)) > 0.35)
            await request("cancel")
            stopped = await wait(lambda s: s["status"] == "cancelled" and s["pose"]["speed"] < 0.075)
            await request("goal", x=4.3, y=13.7)
            await request("lidar_feed", enabled=False)
            await wait(lambda s: s["status"] == "stale pose" and s["commanded_mps"] == 0.)
            await request("lidar_feed", enabled=True)
            await wait(lambda s: not s["stale"])
            print(f"Walk, turn, cancel, wave, heart and forward jump passed at pose {stopped['pose']}")
            print(f"{len(contact_patterns)} foot contact patterns, {max_knee_motion:.2f} rad knee movement, "
                  f"{len(grid['cells'])} map cells, recovery error {recovered['position_error_m']:.3f} m")
            if detour:
                await request("reset")
                await wait(lambda s: not s["stale"])
                await request("goal", x=4.60, y=10.80)
                detour_state = await wait(lambda s: s["status"] == "arrived", timeout=85)
                assert detour_state["mode"] == "planner", detour_state["mode"]
                print(f"ROS planner obstacle route arrived with {detour_state['distance_m']:.3f} m goal error")
            writer.finish()
    with capture.open("rb") as recorded:
        summary = make_reader(recorded).get_summary()
        assert summary is not None and summary.statistics.message_count > 40
        print(f"{summary.statistics.message_count} recorded frames in {capture}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=65447)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--detour", action="store_true")
    args = parser.parse_args()
    asyncio.run(check(args.port, args.capture, args.detour))
