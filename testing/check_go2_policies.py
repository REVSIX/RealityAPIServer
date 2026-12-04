"""Exercise the ONNX controller through the same WebSocket commands as Robot Room."""
import argparse
import asyncio
import json
import math
from pathlib import Path
from time import monotonic, time_ns

from mcap.writer import Writer
from websockets.asyncio.client import connect


async def check(port, capture):
    capture.parent.mkdir(parents=True, exist_ok=True)
    with capture.open("wb") as output:
        writer = Writer(output)
        writer.start(profile="robot-room", library="Reality API")
        channel = writer.register_channel("go2/state", "json", 0)
        async with connect(f"ws://127.0.0.1:{port}") as socket:
            async def send(action, **fields):
                await socket.send(json.dumps({"action": "go2_" + action, **fields}))
                reply = json.loads(await socket.recv())
                assert reply["ok"], reply
                return reply["state"]

            async def wait_until(condition, timeout):
                deadline = monotonic() + timeout
                while monotonic() < deadline:
                    state = await send("state")
                    frame = state["physics"]
                    if frame:
                        stamp = time_ns()
                        writer.add_message(channel, stamp, json.dumps(state).encode(), stamp)
                        assert not frame["fallen"], (state["status"], frame["maneuver"], frame["qpos"][:3])
                        assert not state["status"].startswith("action failed"), (state["status"], frame["maneuver"])
                        if condition(state):
                            return state
                    await asyncio.sleep(.075)
                raise AssertionError((state["status"], state["pose"], frame["maneuver"]))

            await send("reset")
            ready = await wait_until(lambda state: not state["stale"], 15)
            assert ready["physics"]["policy"] == "onnx"
            assert {step["name"] for step in ready["actions"]} >= {"backflip", "handstand_walk"}
            await send("plan", steps=[{"kind": "goal", "x": 2.1, "y": 14.},
                                      {"kind": "action", "name": "backflip"},
                                      {"kind": "action", "name": "handstand_walk"}])
            flip = await wait_until(lambda state: abs((state["physics"]["maneuver"] or {})
                                                      .get("rotation_rad", 0.)) > 5.8, 45)
            motion = flip["physics"]["maneuver"]
            assert motion["name"] == "backflip" and abs(motion["rotation_rad"]) > 5.8
            assert motion["airborne_s"] > .05
            result = await wait_until(lambda state: state["status"] == "handstand_walk completed", 65)
            motion = result["physics"]["maneuver"]
            assert motion["performed"] and motion["handstand_s"] > 4. and motion["handstand_travel_m"] > .4
            assert all(result["physics"]["contacts"])
            print(f"Backflip passed {math.degrees(abs(flip['physics']['maneuver']['rotation_rad'])):.0f}° and recovered")
            print(f"Handstand walked {motion['handstand_travel_m']:.2f} m and recovered")
        writer.finish()
    print(f"Recorded {capture}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=65443)
    parser.add_argument("--capture", type=Path, required=True)
    args = parser.parse_args()
    asyncio.run(check(args.port, args.capture))
