"""Check arrival, cancellation, stale pose, and disconnect through Reality API."""
import argparse
import asyncio
import json
from time import monotonic
from websockets.asyncio.client import connect


async def check(port):
    url = f"ws://127.0.0.1:{port}"
    async with connect(url) as watcher:
        async def send(socket, action, **values):
            await socket.send(json.dumps({"action": "go2_" + action, **values}))
            response = json.loads(await socket.recv())
            assert response["ok"], response
            return response["state"]

        async def wait_for(predicate, seconds=18):
            end = monotonic() + seconds
            while monotonic() < end:
                state = await send(watcher, "state")
                if predicate(state):
                    return state
                await asyncio.sleep(0.1)
            raise AssertionError(state)

        async def stopped(status):
            return await wait_for(lambda state: state["status"] == status and state["commanded_mps"] == 0)

        await wait_for(lambda state: not state["stale"])
        async with connect(url) as controller:
            await send(controller, "goal", home=True)
            await stopped("arrived")
            await send(controller, "goal", x=2.1, y=14.0)
            await wait_for(lambda state: state["pose"]["speed"] > 0.05)
            arrived = await stopped("arrived")
            assert arrived["pose"]["x"] > 1.65, arrived
            print(f'{arrived["mode"]}: moved to x={arrived["pose"]["x"]:.2f} m and arrived')
            await send(controller, "goal", home=True)
            await wait_for(lambda state: state["status"] == "moving")
            await send(controller, "cancel")
            await stopped("cancelled")
            await send(controller, "goal", home=True)
            await send(controller, "pose_feed", enabled=False)
            await stopped("stale pose")
            await send(controller, "pose_feed", enabled=True)
            await wait_for(lambda state: not state["stale"])
            await send(controller, "goal", home=True)
            await wait_for(lambda state: state["status"] == "moving")
        await stopped("controller disconnected")

        async with connect(url) as controller:
            await send(controller, "goal", home=True)
            await stopped("arrived")
    print("Cancellation, stale pose, disconnect and reconnect passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=65442)
    asyncio.run(check(parser.parse_args().port))
