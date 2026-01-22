#!/usr/bin/env python3
"""
Minimal Python client for the MuJoCo WebSocket server.
Controls:
- Car: first 4 actuators (wheel_*_motor)
- Humanoid: next 12 actuators
- Quad: last 4 actuators (quad_t1..quad_t4)
"""

import asyncio
import json

import websockets


async def main():
    uri = "ws://localhost:8765"
    async with websockets.connect(uri) as ws:
        info = json.loads(await ws.recv())
        print("Connected:", info)
        names = info["actuator_names"]

        def aid(name: str) -> int:
            try:
                return names.index(name)
            except ValueError as exc:
                raise SystemExit(f"Actuator {name} not found. Available: {names}") from exc

        async def send(msg):
            await ws.send(json.dumps(msg))
            reply = json.loads(await ws.recv())
            print("Server:", reply)
            return reply

        # Drive the car forward
        throttle = 0.8
        for wheel in ("wheel_fl_motor", "wheel_fr_motor", "wheel_rl_motor", "wheel_rr_motor"):
            await send({"type": "set_index", "index": aid(wheel), "value": throttle})

        # Lean humanoid forward a bit
        await send({"type": "set_index", "index": aid("torso_pitch_act"), "value": 0.2})

        # Give quadcopter some lift
        for rotor in ("quad_t1", "quad_t2", "quad_t3", "quad_t4"):
            await send({"type": "set_index", "index": aid(rotor), "value": 12.0})

        # Step simulation for one second (200 steps by default)
        await send({"type": "step", "n": 200})

        # Get current state snapshot
        await send({"type": "get_state"})

        # Optional: reset
        # await send({"type": "reset"})


if __name__ == "__main__":
    asyncio.run(main())
