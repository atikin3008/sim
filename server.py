#!/usr/bin/env python3
"""
Simple MuJoCo simulation server that exposes control over WebSocket.

Entities in the scene (see assets/super_sim.xml):
  - Car with four wheel motors
  - Humanoid with basic joint motors
  - Quadcopter with four upward thrusters

Message protocol (JSON per frame):
  -> {"type": "set_ctrl", "values": [..nu..]}           # replace full control vector
  -> {"type": "set_index", "index": i, "value": v}      # set single actuator
  -> {"type": "step", "n": 20}                          # advance n steps, returns state
  -> {"type": "reset"}                                  # reset simulation
  -> {"type": "get_state"}                              # request current state once
  -> {"type": "ping"}                                   # liveness check

Server will broadcast state periodically:
  <- {"type": "state", "time": t, "qpos": [...], "qvel": [...], "ctrl": [...], "step": k}
"""

import argparse
import asyncio
import contextlib
import json
import os
import signal
import sys
import shutil
from pathlib import Path
from typing import Dict, List, Set

import mujoco
import numpy as np
import websockets
from websockets.legacy.server import WebSocketServerProtocol


class SimServer:
    def __init__(self, xml_path: Path, port: int = 8765, host: str = "0.0.0.0", sim_rate_hz: float = 200.0, broadcast_hz: float = 20.0):
        self.xml_path = Path(xml_path)
        if not self.xml_path.exists():
            raise FileNotFoundError(f"MJCF not found: {self.xml_path}")

        self.model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self.data = mujoco.MjData(self.model)

        self.nu = self.model.nu
        self.ctrl = np.zeros(self.nu)
        self.actuator_names = [mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(self.nu)]

        self.ctrl_lock = asyncio.Lock()
        self.sim_lock = asyncio.Lock()

        self.dt = 1.0 / sim_rate_hz
        self.model.opt.timestep = self.dt
        self.broadcast_period = 1.0 / broadcast_hz
        self.host = host
        self.port = port

        self.clients: Set[WebSocketServerProtocol] = set()
        self.step_counter = 0

        # precompute control limits
        self.ctrl_limited = np.array(self.model.actuator_ctrllimited, dtype=bool)
        self.ctrl_range = np.array(self.model.actuator_ctrlrange)

    # -------------------- control helpers --------------------
    def _apply_limits(self, values: np.ndarray) -> np.ndarray:
        clipped = values.copy()
        for i in range(self.nu):
            if self.ctrl_limited[i]:
                lo, hi = self.ctrl_range[i]
                clipped[i] = np.clip(clipped[i], lo, hi)
        return clipped

    async def set_full_control(self, values: List[float]) -> None:
        if len(values) != self.nu:
            raise ValueError(f"Expected {self.nu} control values, got {len(values)}")
        vec = np.asarray(values, dtype=float)
        vec = self._apply_limits(vec)
        async with self.ctrl_lock:
            self.ctrl[:] = vec

    async def set_single_control(self, index: int, value: float) -> None:
        if not (0 <= index < self.nu):
            raise IndexError(f"Actuator index out of range [0, {self.nu})")
        val = float(value)
        if self.ctrl_limited[index]:
            lo, hi = self.ctrl_range[index]
            val = float(np.clip(val, lo, hi))
        async with self.ctrl_lock:
            self.ctrl[index] = val

    # -------------------- simulation --------------------
    async def _sim_loop(self) -> None:
        """Runs continuously; steps the physics and triggers broadcasts."""
        next_broadcast = 0.0
        while True:
            await asyncio.sleep(self.dt)
            async with self.ctrl_lock:
                self.data.ctrl[:] = self.ctrl
            async with self.sim_lock:
                mujoco.mj_step(self.model, self.data)
                self.step_counter += 1

            # broadcast at lower rate to avoid saturating clients
            if self.step_counter * self.dt >= next_broadcast:
                state = self.pack_state()
                await self.broadcast(state)
                next_broadcast += self.broadcast_period

    def pack_state(self) -> Dict:
        # lock when reading shared state
        # (mj_step is short, so read without lock to minimize jitter; acceptable for visualization/control)
        return {
            "type": "state",
            "time": float(self.data.time),
            "step": self.step_counter,
            "qpos": self.data.qpos.tolist(),
            "qvel": self.data.qvel.tolist(),
            "ctrl": self.ctrl.tolist(),
            "actuator_names": self.actuator_names,
        }

    async def step_sim(self, n: int) -> Dict:
        n = max(1, int(n))
        for _ in range(n):
            async with self.ctrl_lock:
                self.data.ctrl[:] = self.ctrl
            async with self.sim_lock:
                mujoco.mj_step(self.model, self.data)
                self.step_counter += 1
        return self.pack_state()

    async def reset(self) -> None:
        async with self.sim_lock:
            mujoco.mj_resetData(self.model, self.data)
            self.step_counter = 0
        async with self.ctrl_lock:
            self.ctrl[:] = 0.0

    # -------------------- websocket layer --------------------
    async def broadcast(self, payload: Dict) -> None:
        if not self.clients:
            return
        message = json.dumps(payload)
        await asyncio.gather(*(client.send(message) for client in list(self.clients) if client.open), return_exceptions=True)

    async def handler(self, websocket: WebSocketServerProtocol) -> None:
        self.clients.add(websocket)
        info = {
            "type": "info",
            "nu": self.nu,
            "actuator_names": self.actuator_names,
            "timestep": self.model.opt.timestep,
            "message": "send set_ctrl / set_index / step / reset / get_state",
        }
        await websocket.send(json.dumps(info))

        try:
            async for raw in websocket:
                try:
                    msg = json.loads(raw)
                except json.JSONDecodeError:
                    await websocket.send(json.dumps({"type": "error", "error": "invalid_json"}))
                    continue

                mtype = msg.get("type")
                try:
                    if mtype == "set_ctrl":
                        await self.set_full_control(msg["values"])
                        await websocket.send(json.dumps({"type": "ack", "step": self.step_counter}))
                    elif mtype == "set_index":
                        await self.set_single_control(int(msg["index"]), float(msg["value"]))
                        await websocket.send(json.dumps({"type": "ack", "step": self.step_counter}))
                    elif mtype == "step":
                        n = msg.get("n", 1)
                        state = await self.step_sim(n)
                        await websocket.send(json.dumps(state))
                    elif mtype == "reset":
                        await self.reset()
                        await websocket.send(json.dumps({"type": "ack", "reset": True, "step": self.step_counter}))
                    elif mtype == "get_state":
                        await websocket.send(json.dumps(self.pack_state()))
                    elif mtype == "ping":
                        await websocket.send(json.dumps({"type": "pong"}))
                    else:
                        await websocket.send(json.dumps({"type": "error", "error": f"unknown type {mtype}"}))
                except (ValueError, IndexError, KeyError) as exc:
                    await websocket.send(json.dumps({"type": "error", "error": str(exc)}))
        finally:
            self.clients.discard(websocket)

    async def run(self, enable_viewer: bool = False, viewer_hz: float = 60.0) -> None:
        sim_task = asyncio.create_task(self._sim_loop())
        viewer_task = None

        if enable_viewer:
            import mujoco.viewer

            viewer = mujoco.viewer.launch_passive(self.model, self.data)

            async def viewer_loop():
                try:
                    while viewer.is_running():
                        viewer.sync()
                        await asyncio.sleep(1.0 / viewer_hz)
                finally:
                    viewer.close()

            viewer_task = asyncio.create_task(viewer_loop())

        async with websockets.serve(self.handler, self.host, self.port, max_size=2 ** 23):
            print(f"WebSocket server running on ws://{self.host}:{self.port}, using {self.xml_path.name}")
            if enable_viewer:
                print("Viewer enabled (MuJoCo GUI).")
            # graceful shutdown on Ctrl+C
            stop = asyncio.Future()
            loop = asyncio.get_event_loop()
            loop.add_signal_handler(signal.SIGINT, stop.set_result, None)
            loop.add_signal_handler(signal.SIGTERM, stop.set_result, None)
            await stop
        sim_task.cancel()
        if viewer_task:
            viewer_task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await sim_task
        if viewer_task:
            with contextlib.suppress(asyncio.CancelledError):
                await viewer_task


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo humanoid+car+drone websocket server")
    parser.add_argument("--xml", type=Path, default=Path("assets/super_sim.xml"), help="Path to MJCF file")
    parser.add_argument("--host", type=str, default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--sim-rate", type=float, default=200.0, help="Physics steps per second")
    parser.add_argument("--broadcast", type=float, default=20.0, help="State broadcast rate (Hz)")
    parser.add_argument("--viewer", action="store_true", help="Open MuJoCo GUI viewer")
    parser.add_argument("--viewer-hz", type=float, default=60.0, help="Viewer refresh rate")
    args = parser.parse_args()

    # macOS requires viewer to run under mjpython for main-thread OpenGL.
    # Add env flag to avoid re-exec loops when mjpython keeps the same executable name.
    if args.viewer and sys.platform == "darwin" and os.environ.get("MJPYTHON_LAUNCHED") != "1":
        if "mjpython" not in Path(sys.executable).name:
            mjpython = shutil.which("mjpython")
            if mjpython:
                print("Re-executing under mjpython for macOS viewer support...")
                env = os.environ.copy()
                env["MJPYTHON_LAUNCHED"] = "1"
                os.execve(mjpython, ["mjpython", *sys.argv], env)
            else:
                raise RuntimeError("Viewer on macOS требует запуск через mjpython. Установите mujoco (`pip install mujoco`) чтобы получить команду mjpython или запустите вручную: mjpython server.py --viewer")

    server = SimServer(args.xml, port=args.port, host=args.host, sim_rate_hz=args.sim_rate, broadcast_hz=args.broadcast)
    try:
        asyncio.run(server.run(enable_viewer=args.viewer, viewer_hz=args.viewer_hz))
    except KeyboardInterrupt:
        print("Shutting down...")


if __name__ == "__main__":
    main()
