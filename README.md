# SuperSimulation (MuJoCo)

Python server that runs a MuJoCo scene containing a wheeled car, a simple humanoid, and a quadcopter. Control is provided over WebSocket so an external client (Python/JS/C++/Rust) can drive the actuators.

## Quick start
1) Create a venv and install deps:
   ```bash
   python3 -m venv .venv && source .venv/bin/activate
   pip install -r requirements.txt
   ```
2) Run the server:
   ```bash
   python server.py --host 0.0.0.0 --port 8765
   ```
3) Connect with a WebSocket client (ws://localhost:8765). On connect you receive an `info` message listing actuator names.

## Message protocol (JSON per message)
- `{"type":"set_ctrl","values":[...nu...]}` — replace the full control vector.
- `{"type":"set_index","index":i,"value":v}` — set one actuator.
- `{"type":"step","n":50}` — advance `n` physics steps and get a one-off state reply.
- `{"type":"get_state"}` — request the current state immediately.
- `{"type":"reset"}` — reset positions/velocities and zero controls.
- `{"type":"ping"}` — liveness check, returns `{"type":"pong"}`.

The server also broadcasts a `state` message at 20 Hz containing `time`, `step`, `qpos`, `qvel`, `ctrl`, and `actuator_names`.

## MJCF model
Assets are modular:
- `assets/common.xml` — compiler/options/defaults/textures.
- `assets/world.xml` — light and floor.
- `assets/car.xml`, `assets/humanoid.xml`, `assets/quad.xml` — bodies.
- `assets/car_actuators.xml`, `assets/humanoid_actuators.xml`, `assets/quad_actuators.xml` — actuators.
- `assets/super_sim.xml` — top-level that includes everything.

Actuator order (indices): car wheels 0–3, humanoid 4–15, quad rotors 16–19. The server sends `actuator_names` in order with the initial `info` message.

## Client examples
- Python: `python examples/py_client.py` (uses `websockets`).
- Rust: see `examples/rust_client.rs` (requires `tokio`, `tokio-tungstenite`, `serde_json`).
- C++: `examples/cpp_client.cpp` (uses `ixwebsocket` + `nlohmann/json.hpp`; build hint inside the file).

## Включить GUI
MuJoCo viewer можно запустить вместе с сервером:
```bash
python server.py --viewer  # опционально --viewer-hz 60
```
Требуется рабочий OpenGL/GLFW. На macOS viewer должен запускаться через `mjpython`. Скрипт сам попробует перезапуститься через `mjpython` и ставит `MJPYTHON_LAUNCHED=1`, чтобы избежать циклов; при отсутствии утилиты установите `pip install mujoco` (добавит `mjpython`) или вызывайте `mjpython server.py --viewer`.
