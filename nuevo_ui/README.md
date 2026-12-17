# NUEVO UI

Web-based monitoring and control for Project NUEVO. Start with the [local laptop demo](../docs/getting-started/laptop.md) or the [prepared Pi guide](../docs/getting-started/robot.md).
A React/TypeScript frontend communicates over WebSocket with a FastAPI backend (`nuevo_bridge`) that bridges to the Arduino Mega 2560 via UART.

```
Browser  ←── WebSocket ──→  nuevo_bridge (FastAPI)  ←── UART/TLV ──→  Arduino Mega
(React)                       runs on RPi 5                              (firmware)
                                    │
                              ROS2 topics (optional)
                           see ros2_ws/ for details
```

---

## Standalone development prerequisites

For the [laptop simulator](../docs/getting-started/laptop.md) or the [Pi runtime](../docs/guides/instructors.md), Docker builds the frontend and installs the Python dependencies. The remaining instructions are for developers running the web app outside Docker.

| Tool | Version | Notes |
|------|---------|-------|
| Node.js | ≥ 18 | For the frontend dev server |
| npm | ≥ 9 | Bundled with Node.js |
| Python | ≥ 3.11 | For the backend |
| pip | latest | `pip install --upgrade pip` |

---

Install the Python package in an isolated environment from the repository root before using the developer commands below.

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -e nuevo_ui/backend
```

## Standalone laptop demo

For a dashboard without ROS 2, stop the Docker simulator first. From the project root in a macOS or Linux terminal with the virtual environment above activated, run these commands.

```sh
(cd nuevo_ui/frontend && npm ci)
./nuevo_ui/scripts/build.sh
NUEVO_MOCK=1 python -m uvicorn nuevo_bridge.app:app --host 127.0.0.1 --port 8000
```

Open [the dashboard](http://127.0.0.1:8000/) and use the [initial local login](#initial-local-login) on a fresh installation. Stop with Ctrl+C. Accounts for this mode live outside Docker.

## Production build & deploy (RPi, no ROS2)

Use this standalone mode only when the Pi Docker bridge is stopped. It listens on all network interfaces. Keep it on a trusted network and change the initial account credentials before granting other users access.

The frontend must be compiled to static files so `nuevo_bridge` can serve everything on a single port.

```bash
# From nuevo_ui/
cd frontend && npm ci && npm run build && cd .. && cp -r frontend/dist/. backend/static/
```

Then start the backend — it serves both the API and the compiled UI:

```bash
# From nuevo_ui/
cd backend && NUEVO_SERIAL_PORT=/dev/ttyAMA0 python3 -m nuevo_bridge
```

Access the UI from any browser on the local network at `http://<rpi-hostname>:8000`.

### Initial local login
```
username: user
password: 162
```

---

## Development (frontend and backend separated)

The default dev setup runs with mock Arduino data — no hardware needed.

### Using the dev script

The easiest way to run both servers at once:

```bash
cd nuevo_ui
./scripts/dev.sh
```

This starts:
- **Backend** at `http://localhost:8000` — mock mode (no Arduino needed)
- **Frontend** at `http://localhost:5173` — Vite dev server with **hot reload**

Open `http://localhost:5173` in your browser. The frontend proxies `/ws` and `/auth` to the backend automatically.

### Manual startup (two separate terminals)

**Terminal 1 — backend (mock mode, no Arduino needed)**
```bash
cd nuevo_ui/backend
pip install -e . --break-system-packages   # first time only
NUEVO_MOCK=1 python3 -m nuevo_bridge
```

**Terminal 2 — frontend**
```bash
cd nuevo_ui/frontend
npm install       # first time only
npm run dev
```

### Verify it works

1. Visit `http://localhost:8000/health` — should return `{"status": "ok"}`
2. Visit `http://localhost:5173` — dashboard loads, connection badge shows green

---

## Backend options

| Variable | Default | Description |
|----------|---------|-------------|
| `NUEVO_MOCK` | `0` | `1` = simulate Arduino data (no hardware needed) |
| `NUEVO_SERIAL_PORT` | `/dev/ttyAMA0` | Serial device path to the Arduino |
| `NUEVO_SERIAL_BAUD` | `500000` | Baud rate — must match firmware `RPI_BAUD_RATE` |
| `NUEVO_ROS2` | `0` | `1` = enable ROS2 topic bridge (requires ROS2 installed) |

### Mock mode (no Arduino, works on any machine)
```bash
cd nuevo_ui/backend
NUEVO_MOCK=1 python3 -m nuevo_bridge
```

### Real Arduino
```bash
cd nuevo_ui/backend
NUEVO_SERIAL_PORT=/dev/ttyAMA0 python3 -m nuevo_bridge
```

### With ROS2
Set `NUEVO_ROS2=1` to enable ROS2 topic publishing/subscribing alongside the WebSocket bridge. The bridge is started automatically by the Docker entrypoint when running in the ROS2 container.
See [`../ros2_ws/README.md`](../ros2_ws/README.md) for Docker setup and ROS2 integration details.

---

## WebSocket API — summary

All messages are JSON. The frontend connects to `ws://<host>/ws?token=<jwt>`.

For example, `sys_state` carries the Mega uptime, `sys_power` carries supply readings and `io_input_state` carries the button mask. See the [message router](backend/nuevo_bridge/message_router.py) and [protocol reference](../docs/reference/COMMUNICATION_PROTOCOL.md) for the current names and payloads.

---

## Further reading

- [`docs/architecture.md`](docs/architecture.md) — backend internals, message router, TLV codec, WebSocket protocol reference
- [`../ros2_ws/README.md`](../ros2_ws/README.md) — ROS2 integration and Docker setup
- [`../firmware/README.md`](../firmware/README.md) — Arduino firmware and UART protocol
