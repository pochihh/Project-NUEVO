from __future__ import annotations

import asyncio
import os
import sys
from pathlib import Path

import uvicorn


def _ensure_shared_bridge_import() -> None:
    try:
        import nuevo_bridge  # noqa: F401
        return
    except ImportError:
        pass

    candidates = []
    env_path = os.getenv("NUEVO_BRIDGE_SOURCE")
    if env_path:
        candidates.append(Path(env_path))

    repo_guess = Path(__file__).resolve().parents[4] / "nuevo_ui" / "backend"
    candidates.append(repo_guess)

    for candidate in candidates:
        if candidate.exists():
            sys.path.insert(0, str(candidate))
            try:
                import nuevo_bridge  # noqa: F401
                return
            except ImportError:
                continue

    raise ImportError("Could not import shared nuevo_bridge runtime. Set NUEVO_BRIDGE_SOURCE or PYTHONPATH.")


class _SimSerialManager:
    """No-op transport for NUEVO_SIM=1 where MuJoCo provides ROS telemetry."""

    def __init__(self, message_router, ws_manager):
        self.stats = {"connected": True}
        self._stop_event: asyncio.Event | None = None

    def set_decoded_message_sink(self, sink) -> None:
        pass

    def send(self, tlv_type, payload) -> None:
        pass

    async def run(self) -> None:
        self._stop_event = asyncio.Event()
        await self._stop_event.wait()

    def stop(self) -> None:
        if self._stop_event is not None:
            self._stop_event.set()


def main() -> None:
    _ensure_shared_bridge_import()

    from nuevo_bridge.runtime import BridgeRuntime
    from nuevo_bridge.webapp import create_app

    from .ros_controller import RosBridgeController

    sim_mode = os.getenv("NUEVO_SIM", "0") == "1"
    runtime = BridgeRuntime(
        ros_controller_factory=lambda rt: RosBridgeController(rt, sim_mode=sim_mode),
        serial_manager_factory=(lambda mr, wm: _SimSerialManager(mr, wm)) if sim_mode else None,
    )
    app = create_app(runtime)

    uvicorn.run(
        app,
        host=os.getenv("NUEVO_HOST", "0.0.0.0"),
        port=int(os.getenv("NUEVO_PORT", "8000")),
        reload=False,
        log_level="info",
    )
