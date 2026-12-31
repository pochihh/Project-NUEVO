import json
import asyncio
from typing import Set
from fastapi import WebSocket


class WSManager:
    def __init__(self):
        self.connections: Set[WebSocket] = set()

    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        self.connections.add(websocket)
        print(f"[WS] Client connected. Total connections: {len(self.connections)}")

    def disconnect(self, websocket: WebSocket):
        self.connections.discard(websocket)
        print(f"[WS] Client disconnected. Total connections: {len(self.connections)}")

    async def broadcast(self, message: dict):
        if not self.connections:
            return

        json_str = json.dumps(message)

        dead_connections = set()

        for websocket in self.connections:
            try:
                await websocket.send_text(json_str)
            except Exception as e:
                print(f"[WS] Error sending to client: {e}")
                dead_connections.add(websocket)

        for websocket in dead_connections:
            self.disconnect(websocket)

    async def send_to(self, websocket: WebSocket, message: dict):
        try:
            await websocket.send_json(message)
        except Exception as e:
            print(f"[WS] Error sending to specific client: {e}")
            self.disconnect(websocket)

    def get_connection_count(self) -> int:
        return len(self.connections)


ws_manager = WSManager()
