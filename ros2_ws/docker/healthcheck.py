"""Readiness covers both the ROS bridge and the dashboard, even without a UART."""
import json
import os
from urllib.request import urlopen


with urlopen("http://127.0.0.1:8000/health", timeout=2) as response:
    health = json.load(response)
if health.get("status") != "ok" or not health.get("ros2_mode"):
    raise SystemExit("ROS 2 bridge is not ready")
if health.get("mock_mode") != (os.getenv("NUEVO_MOCK") == "1"):
    raise SystemExit("Bridge is running in the wrong mode")
with urlopen("http://127.0.0.1:8000/", timeout=2) as response:
    if response.headers.get_content_type() != "text/html":
        raise SystemExit("Dashboard is missing")
