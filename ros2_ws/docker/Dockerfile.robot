# Build the dashboard without installing Node.js on the laptop or Pi.
FROM node:22-bookworm-slim AS dashboard
WORKDIR /ui
COPY nuevo_ui/frontend/package*.json ./
RUN npm ci --no-audit --no-fund
COPY nuevo_ui/frontend/ ./
RUN npm run build

FROM ros:jazzy-ros-base AS base
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    NUEVO_BRIDGE_SOURCE=/workspace/nuevo_bridge_source \
    NUEVO_USERS_FILE=/data/users.json \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*
# Use the same dependencies as the standalone bridge, without installing
# a second copy of the Python source mounted by Compose.
COPY nuevo_ui/backend/pyproject.toml /tmp/pyproject.toml
RUN python3 -c 'import tomllib; print(*tomllib.load(open("/tmp/pyproject.toml", "rb"))["project"]["dependencies"], sep="\n")' > /tmp/requirements.txt \
    && pip3 install --no-cache-dir --break-system-packages -r /tmp/requirements.txt

WORKDIR /ros2_ws
COPY ros2_ws/docker/entrypoint.robot.sh /entrypoint.sh
COPY ros2_ws/docker/healthcheck.py /healthcheck.py
RUN chmod +x /entrypoint.sh && echo 'source /ros2_ws/install/setup.bash' >> /root/.bashrc
HEALTHCHECK --interval=5s --timeout=5s --start-period=240s --retries=3 CMD ["python3", "/healthcheck.py"]
STOPSIGNAL SIGINT
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "bridge", "bridge.launch.py"]

FROM base AS runtime
COPY --from=dashboard /ui/dist /workspace/nuevo_bridge_source/static

FROM runtime AS mujoco
RUN apt-get update && apt-get install -y --no-install-recommends \
        libgl1 libglx-mesa0 libgl1-mesa-dri libglfw3 libxinerama1 libxcursor1 libxi6 \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages 'mujoco-core[rendering]==4.2.0'

# Only the robot needs the camera loopback client and vision runtime.
FROM base AS robot
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-opencv ros-jazzy-v4l2-camera ffmpeg v4l-utils \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages --no-deps ncnn==1.0.20260114
COPY --from=dashboard /ui/dist /workspace/nuevo_bridge_source/static
