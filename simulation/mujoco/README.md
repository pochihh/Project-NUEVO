# MuJoCo simulation

This folder is reserved for the planned physics simulator in the laptop Docker environment. The [current laptop walkthrough](../../docs/getting-started/laptop.md) uses simulated Arduino telemetry and LiDAR. It runs without MuJoCo.

| Folder | Planned contents |
| --- | --- |
| [models/](models/) | Reusable robot and mechanism definitions in MuJoCo XML (MJCF) |
| [scenes/](scenes/) | Complete environments that place a robot model in a test world |
| [assets/](assets/) | Meshes and textures referenced by models and scenes |
| [src/](src/) | Code to step the simulation and exchange sensor readings and commands with NUEVO |
