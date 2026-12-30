# Notices for the rby1-sim-mujoco image

This image combines software under different licenses. Each part keeps its own license.

| Part | Where in the image | License |
|---|---|---|
| Ubuntu 22.04 (the base image) and its packages | `/usr`, `/etc`, ... | Each package's own license: `/usr/share/doc/<package>/copyright` |
| MuJoCo and the other Python packages of the plant | `/opt/rby1/sim/venv` | MuJoCo: Apache-2.0 (Google DeepMind); the others: see each `*.dist-info` |
| RB-Y1 Core (`app_main`) and its data | `/opt/rby1/core` | Rainbow Robotics; third-party notices in `/opt/rby1/core/app/licenses/` |
| Roboto Regular, Medium and Bold 2.137 (fonts of Core) | `/opt/rby1/core/app/assets/Roboto-*.ttf` | Apache-2.0, copyright 2011 Google Inc. License text: `/opt/rby1/sim/licenses/LICENSE` |
| rby1_sim (the plant) | `/opt/rby1/sim/src` | Apache-2.0, copyright Rainbow Robotics: `/opt/rby1/sim/licenses/LICENSE` and `NOTICE` |

The robot models (MJCF and meshes) are the ones Core installs in `/opt/rby1/core/app/models`.
