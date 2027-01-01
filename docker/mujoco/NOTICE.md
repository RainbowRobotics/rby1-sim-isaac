# Notices for the rby1-sim-mujoco image

This image combines software under different licenses. Each part keeps its own license.

| Part | Where in the image | License |
|---|---|---|
| Ubuntu 22.04 (the base image) and its packages | `/usr`, `/etc`, ... | Each package's own license: `/usr/share/doc/<package>/copyright` |
| MuJoCo, rby1-sdk and the other Python packages of the plant | `/opt/rby1/sim/venv` | Each package's own license, in its `lib/python3.10/site-packages/*.dist-info`. MuJoCo: Apache-2.0 (Google DeepMind), third-party notices in `mujoco-*.dist-info/LICENSES_THIRD_PARTY.md` |
| RB-Y1 Core (`app_main`) and its data | `/opt/rby1/core` | Rainbow Robotics. The libraries in `app_main`, Core's MuJoCo library and the Roboto fonts: `/opt/rby1/core/app/licenses/THIRD_PARTY_NOTICES.md`, with the license texts in `third-party/` and an SPDX SBOM in `sbom.spdx.json` beside it |
| rby1_sim (the plant) | `/opt/rby1/sim/src` | Apache-2.0, copyright Rainbow Robotics: `/opt/rby1/sim/licenses/LICENSE` and `NOTICE` |

The robot models (MJCF and meshes) are the ones Core installs in `/opt/rby1/core/app/models`.

Ubuntu has the source code of its packages: `apt-get source <package>` with the `deb-src` lines of
`/etc/apt/sources.list` enabled, or https://snapshot.ubuntu.com for an older version.
