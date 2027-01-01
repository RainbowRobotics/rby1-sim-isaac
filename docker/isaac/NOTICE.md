# Notices for the rby1-sim-isaac image

This image combines software under different licenses. Each part keeps its own license.

| Part | Where in the image | License |
|---|---|---|
| NVIDIA Isaac Sim (the base image) | `/isaac-sim` | NVIDIA Isaac Sim license: `/isaac-sim/LICENSE.txt`, third-party notices in `/isaac-sim/ThirdPartyNotices.txt` and `/isaac-sim/PACKAGE-LICENSES/` |
| RB-Y1 Core (`app_main`) and its data | `/opt/rby1/core` | Rainbow Robotics. The libraries in `app_main`, Core's MuJoCo library and the Roboto fonts: `/opt/rby1/core/app/licenses/THIRD_PARTY_NOTICES.md`, with the license texts in `third-party/` and an SPDX SBOM in `sbom.spdx.json` beside it |
| rby1_sim (the plant) and the USD assets | `/opt/rby1/sim/src`, `/opt/rby1/sim/assets` | Apache-2.0, copyright Rainbow Robotics: `/opt/rby1/sim/licenses/LICENSE` and `NOTICE` |
| rby1-sdk Python package | `/opt/rby1/sim/site-packages` | See its `rby1_sdk-*.dist-info` |

## NVIDIA Isaac Sim

Isaac Sim starts only after you accept the NVIDIA Isaac Sim Additional Software and Materials License. The
rby1-sim tools ask for that consent once (`--accept-nvidia-eula`) and never assume it; NVIDIA's anonymous usage
data collection stays off unless you opt in (`--privacy-consent`). License text:
https://www.nvidia.com/en-us/agreements/enterprise-software/isaac-sim-additional-software-and-materials-license/
