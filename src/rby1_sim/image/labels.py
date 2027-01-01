# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Label keys of the engine images (docs/image.md "Labels").

Two groups:

- The Core labels, copied from the Core image ``rby1-sim`` with the same keys and values. Core derives each one
  from its ``build_info.json`` (contract ``rby1.core.build_info`` 1.0 or 1.1, which only adds ``mujoco_version``),
  so :data:`CORE_BUILD_INFO_FIELDS` can check them against the ``build_info.json`` the engine image actually holds.
- The engine labels, which only the engine image has: what it was built from (Core image, base, rby1_sim commit)
  and what it ships besides Core (rby1-sdk, rby1_sim, Isaac Sim version).

No label holds a path, an address or an author e-mail (DEC-27, DEC-28).
"""
from __future__ import annotations

from collections.abc import Callable, Mapping
from types import MappingProxyType

PREFIX = "com.rainbow-robotics.rby1."

# --- Core labels (written by Core's docker/sim.dockerfile; the engine image repeats them) ---
ROBOT = PREFIX + "robot"
MODEL_VERSION = PREFIX + "model_version"
CORE_VERSION = PREFIX + "core.version"
CORE_COMMIT = PREFIX + "core.commit"
SDK_COMMIT = PREFIX + "sdk.commit"
CONTROL_SHA256 = PREFIX + "control.sha256"
CONTROL_SERVO_MODEL = PREFIX + "control.servo_model"
CORE_LABELS = (ROBOT, MODEL_VERSION, CORE_VERSION, CORE_COMMIT, SDK_COMMIT, CONTROL_SHA256, CONTROL_SERVO_MODEL)

# --- Engine labels (docker/isaac.Dockerfile, docker/mujoco.Dockerfile) ---
ENGINE = PREFIX + "engine"
CORE_IMAGE = PREFIX + "core.image"  # "<reference>@sha256:<hex>" of the Core image Core was copied from
SIM_VERSION = PREFIX + "sim.version"  # rby1_sim package version
SIM_COMMIT = PREFIX + "sim.commit"  # 40-hex commit of the build context, "-dirty" appended for a live work tree
SDK_VERSION = PREFIX + "sdk.version"  # rby1-sdk Python wheel in the image
ISAAC_VERSION = PREFIX + "isaac.version"
MUJOCO_VERSION = PREFIX + "mujoco.version"  # the mujoco Python package of the plant (DEC-11: Core's MuJoCo)
# The Isaac image's engine labels (the name predates the MuJoCo image and stays for its readers).
ENGINE_LABELS = (ENGINE, CORE_IMAGE, SIM_VERSION, SIM_COMMIT, SDK_VERSION, ISAAC_VERSION)
# The MuJoCo image ships no Isaac Sim; its rby1-sdk wheel powers the session's Core off and on for a reset (P3.10).
MUJOCO_ENGINE_LABELS = (ENGINE, CORE_IMAGE, SIM_VERSION, SIM_COMMIT, SDK_VERSION, MUJOCO_VERSION)

OCI_TITLE = "org.opencontainers.image.title"
OCI_VERSION = "org.opencontainers.image.version"
OCI_REVISION = "org.opencontainers.image.revision"
OCI_BASE_NAME = "org.opencontainers.image.base.name"

ISAAC_ENGINE = "isaac"
ISAAC_IMAGE_TITLE = "rby1-sim-isaac"
MUJOCO_ENGINE = "mujoco"
MUJOCO_IMAGE_TITLE = "rby1-sim-mujoco"
# The value of the engine label -> the engine labels such an image must carry.
ENGINE_LABELS_OF: Mapping[str, tuple[str, ...]] = MappingProxyType({
    ISAAC_ENGINE: ENGINE_LABELS,
    MUJOCO_ENGINE: MUJOCO_ENGINE_LABELS,
})

# Where Core is in an engine image (DEC-10, decisions.md "Install paths").
CORE_ROOT = "/opt/rby1/core"
CORE_APP_DIR = CORE_ROOT + "/app"  # Core's <exe_dir>: build_info.json names the control JSON relative to it
BUILD_INFO_PATH = CORE_APP_DIR + "/build_info.json"
# Notices of the third-party software in Core, from the Core image; docker/*/NOTICE.md refer to them.
CORE_NOTICES_PATH = CORE_APP_DIR + "/licenses/THIRD_PARTY_NOTICES.md"


def _field(*keys: str) -> Callable[[Mapping], str]:
    def read(build_info: Mapping) -> str:
        value: object = build_info
        for key in keys:
            value = value.get(key) if isinstance(value, Mapping) else None
        # build_info writes an unknown commit as null; Core labels it as an empty string, which is not a match.
        return "" if value is None else str(value)
    return read


# build_info.json key of the MuJoCo version Core is built with (rby1.core.build_info 1.1; absent in 1.0, may be null):
# a MuJoCo image's MUJOCO_VERSION label must equal it (DEC-11). Same key as rby1_sim.mujoco.version reads.
BUILD_INFO_MUJOCO_VERSION = "mujoco_version"

# Core label -> the build_info.json field it equals (as Core's tools/sim-image/sim_image.py derives it).
# control.servo_model is not in build_info but in the control JSON it names; verify.content_problems checks it there.
CORE_BUILD_INFO_FIELDS: dict[str, Callable[[Mapping], str]] = {
    ROBOT: _field("robot"),
    MODEL_VERSION: _field("model_version"),
    CORE_VERSION: _field("core_version"),
    CORE_COMMIT: _field("core_commit"),
    SDK_COMMIT: _field("sdk_commit"),
    CONTROL_SHA256: _field("control_json", "file_sha256"),
}
