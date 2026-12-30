# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Fake ``docker image inspect`` documents of engine and Core images (P3.07 tests)."""
from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass, field

from rby1_sim.image import labels as L

ENGINE_DIGEST = "sha256:" + "e" * 64
CORE_DIGEST = "sha256:" + "c" * 64
CORE_IMAGE = f"example/rby1-sim@{CORE_DIGEST}"
CORE_COMMIT = "45ef6ef0d4da7f02ee698f66621cf46a613e297c"
SDK_COMMIT = "dc2b2c3"
CONTROL_SHA256 = "d" * 64
CONTROL_FILE = "sim/control/m_1.3.json"
CONTROL_PATH = f"{L.CORE_APP_DIR}/{CONTROL_FILE}"


def build_info(**changes: object) -> dict:
    document = {
        "schema": "rby1.core.build_info",
        "schema_version": "1.0",
        "robot": "m",
        "model_version": "1.3",
        "robot_name": "rby1m",
        "core_version": "0.13.0",
        "core_commit": CORE_COMMIT,
        "sdk_version": "0.10.2",
        "sdk_commit": SDK_COMMIT,
        "control_json": {"file": CONTROL_FILE, "file_sha256": CONTROL_SHA256},
    }
    document.update(changes)
    return document


def control_json(**changes: object) -> dict:
    """The part of a Core control JSON (rby1.sim.control 1.0) the image check reads."""
    document = {"schema": "rby1.sim.control", "schema_version": "1.0", "servo_model": "v1"}
    document.update(changes)
    return document


def core_labels(**changes: str) -> dict[str, str]:
    labels = {
        L.ROBOT: "m",
        L.MODEL_VERSION: "1.3",
        L.CORE_VERSION: "0.13.0",
        L.CORE_COMMIT: CORE_COMMIT,
        L.SDK_COMMIT: SDK_COMMIT,
        L.CONTROL_SHA256: CONTROL_SHA256,
        L.CONTROL_SERVO_MODEL: "v1",
    }
    labels.update(changes)
    return labels


def engine_labels(**changes: str) -> dict[str, str]:
    labels = {
        **core_labels(),
        L.ENGINE: "isaac",
        L.CORE_IMAGE: CORE_IMAGE,
        L.SIM_VERSION: "1.0.0",
        L.SIM_COMMIT: "f" * 40,
        L.SDK_VERSION: "0.10.2",
        L.ISAAC_VERSION: "6.2.0",
    }
    labels.update(changes)
    return {key: value for key, value in labels.items() if value is not None}


def inspect(labels: Mapping[str, str], digest: str = ENGINE_DIGEST, repository: str = "example/rby1-sim-isaac",
            image_id: str | None = None) -> dict:
    return {
        "Id": image_id or digest,
        "RepoDigests": [f"{repository}@{digest}"],
        "Config": {"Labels": dict(labels)},
    }


@dataclass
class FakeImages:
    """DockerImages backed by dictionaries; records what was asked."""

    inspects: dict[str, Mapping] = field(default_factory=dict)
    files: dict[tuple[str, str], bytes] = field(default_factory=dict)
    asked: list[tuple[str, str]] = field(default_factory=list)

    def add(self, reference: str, document: Mapping, info: Mapping | None = None,
            control: Mapping | None = None) -> FakeImages:
        """An image; with ``info`` it holds that build_info.json and the control JSON it names (``control``)."""
        self.inspects[reference] = document
        if info is not None:
            self.files[(reference, L.BUILD_INFO_PATH)] = json.dumps(info).encode()
            file = (info.get("control_json") or {}).get("file")
            if file:
                self.files[(reference, f"{L.CORE_APP_DIR}/{file}")] = json.dumps(control or control_json()).encode()
        return self

    def inspect(self, reference: str) -> Mapping:
        self.asked.append(("inspect", reference))
        return self.inspects[reference]

    def read_file(self, reference: str, path: str) -> bytes | None:
        self.asked.append(("read_file", reference))
        return self.files.get((reference, path))
