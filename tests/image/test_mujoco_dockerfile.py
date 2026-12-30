# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""docker/mujoco.Dockerfile agrees with DEC-11, the label contract and the build tool (P4.05) [오프]."""
from __future__ import annotations

import re
from pathlib import Path

from image_fakes import FakeImages, core_labels, inspect

from rby1_sim import release
from rby1_sim.image import build
from rby1_sim.image import labels as L
from rby1_sim.models.registry import ModelId
from rby1_sim.mujoco.version import MUJOCO_VERSION

REPO = Path(__file__).resolve().parents[2]
DOCKERFILE = (REPO / build.MUJOCO_DOCKERFILE).read_text(encoding="utf-8")
REQUIREMENTS = (REPO / "docker" / "mujoco" / "requirements.txt").read_text(encoding="utf-8")


def stages() -> dict[str, list[str]]:
    """Instructions per stage name (continuation lines joined)."""
    joined = re.sub(r"\\\n", " ", DOCKERFILE)
    result: dict[str, list[str]] = {}
    current = None
    for line in joined.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        match = re.match(r"FROM\s+\S+(?:\s+AS\s+(\S+))?", line, re.IGNORECASE)
        if match:
            current = match[1] or "<unnamed>"
            result[current] = []
        elif current is not None:
            result[current].append(line)
    return result


def default_arg(name: str) -> str:
    return re.search(rf"^ARG {name}=(\S+)$", DOCKERFILE, re.MULTILINE)[1]


def requirement_pins() -> dict[str, str]:
    lines = [line.strip() for line in REQUIREMENTS.splitlines() if line.strip() and not line.startswith("#")]
    return dict(line.split("==", 1) for line in lines)


def test_the_base_is_ubuntu_22_04_by_digest() -> None:
    # Python 3.10, the lowest Python of rby1_sim, from the distribution, so the image needs no Python build.
    assert re.fullmatch(r"ubuntu:22\.04@sha256:[0-9a-f]{64}", default_arg("UBUNTU_BASE"))


def test_the_mujoco_is_core_s() -> None:
    # DEC-11: the label, the venv's pin and the plant's guard name the MuJoCo built into Core.
    assert default_arg("MUJOCO_VERSION") == MUJOCO_VERSION
    assert requirement_pins()["mujoco"] == MUJOCO_VERSION


def test_every_requirement_is_pinned_and_installed_from_wheels() -> None:
    # A wheel-only, fully pinned venv builds the same image on amd64 and arm64 without a compiler.
    lines = [line.strip() for line in REQUIREMENTS.splitlines() if line.strip() and not line.startswith("#")]
    assert lines and all(re.fullmatch(r"[a-z0-9\-]+==[\w.]+", line) for line in lines)
    assert "--only-binary=:all:" in DOCKERFILE


def test_the_final_stage_only_copies_with_link() -> None:
    final = stages()["runtime"]
    assert not [line for line in final if line.split()[0].upper() in {"RUN", "ADD"}]
    copies = [line for line in final if line.upper().startswith("COPY")]
    assert copies and all(" --link " in f" {line} " for line in copies)
    # --chown in a --link copy would hand the parents it creates (/opt) to the new owner
    assert not [line for line in copies if "--chown" in line]
    assert list(stages())[-1] == "runtime"  # a build without --target builds the image


def test_core_is_copied_with_the_owner_of_the_container_user() -> None:
    assert "COPY --chown=1234:1234 --from=core /root/exe/ /out/opt/rby1/core/" in stages()["core-tree"]
    assert L.CORE_ROOT == "/opt/rby1/core" and "USER 1234:1234" in stages()["runtime"]


def test_the_license_files_ship_with_the_package_and_beside_the_notices() -> None:
    assert "COPY pyproject.toml README.md LICENSE NOTICE /work/" in stages()["sim-tree"]
    assert "COPY LICENSE NOTICE docker/mujoco/NOTICE.md /out/opt/rby1/sim/licenses/" in stages()["sim-tree"]


def test_every_build_arg_the_tool_passes_is_declared() -> None:
    declared = set(re.findall(r"^ARG (\w+)", DOCKERFILE, re.MULTILINE))
    core = FakeImages().add("core:1", inspect(core_labels()))
    plan = build.plan_build(release.load(REPO), ModelId("m", "1.3"), "core:1", core,
                            build.SourceTree(REPO, "a" * 40, dirty=False), engine=L.MUJOCO_ENGINE)
    assert set(plan.build_args) <= declared
    # only these keep their Dockerfile defaults
    assert declared - set(plan.build_args) == {"UBUNTU_BASE", "MUJOCO_VERSION"}


def test_the_dockerfile_writes_every_label_of_the_contract() -> None:
    written = set(re.findall(r"^\s*((?:com\.rainbow-robotics|org\.opencontainers)\.[\w.\-]+)=", DOCKERFILE,
                             re.MULTILINE))
    assert set(L.CORE_LABELS) | set(L.MUJOCO_ENGINE_LABELS) <= written
    assert 'com.rainbow-robotics.rby1.engine="mujoco"' in DOCKERFILE


def test_paths_have_no_empty_entries() -> None:
    value = re.search(r"PYTHONPATH=(\S+)", DOCKERFILE)[1]
    assert "" not in value.split(":")


def test_the_image_sets_no_library_path_for_the_plant() -> None:
    # Core's directory holds its own libmujoco.so.3.2.0: an image-wide LD_LIBRARY_PATH would make the plant's Python
    # load it instead of the wheel's (DEC-11). Core gets the path with `docker exec --env` (rby1_sim.cli.isolation).
    runtime = " ".join(stages()["runtime"])
    assert "LD_LIBRARY_PATH" not in runtime


def test_the_plant_is_the_entry_point_under_tini() -> None:
    # tini forwards TERM/INT to the plant and returns its exit code (DEC-08); Core is started with docker exec.
    assert ('ENTRYPOINT ["/usr/bin/tini", "-g", "--", "/opt/rby1/sim/venv/bin/python", "-m", "rby1_sim.mujoco"]'
            in DOCKERFILE)
