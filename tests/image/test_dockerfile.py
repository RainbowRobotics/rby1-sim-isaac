# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""docker/isaac.Dockerfile agrees with release.toml, the label contract and the build tool (P3.06) [오프]."""
from __future__ import annotations

import re
from pathlib import Path

from image_fakes import FakeImages, core_labels, inspect

from rby1_sim import release
from rby1_sim.cli.host import TELEMETRY_OFF_VARIABLE
from rby1_sim.image import build
from rby1_sim.image import labels as L
from rby1_sim.models.registry import ModelId

REPO = Path(__file__).resolve().parents[2]
DOCKERFILE = (REPO / build.DOCKERFILE).read_text(encoding="utf-8")

# What each Isaac Sim base runs pip with, read from the base itself, keyed by the digest of ISAAC_BASE. CI never
# downloads the base (tools/ci/image_build.py), and its config names no Python, so this table is how a bump of
# ISAAC_BASE is made to re-read them: the builder stages would otherwise write a wrong-ABI wheel or a #! line to a
# missing interpreter without any CI job noticing. Read a new base with
#   docker run --rm --network none --entrypoint /isaac-sim/python.sh <ISAAC_BASE> -c \
#     "import sys, pip; print('%d.%d' % sys.version_info[:2], sys.executable, pip.__version__)"
# which prints PYTHON_VERSION, BASE_PYTHON and BASE_PIP_VERSION in that order.
BASE_PYTHON_OF_BASE = {
    # Isaac Sim 6.2.0 (Python 3.12.14), read 2026-12-20
    "sha256:a025b65a7442d56806a1cc3f5eed081caf736c24b72d62dccf68ef66945d8690":
        ("3.12", "/isaac-sim/kit/python/bin/python3", "26.2.1"),
}


def stages() -> dict[str, list[str]]:
    """Instructions per stage name (continuation lines joined)."""
    joined = re.sub(r"\\\n", " ", DOCKERFILE)
    result: dict[str, list[str]] = {}
    current = None
    for line in joined.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        match = re.match(r"FROM\s+(?:--platform=\S+\s+)?\S+(?:\s+AS\s+(\S+))?", line, re.IGNORECASE)
        if match:
            current = match[1] or "<unnamed>"
            result[current] = []
        elif current is not None:
            result[current].append(line)
    return result


def default_arg(name: str) -> str:
    return re.search(rf"^ARG {name}=(\S+)$", DOCKERFILE, re.MULTILINE)[1]


def test_the_base_is_the_isaac_release_of_release_toml_by_digest() -> None:
    version = release.load(REPO).isaac.version
    assert default_arg("ISAAC_VERSION") == version
    assert re.fullmatch(rf"nvcr\.io/nvidia/isaac-sim:{re.escape(version)}@sha256:[0-9a-f]{{64}}",
                        default_arg("ISAAC_BASE"))


def test_the_final_stage_only_copies_with_link() -> None:
    final = stages()["runtime"]
    assert not [line for line in final if line.split()[0].upper() in {"RUN", "ADD", "WORKDIR"}]
    copies = [line for line in final if line.upper().startswith("COPY")]
    assert copies and all(" --link " in f" {line} " for line in copies)
    # --chown in a --link copy would hand the parents it creates (/opt) to the new owner
    assert not [line for line in copies if "--chown" in line]


def test_every_build_arg_the_tool_passes_is_declared_and_every_label_arg_is_passed() -> None:
    declared = set(re.findall(r"^ARG (\w+)", DOCKERFILE, re.MULTILINE))
    core = FakeImages().add("core:1", inspect(core_labels()))
    plan = build.plan_build(release.load(REPO), ModelId("m", "1.3"), "core:1", core,
                            build.SourceTree(REPO, "a" * 40, dirty=False))
    passed = set(plan.build_args)
    assert passed <= declared
    # only these keep their Dockerfile defaults
    assert declared - passed == {"ISAAC_VERSION", "ISAAC_BASE", "PYTHON_VERSION", "BASE_PYTHON", "BASE_PIP_VERSION",
                                 "BUILDER_BASE", "TARGETARCH"}


def from_lines() -> dict[str, str]:
    """The image each stage starts from."""
    return {match[2] or "<unnamed>": match[1] for match in
            re.finditer(r"^FROM\s+(?:--platform=\S+\s+)?(\S+)(?:\s+AS\s+(\S+))?", DOCKERFILE, re.MULTILINE)}


def test_only_the_runtime_stage_starts_from_isaac_sim() -> None:
    # P3.15: a build that does not load the image never downloads the Isaac Sim base (a hosted runner has ~14 GB)
    assert [stage for stage, image in from_lines().items() if "ISAAC_BASE" in image] == ["runtime"]
    assert from_lines()["tree-base"] == "${BUILDER_BASE}"
    assert list(stages())[-1] == "runtime"  # a build without --target builds the image


def test_the_builder_runs_the_python_minor_version_of_the_base() -> None:
    builder = re.fullmatch(r"python:(\d+\.\d+)-slim-\w+@sha256:[0-9a-f]{64}", default_arg("BUILDER_BASE"))
    assert builder and builder[1] == default_arg("PYTHON_VERSION")
    assert default_arg("BASE_PYTHON").startswith("/isaac-sim/")
    assert re.fullmatch(r"\d+(\.\d+)+", default_arg("BASE_PIP_VERSION"))


def test_the_python_pins_are_those_read_from_the_pinned_base() -> None:
    digest = default_arg("ISAAC_BASE").split("@", 1)[1]
    assert digest in BASE_PYTHON_OF_BASE, (
        f"ISAAC_BASE {digest} is not in BASE_PYTHON_OF_BASE: read its Python from the base (see the comment there) "
        "and update PYTHON_VERSION, BASE_PYTHON and BASE_PIP_VERSION in docker/isaac.Dockerfile")
    pins = (default_arg("PYTHON_VERSION"), default_arg("BASE_PYTHON"), default_arg("BASE_PIP_VERSION"))
    assert pins == BASE_PYTHON_OF_BASE[digest]


def test_the_delta_stage_copies_what_the_runtime_stage_copies() -> None:
    def copies(stage: str) -> list[str]:
        return [line for line in stages()[stage] if line.upper().startswith("COPY")]
    assert copies("delta") == copies("runtime") and from_lines()["delta"] == "scratch"


def test_the_dockerfile_writes_every_label_of_the_contract() -> None:
    written = set(re.findall(r"^\s*((?:com\.rainbow-robotics|org\.opencontainers)\.[\w.\-]+)=", DOCKERFILE,
                             re.MULTILINE))
    assert set(L.CORE_LABELS) | set(L.ENGINE_LABELS) <= written


def test_the_image_sends_no_usage_data_on_its_own() -> None:
    # DEC-88: also for a container that rby1-sim run did not start.
    environment = " ".join(line for line in stages()["runtime"] if line.startswith("ENV "))
    assert f"{TELEMETRY_OFF_VARIABLE}=1" in environment.split()


def test_paths_have_no_empty_entries() -> None:
    for name in ("LD_LIBRARY_PATH", "PYTHONPATH"):
        value = re.search(rf"{name}=(\S+)", DOCKERFILE)[1]
        assert "" not in value.split(":"), name


def test_the_license_files_ship_with_the_package_and_beside_the_notices() -> None:
    # Apache-2.0 section 4(a): pip puts the LICENSE and NOTICE of /work into the plant's dist-info/licenses/
    assert "COPY pyproject.toml README.md LICENSE NOTICE /work/" in stages()["sim-tree"]
    assert "COPY LICENSE NOTICE docker/isaac/NOTICE.md /out/opt/rby1/sim/licenses/" in stages()["skeleton"]
    assert (REPO / "LICENSE").is_file() and (REPO / "NOTICE").is_file()


def test_core_is_installed_where_the_install_paths_say() -> None:
    assert "/out/opt/rby1/core/" in DOCKERFILE and L.CORE_ROOT == "/opt/rby1/core"
    assert "ln -s /opt/rby1/core /out/opt/rby1-sim-isaac/sdk" in DOCKERFILE
    assert 'ENTRYPOINT ["/opt/rby1/sim/bin/entrypoint.sh"]' in DOCKERFILE


def test_the_image_replaces_the_health_check_of_its_base() -> None:
    # The base's reads the log of an app this image does not run: the container stayed "unhealthy" for its whole life.
    assert 'CMD ["/opt/rby1/sim/bin/healthcheck.sh"]' in next(
        line for line in stages()["runtime"] if line.startswith("HEALTHCHECK"))


def test_the_image_never_accepts_the_license_itself() -> None:
    assert "ACCEPT_EULA" not in DOCKERFILE  # DEC-94: the user types it
