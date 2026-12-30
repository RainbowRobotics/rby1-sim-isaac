# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Provenance of generated golden data: source blobs, tool versions and host flags.

Everything here must be deterministic on one host, because the golden files are
required to regenerate byte for byte.
"""
from __future__ import annotations

import hashlib
import platform
import subprocess
import sys
from pathlib import Path

import numpy as np

# The servo semantics are frozen at this sim commit (DEC-29, servo_model v1).
SOURCE_COMMIT = "4bb8828370bf3be8ef714099dd6f1acecaef0c21"

# Git blob SHAs of the servo sources at SOURCE_COMMIT (`git ls-tree 4bb8828 src/`).
SOURCE_BLOB_SHAS = {
    "src/config.py": "7995fbd29507c6312f9da14088172329f1440206",
    "src/motor_profiles.py": "a06fafd5c89243a7c153ca1e5d1cfdd399472a0b",
    "src/rby1_controller.py": "60da1d825efde4d2d53951dd8eaec1c218ea86fd",
    "src/rby1_task.py": "4ed2dee707fb97625dd2eee5b7cdf4bb20228b61",
}

# The flat assets of SOURCE_COMMIT. Since P5.04 assets/ holds layered robots and these paths only forward to them,
# so the frozen servo reads its torque limits from these blobs in git history (frozen_asset).
ASSET_BLOB_SHAS = {
    "assets/model_v_1_2_a.usd": "3c0c198d0b5130ddf8eb4ed995cc70e318e91139",
    "assets/model_v_1_2_m.usd": "1da3f206839a6addf67d41c373e5d7b1debc5b63",
    "assets/model_v_1_3_m.usd": "f4d35c4e87c359625cf57d83923d4de94696a6d9",
}

# Only the flags that can change floating-point results of numpy kernels (tanh SIMD paths).
_RELEVANT_CPU_FLAGS = ("sse2", "sse4_2", "avx", "avx2", "fma", "avx512f")

REPO_ROOT = Path(__file__).resolve().parents[2]


def git_blob_sha(path: Path) -> str:
    """Git blob SHA-1 of a file, computed without git so it works in any checkout or archive."""
    data = path.read_bytes()
    return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def frozen_asset(relative: str, destination: Path) -> Path:
    """``relative`` (a key of ASSET_BLOB_SHAS) as it was at SOURCE_COMMIT, written into ``destination``."""
    blob = ASSET_BLOB_SHAS[relative]
    result = subprocess.run(["git", "-C", str(REPO_ROOT), "cat-file", "blob", blob], capture_output=True, check=False)
    if result.returncode != 0:
        raise SystemExit(f"{relative} of {SOURCE_COMMIT[:7]} (blob {blob}) is not in this checkout's history: "
                         "git fetch --unshallow")
    path = destination / Path(relative).name
    path.write_bytes(result.stdout)
    if git_blob_sha(path) != blob:
        raise SystemExit(f"{path}: content is not blob {blob}")
    return path


def blob_shas(paths: list[str], root: Path = REPO_ROOT) -> dict[str, str]:
    return {rel: git_blob_sha(root / rel) for rel in paths}


# Servo sources of the P1 package layout (src/rby1_sim of the P1 releases, before P3.03 removed the servo),
# relative to src/. The four flat files moved there without a logic change; RBY1ModelConfig (model keys,
# motor_group_overrides that pick the arm_6 gains and delays) left rby1_task.py for models/registry.py, and the USD
# path that the torque limit is read from resolves in common/paths.py. Since P3.03 the package has no servo, so a
# regression run takes a P1 or 4bb8828 src/ from git.
PACKAGE_SERVO_SOURCES = (
    "rby1_sim/servo_legacy/constants.py",
    "rby1_sim/servo_legacy/motor_profiles.py",
    "rby1_sim/servo_legacy/controller.py",
    "rby1_sim/isaac/task.py",
    "rby1_sim/models/registry.py",
    "rby1_sim/common/paths.py",
    # Parses the servo environment variables (RBY1_PD_VELOCITY_WINDOW, RBY1_FRICTION_VELOCITY_EPS, ...).
    "rby1_sim/common/env_values.py",
)

# Package modules the harness also loads that cannot change a servo output: package docstrings
# (and the distribution version lookup) and the exception classes with their exit codes.
PACKAGE_NON_SERVO_MODULES = (
    "rby1_sim/__init__.py",
    "rby1_sim/common/__init__.py",
    "rby1_sim/common/errors.py",
    "rby1_sim/isaac/__init__.py",
    "rby1_sim/models/__init__.py",
    "rby1_sim/servo_legacy/__init__.py",
)


def is_package_layout(src_dir: Path) -> bool:
    """True for a src/ of the P1 package layout with its Python servo (``rby1_sim.servo_legacy``)."""
    return (src_dir / "rby1_sim" / "servo_legacy" / "controller.py").is_file()


def is_flat_layout(src_dir: Path) -> bool:
    """True for the flat src/ of 4bb8828 and earlier (``rby1_controller.py`` next to ``rby1_task.py``).

    The rby1_sim checkouts also have a ``rby1_task.py``: a deprecated alias of the package module, not the servo.
    """
    return (src_dir / "rby1_controller.py").is_file() and not (src_dir / "rby1_sim").is_dir()


def has_servo_sources(src_dir: Path) -> bool:
    """Whether ``src_dir`` holds the Python servo the generators run: 4bb8828 (flat) or a P1 package layout."""
    return is_flat_layout(src_dir) or is_package_layout(src_dir)


def source_blob_shas(src_dir: Path) -> dict[str, str]:
    """Blob SHAs of the servo sources actually imported, keyed by their repository path."""
    if is_package_layout(src_dir):
        return {f"src/{rel}": git_blob_sha(src_dir / rel) for rel in PACKAGE_SERVO_SOURCES}
    return {rel: git_blob_sha(src_dir / Path(rel).name) for rel in SOURCE_BLOB_SHAS}


def is_frozen_source(src_dir: Path) -> bool:
    return source_blob_shas(src_dir) == SOURCE_BLOB_SHAS


def check_sources(src_dir: Path, out_dir: Path, committed_dir: Path) -> None:
    """Committed goldens come only from the frozen v1 sources (DEC-29).

    Any other source with the servo (a P1 package layout) may run only into another
    directory, as a regression run whose output is compared with the committed files. A src/
    without the servo (this checkout since P3.03) is refused.
    """
    if not has_servo_sources(src_dir):
        print(f"{src_dir} holds no Python servo: the rby1_sim package lost it in P3.03 (the rby1 core runs the "
              f"servo). Run the generators on the frozen v1 sources: git archive {SOURCE_COMMIT[:7]} src | tar -x "
              "-C DIR, then --src DIR/src.", file=sys.stderr)
        raise SystemExit(3)  # DEC-08: configuration error
    if is_frozen_source(src_dir):
        return
    out, committed = out_dir.resolve(), committed_dir.resolve()
    if out == committed or committed in out.parents:
        print(f"servo sources in {src_dir} differ from {SOURCE_COMMIT[:7]}: goldens in {committed_dir} must come "
              "from the frozen v1 sources (DEC-29). Write a regression run elsewhere (--out) and compare it, or "
              f"generate from a {SOURCE_COMMIT[:7]} src/ (--src).", file=sys.stderr)
        raise SystemExit(3)  # DEC-08: configuration error
    print(f"regression run: servo sources in {src_dir} are not the frozen {SOURCE_COMMIT[:7]} files; "
          f"compare {out_dir} with {committed_dir}", file=sys.stderr)


def cpu_flags() -> list[str]:
    try:
        text = Path("/proc/cpuinfo").read_text()
    except OSError:
        return []
    for line in text.splitlines():
        if line.startswith("flags"):
            present = set(line.split(":", 1)[1].split())
            return [flag for flag in _RELEVANT_CPU_FLAGS if flag in present]
    return []


def numpy_dispatch() -> dict[str, str]:
    """SIMD target numpy picked for the kernels a golden depends on.

    numpy's float64 tanh has an X86_V3 (AVX2/FMA) kernel that differs from libm by
    a few ulp, so torque-friction payloads depend on this value.
    """
    from numpy.lib import introspect

    info = introspect.opt_func_info(func_name="^tanh$", signature="float64")
    return {"tanh_float64": info.get("tanh", {}).get("dd", {}).get("current", "unknown")}


def generator_block(tool_files: list[str], src_dir: Path) -> dict:
    """Provenance block of the S00 parameter files: the DEC-19 keys plus the tool blobs and host."""
    return {
        "commit": SOURCE_COMMIT,
        "source_blob_shas": source_blob_shas(src_dir),
        "tool_blob_shas": blob_shas(tool_files),
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "machine": platform.machine(),
        "cpu_flags": cpu_flags(),
        "byteorder": sys.byteorder,
    }


def golden_generator_block(src_dir: Path) -> dict:
    """Exactly the `generator` keys DEC-19 defines, so a strict reader accepts the vector header."""
    return {
        "commit": SOURCE_COMMIT,
        "source_blob_shas": source_blob_shas(src_dir),
        "numpy_version": np.__version__,
        "cpu_flags": cpu_flags(),
    }


def host_block() -> dict:
    """Host facts that may change a regenerated header (and, through numpy_dispatch, friction payloads)."""
    return {
        "python_version": platform.python_version(),
        "machine": platform.machine(),
        "byteorder": sys.byteorder,
        "numpy_dispatch": numpy_dispatch(),
    }
