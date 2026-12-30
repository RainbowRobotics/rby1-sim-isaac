#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The CI job of the three-plant SIL (P4.07): plants a and b on a CPU runner, from the MuJoCo engine image (P4.05).

    python tools/sil/ci_job.py --model m_v1.3 --work-dir DIR [--core-image REF] [--keep-image]

1. The Core image: ``--core-image``, else the one release.toml pins for the model (``core_image``, schema 1.1).
   Without either there is no Core to compare (the CI stub Core of tools/ci/image_build.py has no ``app_main``):
   the job says so as a notice and in the step summary and exits 0, as the image jobs build on a stub until then.
2. Builds the MuJoCo engine image on it (``python -m rby1_sim.image build --engine mujoco``, a local tag).
3. ``three_plant.py run --plants a,b`` into ``DIR/sil-<model>``; its report goes to the step summary.
4. Removes the image tag (``--keep-image`` keeps it).

Exit codes: those of three_plant.py (0 pass, 4 a gate failed, 3 environment, 5 plant lost), or of the build.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools" / "ci"))

import image_build  # noqa: E402  (annotations, step summary, release.toml's Core image)

from rby1_sim import release as release_pins  # noqa: E402
from rby1_sim.common.errors import ExitCode  # noqa: E402
from rby1_sim.models.registry import parse_model  # noqa: E402

LOCAL_TAG = "rby1-sim-mujoco-sil"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", required=True, help="robot model, e.g. m_v1.3")
    parser.add_argument("--work-dir", type=Path, required=True, help="where the SIL output goes")
    parser.add_argument("--core-image", default="", help="Core image (default: release.toml core_image)")
    parser.add_argument("--keep-image", action="store_true", help="keep the MuJoCo image tag afterwards")
    args = parser.parse_args(argv)
    model = parse_model(args.model)
    core_image = args.core_image or image_build.core_image_of(release_pins.load(REPO_ROOT), model)
    if not core_image:
        message = (f"three-plant SIL {model.display_name}: skipped, release.toml pins no Core image for it "
                   "(the CI stub Core cannot run); it runs once a P2 or later Core image is pinned")
        image_build.annotate("notice", message)
        image_build.write_step_summary([f"- {message}"])
        return ExitCode.OK
    tag = f"{LOCAL_TAG}:ci-{model.robot}_v{model.version}"
    build = [sys.executable, "-m", "rby1_sim.image", "build", "--engine", "mujoco", "--model", args.model,
             "--core-image", core_image, "--tag", tag]
    code = subprocess.run(build, cwd=REPO_ROOT, check=False).returncode
    if code != 0:
        image_build.annotate("error", f"the MuJoCo engine image on {core_image} did not build (exit {code})")
        return code
    out = args.work_dir / f"sil-{model.robot}_v{model.version}"
    try:
        code = subprocess.run([sys.executable, str(REPO_ROOT / "tools" / "sil" / "three_plant.py"), "run",
                               "--model", args.model, "--mujoco-image", tag, "--plants", "a,b", "--out", str(out)],
                              cwd=REPO_ROOT, check=False).returncode
    finally:
        if not args.keep_image:
            subprocess.run(["docker", "image", "rm", tag], capture_output=True, check=False)
    report = out / "report.txt"
    lines = [f"### Three-plant SIL {model.display_name} (a: Core sim mode, b: MuJoCo plant), exit {code}", "",
             "```", *(report.read_text(encoding="utf-8").splitlines() if report.is_file() else ["no report"]),
             "```"]
    image_build.write_step_summary(lines)
    if code != 0:
        image_build.annotate("error", f"three-plant SIL {model.display_name} exited {code} (see the step summary)")
    return code


if __name__ == "__main__":
    sys.exit(main())
