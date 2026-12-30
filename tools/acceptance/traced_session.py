# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim run`` with Core's per-tick servo trace (P3.16 c/d): the closed-loop recorder of the torque link.

    python tools/acceptance/traced_session.py --trace-dir DIR --trace-name NAME -- run --session S --sdk-port 50651 ...
    python tools/acceptance/traced_session.py --finish SESSION    # Ctrl-C to Core: it writes the trace and exits

The P0 recorder (``tools/golden/record_entry.py``) captures the legacy UDP link and nothing of plant protocol v1.
In torque mode Core itself records every tick of the link (``app_main --servo-trace``, P2.18): the plant position
it observed, the command table and the torque it sent, tick-aligned from state 0 of the link. This wrapper runs
the unchanged ``rby1-sim run`` and changes only two things of the session (Decorator pattern on
``isolation.plan_launch``, so the CLI's checks, port locks, readiness and cleanup all stay its own):

- ``DIR`` is bind-mounted into the session container at ``/run/rby1-sim/trace`` (it must be writable by the
  container user, uid 1234);
- Core gets ``--servo-trace /run/rby1-sim/trace/NAME``;
- ``--gpu-dynamics`` (experimental, P5.09) mounts ``gpu_dynamics.py`` and its ``.pth`` line into the image's
  ``site-packages`` and sets ``RBY1_SIM_P509_GPU_DYNAMICS=1``: the plant's scene then runs PhysX GPU dynamics (on
  Isaac Sim 6.2 ``--physics-device gpu`` alone keeps CPU dynamics);
- ``--core-override JSON`` (repeatable) hands a control JSON merge patch to Core only (``app_main
  --control-override``), for the Core-side keys (``observation``, ``protection``) that do not change the plant.
  It exists because ``rby1-sim run`` and the plant decide from the Core version whether Core reads control JSON,
  and the P2 Core still reports 0.12.0 (``release.toml`` pins 0.12.0 too), so both refuse ``--control-override``
  and ``--no-protection`` even with an image that carries control JSON (finding of P3.16, docs/acceptance/p3.md).

The trace is complete once Core exits through Ctrl-C (``--finish``, or ``rby1-sim stop`` after it); the session
then ends as it does whenever Core ends (the exit code is Core's, 5 for a clean Core exit).
"""
from __future__ import annotations

import argparse
import dataclasses
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "src") not in sys.path:
    sys.path.insert(0, str(REPO / "src"))

import json  # noqa: E402

from rby1_sim.cli import isolation  # noqa: E402
from rby1_sim.cli import main as cli_main  # noqa: E402

CONTAINER_TRACE_DIR = "/run/rby1-sim/trace"
HERE = Path(__file__).resolve().parent
IMAGE_SITE_PACKAGES = "/isaac-sim/kit/python/lib/python3.12/site-packages"  # /isaac-sim/python.sh's site dir
# host file -> name in the image's site-packages; the .pth line imports the module by that name
GPU_DYNAMICS_FILES = (("gpu_dynamics.py", "rby1_p509_gpu_dynamics.py"),
                      ("p509_gpu_dynamics.pth", "rby1_p509_gpu_dynamics.pth"))


@dataclasses.dataclass(frozen=True)
class TracedSessionLaunch(isolation.SessionLaunch):
    """A session whose Core writes its servo trace into a host directory."""

    trace_dir: Path | None = None  # None: no trace, only the Core overrides
    trace_name: str = "trace"
    core_overrides: tuple[str, ...] = ()
    gpu_dynamics: bool = False

    def run_args(self, *args_, **kwargs) -> list[str]:
        # Forward whatever the CLI passes (the launcher record since wave 7): a decorator must not narrow the signature.
        args = super().run_args(*args_, **kwargs)
        extra = []
        if self.trace_dir is not None:
            extra += ["--mount", f"type=bind,src={self.trace_dir},dst={CONTAINER_TRACE_DIR}"]
        if self.gpu_dynamics:
            for source, name in GPU_DYNAMICS_FILES:
                extra += ["--mount", f"type=bind,src={HERE / source},dst={IMAGE_SITE_PACKAGES}/{name},readonly"]
            extra += ["--env", "RBY1_SIM_P509_GPU_DYNAMICS=1"]
        if not extra:
            return args
        image_at = len(args) - len(self.plant_args()) - 1  # run_args ends with the image and the plant arguments
        return [*args[:image_at], *extra, *args[image_at:]]

    def core_exec_args(self, *args_, **kwargs) -> list[str]:
        args = super().core_exec_args(*args_, **kwargs)
        for patch in self.core_overrides:
            args += ["--control-override", patch]
        if self.trace_dir is None:
            return args
        return [*args, "--servo-trace", f"{CONTAINER_TRACE_DIR}/{self.trace_name}"]


def traced(plan_launch, trace_dir: Path | None, trace_name: str, core_overrides: tuple[str, ...] = (),
           gpu_dynamics: bool = False):
    def plan_traced_launch(*args, **kwargs) -> TracedSessionLaunch:
        launch = plan_launch(*args, **kwargs)
        fields = {f.name: getattr(launch, f.name) for f in dataclasses.fields(launch)}
        return TracedSessionLaunch(**fields, trace_dir=trace_dir, trace_name=trace_name,
                                   core_overrides=core_overrides, gpu_dynamics=gpu_dynamics)

    return plan_traced_launch


def finish(session: str) -> int:
    """Ctrl-C to the session's Core (app_main finishes the trace on SIGINT, cli/README.md)."""
    container = f"rby1-sim-{session}"
    return subprocess.run(["docker", "exec", container, "pkill", "-INT", "-x", "app_main"], check=False).returncode


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--trace-dir", type=Path,
                        help="host directory for the trace (writable by uid 1234); without it Core records nothing")
    parser.add_argument("--trace-name", default="trace", help="trace stem inside the directory")
    parser.add_argument("--core-override", action="append", default=[], metavar="JSON",
                        help="control JSON merge patch for Core only (repeatable; Core-side keys)")
    parser.add_argument("--gpu-dynamics", action="store_true",
                        help="experimental (P5.09): PhysX GPU dynamics in the plant (gpu_dynamics.py)")
    parser.add_argument("--finish", metavar="SESSION", help="send Ctrl-C to the Core of SESSION and exit")
    parser.add_argument("cli", nargs=argparse.REMAINDER, help="-- rby1-sim arguments (run ...)")
    args = parser.parse_args(argv)
    if args.finish:
        return finish(args.finish)
    cli_args = args.cli[1:] if args.cli[:1] == ["--"] else args.cli
    if cli_args[:1] != ["run"]:
        parser.error("give the rby1-sim run arguments after --")
    trace_dir = args.trace_dir.resolve() if args.trace_dir is not None else None
    if trace_dir is not None and not trace_dir.is_dir():
        parser.error(f"--trace-dir {trace_dir} is not a directory")
    for patch in args.core_override:
        json.loads(patch)  # a typo fails here, not inside the container
    isolation.plan_launch = traced(isolation.plan_launch, trace_dir, args.trace_name, tuple(args.core_override),
                                   args.gpu_dynamics)
    return cli_main.main(cli_args)


if __name__ == "__main__":
    sys.exit(main())
