# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Marks and builders of the release tests that P4.10 ports (tests/mujoco_plant/PORTING.md lists every one).

A release test whose behaviour this design does not have stays in the suite as an expected failure that names the
plan task that adds it, or the decision not to, so the gap shows in every run (``pytest -ra`` prints the reasons)
and cannot be lost:

- :func:`not_ported`: nothing to run (no module, no API). The body only says where the release test is; the test is
  not run. If the behaviour is ever added, the port replaces the body and the mark goes.
- :func:`awaiting`: the test runs and must fail today in the stated way. ``strict`` turns an unexpected pass into a
  failure, so the task that makes it pass also has to drop the mark and move the row in PORTING.md.
"""
from __future__ import annotations

import argparse
from pathlib import Path
from typing import NoReturn

import pytest
from mujoco_fixtures import REPO_ROOT

from rby1_sim import release
from rby1_sim.cli import isolation, session
from rby1_sim.cli.main import build_parser

# Why a release test is not ported; the reason of every mark starts with one. The plan tasks that had added
# behaviour (P4.04, P4.05 + P3.09, P4.07, P3.10 for MuJoCo) have all landed. What is left is not implemented and not
# ported by decision (DEC-83): a scene API, a setting of the viewer's stiffness, and the generic joint device, whose
# registry P3.12b replaced with gripper plugins (entry point group rby1_sim.devices).
BY_DECISION = "not ported by decision (DEC-83)"
NO_SCENE_API = f"{BY_DECISION}: the MuJoCo plant has no scene or object API"

PORTING = "tests/mujoco_plant/PORTING.md"
# The CLI tests' pinned release (tests/cli/fixtures): session plans must not follow the checkout's live pins.
RELEASE_TEXT = (REPO_ROOT / "tests" / "cli" / "fixtures" / "release.toml").read_text(encoding="utf-8")


def not_ported(task: str, reason: str) -> pytest.MarkDecorator:
    # run=False: the body never runs, so the test cannot pass or fail and strict would have no effect. Dropping the
    # mark runs release_test(), which fails until the port replaces it.
    return pytest.mark.xfail(run=False, reason=f"{task}: {reason}")


def awaiting(task: str, reason: str, raises: type[BaseException] | tuple[type[BaseException], ...] = AssertionError
             ) -> pytest.MarkDecorator:
    return pytest.mark.xfail(strict=True, raises=raises, reason=f"{task}: {reason}")


def release_test(test_id: str) -> NoReturn:
    """The body of a :func:`not_ported` test: fails with the release test's id if the mark is dropped too early."""
    pytest.fail(f"not ported: the release's {test_id}; see {PORTING}")


def parse_run(*argv: str) -> argparse.Namespace:
    return build_parser().parse_args(["run", *argv])


def plan_session(home: Path, *argv: str) -> session.SessionPlan:
    """What ``rby1-sim run ARGV`` resolves on a Linux host whose home is ``home`` (no docker, no ports)."""
    return session.plan_session("run", parse_run(*argv), {"HOME": str(home)},
                                release.parse(RELEASE_TEXT, "release.toml"), "linux")


def launch(home: Path, *argv: str, **options) -> isolation.SessionLaunch:
    """The isolated session of ``rby1-sim run ARGV``; ``options`` go to :func:`isolation.plan_launch`."""
    return isolation.plan_launch(plan_session(home, *argv), {"HOME": str(home)}, "engine:local", **options)


def published_flags(args: list[str]) -> list[str]:
    return [args[index + 1] for index, arg in enumerate(args) if arg == "--publish"]
