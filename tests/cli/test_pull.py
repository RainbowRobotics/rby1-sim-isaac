# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim pull``: one ``docker pull`` by digest; docker's own failures are environment errors (DEC-08: 3)."""
from __future__ import annotations

from rby1_sim.common.errors import ExitCode

A_1_2 = "example/rby1-sim-isaac:0.12.0-a_v1.2-isaac6.2.0@sha256:" + "a" * 64
M_1_3 = "example/rby1-sim-isaac:0.12.0-m_v1.3-isaac6.2.0@sha256:" + "c" * 64


def test_pull_default_image_by_digest(host) -> None:
    result = host.run("pull")
    assert result.code == 0, result.stderr
    assert host.docker.calls == [["docker", "pull", A_1_2]]


def test_pull_the_model_asked_for(host) -> None:
    assert host.run("pull", "--model", "m_v1.3").code == 0
    assert host.docker.calls == [["docker", "pull", M_1_3]]


def test_dry_run_shows_the_command_it_would_run(host) -> None:
    document = host.run("pull", "--dry-run", "--model", "m_v1.3").json()
    assert document["docker"] == ["docker", "pull", M_1_3]
    assert host.docker.calls == []


def test_failed_pull_exits_3(host) -> None:
    host.docker.code = 1
    result = host.run("pull")
    assert result.code == int(ExitCode.CONFIG)
    assert f"docker pull {A_1_2} failed with exit code 1" in result.stderr


def test_missing_docker_exits_3(host) -> None:
    host.docker.missing = True
    result = host.run("pull")
    assert result.code == int(ExitCode.CONFIG)
    assert "'docker' not found on PATH" in result.stderr


def test_engine_without_image_exits_4_before_docker(host) -> None:
    result = host.run("pull", "--engine", "mujoco")
    assert result.code == int(ExitCode.MISMATCH)
    assert "release.toml pins no mujoco engine images to pull" in result.stderr
    assert "python -m rby1_sim.image build --engine mujoco" in result.stderr
    assert host.docker.calls == []


RUN_ONLY_PROFILE = """schema_version = "1.0"

[robot]
model = "m"
version = "1.3"

[link]
plant_protocol = "torque"

[gripper]
dir = "grippers"

[protection]
enabled = false

[protection.joints]
right_arm_6 = false

[control_override.observation]
current = "ideal"
"""


def test_profile_keys_run_would_refuse_do_not_stop_a_pull(host) -> None:
    """With Core 0.12.0 `run` exits 4 on these keys; they do not change which image is pulled."""
    host.profile("p.toml", RUN_ONLY_PROFILE)
    assert host.run("run", "--dry-run", "--profile", "p.toml").code == int(ExitCode.MISMATCH)
    result = host.run("pull", "--profile", "p.toml")
    assert result.code == 0, result.stderr
    assert host.docker.calls == [["docker", "pull", M_1_3]]


def test_pull_still_validates_the_profile(host) -> None:
    host.profile("bad.toml", 'schema_version = "1.0"\n[protection.joints]\nright_arm_6 = 0\n')
    assert host.run("pull", "--profile", "bad.toml").code == int(ExitCode.CONFIG)
    assert host.docker.calls == []
