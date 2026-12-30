# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim run --dry-run`` and ``pull --dry-run`` snapshots per robot, version, engine and host (P3.08).

A snapshot is the whole JSON document. Regenerate them after an intended change with
    RBY1_SIM_UPDATE_SNAPSHOTS=1 python -m pytest tests/cli/test_dry_run.py
and review the diff: it is the user-visible change.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field
from pathlib import Path

import pytest
from cli_host import NEW_CORE_RELEASE_TEXT, RELEASE_TEXT

from rby1_sim.cli import session
from rby1_sim.common.errors import ExitCode

SNAPSHOTS = Path(__file__).parent / "snapshots"
UPDATE = os.environ.get("RBY1_SIM_UPDATE_SNAPSHOTS") == "1"
VERSION_PLACEHOLDER = "<rby1_sim version>"
# The session directory lies under the test's HOME; snapshots hold no machine path.
TMP_PLACEHOLDER = "<tmp>"

HEADLESS_SDK_PROFILE = """schema_version = "1.0"

[robot]
model = "m"
version = "1.2"

[engine]
headless = true

[core]
sdk_port = 50681

[gripper]
enabled = true
"""

PROTECTION_PROFILE = """schema_version = "1.0"

[protection]
enabled = true

[protection.joints]
right_arm_6 = false
left_arm_6 = false

[control_override.observation]
current = "ideal"
"""


@dataclass(frozen=True)
class Case:
    name: str
    argv: tuple[str, ...]
    platform: str = "linux"
    release_text: str = RELEASE_TEXT
    profiles: dict[str, str] = field(default_factory=dict)
    environ: dict[str, str] = field(default_factory=dict)


CASES = (
    Case("run_default", ("run", "--dry-run")),
    Case("run_a_1.2_gpu", ("run", "--dry-run", "--model", "a_v1.2", "--engine", "isaac")),
    Case("run_m_1.2_headless", ("run", "--dry-run", "--model", "m", "--headless")),
    Case("run_m_1.3_gripper_session", ("run", "--dry-run", "--model", "m_v1.3", "--gripper", "--session", "lab-2",
                                       "--sdk-port", "50682")),
    Case("run_profile_m_1.2", ("run", "--dry-run", "--profile", "sdk.toml"), profiles={"sdk.toml": HEADLESS_SDK_PROFILE},
         environ={"RBY1_TIMING_LOG": "1"}),
    Case("run_darwin_forced_headless", ("run", "--dry-run", "--model", "m_v1.3"), platform="darwin"),
    Case("run_gui_display_local_image", ("run", "--dry-run", "--model", "m_v1.3", "--session", "gui",
                                         "--image", "rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0",
                                         "--privacy-consent"),
         environ={"DISPLAY": ":1"}),
    Case("run_win32_render_rate_kept", ("run", "--dry-run", "--no-headless", "--render-hz", "10"), platform="win32"),
    Case("run_new_core_overrides", ("run", "--dry-run", "--profile", "protect.toml",
                                    "--control-override", '{"friction": {"model": "torque"}}', "--no-protection",
                                    "--plant-protocol", "torque"),
         release_text=NEW_CORE_RELEASE_TEXT, profiles={"protect.toml": PROTECTION_PROFILE}),
    # P5.03: the renderer container draws in the window; the plant runs headless and opens no X11.
    Case("run_split_renderer_gui_keep_running", ("run", "--dry-run", "--model", "m_v1.3", "--session", "view",
                                                 "--sdk-port", "50687", "--split-renderer",
                                                 "--keep-running-without-viewer"),
         environ={"DISPLAY": ":1"}),
    Case("run_split_renderer_offscreen", ("run", "--dry-run", "--model", "a_v1.2", "--headless", "--split-renderer",
                                          "--fifo-priority", "80", "--session", "ci", "--sdk-port", "50688")),
    Case("pull_m_1.3", ("pull", "--dry-run", "--model", "m_v1.3")),
    Case("pull_profile_default", ("pull", "--dry-run", "--profile", "sdk.toml"),
         profiles={"sdk.toml": HEADLESS_SDK_PROFILE}),
)


def _normalized(document: dict, tmp_path: Path | None = None) -> dict:
    assert document["rby1_sim_version"], "the document names the rby1_sim version"
    document = {**document, "rby1_sim_version": VERSION_PLACEHOLDER}
    return document if tmp_path is None else _without_tmp(document, str(tmp_path))


def _without_tmp(value, tmp: str):
    """Paths under the test's tmp directory as <tmp>/..., with '/' on every host (Windows CI runs these too)."""
    if isinstance(value, dict):
        return {key: _without_tmp(item, tmp) for key, item in value.items()}
    if isinstance(value, list):
        return [_without_tmp(item, tmp) for item in value]
    if isinstance(value, str) and tmp in value:
        head, _, tail = value.partition(tmp)
        return head + TMP_PLACEHOLDER + tail.replace("\\", "/")
    return value


@pytest.mark.parametrize("case", CASES, ids=lambda case: case.name)
def test_dry_run_snapshot(host, case: Case) -> None:
    host.platform, host.release_text = case.platform, case.release_text
    host.environ.update(case.environ)
    for name, text in case.profiles.items():
        host.profile(name, text)
    result = host.run(*case.argv)
    assert result.code == 0, result.stderr
    document = _normalized(result.json(), host.tmp_path)
    snapshot = SNAPSHOTS / f"{case.name}.json"
    rendered = json.dumps(document, indent=2) + "\n"
    if UPDATE:
        snapshot.write_text(rendered, encoding="utf-8")
    assert snapshot.is_file(), f"no snapshot {snapshot.name}; run with RBY1_SIM_UPDATE_SNAPSHOTS=1"
    assert rendered == snapshot.read_text(encoding="utf-8")
    assert host.docker.calls == [], "a dry run starts no process"


def test_every_snapshot_has_a_case() -> None:
    assert sorted(path.stem for path in SNAPSHOTS.glob("*.json")) == sorted(case.name for case in CASES)


def test_dry_run_document_declares_its_format(host) -> None:
    document = host.run("run", "--dry-run").json()
    assert (document["format"], document["format_version"]) == (session.PLAN_FORMAT, session.PLAN_FORMAT_VERSION)


def test_non_linux_notice_goes_to_stderr(host) -> None:
    host.platform = "darwin"
    result = host.run("run", "--dry-run")
    assert "[rby1-sim] NOTICE: engine.headless forced to true" in result.stderr
    assert result.json()["notices"] == [result.stderr.split("NOTICE: ", 1)[1].strip()]


def test_linux_keeps_the_gui_and_has_no_notice(host) -> None:
    result = host.run("run", "--dry-run")
    assert result.json()["settings"]["engine"]["headless"] is False
    assert result.stderr == ""


def test_no_protection_is_the_documented_override(host) -> None:
    """DEC-31: --no-protection == --control-override '{"protection":{"enabled":false}}', applied last."""
    host.release_text = NEW_CORE_RELEASE_TEXT
    flag = host.run("run", "--dry-run", "--no-protection").json()["control_overrides"]
    override = host.run("run", "--dry-run", "--control-override", '{"protection":{"enabled":false}}').json()
    assert [layer["patch"] for layer in flag] == [layer["patch"] for layer in override["control_overrides"]] \
        == [{"protection": {"enabled": False}}]
    assert flag[0]["source"] == "--no-protection"


def test_profile_protection_takes_the_control_json_v1_shape(host) -> None:
    """P2.07 schema: only `enabled` under `protection`; each joint's switch is joints.<joint>.protection.enabled."""
    host.release_text = NEW_CORE_RELEASE_TEXT
    host.profile("protect.toml", PROTECTION_PROFILE)
    layers = host.run("run", "--dry-run", "--profile", "protect.toml").json()["control_overrides"]
    assert [layer["patch"] for layer in layers] == [
        {"observation": {"current": "ideal"}},
        {"protection": {"enabled": True},
         "joints": {"right_arm_6": {"protection": {"enabled": False}}, "left_arm_6": {"protection": {"enabled": False}}}},
    ]


def test_profile_joints_alone_leave_the_master_switch_unset(host) -> None:
    host.release_text = NEW_CORE_RELEASE_TEXT
    host.profile("wrist.toml", 'schema_version = "1.0"\n[protection.joints]\ntorso_1 = false\n')
    layers = host.run("run", "--dry-run", "--profile", "wrist.toml").json()["control_overrides"]
    assert [layer["patch"] for layer in layers] == [{"joints": {"torso_1": {"protection": {"enabled": False}}}}]


@pytest.mark.parametrize("argv, message", [
    (("--no-protection",), "protection.enabled (cli --no-protection): needs a Core image"),
    (("--control-override", "{}"), "control_override (cli --control-override): needs a Core image"),
    (("--engine", "mujoco"), "release.toml pins no mujoco engine images yet: build one with python -m "
                             "rby1_sim.image build --engine mujoco"),
    (("--engine", "core_mujoco"), "engine 'core_mujoco' has no session in this release"),
])
def test_keys_this_release_cannot_honour_exit_4(host, argv, message) -> None:
    result = host.run("run", "--dry-run", *argv)
    assert result.code == int(ExitCode.MISMATCH)
    assert message in result.stderr
    assert result.stdout == ""


def test_contradicting_protection_flags_exit_2(host) -> None:
    host.release_text = NEW_CORE_RELEASE_TEXT
    result = host.run("run", "--dry-run", "--no-protection", "--control-override", '{"protection":{"enabled":true}}')
    assert result.code == int(ExitCode.USAGE)


def test_invalid_override_json_exits_3(host) -> None:
    host.release_text = NEW_CORE_RELEASE_TEXT
    assert host.run("run", "--dry-run", "--control-override", "{bad").code == int(ExitCode.CONFIG)


def test_robot_without_a_pinned_image_exits_4(host) -> None:
    # The registry knows Model M v1.3; these pins have no image for it.
    m_1_3_entry = RELEASE_TEXT.index('[[images.isaac]]\nrobot = "m"\nversion = "1.3"')
    host.release_text = RELEASE_TEXT[:m_1_3_entry] + RELEASE_TEXT[RELEASE_TEXT.index("[assets]"):]
    result = host.run("run", "--dry-run", "--model", "m_v1.3")
    assert result.code == int(ExitCode.MISMATCH)
    assert "release.toml pins no isaac image for Model M v1.3" in result.stderr


def test_image_model_variables_of_the_shell_do_not_pin_the_robot(host) -> None:
    """ROBOT_MODEL_* belong inside an image; on the host --model picks the image, so they cannot conflict."""
    host.environ.update({"ROBOT_MODEL_NAME": "m", "ROBOT_MODEL_VERSION": "1.3"})
    result = host.run("run", "--dry-run", "--model", "a")
    assert result.code == 0, result.stderr
    assert result.json()["robot"]["model"] == "a"
    default = host.run("run", "--dry-run").json()
    assert (default["robot"]["model"], default["sources"]["robot.model"]) == ("a", "default (release.toml)")


def test_legacy_environment_is_layer_3_with_its_warning(host) -> None:
    host.environ["RBY1_PHYSICS_DEVICE"] = "cpu"
    result = host.run("run", "--dry-run")
    document = result.json()
    assert document["settings"]["engine"]["physics_device"] == "cpu"
    assert document["sources"]["engine.physics_device"] == "env RBY1_PHYSICS_DEVICE"
    assert "DEPRECATED: environment variable RBY1_PHYSICS_DEVICE" in result.stderr
    host.environ["RBY1_PHYSICS_DEVICE"] = "GPU!"
    assert host.run("run", "--dry-run").code == int(ExitCode.CONFIG)


def test_pull_ignores_the_run_environment(host) -> None:
    host.environ["RBY1_PHYSICS_DEVICE"] = "not a device"
    result = host.run("pull", "--dry-run")
    assert result.code == 0, result.stderr
    assert result.stderr == ""
