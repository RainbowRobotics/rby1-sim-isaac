# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

import copy

import pytest

import rbylog
import replay_config

MASTER_SHA = "ab" * 32


def _master_header() -> dict:
    return rbylog.base_header(
        "record",
        model="a",
        dt=0.002,
        headless=True,
        physics_device="gpu",
        gripper={"enabled": True, "name": "rb_gripper"},
        image={"ref": "repo:tag", "digest": "sha256:" + "1" * 64},
        source_commit="4bb8828370bf3be8ef714099dd6f1acecaef0c21",
        sources={"src/config.py": "a" * 40},
        assets={"assets/model_v_1_2_a.usd": "b" * 40},
        codec={"file": "udp_protocol.so", "sha256": "c" * 64},
        versions={"python": "3.12.0", "numpy": "1.26.4", "isaac_sim": "6.2.0"},
        env={"RBY1_HEADLESS": "1", "RBY1_REALTIME": "1", "RBY1_SERVO_PROFILE": "no_delay", "ROBOT_MODEL_NAME": "A"},
    )


def _replay_header(master: dict) -> dict:
    plant = copy.deepcopy(master)
    plant.update(kind="replay-plant", replay_of=MASTER_SHA, cross_device_replay=None)
    plant["env"]["RBY1_REALTIME"] = "0"
    return plant


def test_replay_env_keeps_simulator_settings_only():
    assert replay_config.replay_env(_master_header()) == {"RBY1_SERVO_PROFILE": "no_delay"}


def test_replay_env_refuses_a_value_docker_cannot_take():
    header = _master_header()
    header["env"]["RBY1_FF_DELAY"] = "fitted\nRBY1_X=1"
    with pytest.raises(replay_config.ConfigError, match="RBY1_FF_DELAY"):
        replay_config.replay_env(header)


def test_same_configuration_has_no_difference():
    master = _master_header()
    assert replay_config.config_differences(master, MASTER_SHA, _replay_header(master)) == []


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        (lambda h: h["env"].update(RBY1_SERVO_PROFILE="delayed"), "env.RBY1_SERVO_PROFILE"),
        (lambda h: h["env"].pop("RBY1_SERVO_PROFILE"), "env.RBY1_SERVO_PROFILE"),
        (lambda h: h["sources"].update({"src/config.py": "d" * 40}), "sources.src/config.py"),
        (lambda h: h["assets"].clear(), "assets.assets/model_v_1_2_a.usd"),
        (lambda h: h["codec"].update(sha256="e" * 64), "codec.sha256"),
        (lambda h: h["image"].update(digest="sha256:" + "2" * 64), "image.digest"),
        (lambda h: h.update(replay_of="ff" * 32), "replay_of"),
        (lambda h: h.update(kind="record"), "kind"),
        (lambda h: h.update(physics_device="cpu"), "physics_device"),
    ],
)
def test_every_plant_difference_is_reported(change, expected):
    master = _master_header()
    plant = _replay_header(master)
    change(plant)
    differences = replay_config.config_differences(master, MASTER_SHA, plant)
    assert any(line.startswith(expected) for line in differences), differences


def test_allow_plant_change_lists_provenance_but_keeps_the_experiment():
    master = _master_header()
    plant = _replay_header(master)
    plant["sources"]["src/config.py"] = "d" * 40
    plant["codec"]["sha256"] = "e" * 64
    assert replay_config.config_differences(master, MASTER_SHA, plant) != []
    assert replay_config.config_differences(master, MASTER_SHA, plant, allow_plant_change=True) == []
    assert [line.split(":")[0] for line in replay_config.plant_changes(master, plant)] == [
        "sources.src/config.py", "codec.sha256"]
    plant["env"]["RBY1_SERVO_PROFILE"] = "delayed"  # a simulator setting is the experiment, not the plant
    assert replay_config.config_differences(master, MASTER_SHA, plant, allow_plant_change=True) != []


def test_declared_cross_device_replay_is_accepted():
    master = _master_header()
    plant = _replay_header(master)
    plant.update(physics_device="cpu", cross_device_replay={"master": "gpu", "replay": "cpu"})
    assert replay_config.config_differences(master, MASTER_SHA, plant) == []


def test_cli_exit_codes(tmp_path):
    master = _master_header()
    master_path = rbylog.RbylogWriter(master).write(tmp_path / "master.rbylog", compression="none")
    sha = replay_config.hashlib.sha256(master_path.read_bytes()).hexdigest()
    plant = _replay_header(master)
    plant["replay_of"] = sha
    plant_path = rbylog.RbylogWriter(plant).write(tmp_path / "plant.rbylog", compression="none")
    assert replay_config.main(["check", str(master_path), str(plant_path)]) == 0
    plant["env"]["RBY1_FF_DELAY"] = "equal"
    rbylog.RbylogWriter(plant).write(plant_path, compression="none")
    assert replay_config.main(["check", str(master_path), str(plant_path)]) == 4
    assert replay_config.main(["check", str(master_path), str(tmp_path / "missing.rbylog")]) == 3
    del plant["env"]["RBY1_FF_DELAY"]
    plant["codec"]["sha256"] = "e" * 64  # a P1.03 plant with the public codec
    rbylog.RbylogWriter(plant).write(plant_path, compression="none")
    assert replay_config.main(["check", str(master_path), str(plant_path)]) == 4
    assert replay_config.main(["check", "--allow-plant-change", str(master_path), str(plant_path)]) == 0
