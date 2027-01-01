# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``--assets`` and ``--mount`` of the session tools: other USD files in an unchanged engine image."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import pytest

import closed_loop
import traced_session
from cli_host import RELEASE_TEXT
from rby1_sim import release
from rby1_sim.cli import isolation, session
from rby1_sim.cli.main import build_parser
from rby1_sim.common import paths
from rby1_sim.common.errors import ConfigError
from rby1_sim.models import registry

REPO = Path(__file__).resolve().parents[2]
ROBOT_IN_IMAGE = "/opt/rby1/sim/assets/robots/m/1.3/isaac"
GRIPPER_IN_IMAGE = "/opt/rby1/sim/assets/grippers/rb_gripper"


def _launch(tmp_path: Path, *flags: str) -> isolation.SessionLaunch:
    args = build_parser().parse_args(["run", "--headless", "--model", "m_v1.3", "--session", "s1",
                                      "--sdk-port", "50651", *flags])
    env = {"HOME": str(tmp_path)}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    return isolation.plan_launch(plan, env, "engine:local")


def _assets(tmp_path: Path, robot: str = "robots/m/1.3/isaac", gripper: bool = True) -> Path:
    assets = tmp_path / "checkout" / "assets"
    for folder, name in ((robot, "interface.usda"), *([("grippers/rb_gripper/isaac", "rb_gripper_left.usd")]
                                                      if gripper else [])):
        (assets / folder).mkdir(parents=True)
        (assets / folder / name).write_text(name)
    return assets


def _bind(source: Path, target: str) -> list[str]:
    return ["--mount", f"type=bind,source={source},target={target},readonly"]


def test_the_mounts_cover_what_the_engine_image_reads(monkeypatch) -> None:
    # Both ends of the rule: where the image build puts the assets, and where its rby1_sim looks for them.
    build = (REPO / "docker" / "isaac.Dockerfile").read_text(encoding="utf-8")
    copies = [line.split()[-1] for line in build.splitlines() if line.startswith("COPY") and " assets/" in line]
    assert copies == [f"/out{traced_session.IMAGE_ASSETS}/${{MODEL_ASSET_DIR}}/",
                      f"/out{traced_session.IMAGE_ASSETS}/{traced_session.GRIPPER_ASSETS}/"]
    monkeypatch.setattr(paths, "SRC_DIR", "/opt/rby1/sim/src")
    monkeypatch.delenv("RBY1_USD_PATH", raising=False)
    for model in registry.registered_models():
        config = registry.model_config(model)
        robot = traced_session.asset_mounts(REPO / "assets", model)[0]
        used = paths.resolve_model_usd_path(config.usd_relative_path, config.base_usd_file_name)
        assert used == f"{robot.target}/interface.usda"
        assert robot.source == REPO / "assets" / "robots" / model.robot / model.version / "isaac"


def test_assets_replace_the_robot_and_the_gripper(tmp_path) -> None:
    plain, assets = _launch(tmp_path), _assets(tmp_path)
    launch = traced_session.traced(lambda *a, **k: plain, None, "trace", assets=assets)()
    args = launch.run_args()
    image_at = args.index("engine:local")
    added = [*_bind(assets / "robots/m/1.3/isaac", ROBOT_IN_IMAGE),
             *_bind(assets / "grippers/rb_gripper", GRIPPER_IN_IMAGE)]
    assert args[image_at - len(added):image_at] == added
    assert args[:image_at - len(added)] + args[image_at:] == plain.run_args()
    assert launch.core_exec_args() == plain.core_exec_args()


def test_assets_without_a_gripper_keep_the_image_s(tmp_path) -> None:
    mounts = traced_session.asset_mounts(_assets(tmp_path, gripper=False), registry.M_1_3)
    assert [mount.target for mount in mounts] == [ROBOT_IN_IMAGE]


def test_assets_of_another_robot_are_refused(tmp_path) -> None:
    plain, assets = _launch(tmp_path), _assets(tmp_path, robot="robots/a/1.2/isaac")
    with pytest.raises(ConfigError, match="robots/m/1.3/isaac/interface.usda"):
        traced_session.traced(lambda *a, **k: plain, None, "trace", assets=assets)()


def test_assets_need_the_isaac_plant(tmp_path) -> None:
    plain = _launch(tmp_path, "--engine", "mujoco")
    with pytest.raises(ConfigError, match="--engine isaac"):
        traced_session.traced(lambda *a, **k: plain, None, "trace", assets=_assets(tmp_path))()


def test_the_renderer_composes_the_same_files(tmp_path) -> None:
    plain = _launch(tmp_path, "--split-renderer")
    extra = traced_session.ReadOnlyMount(tmp_path / "robot.py", "/opt/rby1/sim/src/rby1_sim/isaac/robot.py")
    launch = traced_session.traced(lambda *a, **k: plain, None, "trace", mounts=(extra,))()
    for args, container_args in ((launch.run_args(), plain.plant_args()),
                                 (launch.renderer_run_args(), plain.renderer.entry_args())):
        image_at = args.index("engine:local")
        assert args[image_at - 2:image_at] == _bind(extra.source, extra.target)
        assert args[image_at + 1:] == container_args


@pytest.mark.parametrize("text", ["/only/a/source", "source:", ":/target", "{tmp}:relative/target",
                                  "{tmp}/gone:/target"])
def test_mount_wants_an_existing_source_and_an_absolute_target(tmp_path, text) -> None:
    with pytest.raises(argparse.ArgumentTypeError):
        traced_session.ReadOnlyMount.parse(text.replace("{tmp}", str(tmp_path)))


def test_a_mount_names_its_files_by_content(tmp_path) -> None:
    (tmp_path / "layers" / "sub").mkdir(parents=True)
    for name in ("b.usda", "sub/a.usda"):
        (tmp_path / "layers" / name).write_text(name)
    digest = {name: hashlib.sha256(name.encode()).hexdigest() for name in ("b.usda", "sub/a.usda")}
    folder = traced_session.ReadOnlyMount.parse(f"{tmp_path}/layers:/there").document()
    assert folder == {"source": str(tmp_path / "layers"), "target": "/there", "files": digest}
    single = traced_session.ReadOnlyMount.parse(f"{tmp_path}/layers/b.usda:/there/b.usda").document()
    assert single["files"] == {"b.usda": digest["b.usda"]}


def _record(monkeypatch, tmp_path: Path, *flags: str) -> tuple[int, list[list[str]], list[dict]]:
    commands, summaries = [], []
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(closed_loop.subprocess, "Popen", lambda argv, **k: commands.append(argv))
    monkeypatch.setattr(closed_loop, "_wait_for", lambda path, timeout, process: False)
    monkeypatch.setattr(closed_loop, "_end", lambda *args: summaries.append(args[-2]) or args[-1])
    code = closed_loop.main(["record", "--model", "m_v1.3", "--image", "i", "--session", "s", "--sdk-port", "50651",
                             "--out-dir", str(tmp_path), "--sdk-python", "py", "--command", "true", *flags])
    return code, commands, summaries


def test_record_runs_the_mounts_it_names_in_the_summary(monkeypatch, tmp_path) -> None:
    assets, extra = _assets(tmp_path), tmp_path / "robot.py"
    extra.write_text("robot")
    _, [command], [summary] = _record(monkeypatch, tmp_path, "--assets", str(assets), "--mount", f"{extra}:/robot.py")
    started = [traced_session.ReadOnlyMount.parse(command[at + 1]) for at, flag in enumerate(command)
               if flag == "--mount"]
    assert command.index("--mount") < command.index("--")  # options of traced_session.py, not of rby1-sim run
    assert [mount.document() for mount in started] == summary["mounts"]
    assert [mount["target"] for mount in summary["mounts"]] == [ROBOT_IN_IMAGE, GRIPPER_IN_IMAGE, "/robot.py"]
    assert summary["mounts"][2]["files"] == {"robot.py": hashlib.sha256(b"robot").hexdigest()}
    json.dumps(summary["mounts"])


def test_record_without_mounts_starts_the_same_command(monkeypatch, tmp_path) -> None:
    _, [command], [summary] = _record(monkeypatch, tmp_path)
    assert "--mount" not in command and "--assets" not in command
    assert summary["mounts"] == []


def test_record_refuses_wrong_assets_before_it_starts_a_session(monkeypatch, tmp_path, capsys) -> None:
    code, commands, _ = _record(monkeypatch, tmp_path, "--assets", str(tmp_path))
    assert code == 3 and commands == []
    assert "Model M v1.3" in capsys.readouterr().err
