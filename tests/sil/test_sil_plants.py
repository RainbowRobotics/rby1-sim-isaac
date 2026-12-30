# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The SIL plant launchers (P4.07) as command lines: isolation, port locks, cleanup; and the session shim."""
from __future__ import annotations

import dataclasses
import json
import subprocess
import sys
from pathlib import Path

import pytest
from sil import plants, session_shim

from rby1_sim import release as release_pins
from rby1_sim.cli import isolation, session
from rby1_sim.cli.main import build_parser
from rby1_sim.common.errors import ConfigError, PeerLostError

REPO_ROOT = Path(__file__).resolve().parents[2]
HOST_PORTS_OF_OTHER_USERS = {"50051", "5005", "5006", "5007", "5008"}


class RecordingDocker(plants.Docker):
    """Records the docker command lines; every container counts as stopped."""

    def __init__(self) -> None:
        self.calls: list[list[str]] = []
        super().__init__(argv=("docker",), runner=self._run)

    def _run(self, argv, **_kwargs) -> subprocess.CompletedProcess:
        self.calls.append(list(argv[1:]))
        stdout = "0\n" if argv[1:2] == ["inspect"] and "{{.State.ExitCode}}" in argv else ""
        return subprocess.CompletedProcess(argv, 0, stdout=stdout, stderr="")

    def running(self, container: str) -> bool:
        return False


def _core_sim(tmp_path: Path, docker: RecordingDocker, port: int = 50656) -> plants.CoreSimPlant:
    spec = plants.PlantSpec("a", "Core sim mode", "rby1-sim-mujoco-local:test", port,
                            control_overrides=('{"observation":{"current":"ideal"}}',))
    return plants.CoreSimPlant(spec, tmp_path / "logs", docker=docker,
                               environ={"RBY1_SIM_PORT_LOCK_DIR": str(tmp_path / "locks")}, name_suffix="t")


def test_core_sim_mode_publishes_only_its_grpc_port_on_loopback(tmp_path):
    argv = _core_sim(tmp_path, RecordingDocker()).run_argv()
    published = [argv[index + 1] for index, value in enumerate(argv) if value == "--publish"]
    assert published == ["127.0.0.1:50656:50051"]
    assert "--network" in argv and argv[argv.index("--network") + 1] == "rby1-sil-a-t"
    assert "host" not in argv
    image_at = argv.index("rby1-sim-mujoco-local:test")
    assert argv[image_at + 1:] == ["sim", "--headless", "--control-override", '{"observation":{"current":"ideal"}}']
    # only the container side is Core's fixed 50051; nothing of the host's default session is bound
    assert not HOST_PORTS_OF_OTHER_USERS & {value.split(":")[1] for value in published}


def test_core_sim_mode_takes_the_port_lock_and_removes_everything_on_stop(tmp_path, monkeypatch):
    monkeypatch.setattr(plants.host, "ports_in_use", lambda ports: [])  # not the host's sockets (P0 block 5065x)
    docker = RecordingDocker()
    plant = _core_sim(tmp_path, docker)
    assert plant.start() == "127.0.0.1:50656"
    assert (tmp_path / "locks" / "50656" / "owner").is_file()
    result = plant.stop()
    assert result["core_exit"] == 0
    verbs = [call[:2] for call in docker.calls]
    assert ["network", "create"] in verbs and ["rm", "-f"] in verbs and ["network", "rm"] in verbs
    assert verbs.index(["stop", "--time"]) < verbs.index(["rm", "-f"])
    assert not (tmp_path / "locks" / "50656").exists()
    assert plant.stop() == {}  # a second stop does nothing


def test_core_sim_mode_refuses_a_bound_port(tmp_path, monkeypatch):
    monkeypatch.setattr(plants.host, "ports_in_use", lambda ports: list(ports))
    plant = _core_sim(tmp_path, RecordingDocker())
    with pytest.raises(ConfigError, match="already bound"):
        plant.start()
    assert not (tmp_path / "locks" / "50656").exists()


def test_a_session_plant_runs_rby1_sim_through_the_shim_without_the_gripper_bridge(tmp_path):
    spec = plants.PlantSpec("c", "Isaac", "rby1-sim-isaac-local:test", 50658,
                            core_overrides=('{"observation":{"current":"ideal"}}',))
    plant = plants.SessionPlant(spec, tmp_path, engine="isaac", model="m_v1.3", ready_timeout_s=900,
                                accept_nvidia_eula=True, session="sil-c", python="python3")
    argv = plant.run_argv()
    separator = argv.index("--")
    assert argv[:separator] == ["python3", str(plants.SESSION_SHIM), "--core-override",
                                '{"observation":{"current":"ideal"}}']
    rest = argv[separator + 1:]
    assert rest[:3] == ["run", "--engine", "isaac"]
    for flag, value in (("--sdk-port", "50658"), ("--session", "sil-c"), ("--image", "rby1-sim-isaac-local:test")):
        assert rest[rest.index(flag) + 1] == value
    assert {"--headless", "--no-sim-gripper", "--accept-nvidia-eula"} <= set(rest)
    assert "--control-override" not in rest
    assert plant.state_dir == tmp_path / "state" / "rby1-sim" / "sil-c"


def test_the_eula_flag_is_only_for_isaac(tmp_path):
    spec = plants.PlantSpec("b", "MuJoCo", "img", 50657, control_overrides=("{}",))
    argv = plants.SessionPlant(spec, tmp_path, engine="mujoco", model="m_v1.3", ready_timeout_s=60,
                               accept_nvidia_eula=True).run_argv()
    assert "--accept-nvidia-eula" not in argv and argv[argv.index("--control-override") + 1] == "{}"


class _Session:
    """A ``rby1-sim run`` that writes ready.json after ``ready_after_s`` (None: it hangs), and its clock."""

    def __init__(self, plant: plants.SessionPlant, ready_after_s: float | None) -> None:
        self.plant, self.ready_after_s, self.now = plant, ready_after_s, 0.0

    def poll(self) -> None:
        return None

    def monotonic(self) -> float:
        return self.now

    def sleep(self, _seconds: float) -> None:
        self.now += 10.0
        if self.ready_after_s is not None and self.now >= self.ready_after_s:
            self.plant.state_dir.mkdir(parents=True, exist_ok=True)
            (self.plant.state_dir / "ready.json").write_text(json.dumps({"endpoint": self.plant.endpoint}))


def _started(monkeypatch, tmp_path: Path, ready_after_s: float | None) -> _Session:
    plant = plants.SessionPlant(plants.PlantSpec("c", "Isaac", "img", 50658), tmp_path, engine="isaac",
                                model="m_v1.3", ready_timeout_s=60)
    session_run = _Session(plant, ready_after_s)
    monkeypatch.setattr(plants, "time", session_run)
    monkeypatch.setattr(plants.subprocess, "Popen", lambda *a, **k: session_run)
    return session_run


def test_a_session_that_run_still_waits_for_is_not_given_up(monkeypatch, tmp_path):
    session_run = _started(monkeypatch, tmp_path, ready_after_s=1400.0)  # a first start that compiles
    assert session_run.plant.start() == session_run.plant.endpoint


def test_a_run_that_hangs_is_given_up(monkeypatch, tmp_path):
    session_run = _started(monkeypatch, tmp_path, ready_after_s=None)
    with pytest.raises(PeerLostError, match="neither ready nor ended within 1560 s"):
        session_run.plant.start()


# --- session shim ------------------------------------------------------------------------------------------------


def test_the_shim_splits_its_own_core_overrides_from_the_rby1_sim_arguments():
    own, rest = session_shim._split(["--core-override", '{"a":1}', "--", "run", "--engine", "mujoco"])
    assert own == ['{"a":1}'] and rest == ["run", "--engine", "mujoco"]
    assert session_shim._split(["run"]) == ([], ["run"])
    with pytest.raises(SystemExit):
        session_shim._split(["--other", "x", "--", "run"])
    with pytest.raises(json.JSONDecodeError):
        session_shim._split(["--core-override", "{bad", "--", "run"])


def test_the_stand_in_core_is_the_first_one_with_control_json():
    version = session_shim.stand_in_version()
    assert session.core_has_control_json(version)
    assert not session.core_has_control_json(".".join(map(str, session.LAST_CORE_WITHOUT_CONTROL_JSON)))


def _plan(tmp_path: Path, *argv: str):
    release = release_pins.load(REPO_ROOT)
    release = dataclasses.replace(release, core=dataclasses.replace(release.core,
                                                                    version=session_shim.stand_in_version()))
    args = build_parser().parse_args(["run", *argv])
    env = {"HOME": str(tmp_path)}
    return session.plan_session("run", args, env, release, "linux"), env


def test_with_a_stand_in_core_a_mujoco_session_takes_the_override_for_plant_and_core(tmp_path):
    patch = '{"observation":{"current":"ideal"}}'
    plan, env = _plan(tmp_path, "--engine", "mujoco", "--model", "m_v1.3", "--sdk-port", "50657", "--headless",
                      "--no-sim-gripper", "--control-override", patch)
    launch = isolation.plan_launch(plan, env, "engine:local")
    assert "--control-override" in launch.plant_args()
    assert "--control-json" in launch.core_exec_args()


def test_core_overrides_reach_core_only(tmp_path):
    patch = '{"observation":{"current":"ideal"}}'
    plan, env = _plan(tmp_path, "--engine", "isaac", "--model", "m_v1.3", "--sdk-port", "50658", "--headless",
                      "--no-sim-gripper")
    launch = session_shim.with_core_overrides(isolation.plan_launch, (patch,))(plan, env, "engine:local")
    plain = isolation.plan_launch(plan, env, "engine:local")
    assert launch.core_exec_args() == [*plain.core_exec_args(), "--control-override", patch]
    assert launch.run_args() == plain.run_args()


def test_the_shim_refuses_an_image_without_core_control_json(monkeypatch, capsys):
    monkeypatch.setattr(session_shim, "image_installs_control_json", lambda image, model: False)
    code = session_shim.main(["--", "run", "--engine", "mujoco", "--model", "m_v1.3", "--image", "old:0.12.0"])
    assert code == 4
    assert "installs no Core control JSON" in capsys.readouterr().err


def test_three_plant_cli_rejects_bad_plant_lists():
    sys_path_tools = str(REPO_ROOT / "tools")
    if sys_path_tools not in sys.path:
        sys.path.insert(0, sys_path_tools)
    from sil import three_plant

    parser = three_plant.build_parser()
    with pytest.raises(SystemExit):
        parser.parse_args(["run", "--mujoco-image", "x", "--out", "o", "--plants", "a,d"])
    with pytest.raises(SystemExit):
        parser.parse_args(["run", "--mujoco-image", "x", "--out", "o", "--ports", "50656,50656,50658"])
    args = parser.parse_args(["run", "--mujoco-image", "x", "--out", "o"])
    assert args.plants == ["a", "b"] and args.ports == (50656, 50657, 50658)


def test_three_plant_run_refuses_an_output_directory_with_records_of_an_earlier_run(tmp_path):
    from sil import three_plant

    (tmp_path / "records").mkdir()
    (tmp_path / "records" / "c-gravity.json").write_text("{}", encoding="utf-8")
    args = three_plant.build_parser().parse_args(["run", "--mujoco-image", "x", "--out", str(tmp_path)])
    args.docker = None  # refused before any image is read
    with pytest.raises(ConfigError, match="earlier run"):
        three_plant.command_run(args)


def test_the_ci_job_passes_with_a_notice_while_release_toml_pins_no_core_image(monkeypatch, tmp_path, capsys):
    from sil import ci_job

    summary = tmp_path / "summary.md"
    monkeypatch.setenv("GITHUB_STEP_SUMMARY", str(summary))
    monkeypatch.setattr(ci_job.image_build, "core_image_of", lambda release, model: "")
    monkeypatch.setattr(ci_job.subprocess, "run", lambda *a, **k: pytest.fail("nothing may be built or run"))
    assert ci_job.main(["--model", "m_v1.3", "--work-dir", str(tmp_path)]) == 0
    assert "skipped, release.toml pins no Core image" in summary.read_text(encoding="utf-8")
