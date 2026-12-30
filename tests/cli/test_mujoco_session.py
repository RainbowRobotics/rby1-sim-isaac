# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim run --engine mujoco``: one container with Core in torque mode and the MuJoCo plant (P4.05) [오프]."""
from __future__ import annotations

import subprocess

import pytest
from cli_host import Host
from test_reset import Plant, _cli
from test_reset import world  # noqa: F401  (the reset tests' session, a fixture)
from test_runner import PLANT_LINES, ScriptedDocker, _runner

from rby1_sim.cli import isolation
from rby1_sim.common.errors import ExitCode
from rby1_sim.image import labels as L

IMAGE = "rby1-sim-mujoco-local:0.12.0-m_v1.3"


def dry_run(host: Host, *argv: str) -> dict:
    result = host.run("run", "--dry-run", "--engine", "mujoco", "--image", IMAGE, *argv)
    assert result.code == 0, result.stderr
    return result.json()


def test_the_session_has_no_gpu_no_nvidia_license_and_no_caches(host: Host) -> None:
    plan = dry_run(host, "--model", "m_v1.3", "--headless")
    run = plan["session"]["docker"]["run"]
    assert "--gpus" not in run and "--shm-size" not in run
    assert not [arg for arg in run if arg.startswith(("ACCEPT_EULA", "PRIVACY_CONSENT"))]
    assert plan["session"]["volumes"] == [] and plan["session"]["nvidia_eula"] is None
    assert plan["image"]["engine"] == "mujoco" and plan["image"]["isaac_version"] is None
    assert plan["image"]["pinned_ref"] is None and plan["session"]["image_ref"] == IMAGE
    # the plant takes flags, not the session profile
    assert not [arg for arg in run if isolation.CONTAINER_PROFILE in arg]


def test_core_runs_in_torque_mode_and_the_plant_gets_the_settings_as_flags(host: Host) -> None:
    plan = dry_run(host, "--model", "m_v1.3", "--headless", "--fault-hold-s", "0.5")
    core = plan["session"]["docker"]["core"]
    assert core[-5:] == ["./app_main", "isaac", "--headless", "--plant-protocol", "torque"]
    # Core's library path for Core's process only: the plant's Python keeps the wheel's libmujoco (DEC-11).
    assert core[:7] == ["exec", "--workdir", "/opt/rby1/core/app", "--env", "LD_LIBRARY_PATH=/opt/rby1/core/app",
                        "rby1-sim-default", "./app_main"]
    run = plan["session"]["docker"]["run"]
    plant = run[run.index(IMAGE) + 1:]
    assert plant == ["--model", "m_1.3", "--state-host", "127.0.0.1", "--state-port", "5005", "--cmd-port", "5006",
                     "--realtime", "--core-restart-ok", "--fault-hold-s", "0.5"]


def test_the_gripper_bridge_uses_the_session_s_ports(host: Host) -> None:
    plan = dry_run(host, "--model", "a_v1.2", "--headless", "--gripper", "--sdk-port", "50685")
    run = plan["session"]["docker"]["run"]
    plant = run[run.index(IMAGE) + 1:]
    assert plant[plant.index("--gripper"):] == ["--gripper", "--gripper-cmd-port", "5007", "--gripper-state-ip",
                                                isolation.HOST_GATEWAY, "--gripper-state-port", "55048"]
    assert "127.0.0.1:55047:5007/udp" in run and f"{isolation.HOST_GATEWAY}:host-gateway" in run


def test_a_gripper_without_bridge_is_driven_but_takes_no_commands(host: Host) -> None:
    plan = dry_run(host, "--model", "m_v1.3", "--headless", "--gripper", "--no-sim-gripper")
    run = plan["session"]["docker"]["run"]
    assert run[-2:] == ["--gripper", "--no-gripper-bridge"] and "--add-host" not in run


def test_a_window_session_opens_the_viewer(host: Host) -> None:
    host.environ["DISPLAY"] = ":0"
    plan = dry_run(host, "--model", "m_v1.3", "--render-hz", "30")
    run = plan["session"]["docker"]["run"]
    assert run[-3:] == ["--viewer", "--render-hz", "30"]
    assert "--ipc" in run and f"XAUTHORITY={isolation.CONTAINER_XAUTHORITY}" in run


def test_control_overrides_reach_the_plant_and_core(host: Host) -> None:
    from cli_host import NEW_CORE_RELEASE_TEXT

    host.release_text = NEW_CORE_RELEASE_TEXT
    plan = dry_run(host, "--model", "m_v1.3", "--headless", "--no-protection")
    run, core = plan["session"]["docker"]["run"], plan["session"]["docker"]["core"]
    assert run[run.index("--control-override") + 1] == '{"protection":{"enabled":false}}'
    assert core[core.index("--control-json") + 1] == "/tmp/rby1-sim/control/m_1.3.effective.json"


def test_without_image_the_session_says_how_to_build_one(host: Host) -> None:
    result = host.run("run", "--engine", "mujoco", "--model", "m_v1.3", "--headless")
    assert result.code == ExitCode.MISMATCH
    assert "python -m rby1_sim.image build --engine mujoco" in result.stderr
    # no NVIDIA license question for MuJoCo, and nothing started
    assert "--accept-nvidia-eula" not in result.stderr and host.docker.calls == []


@pytest.mark.parametrize("argv, code, message", [
    (("--plant-protocol", "legacy"), ExitCode.MISMATCH, "the MuJoCo plant speaks the torque protocol only"),
    (("--gripper", "--gripper-name", "my_hand"), ExitCode.MISMATCH, "drives only 'rb_gripper'"),
    (("--gripper", "--gripper-dir", "hands"), ExitCode.MISMATCH, "user gripper folders hold Isaac Sim assets"),
])
def test_what_the_mujoco_plant_cannot_do_is_refused(host: Host, argv, code, message) -> None:
    result = host.run("run", "--dry-run", "--engine", "mujoco", "--image", IMAGE, "--headless", *argv)
    assert result.code == code and message in result.stderr


@pytest.mark.parametrize(("argv", "flag"), [
    (("--split-renderer",), "--split-renderer"),
    (("--split-renderer", "--keep-running-without-viewer"), "--split-renderer"),
    (("--physics-thread",), "--physics-thread"),
    (("--physics-thread", "--fifo-priority", "10"), "--physics-thread"),
])
def test_isaac_plant_run_options_are_refused(host: Host, argv, flag: str) -> None:
    result = host.run("run", "--dry-run", "--engine", "mujoco", "--image", IMAGE, "--headless", *argv)
    assert result.code == ExitCode.USAGE and f"{flag} is an option of the Isaac plant" in result.stderr


def test_fault_hold_is_a_mujoco_option(host: Host) -> None:
    result = host.run("run", "--headless", "--fault-hold-s", "1", "--image", "isaac:local")
    assert result.code == ExitCode.USAGE and "--fault-hold-s is an option of the MuJoCo plant" in result.stderr
    assert "--accept-nvidia-eula" not in result.stderr


@pytest.mark.parametrize(("key", "toml"), [
    ("debug.timing_log", "[debug]\ntiming_log = true\n"),
    # Allowed in a profile without engine.name; --engine mujoco then drops them, so the user hears it.
    ("engine.physics_device", '[engine]\nphysics_device = "cpu"\n'),
    ("engine.kit_args", '[engine]\nkit_args = ["--no-window"]\n'),
])
def test_isaac_plant_settings_are_named_as_ignored(host: Host, key: str, toml: str) -> None:
    profile = host.profile("isaac.toml", f'schema_version = "1.0"\n{toml}')
    result = host.run("run", "--dry-run", "--engine", "mujoco", "--image", IMAGE, "--headless", "--profile", profile)
    assert result.code == 0, result.stderr
    assert f"{key} has no effect with engine.name = 'mujoco'" in result.stderr


def test_the_reset_s_core_settings_reach_the_plant_as_flags(host: Host) -> None:
    """core.reset_settle_s and core.allow_shared_host are the MuJoCo plant's too (its world reset), as flags."""
    profile = host.profile("reset.toml", 'schema_version = "1.0"\n[core]\nreset_settle_s = 1.25\n'
                                         "allow_shared_host = true\n")
    result = host.run("run", "--dry-run", "--engine", "mujoco", "--image", IMAGE, "--headless", "--profile", profile)
    assert result.code == 0, result.stderr
    run = result.json()["session"]["docker"]["run"]
    plant = run[run.index(IMAGE) + 1:]
    assert plant[plant.index("--core-reset-settle-s"):][:3] == ["--core-reset-settle-s", "1.25",
                                                               "--core-allow-shared-host"]
    assert "has no effect" not in result.stderr
    # The settle above the default raises Core's plant-lost limit as for an Isaac session (10000 + 750 ms).
    core = result.json()["session"]["docker"]["core"]
    assert core[core.index("--lockstep-timeout-ms") + 1] == "10750"


def test_a_default_session_keeps_the_plant_s_reset_defaults_which_are_the_profile_s() -> None:
    from rby1_sim.config.schema import KEY_BY_NAME
    from rby1_sim.mujoco import runner

    defaults = runner.build_parser().parse_args([])
    assert defaults.core_reset_settle_s == KEY_BY_NAME["core.reset_settle_s"].default
    assert defaults.core_allow_shared_host is KEY_BY_NAME["core.allow_shared_host"].default is False
    # The session does not pass core.grpc_address: the plant's default is the pinned in-container address.
    assert defaults.core_grpc_address == isolation.PINNED_IN_CONTAINER["core.grpc_address"]


def test_a_mujoco_image_is_checked_as_a_mujoco_image(host: Host) -> None:
    class IsaacImages:
        def inspect(self, reference: str) -> dict:
            return {"Id": "sha256:" + "e" * 64, "RepoDigests": [], "Config": {"Labels": {L.ENGINE: "isaac"}}}

        def read_file(self, reference: str, path: str) -> bytes | None:
            return None

    host.images = IsaacImages()
    result = host.run("run", "--engine", "mujoco", "--image", "isaac:local", "--model", "m_v1.3", "--headless")
    assert result.code == ExitCode.MISMATCH and "not a mujoco image" in result.stderr
    assert host.docker.calls == []


def _mujoco_container(world) -> None:  # noqa: F811
    """The session container's image says engine=mujoco, as the MuJoCo image's label does."""
    capture = world.docker.capture

    def engine_label(argv):
        if list(argv[1:4]) == ["container", "inspect", "--format"] and "engine" in argv[4]:
            return subprocess.CompletedProcess(argv, 0, "mujoco\n", "")
        return capture(argv)

    world.docker.capture = engine_label


MUJOCO_PYTHON = isolation.ENGINE_RUNTIMES["mujoco"].image_python


def test_each_engine_runs_helpers_on_the_python_its_image_build_installs() -> None:
    from rby1_sim.image import build

    assert MUJOCO_PYTHON == build.MUJOCO_PYTHON
    assert isolation.ENGINE_RUNTIMES["isaac"].image_python == build.BASE_PYTHON_SH


def test_reset_of_a_mujoco_session_takes_the_isaac_path_with_the_image_s_python(world) -> None:  # noqa: F811
    """P3.10 for MuJoCo: the same marker, epoch and power-on step; the helper runs on the MuJoCo image's venv."""
    _mujoco_container(world)
    plant = Plant(world, python=MUJOCO_PYTHON, log_lines=(
        "[MuJoCo plant] Reset requested; resetting Core first, physics steps until it is done",
        "[MuJoCo plant] Core at 127.0.0.1:50051 (Model M v1.3, 26 DoF): control manager disabled, power off",
        "[MuJoCo plant] the reset ends the FAULT (right_arm_6 1e9 N*m (bound 30 N*m))",
        "wall_dt=1.000s, sim_dt=1.000s, rtf=1.000",
    ))
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == 0, result.stderr
    touch, power = plant.exec_calls
    assert touch == ["touch", "/tmp/rby1-sim/reset"]
    assert power[:2] == [MUJOCO_PYTHON, "-c"] and power[3:] == ["--model", "m", "--version", "1.3"]
    assert "[MuJoCo plant] the reset ends the FAULT" in result.stderr and "rtf=" not in result.stderr
    assert "reset done: epoch 1 -> 2, power cycled, no fault" in result.stderr


def test_a_mujoco_reset_collects_the_plant_s_warnings_and_never_asks_for_play(world) -> None:  # noqa: F811
    world.write_session("a", pid=101, headless=False)
    _mujoco_container(world)
    Plant(world, python=MUJOCO_PYTHON, log_lines=("[MuJoCo plant] WARNING: no Core answered at 127.0.0.1:50051",))
    result = _cli(world).run("reset", "--session", "a")
    assert result.code == 0, result.stderr
    assert "press Play" not in result.stderr
    assert "[MuJoCo plant] WARNING: no Core answered" in result.stderr


def test_core_restart_overrides_run_on_the_mujoco_image_s_python(world) -> None:  # noqa: F811
    """The control helper of core restart --control-override, like reset's, needs the image's own Python."""
    from test_core_restart import Run

    _mujoco_container(world)
    run = Run(world, python=MUJOCO_PYTHON)
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override",
                             '{"observation": {"current": "firmware"}}')
    assert result.code == 0, result.stderr
    assert [call[0] for call in run.exec_calls if call[1:2] == ["-c"] and call[0] != "bash"] == [MUJOCO_PYTHON]


# --- the release's test_mujoco_core_owner.py (P4.10): one owner starts Core and the plant and stops both ------------
# The release's owner was a Python parent of two child processes; here it is the session runner, and both children
# live in the session container, so "stopping the simulator" is docker stop of that container.

MUJOCO_PLANT_LINES = (
    "[MuJoCo plant] Model M v1.3, 26 joints, dt 2 ms\n",
    *PLANT_LINES[1:],
)


def _mujoco_runner(tmp_path, fake: ScriptedDocker):
    return _runner(tmp_path, fake, "--engine", "mujoco", "--model", "m_v1.3")


def _stopped_and_removed(fake: ScriptedDocker) -> bool:
    calls = [call[:4] for call in fake.calls]
    return (["stop", "--time", str(isolation.STOP_TIMEOUT_S), "rby1-sim-s1"] in calls
            and ["rm", "--force", "rby1-sim-s1"] in calls and ["network", "rm", "rby1-sim-s1"] in calls)


def test_stop_during_simulator_startup_is_not_a_failure(tmp_path) -> None:
    """Ctrl-C while the plant waits for Core and before ready: the INT code, not a plant failure, and no leftovers."""
    import signal

    fake = ScriptedDocker(plant_lines=MUJOCO_PLANT_LINES[:2], keep_logs_open=True)
    session_runner, _, err = _mujoco_runner(tmp_path, fake)
    start_core = session_runner._start_core
    ready = []
    session_runner._write_ready = ready.append

    def start_core_then_interrupt() -> None:
        start_core()
        session_runner._on_signal(signal.SIGINT, None)

    session_runner._start_core = start_core_then_interrupt
    assert session_runner.run() == 130
    assert ready == [] and "SIGINT: stopping the session" in err.getvalue()
    assert "the plant exited" not in err.getvalue()
    assert _stopped_and_removed(fake)


def test_running_simulator_stops_cleanly(tmp_path) -> None:
    """rby1-sim stop on a ready MuJoCo session: 143 (docs/cli.md), the container stopped with its grace period."""
    fake = ScriptedDocker(plant_lines=MUJOCO_PLANT_LINES, keep_logs_open=True)
    session_runner, _, err = _mujoco_runner(tmp_path, fake)
    write_ready = session_runner._write_ready

    def ready_then_stop(linked) -> None:
        write_ready(linked)
        session_runner.launch.stop_file.write_text("requested_by=2\n")

    session_runner._write_ready = ready_then_stop
    assert session_runner.run() == 143
    assert "the plant exited" not in err.getvalue()
    assert _stopped_and_removed(fake)


def test_simulator_killed_by_someone_else_is_still_a_failure(tmp_path) -> None:
    """A plant killed from outside (docker kill: 137) ends the session with 137, named as the plant's code."""
    fake = ScriptedDocker(plant_lines=MUJOCO_PLANT_LINES, plant_exit=137, plant_exits_after_ready=True)
    session_runner, _, err = _mujoco_runner(tmp_path, fake)
    assert session_runner.run() == 137
    assert "the plant exited with 137" in err.getvalue()
    assert _stopped_and_removed(fake)


def test_sigterm_exit_counts_only_when_this_owner_sent_it(tmp_path) -> None:
    """A TERM the session did not send (docker stop from another shell): the plant's 143 is reported as its exit,
    not as a stop this session asked for."""
    fake = ScriptedDocker(plant_lines=MUJOCO_PLANT_LINES, plant_exit=143, plant_exits_after_ready=True)
    session_runner, _, err = _mujoco_runner(tmp_path, fake)
    assert session_runner.run() == 143
    assert "the plant exited with 143" in err.getvalue()
    assert "stopping the session" not in err.getvalue()


def test_simulator_that_ignores_sigterm_is_forced(tmp_path) -> None:
    """The release killed a child that ignored TERM; here docker stop does, after the grace period, and rm --force
    removes whatever is left. The plant is modelled as one that ignored TERM: docker reports it killed (137). The
    session still ends as the stop it asked for (143), not as a plant failure, and asks for both in that order."""
    fake = ScriptedDocker(plant_lines=MUJOCO_PLANT_LINES, keep_logs_open=True, plant_exit=137)
    session_runner, _, err = _mujoco_runner(tmp_path, fake)
    write_ready = session_runner._write_ready

    def ready_then_stop(linked) -> None:
        write_ready(linked)
        session_runner.launch.stop_file.write_text("requested_by=2\n")

    session_runner._write_ready = ready_then_stop
    assert session_runner.run() == 143
    calls = [call[:4] for call in fake.calls]
    stop = calls.index(["stop", "--time", str(isolation.STOP_TIMEOUT_S), "rby1-sim-s1"])
    assert calls.index(["rm", "--force", "rby1-sim-s1"]) > stop
    assert "the plant exited" not in err.getvalue()
