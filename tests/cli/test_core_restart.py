# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim core restart`` (P3.10) on a scripted host: the control step, the request to the run, the relink and
Core's control JSON line."""
from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest
from cli_host import Host
from ops_host import OpsWorld

from rby1_sim.cli import core_restart, diagnostics, isolation
from rby1_sim.common.errors import ConfigError, ExitCode
from rby1_sim.models import control, registry

# The image Python the control helper runs with in an Isaac session.
ISAAC_PYTHON = isolation.ENGINE_RUNTIMES["isaac"].image_python

SHA_BASE = "a" * 64
SHA_NEW = "b" * 64
CORE_LINE = "[App] Control JSON: {path} (effective sha256 {sha})"


def _helper_stdout(path: str = "/tmp/rby1-sim/control/core-restart/x.json", sha: str = SHA_NEW, **result) -> str:
    document = result or {"path": path, "sha256": sha}
    return f"python.sh noise\n{core_restart.RESULT_PREFIX}{json.dumps(document)}\n"


class Run:
    """The owning ``rby1-sim run``: answers a restart request, logs the new Core, and the plant links again."""

    def __init__(self, world: OpsWorld, name: str = "a", *, phase: str = core_restart.Phase.STARTED,
                 relink: bool = True, core_sha: str | None = None, helper_stdout: str = "",
                 answer: bool = True, grpc_ok: bool = True, core_line: str | None = None,
                 python: str = ISAAC_PYTHON):
        self.world, self.name = world, name
        self.python = python
        self.phase, self.relink, self.answer, self.grpc_ok = phase, relink, answer, grpc_ok
        self.core_sha = core_sha
        self.core_line = core_line
        self.helper_stdout = helper_stdout or _helper_stdout()
        self.requests: list[core_restart.RestartRequest] = []
        self.exec_calls: list[list[str]] = []
        world.docker.on_exec = self.on_exec
        world.clock.on_sleep = self.on_sleep

    @property
    def directory(self) -> Path:
        return self.world.state_dir(self.name)

    def on_exec(self, rest: list[str]) -> subprocess.CompletedProcess:
        self.exec_calls.append(rest)
        if rest[:2] == [self.python, "-c"]:
            return subprocess.CompletedProcess(rest, 0, self.helper_stdout, "")
        if rest[:2] == ["bash", "-c"]:  # the gRPC probe
            return subprocess.CompletedProcess(rest, 0 if self.grpc_ok else 1, "", "")
        if rest[:2] == ["kill", "-USR1"]:
            return subprocess.CompletedProcess(rest, 0, "", "")
        return subprocess.CompletedProcess(rest, 1, "", "unexpected exec")

    def on_sleep(self, now: float) -> None:
        request_file = self.directory / isolation.CORE_RESTART_REQUEST_FILE
        if not request_file.exists() or not self.answer:
            return
        request = core_restart.read_request(request_file)
        assert request is not None
        if any(taken.id == request.id for taken in self.requests):
            return  # open: the run keeps the request until the plant links
        self.requests.append(request)
        core_log = self.directory / "core.log"
        with core_log.open("a") as log:
            log.write("[old core] [App] Control JSON: old (effective sha256 " + SHA_BASE + ")\n")
            log.write("[rby1-sim] core restart: Core ended with 143\n")
            offset = log.tell()
            sha = self.core_sha or (SHA_NEW if request.control_json else SHA_BASE)
            line = self.core_line or CORE_LINE.format(path=request.control_json or "/opt/m_1.3.json", sha=sha)
            log.write(f"[12/20/26 11:09:07.8] [info] [06:03] {line}\n")
        core_restart.write_state(self.directory / isolation.CORE_RESTART_STATE_FILE, core_restart.RestartState(
            request.id, self.phase, "Core ended with 143 and was started again", core_log_offset=offset,
            previous_exit=143))
        if self.phase != core_restart.Phase.STARTED:
            request_file.unlink()
        elif self.relink:
            with (self.directory / "plant.log").open("a") as log:
                log.write("[CoreLink] relinked at epoch 2: rby1 core restarted (new instance)\n")
            self.world.set_epoch(self.name, 2)
            request_file.unlink()


@pytest.fixture
def world(tmp_path) -> OpsWorld:
    world = OpsWorld(tmp_path)
    world.docker.add_session("a")
    directory = world.write_session("a", pid=101)
    (directory / "plant.log").write_text(f"{diagnostics.RUN_START_MARKER} rby1-sim-a\n[Simulation] Starting...\n")
    (directory / "core.log").write_text("[App] Control JSON: first (effective sha256 " + SHA_BASE + ")\n")
    return world


def _cli(world: OpsWorld) -> Host:
    return Host(world.tmp_path, world.environ, ops=world.ops())


def test_restart_without_override_keeps_the_control_json_and_prints_core_s_line(world) -> None:
    run = Run(world)
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == 0, result.stderr
    request, = run.requests
    assert request.control_json is None
    # Only the new Core's line, on stdout: what a sweep tool checks.
    assert result.stdout == f"[App] Control JSON: /opt/m_1.3.json (effective sha256 {SHA_BASE})\n"
    assert not any(call[:2] == [ISAAC_PYTHON, "-c"] for call in run.exec_calls)
    err = result.stderr
    assert "Core restart requested (epoch 1)" in err and "the plant linked to the new Core at epoch 2" in err
    assert "[CoreLink] relinked at epoch 2" in err
    assert "core restart done: epoch 1 -> 2, Core runs the control JSON it ran" in err
    # Every exec targets the session's own container, never the host.
    assert all(call[1] == "rby1-sim-a" for call in world.docker.calls if call[0] == "exec")
    assert run.exec_calls[-1][:2] == ["bash", "-c"] and "/dev/tcp/127.0.0.1/50051" in run.exec_calls[-1][2]


def test_restart_with_override_writes_the_document_in_the_container_and_checks_core_s_hash(world, tmp_path) -> None:
    run = Run(world)
    patch_file = tmp_path / "override.json"
    patch_file.write_text('{"protection": {"enabled": false}}\n')
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", str(patch_file),
                             "--control-override", '{"observation": {"current": "firmware"}}')
    assert result.code == 0, result.stderr
    helper = next(call for call in run.exec_calls if call[:2] == [ISAAC_PYTHON, "-c"])
    assert helper[2] == (Path(core_restart.__file__).parents[1] / "isaac" / "core_control.py").read_text()
    request, = run.requests
    out = helper[helper.index("--out") + 1]
    assert out.startswith(isolation.CONTAINER_CORE_RESTART_DIR + "/") and out.endswith(f"{request.id}.json")
    assert helper[helper.index("--model") + 1:helper.index("--model") + 4] == ["m", "--version", "1.3"]
    assert [helper[i + 1] for i, arg in enumerate(helper) if arg == "--override"] == \
        ['{"protection": {"enabled": false}}\n', '{"observation": {"current": "firmware"}}']
    # The run is asked to start Core with the helper's document (its path from the helper's result).
    assert request.control_json == "/tmp/rby1-sim/control/core-restart/x.json"
    assert result.stdout.rstrip().endswith(f"(effective sha256 {SHA_NEW})")
    # The helper's hash is said in other words, so the last 'effective sha256' of the output is Core's own.
    assert "effective sha256" not in result.stderr and f"sha256 {SHA_NEW}" in result.stderr
    assert "Core runs the --control-override document" in result.stderr


def test_a_core_that_logs_another_hash_than_the_override_s_exits_4(world) -> None:
    Run(world, core_sha="c" * 64)
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", "{}")
    assert result.code == ExitCode.MISMATCH
    assert f"runs control JSON sha256 {'c' * 64}, not the {SHA_NEW}" in result.stderr


@pytest.mark.parametrize("code, error_code", [(3, ExitCode.CONFIG), (4, ExitCode.MISMATCH)])
def test_an_override_the_image_refuses_exits_3_or_4_and_leaves_core_alone(world, code, error_code) -> None:
    run = Run(world, helper_stdout=_helper_stdout(error="joints.x: unknown joint", exit_code=code))
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", '{"joints": {}}')
    assert result.code == error_code
    assert "--control-override refused: joints.x: unknown joint" in result.stderr
    assert run.requests == [] and not (run.directory / isolation.CORE_RESTART_REQUEST_FILE).exists()


def test_an_override_of_an_unknown_key_is_refused_on_the_host(world) -> None:
    run = Run(world)
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", '{"no_such_key": 1}')
    assert result.code == ExitCode.CONFIG
    assert "no_such_key" in result.stderr and run.exec_calls == [] and run.requests == []


@pytest.mark.parametrize("value, message", [
    ("missing.json", "not a JSON object and not a readable file"),
    ('{"a": ', "not valid JSON"),
    ("[1]", "not a JSON object and not a readable file"),
])
def test_override_values_that_are_neither_json_objects_nor_files_exit_3(world, value, message) -> None:
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", value)
    assert result.code == ExitCode.CONFIG and message in result.stderr


def test_a_file_that_holds_no_object_exits_3(tmp_path) -> None:
    path = tmp_path / "list.json"
    path.write_text("[1, 2]")
    with pytest.raises(ConfigError, match="must be a JSON object"):
        core_restart.parse_overrides([str(path)])


def test_a_run_that_could_not_restart_core_exits_5(world) -> None:
    Run(world, phase=core_restart.Phase.FAILED)
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == ExitCode.PEER_LOST
    assert "Core was not restarted" in result.stderr


def test_a_run_that_does_not_answer_exits_5_and_takes_its_request_back(world) -> None:
    Run(world, answer=False)
    result = _cli(world).run("core", "restart", "--session", "a", "--timeout", "2")
    assert result.code == ExitCode.PEER_LOST
    assert "did not take the Core restart request within 2 s" in result.stderr
    assert not (world.state_dir("a") / isolation.CORE_RESTART_REQUEST_FILE).exists()


def test_a_plant_that_does_not_link_to_the_new_core_gets_a_thread_dump_and_exits_5(world) -> None:
    run = Run(world, relink=False)
    with (world.state_dir("a") / "plant.log").open("a") as log:
        log.write(f"{diagnostics.THREAD_DUMP_MARKER} 77 (in the session container)\n")
    result = _cli(world).run("core", "restart", "--session", "a", "--timeout", "3")
    assert result.code == ExitCode.PEER_LOST
    assert "did not link to the new Core within 3 s" in result.stderr
    assert ["kill", "-USR1", "77"] in run.exec_calls and "Python threads were dumped" in result.stderr


def test_a_session_that_ends_during_the_restart_exits_5(world) -> None:
    run = Run(world, relink=False)
    original = run.on_sleep

    def end_after_answer(now: float) -> None:
        original(now)
        if run.requests:
            world.live.discard(101)

    world.clock.on_sleep = end_after_answer
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == ExitCode.PEER_LOST
    assert "stopped being ready during the Core restart" in result.stderr


def test_a_core_without_a_control_line_exits_5(world) -> None:
    Run(world, core_line="[App] App main")
    result = _cli(world).run("core", "restart", "--session", "a", "--timeout", "2")
    assert result.code == ExitCode.PEER_LOST and "logged no control JSON line" in result.stderr


def test_a_new_core_whose_grpc_port_does_not_answer_exits_5(world) -> None:
    Run(world, grpc_ok=False)
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == ExitCode.PEER_LOST and "gRPC port does not answer" in result.stderr


def test_a_plant_that_does_not_link_in_time_has_its_restart_withdrawn(world) -> None:
    Run(world, relink=False)
    result = _cli(world).run("core", "restart", "--session", "a", "--timeout", "2")
    assert result.code == ExitCode.PEER_LOST
    # Closed, so a new restart may follow; the run still takes the plant's late link.
    assert not (world.state_dir("a") / isolation.CORE_RESTART_REQUEST_FILE).exists()


def test_a_restart_the_run_answered_as_already_linked_succeeds(world) -> None:
    run = Run(world)
    original = run.on_sleep

    def linked_at_once(now: float) -> None:
        original(now)
        state_file = run.directory / isolation.CORE_RESTART_STATE_FILE
        state = core_restart.read_state(state_file)
        if state is not None and state.phase == core_restart.Phase.STARTED:
            core_restart.write_state(state_file, core_restart.RestartState(
                state.id, core_restart.Phase.LINKED, state.message, state.core_log_offset, state.previous_exit))

    world.clock.on_sleep = linked_at_once
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == 0, result.stderr


def test_the_helper_s_notes_go_to_stderr(world) -> None:
    document = {"path": "/tmp/rby1-sim/control/core-restart/x.json", "sha256": SHA_NEW,
                "notes": ["the plant keeps its larger safety bound for torso_1"]}
    Run(world, helper_stdout=f"{core_restart.RESULT_PREFIX}{json.dumps(document)}\n")
    result = _cli(world).run("core", "restart", "--session", "a", "--control-override", "{}")
    assert result.code == 0, result.stderr
    assert "core restart: note: the plant keeps its larger safety bound for torso_1" in result.stderr
    assert "note" not in result.stdout


def test_a_pending_restart_is_not_doubled(world) -> None:
    (world.state_dir("a") / isolation.CORE_RESTART_REQUEST_FILE).write_text("{}")
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == ExitCode.CONFIG and "already in progress" in result.stderr


@pytest.mark.parametrize("prepare, state", [
    (lambda world: (world.state_dir("a") / "ready.json").unlink(), "starting"),
    (lambda world: world.live.discard(101), "orphaned"),
])
def test_only_a_ready_session_restarts_its_core(world, prepare, state) -> None:
    prepare(world)
    result = _cli(world).run("core", "restart", "--session", "a")
    assert result.code == ExitCode.CONFIG
    assert f"session 'a' is {state}, not ready" in result.stderr
    assert not any(call[0] == "exec" for call in world.docker.calls)


def test_request_and_state_round_trip_and_reject_other_documents() -> None:
    request = core_restart.RestartRequest("id1", "/tmp/x.json", 12, "2026-12-20T00:00:00Z")
    assert core_restart.RestartRequest.parse(request.render()) == request
    state = core_restart.RestartState("id1", core_restart.Phase.STARTED, "ok", core_log_offset=5, previous_exit=143)
    assert core_restart.RestartState.parse(state.render()) == state
    assert core_restart.RestartState.parse(request.render()) is None
    assert core_restart.RestartRequest.parse('{"format": "rby1.sim.core-restart-request", "format_version": "2.0", '
                                             '"id": "x"}') is None
    assert core_restart.RestartRequest.parse("not json") is None


@pytest.mark.parametrize("field, value", [("requested_by", "abc"), ("requested_by", [1]), ("requested_by", True)])
def test_a_request_with_a_malformed_field_is_read_without_raising(field, value) -> None:
    document = {"format": core_restart.REQUEST_FORMAT, "format_version": "1.0", "id": "x", field: value}
    request = core_restart.RestartRequest.parse(json.dumps(document))
    assert request is not None and request.requested_by == 0


def test_a_state_with_malformed_numbers_is_read_without_raising() -> None:
    document = {"format": core_restart.STATE_FORMAT, "format_version": "1.0", "id": "x", "phase": "started",
                "core_log_offset": "12", "previous_exit": {"a": 1}}
    state = core_restart.RestartState.parse(json.dumps(document))
    assert state is not None and (state.core_log_offset, state.previous_exit) == (0, None)


def test_the_dump_pid_comes_only_from_the_current_run_s_part_of_plant_log(tmp_path) -> None:
    log = tmp_path / "plant.log"
    log.write_text(f"{diagnostics.RUN_START_MARKER} c\n{diagnostics.THREAD_DUMP_MARKER} 66\n"
                   f"{diagnostics.RUN_START_MARKER} c\n[Simulation] an older plant without the handler\n")
    assert diagnostics.plant_pid(log) is None
    with log.open("a") as stream:
        stream.write(f"{diagnostics.THREAD_DUMP_MARKER} 68\n")
    assert diagnostics.plant_pid(log) == 68
    # A log without a run start (a run older than the dump support) names no PID.
    log.write_text(f"{diagnostics.THREAD_DUMP_MARKER} 66\n")
    assert diagnostics.plant_pid(log) is None


def test_no_dump_is_requested_from_a_pid_of_an_earlier_run(world) -> None:
    run = Run(world, relink=False)
    log = world.state_dir("a") / "plant.log"
    log.write_text(f"{diagnostics.RUN_START_MARKER} rby1-sim-a\n{diagnostics.THREAD_DUMP_MARKER} 66\n"
                   f"{diagnostics.RUN_START_MARKER} rby1-sim-a\n[Simulation] Starting...\n")
    result = _cli(world).run("core", "restart", "--session", "a", "--timeout", "2")
    assert result.code == ExitCode.PEER_LOST and "no thread dump" in result.stderr
    assert not any(call[:1] == ["kill"] for call in run.exec_calls)


def test_the_result_prefix_and_dump_marker_are_the_image_side_s_own() -> None:
    from rby1_sim.isaac import app, core_control

    assert core_restart.RESULT_PREFIX == core_control.RESULT_PREFIX
    assert diagnostics.THREAD_DUMP_MARKER == app.THREAD_DUMP_MARKER


# --- the control helper itself, against an image's control directory --------------------------------------------------

CONTROL_TESTS = Path(__file__).resolve().parents[1] / "control"
CORE_LOGGED = json.loads((CONTROL_TESTS / "core_logged_sha256.json").read_text(encoding="utf-8"))


@pytest.fixture
def image_control_dir(tmp_path: Path) -> Path:
    directory = tmp_path / "app" / "sim" / "control"
    (directory / "schema").mkdir(parents=True)
    shutil.copy(CONTROL_TESTS / "fixtures" / "valid" / "full_m_1.3.json", directory / "m_1.3.json")
    shutil.copy(Path(control.__file__).parent / "control_contract" / control.SCHEMA_FILE_NAME,
                directory / "schema" / control.SCHEMA_FILE_NAME)
    return directory


@pytest.mark.parametrize("case", [case for case in CORE_LOGGED["cases"] if case["base"].endswith("full_m_1.3.json")],
                         ids=lambda case: case["id"])
def test_the_helper_writes_the_document_whose_hash_core_logged(case, image_control_dir, tmp_path) -> None:
    from rby1_sim.isaac import core_control

    out = tmp_path / "out" / "restart.json"
    result = core_control.write_effective("m", "1.3", case["overrides"], out, control_dir=image_control_dir,
                                          check_plant=False)
    assert result == {"path": str(out), "sha256": case["core_sha256"]}
    assert control.canonical_sha256(json.loads(out.read_text(encoding="utf-8"))) == case["core_sha256"]


def test_the_helper_reports_a_refused_override_with_its_exit_code_and_writes_nothing(image_control_dir,
                                                                                    tmp_path, capsys) -> None:
    from rby1_sim.isaac import core_control

    out = tmp_path / "restart.json"
    code = core_control.main(["--model", "m", "--version", "1.3", "--out", str(out), "--control-dir",
                              str(image_control_dir), "--work-dir", str(tmp_path / "work"),
                              "--override", '{"protection": {"enabled": "no"}}'])
    printed = capsys.readouterr().out
    assert code == ExitCode.CONFIG and not out.exists()
    document = json.loads(printed.strip().removeprefix(core_control.RESULT_PREFIX))
    assert document["exit_code"] == ExitCode.CONFIG and "protection" in document["error"]


# --- the plant keeps its own document: what a restart may change ------------------------------------------------------


def _base_document() -> dict:
    return json.loads((CONTROL_TESTS / "fixtures" / "valid" / "full_m_1.3.json").read_text(encoding="utf-8"))


def _changed(document: dict, joint: str, section: str, key: str, value) -> dict:
    changed = json.loads(json.dumps(document))
    changed["joints"][joint][section][key] = value
    return changed


def test_core_only_values_are_no_conflict() -> None:
    from rby1_sim.isaac import core_control

    plant = _base_document()
    new = _changed(plant, "torso_1", "servo", "kp", 1.0)
    new["protection"]["enabled"] = False
    new = _changed(new, "torso_1", "physics", "static_friction", 99.0)  # Core's with friction model torque
    assert core_control.plant_conflicts(plant, new) == ([], [])


@pytest.mark.parametrize("section, key", [("physics", "armature"), ("servo", "torque_limit"),
                                          ("physics", "dynamic_friction"), ("physics", "viscous_friction")])
def test_a_plant_applied_change_or_a_raised_bound_term_is_refused(section, key) -> None:
    from rby1_sim.isaac import core_control

    plant = _base_document()
    raised = plant["joints"]["right_arm_6"][section][key] * 2 + 1
    refusals, _ = core_control.plant_conflicts(plant, _changed(plant, "right_arm_6", section, key, raised))
    assert len(refusals) == 1 and refusals[0].startswith(f"right_arm_6.{section}.{key}")


@pytest.mark.parametrize("section, key", [("servo", "torque_limit"), ("physics", "dynamic_friction"),
                                          ("physics", "viscous_friction")])
def test_a_lowered_bound_term_is_a_note(section, key) -> None:
    from rby1_sim.isaac import core_control

    plant = _base_document()
    lowered = plant["joints"]["right_arm_6"][section][key] / 2
    refusals, notes = core_control.plant_conflicts(plant, _changed(plant, "right_arm_6", section, key, lowered))
    assert refusals == [] and len(notes) == 1 and notes[0].startswith(f"right_arm_6.{section}.{key}")


def test_with_engine_friction_every_friction_value_and_the_model_are_the_plant_s() -> None:
    from rby1_sim.isaac import core_control

    plant = _base_document()
    plant["friction"]["model"] = "engine"
    lowered = _changed(plant, "torso_1", "physics", "static_friction",
                       plant["joints"]["torso_1"]["physics"]["static_friction"] / 2)
    refusals, notes = core_control.plant_conflicts(plant, lowered)
    assert len(refusals) == 1 and "torso_1.physics.static_friction" in refusals[0] and notes == []
    other_model = json.loads(json.dumps(plant))
    other_model["friction"]["model"] = "torque"
    refusals, _ = core_control.plant_conflicts(plant, other_model)
    assert refusals == ["friction.model 'torque' (the plant applies 'engine')"]


def test_the_helper_refuses_an_armature_override_against_the_image_s_document(image_control_dir, tmp_path,
                                                                              capsys) -> None:
    from rby1_sim.isaac import core_control

    out = tmp_path / "restart.json"
    code = core_control.main(["--model", "m", "--version", "1.3", "--out", str(out), "--control-dir",
                              str(image_control_dir), "--work-dir", str(tmp_path / "work"), "--override",
                              '{"joints": {"right_arm_6": {"physics": {"armature": 0.25}}}}'])
    document = json.loads(capsys.readouterr().out.strip().removeprefix(core_control.RESULT_PREFIX))
    assert code == ExitCode.MISMATCH and not out.exists()
    assert document["exit_code"] == ExitCode.MISMATCH
    assert "right_arm_6.physics.armature 0.25" in document["error"] and "rby1-sim run --control-override" in \
        document["error"]


def test_the_helper_compares_with_the_plant_s_own_effective_document(image_control_dir, tmp_path, capsys) -> None:
    from rby1_sim.isaac import core_control

    # The plant started with this armature (its effective file in the work directory): the same value passes.
    patch = '{"joints": {"right_arm_6": {"physics": {"armature": 0.25}}}}'
    model = registry.ModelId("m", "1.3")
    started = control.load_control(model, control_dir=image_control_dir,
                                   overrides=[control.ControlOverride(source="start", text=patch)])
    work = tmp_path / "work"
    started.write_effective(work / control.effective_file_name(control.ControlModel.of(model)))
    out = tmp_path / "restart.json"
    code = core_control.main(["--model", "m", "--version", "1.3", "--out", str(out), "--control-dir",
                              str(image_control_dir), "--work-dir", str(work), "--override", patch,
                              "--override", '{"joints": {"right_arm_6": {"servo": {"torque_limit": 0.5}}}}'])
    document = json.loads(capsys.readouterr().out.strip().removeprefix(core_control.RESULT_PREFIX))
    assert code == 0 and out.exists(), document
    assert "right_arm_6.servo.torque_limit 0.5" in document["notes"][0]
    # Back to the image's own armature is a change for this plant.
    code = core_control.main(["--model", "m", "--version", "1.3", "--out", str(out), "--control-dir",
                              str(image_control_dir), "--work-dir", str(work), "--override", "{}"])
    assert code == ExitCode.MISMATCH
