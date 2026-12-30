# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``rby1-sim status`` and ``rby1-sim stop`` (P3.10) on a scripted host: docker objects, run processes, files."""
from __future__ import annotations

import json
import os

import pytest
from cli_host import Host
from ops_host import FakeProbe, OpsWorld

from rby1_sim.cli import host, sessions
from rby1_sim.cli.sessions import SessionState
from rby1_sim.common.errors import ExitCode


@pytest.fixture
def world(tmp_path) -> OpsWorld:
    return OpsWorld(tmp_path)


def _cli(world: OpsWorld) -> Host:
    return Host(world.tmp_path, world.environ, ops=world.ops())


# --- classification ----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("alive, ready, container, network, files, state", [
    (True, True, "running", True, True, SessionState.READY),
    (True, False, None, False, True, SessionState.STARTING),
    (True, False, "running", True, True, SessionState.STARTING),
    (True, True, "exited", True, True, SessionState.STOPPING),
    (True, True, None, False, True, SessionState.STOPPING),
    (False, True, "running", True, True, SessionState.ORPHANED),
    (False, False, None, True, False, SessionState.ORPHANED),
    (False, True, None, False, True, SessionState.STALE),
    (False, False, None, False, False, SessionState.STOPPED),
])
def test_state_follows_run_container_network_and_files(alive, ready, container, network, files, state) -> None:
    assert sessions._classify(alive, {} if ready else None, container, network, files) is state


# --- status ----------------------------------------------------------------------------------------------------------


def test_status_lists_every_session_and_cleans_a_stale_one(world) -> None:
    world.docker.add_session("a")
    world.write_session("a", pid=101)
    world.docker.add_session("b")
    world.write_session("b", pid=102, epoch=3)
    # c: its run was killed, its container went with a reboot; only the files are left.
    stale = world.write_session("c", pid=103, alive=False)
    # d: its run was killed; the container still runs.
    world.docker.add_session("d")
    world.write_session("d", pid=104, alive=False)
    result = _cli(world).run("status", "--json")
    assert result.code == 0
    document = result.json()
    assert (document["format"], document["format_version"]) == ("rby1.sim.status", "1.3")
    by_name = {entry["name"]: entry for entry in document["sessions"]}
    assert {name: entry["state"] for name, entry in by_name.items()} == \
        {"a": "ready", "b": "ready", "c": "stale", "d": "orphaned"}
    assert by_name["b"]["epoch"] == 3 and by_name["b"]["endpoint"] == "127.0.0.1:50681"
    assert by_name["a"]["container"] == {"name": "rby1-sim-a", "state": "running"}
    assert by_name["a"]["runner"] == {"pid": 101, "alive": True}
    assert by_name["a"]["renderer"] == {"name": "rby1-sim-a-renderer", "state": None}
    assert by_name["c"]["cleaned"] == ["ready.json", "runner.pid"]
    assert not (stale / "ready.json").exists() and not (stale / "runner.pid").exists()
    assert "rby1-sim stop --session d" in by_name["d"]["hint"]
    # status changes no docker object
    assert not any(call[0] in ("stop", "rm") or call[:2] == ["network", "rm"] for call in world.docker.calls)


@pytest.mark.parametrize("published, open_address", [
    ("127.0.0.1:50681", None),
    ("[::1]:50681", None),
    ("0.0.0.0:50681", "0.0.0.0:50681"),
    ("[2001:db8::1]:50681", "[2001:db8::1]:50681"),
    ("192.0.2.10:50681", ""),  # the endpoint itself: not said twice
])
def test_status_says_when_the_sdk_port_is_open_to_other_machines(world, published, open_address) -> None:
    ports = [{"purpose": "gripper_cmd", "host": "127.0.0.1:55007", "container": "5007/udp"},
             {"purpose": "sdk", "host": published, "container": "50051/tcp"}]
    world.docker.add_session("a")
    endpoint = published if open_address == "" else "127.0.0.1:50681"
    world.write_session("a", pid=101, ready={
        "format": "rby1.sim.ready", "format_version": "1.3", "session": "a", "endpoint": endpoint, "epoch": 1,
        "published": ports})
    [entry] = _cli(world).run("status", "--json").json()["sessions"]
    assert (entry["endpoint"], entry["published"]) == (endpoint, ports)
    line = _cli(world).run("status").stdout
    assert ("open to other machines" in line) == (open_address is not None)
    where = f" on {open_address}" if open_address else ""
    assert open_address is None or f"SDK {endpoint}, open to other machines{where}, epoch 1" in line


def test_status_of_one_session_and_of_none(world) -> None:
    world.docker.add_session("a")
    world.write_session("a", pid=101)
    result = _cli(world).run("status", "--session", "a")
    assert result.code == 0
    assert result.stdout.startswith("a: ready (SDK 127.0.0.1:50681, epoch 1, Model M v1.3, run pid 101)")
    gone = _cli(world).run("status", "--session", "zz", "--json").json()["sessions"]
    assert [entry["state"] for entry in gone] == ["stopped"]
    assert _cli(OpsWorld(world.tmp_path / "empty")).run("status").stdout == "no rby1-sim session on this host\n"


def test_a_container_without_the_session_label_is_not_a_session(world) -> None:
    world.docker.containers["rby1-sim-x"] = {"status": "running", "session": "someone-else"}
    view = sessions.inspect_session(world.ops(), "x")
    assert view.state is SessionState.STOPPED and view.container_state is None


# --- who owns a session -------------------------------------------------------------------------------------------


def test_the_runner_record_round_trips_and_a_record_without_pid_or_session_names_no_run(tmp_path) -> None:
    record = host.RunnerRecord(4242, "a", "linux:123456")
    assert host.RunnerRecord.parse(record.render()) == record
    path = tmp_path / "runner.pid"
    path.write_text(record.render())
    assert host.read_runner_record(path) == record
    for text in ("4242\n", "pid=4242\n", "session=a\n", "pid=x\nsession=a\n", ""):
        assert host.RunnerRecord.parse(text) is None, text
    assert host.read_runner_record(tmp_path / "missing") is None


def test_a_reused_pid_is_not_the_run_even_when_it_is_another_sessions_run() -> None:
    probe = FakeProbe({7})
    assert host.runner_alive(host.RunnerRecord(7, "a", "test:7"), "a", probe)
    # the PID runs, but started at another time: the system gave it to another program (or another session's run)
    assert not host.runner_alive(host.RunnerRecord(7, "a", "test:earlier"), "a", probe)
    # a record of another session (a copied directory) does not own this one
    assert not host.runner_alive(host.RunnerRecord(7, "b", "test:7"), "a", probe)
    assert not host.runner_alive(host.RunnerRecord(8, "a", "test:8"), "a", probe)
    assert not host.runner_alive(None, "a", probe)
    # a run started from a script through the Python API is judged the same way: no command line marker needed
    assert host.runner_alive(host.RunnerRecord(7, "a", "test:7"), "a", probe)


def test_a_start_time_the_host_cannot_tell_falls_back_to_the_pid() -> None:
    # the writer could not read its start time (ps missing): judged by the PID alone
    assert host.runner_alive(host.RunnerRecord(7, "a", ""), "a", FakeProbe({7}))
    # the reader cannot read it now: the PID runs, so on the safe side
    assert host.runner_alive(host.RunnerRecord(7, "a", "test:7"), "a", FakeProbe({7}, started={7: None}))


def test_status_shows_a_session_whose_run_pid_was_reused_as_orphaned(world) -> None:
    world.docker.add_session("a")
    directory = world.write_session("a", pid=101)
    (directory / "runner.pid").write_text(host.RunnerRecord(101, "a", "test:before-reboot").render())
    view = sessions.inspect_session(world.ops(), "a")
    assert view.state is SessionState.ORPHANED and view.runner_pid == 101 and not view.runner_alive


def test_read_ready_ignores_a_document_of_another_format_or_major_version(tmp_path) -> None:
    path = tmp_path / "ready.json"
    for document, understood in (({"format": "rby1.sim.ready", "format_version": "1.1", "epoch": 2}, True),
                                 ({"format": "rby1.sim.ready", "format_version": "1.7"}, True),
                                 ({"format": "rby1.sim.ready", "format_version": "2.0"}, False),
                                 ({"format": "rby1.sim.status", "format_version": "1.0"}, False),
                                 ({"epoch": 2}, False), ([1, 2], False)):
        path.write_text(json.dumps(document))
        assert (sessions.read_ready(path) is not None) is understood, document


# --- stop ------------------------------------------------------------------------------------------------------------


def test_stop_asks_the_run_to_stop_and_waits_for_its_cleanup(world) -> None:
    world.docker.add_session("a")
    directory = world.write_session("a", pid=101)

    def run_cleans_up() -> None:
        # The run's own cleanup (runner.SessionRunner._cleanup) once it sees the request.
        world.docker.containers.clear()
        world.docker.networks.clear()
        for name in ("ready.json", "stop.request", "runner.pid"):
            (directory / name).unlink()
        world.live.discard(101)

    world.on_stop_request["a"] = run_cleans_up
    result = _cli(world).run("stop", "--session", "a")
    assert result.code == 0
    assert world.stop_requests == ["a"]
    assert "session 'a' stopped (ready before" in result.stderr and "its run cleaned up" in result.stderr
    assert "asked rby1-sim run pid 101 to stop (stop.request)" in result.stderr
    # stop itself removed nothing: the run did
    assert not any(call[0] == "rm" or call[:2] == ["network", "rm"] for call in world.docker.calls)


def test_stop_removes_what_a_killed_run_left_behind(world) -> None:
    world.docker.add_session("a")
    directory = world.write_session("a", pid=101, alive=False)
    (directory / "display.xauth").write_text("cookie")
    locks = world.tmp_path / "locks"
    # PIDs above the kernel limit: never running, so the locks are stale.
    for port, container, pid in ((50681, "rby1-sim-a", 999999901), (55007, "rby1-sim-a", 999999901),
                                 (50682, "rby1-sim-b", 102)):
        (locks / str(port)).mkdir(parents=True)
        (locks / str(port) / "owner").write_text(f"container={container}\npid={pid}\ncreated=x\n")
    result = _cli(world).run("stop", "--session", "a")
    assert result.code == 0, result.stderr
    assert not (directory / "stop.request").exists()  # nothing to ask: the run is gone
    commands = [" ".join(call[:2]) for call in world.docker.calls]
    assert commands.index("stop --time") < commands.index("rm --force") < commands.index("network rm")
    assert world.docker.containers == {} and world.docker.networks == {}
    assert not any((directory / name).exists() for name in ("ready.json", "runner.pid", "display.xauth"))
    # only the session's own locks; another session's stays
    assert sorted(path.name for path in locks.iterdir()) == ["50682"]
    assert "released port locks 50681, 55007" in result.stderr


def test_stop_of_a_session_that_is_not_running_is_a_no_op(world) -> None:
    result = _cli(world).run("stop", "--session", "nothing")
    assert result.code == 0
    assert "is not running: nothing to stop" in result.stderr
    assert not any(call[0] in ("stop", "rm") for call in world.docker.calls)


def test_stop_falls_back_when_the_run_does_not_end(world) -> None:
    world.docker.add_session("a")
    world.write_session("a", pid=101)
    report = sessions.stop_session(world.ops(), "a", wait_s=2.0)
    assert "the run did not end in time" in report.actions
    assert world.docker.containers == {} and world.docker.networks == {}
    # the run still owns its files and locks, and the request stays for it
    assert (world.state_dir("a") / "runner.pid").exists() and (world.state_dir("a") / "stop.request").exists()


def test_stop_that_cannot_remove_the_container_exits_3(world) -> None:
    world.docker.add_session("a")
    world.write_session("a", pid=101, alive=False)
    world.docker.refuse_rm = True
    result = _cli(world).run("stop", "--session", "a")
    assert result.code == ExitCode.CONFIG
    assert "the container rby1-sim-a" in result.stderr and "could not be removed" in result.stderr


def test_status_document_is_json_serialisable(world) -> None:
    world.docker.add_session("a")
    world.write_session("a")
    json.dumps(sessions.status_document(sessions.status(world.ops())))


def test_stop_never_signals_the_run(world, monkeypatch) -> None:
    """On Windows a signal to another process is TerminateProcess: the run would end without its cleanup."""
    def no_kill(pid, number):
        raise AssertionError(f"stop sent signal {number} to {pid}")

    monkeypatch.setattr(os, "kill", no_kill)
    world.docker.add_session("a")
    world.write_session("a", pid=101)
    world.on_stop_request["a"] = lambda: world.live.discard(101)
    assert sessions.stop_session(world.ops(), "a").actions[:2] == (
        "asked rby1-sim run pid 101 to stop (stop.request)", "its run cleaned up")


# --- orphans found by the container's launcher labels (P3.10) ----------------------------------------------------------


def _launcher_labels(pid: int) -> dict[str, str]:
    from rby1_sim.cli.isolation import LAUNCHER_PID_LABEL, LAUNCHER_STARTED_LABEL

    return {LAUNCHER_PID_LABEL: str(pid), LAUNCHER_STARTED_LABEL: f"test:{pid}"}


def test_a_container_whose_launcher_was_killed_is_orphaned_without_a_session_directory(world) -> None:
    """The session directory is gone or under another HOME: the labels still name the run, which is dead."""
    world.docker.add_session("k", status="exited", labels=_launcher_labels(555))
    view = sessions.inspect_session(world.ops(), "k")
    assert (view.state, view.runner_pid, view.runner_alive) == (SessionState.ORPHANED, 555, False)
    result = _cli(world).run("status")
    assert "k: orphaned (run pid 555 (gone), container exited)" in result.stdout
    assert "rby1-sim stop --session k removes" in result.stdout
    stop = _cli(world).run("stop", "--session", "k")
    assert stop.code == 0, stop.stderr
    assert world.docker.containers == {} and world.docker.networks == {}


def test_a_live_launcher_named_by_the_labels_is_not_an_orphan(world) -> None:
    world.docker.add_session("l", labels=_launcher_labels(556))
    world.live.add(556)
    view = sessions.inspect_session(world.ops(), "l")
    assert view.state is SessionState.STARTING and view.runner_alive


def test_a_reused_pid_of_the_launcher_is_not_taken_for_it(world) -> None:
    world.docker.add_session("m", labels=_launcher_labels(557))
    world.live.add(557)
    ops = world.ops()
    probe = FakeProbe(world.live, started={557: "test:other"})
    ops = sessions.OpsHost(environ=ops.environ, docker=ops.docker,
                           runner_alive=lambda record, name: host.runner_alive(record, name, probe=probe))
    assert sessions.inspect_session(ops, "m").state is SessionState.ORPHANED


def test_runner_pid_wins_over_the_labels(world) -> None:
    world.docker.add_session("n", labels=_launcher_labels(558))
    world.write_session("n", pid=101)
    view = sessions.inspect_session(world.ops(), "n")
    assert (view.state, view.runner_pid) == (SessionState.READY, 101)


def test_status_cleans_a_core_restart_left_by_a_run_that_is_gone(world) -> None:
    directory = world.write_session("o", pid=103, alive=False)
    (directory / "core-restart.request").write_text("{}")
    (directory / "core-restart.state").write_text("{}")
    view, = sessions.status(world.ops(), ["o"])
    assert {"core-restart.request", "core-restart.state"} <= set(view.cleaned)


# --- the renderer container of a --split-renderer session (P5.03, covered by P3.10b in wave 8) ------------------------


def _add_renderer(world: OpsWorld, name: str, status: str, labels: dict[str, str] | None = None) -> None:
    world.docker.containers[f"rby1-sim-{name}-renderer"] = {"status": status, "session": name,
                                                             "labels": labels or {}}


def test_a_renderer_left_alone_is_an_orphan_that_stop_removes(world) -> None:
    """The session container is gone (removed by hand, say) but the renderer of the killed run still runs."""
    _add_renderer(world, "r", "running", _launcher_labels(560))
    view = sessions.inspect_session(world.ops(), "r")
    assert (view.state, view.runner_pid, view.renderer_state) == (SessionState.ORPHANED, 560, "running")
    status = _cli(world).run("status", "--session", "r")
    assert "r: orphaned (run pid 560 (gone), renderer running)" in status.stdout
    entry, = _cli(world).run("status", "--session", "r", "--json").json()["sessions"]
    assert (entry["state"], entry["container"]["state"]) == ("orphaned", None)
    assert entry["renderer"] == {"name": "rby1-sim-r-renderer", "state": "running"}
    stop = _cli(world).run("stop", "--session", "r")
    assert stop.code == 0, stop.stderr
    assert world.docker.containers == {}
    assert ["stop", "--time", "30", "rby1-sim-r-renderer"] in world.docker.calls


def test_a_renderer_of_a_live_run_does_not_make_an_orphan(world) -> None:
    world.docker.add_session("q", labels=_launcher_labels(561))
    _add_renderer(world, "q", "running", _launcher_labels(561))
    world.write_session("q", pid=561)
    assert sessions.inspect_session(world.ops(), "q").state is SessionState.READY


def test_stop_that_cannot_remove_the_renderer_exits_3(world) -> None:
    _add_renderer(world, "p", "exited", _launcher_labels(562))
    world.docker.refuse_rm = True
    result = _cli(world).run("stop", "--session", "p")
    assert result.code == ExitCode.CONFIG
    # Each leftover is named by its own container name, not the session container's.
    assert "the renderer container rby1-sim-p-renderer could not be removed" in result.stderr
    assert "container rby1-sim-p " not in result.stderr
