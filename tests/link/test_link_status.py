# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The link state a plant publishes inside an engine image (DEC-93) [오프]."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from rby1_sim.common import session_end
from rby1_sim.common.errors import ConfigError
from rby1_sim.common.link_status import LinkPhase, LinkStatus, LinkStatusFile, read_status, status_file_from_environ
from rby1_sim.config import core_command

ABOUT = LinkStatus(LinkPhase.WAITING, core_args=("isaac", "--headless"), reset_marker="/tmp/rby1-sim/reset")
ENDPOINTS = {"link.state_port": 5005, "link.cmd_port": 5006, "core.grpc_address": "127.0.0.1:50051"}


def test_the_file_follows_the_link_and_remembers_that_it_once_stood(tmp_path) -> None:
    path = tmp_path / "run" / "link.json"
    status = LinkStatusFile(path, ABOUT)
    assert read_status(path) is None
    status.publish(LinkPhase.WAITING, 1, "")
    first = read_status(path)
    assert (first.phase, first.epoch, first.ever_linked, first.core_args) == (LinkPhase.WAITING, 1, False, ABOUT.core_args)
    status.publish(LinkPhase.LINKED, 1, "0.12.0")
    assert read_status(path).core_version == "0.12.0"
    status.publish(LinkPhase.WAITING, 2, "")
    assert read_status(path).ever_linked and read_status(path).epoch == 2
    assert [entry.name for entry in path.parent.iterdir()] == ["link.json"]  # no temporary file stays


def test_a_new_plant_removes_the_state_of_the_last_one(tmp_path) -> None:
    LinkStatusFile(tmp_path / "l", ABOUT).publish(LinkPhase.LINKED, 4, "")
    LinkStatusFile(tmp_path / "l", ABOUT)
    assert read_status(tmp_path / "l") is None


@pytest.mark.parametrize("text", ["", "{", "[]", '{"phase": "linked"}', '{"phase": "x", "core_args": []}'])
def test_an_unreadable_file_is_no_state(tmp_path, text) -> None:
    (tmp_path / "l").write_text(text)
    assert read_status(tmp_path / "l") is None


def test_a_failed_write_ends_only_a_plant_whose_core_depends_on_it(tmp_path, capsys) -> None:
    (tmp_path / "file").write_text("")
    path = tmp_path / "file" / "link.json"  # its directory is a file
    with pytest.raises(ConfigError, match="cannot write the link status"):
        LinkStatusFile(path, ABOUT, required=True).publish(LinkPhase.WAITING, 1, "")
    status = LinkStatusFile(path, ABOUT)
    status.publish(LinkPhase.WAITING, 1, "")
    status.publish(LinkPhase.LINKED, 1, "")
    assert capsys.readouterr().err.count("cannot write the link status") == 1


def test_an_ending_plant_keeps_its_own_code_when_the_last_write_fails(tmp_path) -> None:
    directory = tmp_path / "run"
    status = LinkStatusFile(directory / "l", ABOUT, required=True)
    status.publish(LinkPhase.LINKED, 1, "")
    (directory / "l").unlink()
    directory.rmdir()
    directory.write_text("")
    status.publish(LinkPhase.CLOSED, 1, "")  # no exception


def test_a_plant_outside_an_image_writes_nothing() -> None:
    assert status_file_from_environ({}, ABOUT) is None


def _control(document: str = "/opt/rby1/core/app/sim/control/m_1.3.json"):
    return SimpleNamespace(core_arguments=lambda work_dir: ["--control-json", document])


def _status(environ, **changes):
    options = {"control": _control(), "work_dir": None, "reset_settle_s": 0.5, "reset_marker": "/m", "headless": True,
               "endpoints": ENDPOINTS, "state_host": "127.0.0.1", **changes}
    return core_command.link_status_file(environ, **options)


def test_the_plant_hands_core_its_control_json_and_settle_time(tmp_path) -> None:
    status = _status({"RBY1_LINK_STATUS_FILE": str(tmp_path / "l")}, reset_settle_s=30.0)
    status.publish(LinkPhase.WAITING, 1, "")
    assert read_status(tmp_path / "l").core_args == (
        "isaac", "--headless", "--plant-protocol", "torque", "--lockstep-timeout-ms", "39500", "--control-json",
        "/opt/rby1/core/app/sim/control/m_1.3.json")


def test_core_gets_an_absolute_path(tmp_path, monkeypatch) -> None:
    # Core runs in its own directory: a path relative to the plant's would name another file there, or none.
    monkeypatch.chdir(tmp_path)
    _status({"RBY1_LINK_STATUS_FILE": str(tmp_path / "l")}, control=_control("my.json")).publish(LinkPhase.WAITING, 1, "")
    assert read_status(tmp_path / "l").core_args[-1] == str(tmp_path / "my.json")


@pytest.mark.parametrize("changes", [
    {"endpoints": {**ENDPOINTS, "link.state_port": 6005}}, {"endpoints": {**ENDPOINTS, "link.cmd_port": 6006}},
    {"endpoints": {**ENDPOINTS, "core.grpc_address": "10.0.0.1:50051"}}, {"state_host": "10.0.0.1"}])
def test_settings_that_point_past_the_images_core_are_refused_only_beside_it(tmp_path, changes) -> None:
    environ = {"RBY1_LINK_STATUS_FILE": str(tmp_path / "l")}
    assert _status(environ, **changes) is not None  # rby1-sim run pins its own, and RBY1_SIM_CORE=external may differ
    with pytest.raises(ConfigError, match="RBY1_SIM_CORE=external"):
        _status({**environ, "RBY1_LINK_STATUS_REQUIRED": "1"}, **changes)


@pytest.mark.parametrize(("returncode", "served", "code"), [(0, True, 0), (0, False, 5), (4, False, 4), (-9, True, 137)])
def test_the_end_code_of_a_plant(returncode, served, code) -> None:
    assert session_end.plant_ended(returncode, served=served) == code


def test_the_end_codes_of_core_and_of_a_stop() -> None:
    assert [session_end.core_ended(code) for code in (0, 3, 137, -9)] == [5, 3, 137, 137]
    assert [session_end.stopped_by(number) for number in (2, 15)] == [130, 143]
