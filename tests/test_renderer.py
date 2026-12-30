# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The renderer container's engine-free parts (P5.03): its options, the viewport capture handoff and its end on
INT and TERM."""
from __future__ import annotations

import os
import signal
import sys
import types
from pathlib import Path

import pytest

from rby1_sim.common import usage_data
from rby1_sim.common.errors import UsageError
from rby1_sim.common.stop_request import StopRequest
from rby1_sim.isaac.renderer import (
    CAPTURE_FILE,
    CAPTURE_PARTIAL,
    CAPTURE_REQUEST,
    DEFAULT_RUN_DIR,
    CaptureHandoff,
    RendererProcess,
    parse_options,
)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


def test_the_session_passes_its_run_directory_rate_and_off_screen_mode() -> None:
    options = parse_options(["--run-dir", "/tmp/rby1-sim", "--render-hz", "30", "--headless"])
    assert (options.run_dir, options.render_hz, options.headless) == (Path("/tmp/rby1-sim"), 30.0, True)
    assert parse_options([]).run_dir == DEFAULT_RUN_DIR and not parse_options([]).headless


@pytest.mark.parametrize("argv", [["--render-hz", "0"], ["--render-hz", "x"], ["--watchdog-s", "-1"],
                                  ["--wait-s", "nan"], ["--headles"], ["--unknown"]])
def test_a_bad_option_is_a_usage_error(argv: list[str]) -> None:
    with pytest.raises(UsageError):
        parse_options(argv)


def test_every_request_gets_its_own_whole_picture(tmp_path: Path) -> None:
    capture = CaptureHandoff(tmp_path, clock=FakeClock())
    for round_ in range(3):
        (tmp_path / CAPTURE_REQUEST).touch()
        target = capture.take_request()
        assert target == tmp_path / CAPTURE_PARTIAL and not (tmp_path / CAPTURE_REQUEST).exists()
        capture.poll()  # Kit has not written yet
        target.write_bytes(b"png" * (round_ + 1))
        capture.poll()  # written: the size must hold one more frame before the handoff
        assert not (tmp_path / CAPTURE_FILE).exists()
        capture.poll()
        assert (tmp_path / CAPTURE_FILE).read_bytes() == b"png" * (round_ + 1) and not target.exists()
        (tmp_path / CAPTURE_FILE).unlink()
    assert (capture.requested, capture.written, capture.given_up) == (3, 3, 0)


def test_no_request_is_taken_while_a_capture_is_under_way(tmp_path: Path) -> None:
    capture = CaptureHandoff(tmp_path, clock=FakeClock())
    assert capture.take_request() is None
    (tmp_path / CAPTURE_REQUEST).touch()
    assert capture.take_request() is not None
    (tmp_path / CAPTURE_REQUEST).touch()
    assert capture.take_request() is None and (tmp_path / CAPTURE_REQUEST).exists()


def test_a_capture_that_never_comes_is_given_up_and_the_next_request_is_served(tmp_path: Path) -> None:
    clock = FakeClock()
    capture = CaptureHandoff(tmp_path, timeout_s=10.0, clock=clock)
    (tmp_path / CAPTURE_REQUEST).touch()
    capture.take_request()
    clock.now = 10.5
    capture.poll()
    assert capture.given_up == 1
    (tmp_path / CAPTURE_PARTIAL).write_bytes(b"late")  # the given-up capture lands after all
    (tmp_path / CAPTURE_REQUEST).touch()
    assert capture.take_request() is not None and not (tmp_path / CAPTURE_PARTIAL).exists()


# --- wave 9: INT and TERM end the renderer through close() with 130/143, not through Kit's own SIGINT handler ---

class _FakeKit:
    """SimulationApp stand-in: installs a SIGINT handler while it starts (Kit's ends the process with 0), and its
    update() delivers ``signum`` once, as a signal arriving while the renderer waits for the layout."""

    signum: int = 0
    closed: list = []
    configs: list = []

    def __init__(self, config=None) -> None:
        self.configs.append(config)
        signal.signal(signal.SIGINT, self._kits_handler)
        self._pending = True

    @staticmethod
    def _kits_handler(_number, _frame) -> None:
        raise AssertionError("Kit's SIGINT handler must not run")

    def is_running(self) -> bool:
        return True

    def update(self) -> None:
        if self._pending:
            self._pending = False
            signal.raise_signal(self.signum)

    def close(self, exit_code: int = 0) -> None:
        self.closed.append(exit_code)


@pytest.mark.parametrize("signum, code", [(signal.SIGINT, 130), (signal.SIGTERM, 143)])
def test_a_stop_signal_ends_the_renderer_through_close_with_its_code(monkeypatch, tmp_path, signum, code) -> None:
    module = types.ModuleType("isaacsim")
    module.SimulationApp = type("SimulationApp", (_FakeKit,), {"signum": signum, "closed": [], "configs": []})
    monkeypatch.setitem(sys.modules, "isaacsim", module)
    monkeypatch.setenv(usage_data.TELEMETRY_OFF_VARIABLE, "")  # the renderer sets it; restored after the test
    saved = {number: signal.getsignal(number) for number in (signal.SIGINT, signal.SIGTERM)}
    exits: list[int] = []
    stop = StopRequest(60.0, hard_exit=exits.append, log=lambda _line: None)
    try:
        options = parse_options(["--run-dir", str(tmp_path), "--headless", "--wait-s", "30"])
        assert RendererProcess(options, stop).run() == code
    finally:
        stop.cancel()
        for number, handler in saved.items():
            signal.signal(number, handler)
    assert module.SimulationApp.closed == [code] and exits == []
    # Usage data is off without the opt-in, as in the plant (DEC-88).
    assert os.environ[usage_data.TELEMETRY_OFF_VARIABLE] == "1"
    [config] = module.SimulationApp.configs
    assert config["extra_args"][-1] == f"--/structuredLog/privacySettingsFile={usage_data.NO_CONSENT_FILE}"


def test_the_renderer_names_what_it_closes(capsys) -> None:
    process = RendererProcess(parse_options(["--headless"]))
    process.stop_request.handle(signal.SIGTERM)
    try:
        assert "[Renderer] SIGTERM: stopping; the renderer closes Kit first" in capsys.readouterr().err
    finally:
        process.stop_request.cancel()
