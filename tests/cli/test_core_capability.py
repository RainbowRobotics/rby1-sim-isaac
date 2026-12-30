# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""F1 of P3.16: the Core keys follow the Core of the image a session starts (its labels), not release.toml's
version string, so a P2 Core that still reports 0.12.0 honours --no-protection and --control-override."""
from __future__ import annotations

import pytest
from cli_host import NEW_CORE_RELEASE_TEXT, RELEASE_TEXT, Host

from rby1_sim import release
from rby1_sim.cli import image_check, main, session
from rby1_sim.common.errors import ExitCode
from rby1_sim.config import schema
from rby1_sim.image import labels as L

IMAGE = "engine:p2-core"
P2_CORE_LABELS = {L.CORE_VERSION: "0.12.0", L.CONTROL_SHA256: "a" * 64}
OLD_CORE_LABELS = {L.CORE_VERSION: "0.12.0", L.CONTROL_SHA256: ""}


class LabelledImages:
    def __init__(self, labels: dict[str, str]):
        self.labels = labels
        self.asked: list[str] = []

    def inspect(self, reference: str) -> dict:
        self.asked.append(reference)
        return {"Id": "sha256:" + "e" * 64, "RepoDigests": [], "Config": {"Labels": self.labels}}

    def read_file(self, reference: str, path: str) -> bytes | None:
        return None


OLD = release.parse(RELEASE_TEXT)
NEW = release.parse(NEW_CORE_RELEASE_TEXT)


@pytest.mark.parametrize("pins, labels, expected, from_image", [
    (OLD, P2_CORE_LABELS, True, True),
    (NEW, OLD_CORE_LABELS, False, True),
    # Without Core labels (or without the image on this host) the release's Core version decides, as before.
    (OLD, {L.ENGINE: "isaac"}, False, False),
    (NEW, {}, True, False),
    (OLD, None, False, False),
    (NEW, None, True, False),
])
def test_the_image_s_core_labels_decide_before_the_release_version(pins, labels, expected, from_image) -> None:
    capability = session.core_capability(pins, IMAGE, labels)
    assert (capability.control_json, capability.from_image) == (expected, from_image)
    assert (schema.Needs.CORE in session.honoured_needs(pins, capability)) is expected


def test_the_notice_names_the_label_only_when_it_overrules_the_release() -> None:
    overruled = session.capability_notice(OLD, session.core_capability(OLD, IMAGE, P2_CORE_LABELS))
    assert overruled is not None and "honoured" in overruled and L.CONTROL_SHA256 in overruled and IMAGE in overruled
    assert session.capability_notice(NEW, session.core_capability(NEW, IMAGE, P2_CORE_LABELS)) is None
    assert session.capability_notice(OLD, session.core_capability(OLD, IMAGE, None)) is None


@pytest.mark.parametrize("argv", [("--no-protection",), ("--control-override", '{"protection":{"enabled":false}}')])
def test_dry_run_honours_core_keys_of_a_p2_core_image_with_the_0_12_0_pins(host: Host, argv) -> None:
    host.images = LabelledImages(P2_CORE_LABELS)
    result = host.run("run", "--dry-run", "--image", IMAGE, "--model", "m_v1.3", *argv)
    assert result.code == 0, result.stderr
    assert result.json()["control_overrides"][0]["patch"] == {"protection": {"enabled": False}}
    assert any(L.CONTROL_SHA256 in notice for notice in result.json()["notices"])
    assert host.images.asked == [IMAGE]


def test_dry_run_refuses_core_keys_when_the_image_s_core_has_no_control_json(host: Host) -> None:
    host.release_text = NEW_CORE_RELEASE_TEXT
    host.images = LabelledImages(OLD_CORE_LABELS)
    result = host.run("run", "--dry-run", "--image", IMAGE, "--model", "m_v1.3", "--no-protection")
    assert result.code == ExitCode.MISMATCH
    assert "protection.enabled (cli --no-protection): needs a Core image" in result.stderr


def test_dry_run_without_the_image_keeps_the_release_rule(host: Host) -> None:
    result = host.run("run", "--dry-run", "--image", IMAGE, "--model", "m_v1.3", "--no-protection")
    assert result.code == ExitCode.MISMATCH and "needs a Core image" in result.stderr


def test_warnings_are_printed_once_on_success_and_on_a_probe_error(host: Host) -> None:
    host.environ["RBY1_TIMING_LOG"] = "1"
    ok = host.run("run", "--dry-run", "--image", IMAGE, "--model", "m_v1.3")
    assert ok.code == 0 and ok.stderr.count("RBY1_TIMING_LOG") == 1
    host.environ["RBY1_REALTIME"] = "maybe"
    failed = host.run("run", "--dry-run", "--image", IMAGE, "--model", "m_v1.3")
    assert failed.code == ExitCode.CONFIG and failed.stderr.count("RBY1_TIMING_LOG") == 1


@pytest.fixture
def pulled(monkeypatch: pytest.MonkeyPatch):
    """``run`` with an image that is not on this host until the image check pulls it, and no session started."""
    seen: dict[str, object] = {}

    def check(plan, requested, **_):
        seen["checked_plan"] = plan
        return image_check.CheckedImage(requested, {"ref": requested}, seen["labels"])

    class Runner:
        def __init__(self, launch, *_, **__):
            seen["launch"] = launch

        def run(self) -> int:
            return ExitCode.OK

    monkeypatch.setattr(main.image_check, "check_run_image", check)
    monkeypatch.setattr(main.runner, "SessionRunner", Runner)
    return seen


def test_run_judges_core_keys_again_with_the_pulled_image_s_labels(host: Host, pulled) -> None:
    pulled["labels"] = P2_CORE_LABELS
    result = host.run("run", "--headless", "--accept-nvidia-eula", "--image", IMAGE, "--model", "m_v1.3",
                      "--no-protection")
    assert result.code == 0, result.stderr
    assert L.CONTROL_SHA256 in result.stderr
    assert [layer.source for layer in pulled["launch"].plan.config.control_overrides] == ["--no-protection"]
    # Before the pull the Core keys were let through, not refused.
    assert pulled["checked_plan"].config.control_overrides


def test_run_refuses_core_keys_once_the_pulled_image_says_its_core_cannot(host: Host, pulled) -> None:
    pulled["labels"] = OLD_CORE_LABELS
    result = host.run("run", "--headless", "--accept-nvidia-eula", "--image", IMAGE, "--model", "m_v1.3",
                      "--no-protection")
    assert result.code == ExitCode.MISMATCH and "needs a Core image" in result.stderr
    assert "launch" not in pulled
