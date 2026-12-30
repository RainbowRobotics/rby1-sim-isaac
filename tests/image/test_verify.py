# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""P3.07: an engine image is checked against release.toml with fake ``docker image inspect`` JSON [오프]."""
from __future__ import annotations

import json
from pathlib import Path

import pytest
from image_fakes import (CONTROL_FILE, CONTROL_PATH, CONTROL_SHA256, CORE_DIGEST, CORE_IMAGE, ENGINE_DIGEST,
                         FakeImages, build_info, control_json, engine_labels, inspect)

from rby1_sim import release
from rby1_sim.common.errors import ExitCode, MismatchError
from rby1_sim.image import labels as L
from rby1_sim.image.verify import (content_problems, enforce, model_problems, pin_problems, verify_built_image,
                                   verify_pinned_image)
from rby1_sim.models.registry import ModelId

# Frozen schema 1.0 pins: a release bump edits the live release.toml, which the string edits below would not match.
RELEASE_FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "release-1.0.toml"
REF = "example/rby1-sim-isaac:0.13.0-m_v1.3-isaac6.2.0"
M13 = ModelId("m", "1.3")


def labelled_release(control_sha256: str | None = CONTROL_SHA256) -> release.Release:
    """The 0.12.0 release.toml with a labelled M v1.3 image (schema 1.1)."""
    text = RELEASE_FIXTURE.read_text(encoding="utf-8")
    entry = ('[[images.isaac]]\nrobot = "m"\nversion = "1.3"\n'
             'ref = "rainbowroboticsofficial/rby1-sim-isaac:0.12.0-m_v1.3-isaac6.2.0"\n')
    start = text.index(entry)
    end = text.index("\n\n", start)
    pinned = (f'[[images.isaac]]\nrobot = "m"\nversion = "1.3"\nref = "{REF}"\ndigest = "{ENGINE_DIGEST}"\n'
              f'repo_tag = "sim-v1.0.0"\ncore_image = "{CORE_IMAGE}"\n')
    if control_sha256:
        pinned += f'control_sha256 = "{control_sha256}"\n'
    text = text[:start] + pinned + text[end:]
    text = text.replace('schema_version = "1.0"', 'schema_version = "1.1"', 1)
    text = text.replace('[core]\nversion = "0.12.0"\ncommit = "b76a5ce"', '[core]\nversion = "0.13.0"\ncommit = "45ef6ef"')
    return release.parse(text)


def m13(pins: release.Release) -> release.PinnedImage:
    return next(image for image in pins.images if image.key == "m_1.3")


def images_with(labels: dict, digest: str = ENGINE_DIGEST, info: dict | None = None,
                control: dict | None = None) -> FakeImages:
    pins = labelled_release()
    return FakeImages().add(m13(pins).pinned_ref, inspect(labels, digest), build_info() if info is None else info,
                            control)


def report_for(images: FakeImages, pins: release.Release | None = None):
    pins = pins or labelled_release()
    return verify_pinned_image(pins, m13(pins), images)


# --- the four acceptance cases of P3.07 ---

def test_the_pinned_image_matches() -> None:
    report = report_for(images_with(engine_labels()))
    assert report.ok, report.problems
    enforce(report)  # no exception


def test_a_wrong_digest_is_refused() -> None:
    report = report_for(images_with(engine_labels(), digest="sha256:" + "0" * 64))
    assert any("is not" in problem and ENGINE_DIGEST in problem for problem in report.problems)
    with pytest.raises(MismatchError) as raised:
        enforce(report)
    assert raised.value.exit_code == ExitCode.MISMATCH


def test_a_wrong_control_sha_is_refused() -> None:
    other = "9" * 64
    report = report_for(images_with(engine_labels(**{L.CONTROL_SHA256: other}),
                                    info=build_info(control_json={"file": CONTROL_FILE, "file_sha256": other})))
    assert report.problems == (f"label {L.CONTROL_SHA256} is {other!r}, release.toml pins {CONTROL_SHA256!r}",)
    with pytest.raises(MismatchError):
        enforce(report)


@pytest.mark.parametrize("missing", [*L.CORE_LABELS, *L.ENGINE_LABELS])
def test_a_missing_label_is_refused(missing: str) -> None:
    report = report_for(images_with(engine_labels(**{missing: None})))
    assert any(missing in problem and "missing" in problem for problem in report.problems)
    with pytest.raises(MismatchError):
        enforce(report)


# --- further cases ---

def test_allow_mismatch_turns_the_refusal_into_warnings(capsys: pytest.CaptureFixture[str]) -> None:
    report = report_for(images_with(engine_labels(), digest="sha256:" + "0" * 64))
    enforce(report, allow_mismatch=True)
    assert "WARNING" in capsys.readouterr().err


@pytest.mark.parametrize("key, value", [
    (L.CORE_VERSION, "0.12.0"),
    (L.CORE_COMMIT, "b76a5ce" + "0" * 33),
    (L.SDK_COMMIT, "0000000"),
    (L.SDK_VERSION, "0.10.1"),
    (L.ISAAC_VERSION, "6.1.0"),
    (L.CORE_IMAGE, "example/rby1-sim@sha256:" + "1" * 64),
])
def test_each_release_pin_is_compared(key: str, value: str) -> None:
    labels = engine_labels(**{key: value})
    info = build_info(core_version=labels[L.CORE_VERSION], core_commit=labels[L.CORE_COMMIT],
                      sdk_commit=labels[L.SDK_COMMIT])
    report = report_for(images_with(labels, info=info))
    assert len(report.problems) == 1 and key in report.problems[0], report.problems


def test_the_core_image_is_identified_by_digest_whatever_the_mirror_calls_it() -> None:
    report = report_for(images_with(engine_labels(**{L.CORE_IMAGE: f"mirror.example/rby1/rby1-sim@{CORE_DIGEST}"})))
    assert report.ok, report.problems


def test_a_short_pinned_commit_matches_the_full_label() -> None:
    assert labelled_release().core.commit == "45ef6ef"
    assert report_for(images_with(engine_labels())).ok


def test_labels_that_disagree_with_build_info_are_refused() -> None:
    report = report_for(images_with(engine_labels(), info=build_info(core_commit="0" * 40)))
    assert report.problems == (f"label {L.CORE_COMMIT} is {engine_labels()[L.CORE_COMMIT]!r}, but the image's "
                               f"build_info.json says {'0' * 40!r}",)


def test_an_image_without_build_info_is_refused() -> None:
    pins = labelled_release()
    images = FakeImages().add(m13(pins).pinned_ref, inspect(engine_labels()))
    assert any("build_info.json is missing" in problem for problem in report_for(images, pins).problems)


@pytest.mark.parametrize("raw, message", [
    (b"not json", "is not JSON"),
    (json.dumps({"schema": "other"}).encode(), "not an rby1.core.build_info document"),
    (json.dumps(build_info(schema_version="2.0")).encode(), "use a newer rby1-sim"),
])
def test_an_unreadable_build_info_is_a_mismatch(raw: bytes, message: str) -> None:
    pins = labelled_release()
    images = FakeImages().add(m13(pins).pinned_ref, inspect(engine_labels()))
    images.files[(m13(pins).pinned_ref, L.BUILD_INFO_PATH)] = raw
    with pytest.raises(MismatchError, match=message):
        report_for(images, pins)


def test_an_image_of_another_robot_is_refused() -> None:
    labels = engine_labels(**{L.ROBOT: "a", L.MODEL_VERSION: "1.2"})
    report = report_for(images_with(labels, info=build_info(robot="a", model_version="1.2")))
    assert any("built for robot 'a' v1.2" in problem for problem in report.problems)


def test_without_a_control_pin_the_control_label_is_only_checked_against_build_info() -> None:
    pins = labelled_release(control_sha256=None)
    other = "9" * 64
    images = FakeImages().add(m13(pins).pinned_ref, inspect(engine_labels(**{L.CONTROL_SHA256: other})),
                              build_info(control_json={"file": CONTROL_FILE, "file_sha256": other}))
    assert verify_pinned_image(pins, m13(pins), images).ok


def test_an_image_pinned_before_labels_is_checked_by_digest_only() -> None:
    pins = release.parse(RELEASE_FIXTURE.read_text(encoding="utf-8"))  # 0.12.0 images: schema 1.0, no core_image
    image = m13(pins)
    images = FakeImages().add(image.pinned_ref, inspect({}, digest=image.digest))
    report = verify_pinned_image(pins, image, images)
    assert report.ok and report.notes
    assert ("read_file", image.pinned_ref) not in images.asked  # no container is created for it
    wrong = FakeImages().add(image.pinned_ref, inspect({}, digest="sha256:" + "0" * 64))
    assert not verify_pinned_image(pins, image, wrong).ok


def test_the_containerd_image_id_counts_as_a_digest() -> None:
    pins = labelled_release()
    document = inspect(engine_labels(), digest="sha256:" + "0" * 64, image_id=ENGINE_DIGEST)
    assert pin_problems(pins, m13(pins), document)[0] == []


def test_a_local_build_is_checked_against_its_own_core() -> None:
    images = FakeImages().add("local:dev", inspect(engine_labels()), build_info())
    assert verify_built_image("local:dev", M13, images).ok
    assert not verify_built_image("local:dev", ModelId("a", "1.2"), images).ok
    stale = FakeImages().add("local:dev", inspect(engine_labels()), build_info(core_commit="1" * 40))
    assert not verify_built_image("local:dev", M13, stale).ok


def test_content_problems_report_a_foreign_engine_label() -> None:
    assert content_problems(engine_labels(**{L.ENGINE: "mujoco"}), build_info(), control_json()) == [
        f"label {L.ENGINE} is 'mujoco', not an isaac image"]


def test_model_problems_leave_a_missing_label_to_content_problems() -> None:
    assert model_problems({}, M13) == []


# --- control.servo_model is checked against the control JSON build_info.json names (review F3) ---

def test_a_servo_model_label_that_disagrees_with_the_control_json_is_refused() -> None:
    report = report_for(images_with(engine_labels(), control=control_json(servo_model="v2")))
    assert report.problems == (f"label {L.CONTROL_SERVO_MODEL} is 'v1', but the image's {CONTROL_PATH} says 'v2'",)
    images = FakeImages().add("local:dev", inspect(engine_labels()), build_info(), control_json(servo_model="v2"))
    assert not verify_built_image("local:dev", M13, images).ok
    assert ("read_file", "local:dev") in images.asked


def test_a_missing_control_json_is_refused() -> None:
    images = images_with(engine_labels())
    del images.files[(m13(labelled_release()).pinned_ref, CONTROL_PATH)]
    assert report_for(images).problems == (f"{CONTROL_PATH}, the control JSON build_info.json names, is not in the "
                                           "image",)


@pytest.mark.parametrize("control", [{"file_sha256": CONTROL_SHA256},
                                     {"file": "/etc/m_1.3.json", "file_sha256": CONTROL_SHA256},
                                     {"file": "../../m_1.3.json", "file_sha256": CONTROL_SHA256}])
def test_build_info_must_name_a_control_json_inside_the_core_app_dir(control: dict) -> None:
    report = report_for(images_with(engine_labels(), info=build_info(control_json=control)))
    assert len(report.problems) == 1 and "names no control JSON" in report.problems[0], report.problems


@pytest.mark.parametrize("raw, message", [(b"not json", "is not JSON"), (b"[1]", "is not a JSON object")])
def test_an_unreadable_control_json_is_a_mismatch(raw: bytes, message: str) -> None:
    images = images_with(engine_labels())
    images.files[(m13(labelled_release()).pinned_ref, CONTROL_PATH)] = raw
    with pytest.raises(MismatchError, match=message):
        report_for(images)


# --- build_info 1.1 (Core 3835f87: mujoco_version) is read as 1.0 is, and names the MuJoCo of a MuJoCo image ---

def _mujoco_labels(**changes: str) -> dict[str, str]:
    return engine_labels(**{L.ENGINE: L.MUJOCO_ENGINE, L.ISAAC_VERSION: None, L.MUJOCO_VERSION: "3.2.0", **changes})


def test_a_build_info_1_1_image_is_checked_as_a_1_0_one() -> None:
    info = build_info(schema_version="1.1", mujoco_version="3.2.0")
    images = FakeImages().add("local:dev", inspect(engine_labels()), info, control_json())
    assert verify_built_image("local:dev", M13, images).ok
    assert report_for(images_with(engine_labels(), info=info, control=control_json())).ok


@pytest.mark.parametrize("info", [
    build_info(schema_version="1.1", mujoco_version="3.2.0"),
    build_info(schema_version="1.1", mujoco_version=None),  # Core could not tell: the runtime guard reads the library
    build_info(),  # 1.0 has no such key
])
def test_a_mujoco_image_whose_mujoco_is_core_s_passes(info: dict) -> None:
    assert content_problems(_mujoco_labels(), info, control_json(), L.MUJOCO_ENGINE) == []


def test_a_mujoco_image_whose_mujoco_is_not_core_s_is_refused() -> None:
    info = build_info(schema_version="1.1", mujoco_version="3.3.7")
    assert content_problems(_mujoco_labels(), info, control_json(), L.MUJOCO_ENGINE) == [
        f"label {L.MUJOCO_VERSION} is '3.2.0', but the image's build_info.json says Core is built with MuJoCo "
        "'3.3.7'; Core and the plant use one MuJoCo version (DEC-11)"]
    images = FakeImages().add("local:mj", inspect(_mujoco_labels()), info, control_json())
    assert not verify_built_image("local:mj", M13, images, L.MUJOCO_ENGINE).ok


def test_an_isaac_image_does_not_compare_core_s_mujoco() -> None:
    info = build_info(schema_version="1.1", mujoco_version="3.3.7")
    assert content_problems(engine_labels(), info, control_json()) == []


def test_the_image_check_reads_the_key_the_mujoco_guard_reads() -> None:
    from rby1_sim.mujoco.version import BUILD_INFO_VERSION_KEY

    assert L.BUILD_INFO_MUJOCO_VERSION == BUILD_INFO_VERSION_KEY
