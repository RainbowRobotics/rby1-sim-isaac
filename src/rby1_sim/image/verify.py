# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Does an engine image hold what ``release.toml`` pins (P3.07)?

Three questions, each a pure function of ``docker image inspect`` JSON and the image's ``build_info.json``:

- :func:`content_problems`: do the image's Core labels describe the Core it holds (``build_info.json`` and the
  control JSON it names), and does it carry the engine labels? Every image built by ``docker/isaac.Dockerfile``
  must pass; a local build too.
- :func:`model_problems`: is it the image of the robot asked for?
- :func:`pin_problems`: is it the image ``release.toml`` pins: the digest, and for a labelled image (schema 1.1
  ``core_image``) the Core, rby1-sdk, Isaac Sim and control JSON pins?

Images pinned before the labels existed (no ``core_image``) are checked by digest only, with a note saying so.
A problem refuses the start (exit 4) unless the developer passes ``--allow-mismatch``.
"""
from __future__ import annotations

import json
import sys
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import PurePosixPath

from rby1_sim.common.errors import MismatchError
from rby1_sim.image import labels as L
from rby1_sim.image.docker import DockerImages, digests_of, labels_of
from rby1_sim.models.registry import ModelId
from rby1_sim.release import PinnedImage, Release


@dataclass(frozen=True)
class ImageReport:
    reference: str
    problems: tuple[str, ...] = ()
    notes: tuple[str, ...] = field(default_factory=tuple)

    @property
    def ok(self) -> bool:
        return not self.problems


def _same_commit(actual: str, pinned: str) -> bool:
    """release.toml pins short commits, labels carry full ones: equal when one is a prefix of the other."""
    return len(actual) >= 7 and len(pinned) >= 7 and (actual.startswith(pinned) or pinned.startswith(actual))


def _digest_part(reference: str) -> str:
    return reference.rsplit("@", 1)[1] if "@" in reference else ""


def content_problems(image_labels: Mapping[str, str], build_info: Mapping | None,
                     control_json: Mapping | None, engine: str = L.ISAAC_ENGINE) -> list[str]:
    """The Core labels against the ``build_info.json`` and control JSON in the image, and the presence of the
    labels of an ``engine`` image (``isaac`` or ``mujoco``).

    ``control_json`` is the control JSON that ``build_info.json`` names, None when the image does not hold it.
    """
    required = (*L.CORE_LABELS, *L.ENGINE_LABELS_OF[engine])
    problems = [f"label {key} is missing" for key in required if not image_labels.get(key)]
    if image_labels.get(L.ENGINE) and image_labels[L.ENGINE] != engine:
        article = "an" if engine[0] in "aeiou" else "a"
        problems.append(f"label {L.ENGINE} is {image_labels[L.ENGINE]!r}, not {article} {engine} image")
    if build_info is None:
        problems.append(f"{L.BUILD_INFO_PATH} is missing: the image holds no Core with build_info.json "
                        "(Core older than P2.10, or not built by docker/isaac.Dockerfile)")
        return problems
    for key, read in L.CORE_BUILD_INFO_FIELDS.items():
        label, recorded = image_labels.get(key, ""), read(build_info)
        if label and label != recorded:
            problems.append(f"label {key} is {label!r}, but the image's build_info.json says {recorded!r}")
    if engine == L.MUJOCO_ENGINE:
        problems += _mujoco_version_problems(image_labels, build_info)
    return problems + _servo_model_problems(image_labels, build_info, control_json)


def _mujoco_version_problems(image_labels: Mapping[str, str], build_info: Mapping) -> list[str]:
    """DEC-11: the plant's mujoco (label) is the MuJoCo Core is built with, as a build_info 1.1 names it. A 1.0
    document, or a 1.1 one with null, names none: the plant's runtime guard then reads Core's library name."""
    core = build_info.get(L.BUILD_INFO_MUJOCO_VERSION)
    label = image_labels.get(L.MUJOCO_VERSION, "")
    if not isinstance(core, str) or not core or not label or label == core:
        return []
    return [f"label {L.MUJOCO_VERSION} is {label!r}, but the image's build_info.json says Core is built with MuJoCo "
            f"{core!r}; Core and the plant use one MuJoCo version (DEC-11)"]


def control_json_path(build_info: Mapping) -> str | None:
    """Image path of the control JSON ``build_info.json`` names, or None when it names none inside Core's app dir."""
    control = build_info.get("control_json")
    file = control.get("file") if isinstance(control, Mapping) else None
    if not isinstance(file, str) or not file:
        return None
    relative = PurePosixPath(file)
    # build_info names it relative to <exe_dir>; anything that leaves it is not the Core's control JSON.
    if relative.is_absolute() or ".." in relative.parts:
        return None
    return str(PurePosixPath(L.CORE_APP_DIR) / relative)


def _servo_model_problems(image_labels: Mapping[str, str], build_info: Mapping,
                          control_json: Mapping | None) -> list[str]:
    label = image_labels.get(L.CONTROL_SERVO_MODEL, "")
    path = control_json_path(build_info)
    if path is None:
        return [f"{L.BUILD_INFO_PATH} names no control JSON under {L.CORE_APP_DIR}, so label "
                f"{L.CONTROL_SERVO_MODEL} cannot be checked"]
    if control_json is None:
        return [f"{path}, the control JSON build_info.json names, is not in the image"]
    servo_model = control_json.get("servo_model")
    recorded = "" if servo_model is None else str(servo_model)
    if label and label != recorded:
        return [f"label {L.CONTROL_SERVO_MODEL} is {label!r}, but the image's {path} says {recorded!r}"]
    return []


def model_problems(image_labels: Mapping[str, str], model: ModelId) -> list[str]:
    robot, version = image_labels.get(L.ROBOT, ""), image_labels.get(L.MODEL_VERSION, "")
    if (robot, version) in {("", ""), (model.robot, model.version)}:
        return []  # a missing label is reported by content_problems
    return [f"the image is built for robot {robot!r} v{version}, not for {model.display_name}"]


def pin_problems(release: Release, pinned: PinnedImage, inspect: Mapping) -> tuple[list[str], list[str]]:
    """Problems and notes of an image against its ``release.toml`` entry."""
    problems: list[str] = []
    notes: list[str] = []
    if pinned.digest not in digests_of(inspect):
        problems.append(f"the image is not {pinned.pinned_ref} (digests: {', '.join(sorted(digests_of(inspect))) or 'none'})")
    if not pinned.labelled:
        notes.append(f"labels and build_info.json not checked: release.toml pins no core_image for {pinned.tag} "
                     "(an image built before docker/isaac.Dockerfile)")
        return problems, notes

    image_labels = labels_of(inspect)
    expected: list[tuple[str, str, Callable[[str, str], bool]]] = [
        (L.ROBOT, pinned.robot, str.__eq__),
        (L.MODEL_VERSION, pinned.version, str.__eq__),
        (L.CORE_VERSION, release.core.version, str.__eq__),
        (L.CORE_COMMIT, release.core.commit, _same_commit),
        (L.SDK_COMMIT, release.sdk.commit, _same_commit),
        (L.SDK_VERSION, release.sdk.version, str.__eq__),
        (L.ISAAC_VERSION, release.isaac.version, str.__eq__),
        # The Core image may be pulled from a mirror under another name: its digest is what identifies it.
        (L.CORE_IMAGE, pinned.core_image, lambda actual, pin: _digest_part(actual) == _digest_part(pin)),
    ]
    if pinned.control_sha256:
        expected.append((L.CONTROL_SHA256, pinned.control_sha256, str.__eq__))
    for key, pin, same in expected:
        actual = image_labels.get(key, "")
        if not pin:
            continue  # release.toml pins nothing to compare (for example no [sdk] commit)
        if not actual:
            problems.append(f"label {key} is missing (release.toml: {pin!r})")
        elif not same(actual, pin):
            problems.append(f"label {key} is {actual!r}, release.toml pins {pin!r}")
    return problems, notes


def verify_pinned_image(release: Release, pinned: PinnedImage, images: DockerImages,
                        reference: str | None = None) -> ImageReport:
    """An image (by default the pinned reference) against its ``release.toml`` entry: what ``run`` checks."""
    reference = reference or pinned.pinned_ref
    inspect = images.inspect(reference)
    problems, notes = pin_problems(release, pinned, inspect)
    if pinned.labelled:
        image_labels = labels_of(inspect)
        problems += _content_problems_of(images, reference, image_labels)
        problems += model_problems(image_labels, ModelId(pinned.robot, pinned.version))
    return ImageReport(reference, tuple(dict.fromkeys(problems)), tuple(notes))


def verify_built_image(reference: str, model: ModelId, images: DockerImages,
                       engine: str = L.ISAAC_ENGINE) -> ImageReport:
    """A locally built image without release pins: an ``engine`` image whose labels describe its Core, of ``model``."""
    image_labels = labels_of(images.inspect(reference))
    problems = (_content_problems_of(images, reference, image_labels, engine)
                + model_problems(image_labels, model))
    return ImageReport(reference, tuple(problems))


def _content_problems_of(images: DockerImages, reference: str, image_labels: Mapping[str, str],
                         engine: str = L.ISAAC_ENGINE) -> list[str]:
    build_info = _build_info(images, reference)
    control_json = _control_json(images, reference, build_info) if build_info is not None else None
    return content_problems(image_labels, build_info, control_json, engine)


def _build_info(images: DockerImages, reference: str) -> Mapping | None:
    raw = images.read_file(reference, L.BUILD_INFO_PATH)
    if raw is None:
        return None
    try:
        document = json.loads(raw)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise MismatchError(f"{reference}: {L.BUILD_INFO_PATH} is not JSON ({error})") from None
    if not isinstance(document, Mapping) or document.get("schema") != "rby1.core.build_info":
        raise MismatchError(f"{reference}: {L.BUILD_INFO_PATH} is not an rby1.core.build_info document")
    major = str(document.get("schema_version", "")).split(".")[0]
    if major != "1":
        raise MismatchError(f"{reference}: build_info.json schema_version {document.get('schema_version')!r} "
                            "is not readable by this rby1_sim (reads 1.x); use a newer rby1-sim")
    return document


def _control_json(images: DockerImages, reference: str, build_info: Mapping) -> Mapping | None:
    path = control_json_path(build_info)
    raw = images.read_file(reference, path) if path is not None else None
    if raw is None:
        return None
    try:
        document = json.loads(raw)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise MismatchError(f"{reference}: {path} is not JSON ({error})") from None
    if not isinstance(document, Mapping):
        raise MismatchError(f"{reference}: {path} is not a JSON object")
    return document


def enforce(report: ImageReport, allow_mismatch: bool = False, prefix: str = "[image]") -> None:
    """Refuse (MismatchError, exit 4) an image with problems, or with ``allow_mismatch`` only warn."""
    for note in report.notes:
        print(f"{prefix} note: {note}", file=sys.stderr)
    if report.ok:
        return
    for problem in report.problems:
        print(f"{prefix} {'WARNING' if allow_mismatch else 'ERROR'}: {report.reference}: {problem}", file=sys.stderr)
    if not allow_mismatch:
        raise MismatchError(f"{report.reference} failed the image check ({len(report.problems)} problem(s)); "
                            "use the image release.toml pins (rby1-sim pull), or pass --allow-mismatch to use it "
                            "anyway")
