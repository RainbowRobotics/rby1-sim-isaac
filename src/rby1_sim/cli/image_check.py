# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Which engine image ``rby1-sim run`` starts, and the P3.07 check it makes before (exit 4 on a mismatch)."""
from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field

from rby1_sim.cli.docker import DockerCli
from rby1_sim.cli.session import MUJOCO_BUILD_HINT, SessionPlan
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.image import labels as L
from rby1_sim.image import verify
from rby1_sim.image.docker import DockerImages, labels_of
from rby1_sim.release import Release, image_model, image_release


@dataclass(frozen=True)
class CheckedImage:
    ref: str
    # What ready.json records about the image (its labels say which Core and control JSON it runs).
    info: Mapping[str, object]
    # All labels of the checked image: its Core labels decide which Core keys the session honours (session.py).
    labels: Mapping[str, str] = field(default_factory=dict)


def local_labels(images: DockerImages, reference: str) -> Mapping[str, str] | None:
    """The labels of a local image, None when it is not on this host (or docker cannot say)."""
    try:
        return labels_of(images.inspect(reference))
    except ConfigError:
        return None


def is_earlier_release(release: Release, tag: str) -> bool:
    """Whether ``tag`` is an image from before the engine images: it holds rby1 core, but no simulator."""
    pinned = next((image for image in release.images if image.tag == tag), None)
    if pinned is not None:
        return not pinned.labelled
    if image_model(tag) is None:
        return False
    return image_release(tag) in release.repo_tags or any(image.tag == tag for image in release.legacy_images)


def earlier_release_error(release: Release, tag: str, reference: str) -> MismatchError:
    """Why a session cannot start an image of an earlier release, and which repository tag has the scripts that can."""
    message = (f"{reference} is from an earlier release: it holds rby1 core but no simulator, and a session does not "
               "mount one from the checkout")
    unsupported = next((image.unsupported for image in release.legacy_images if image.tag == tag), "")
    if unsupported:
        return MismatchError(f"{message}. No repository tag supports it (README, Supported images): {unsupported}")
    repo_tag = release.repo_tag_for(tag)
    return MismatchError(f"{message}. To run it, use the docker/ scripts of its own release: git fetch --tags && git "
                         f"checkout {repo_tag}. To stay on this checkout, build an engine image (python -m "
                         "rby1_sim.image build, docs/image.md) and pass it with --image")


def run_image_ref(plan: SessionPlan, requested: str | None) -> str:
    """The reference ``run`` starts: ``--image`` as given, else the pinned image by digest; an engine without pinned
    images (MuJoCo) needs ``--image`` (exit 4)."""
    if requested:
        return requested
    if plan.image is None:
        raise MismatchError(f"release.toml pins no {plan.engine} engine images yet: {MUJOCO_BUILD_HINT}")
    return plan.image.pinned_ref


def check_run_image(plan: SessionPlan, requested: str | None, *, allow_mismatch: bool, images: DockerImages,
                    docker: DockerCli, warn: Callable[[str], None]) -> CheckedImage:
    """Refuse an image this rby1-sim cannot start, pull the pinned image when it is missing, check its labels.

    The images pinned before docker/isaac.Dockerfile run a mounted checkout, which a session never mounts, so they
    are refused whatever ``--allow-mismatch`` says.
    """
    reference = run_image_ref(plan, requested)
    if requested is None and plan.image is not None:
        if not plan.image.labelled:
            raise earlier_release_error(plan.release, plan.image.tag, f"{plan.image.tag}, which release.toml pins for "
                                        f"{plan.config.profile.robot.model.display_name},")
        if docker.call("image", "inspect", reference).returncode != 0:
            warn(f"{reference} is not on this host: pulling it")
            docker.pull(reference)
        report = verify.verify_pinned_image(plan.release, plan.image, images, reference)
    else:
        report = verify.verify_built_image(reference, plan.config.profile.robot.model, images, plan.engine)
    for note in report.notes:
        warn(f"note: {note}")
    for problem in report.problems:
        warn(f"{'WARNING' if allow_mismatch else 'ERROR'}: {reference}: {problem}")
    if not report.ok and not allow_mismatch:
        raise MismatchError(f"{reference} failed the image check ({len(report.problems)} problem(s)); start the "
                            "image release.toml pins, or pass --allow-mismatch to start this one anyway")
    inspect = images.inspect(reference)
    image_labels = labels_of(inspect)
    return CheckedImage(reference, {
        "ref": reference,
        "id": inspect.get("Id"),
        "engine": image_labels.get(L.ENGINE),
        "core_version": image_labels.get(L.CORE_VERSION),
        "core_commit": image_labels.get(L.CORE_COMMIT),
        "control_sha256": image_labels.get(L.CONTROL_SHA256),
        "sim_version": image_labels.get(L.SIM_VERSION),
        "sim_commit": image_labels.get(L.SIM_COMMIT),
    }, image_labels)
