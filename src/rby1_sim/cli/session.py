# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The session a ``rby1-sim`` command would act on: settings, image and notices, without side effects.

:func:`plan_session` is the business logic behind ``rby1-sim run --dry-run`` and ``rby1-sim pull``; it
reads nothing but its arguments, so the command line, the tests and later session code (P3.09) share
it. :func:`plan_document` is the dry-run JSON (``rby1.sim.session-plan`` 1.4, docs/cli.md).
"""
from __future__ import annotations

import argparse
import dataclasses
import re
from collections.abc import Callable, Collection, Mapping
from dataclasses import dataclass
from types import MappingProxyType

from rby1_sim.common.errors import MismatchError
from rby1_sim.common.grpc_address import GrpcAddress
from rby1_sim.common.sdk_address import client_host
from rby1_sim.config import schema
from rby1_sim.config.profile import ResolvedConfig, Source, SourceKind, resolve_config
from rby1_sim.image import labels as L
from rby1_sim.models import registry
from rby1_sim.release import PinnedImage, Release

PLAN_FORMAT = "rby1.sim.session-plan"
# 1.0 since P3.09 added the session fields (network, published ports, volumes, ready.json, docker command lines);
# 1.1 since P3.12b added settings.gripper.dir and session.gripper_asset;
# 1.2 since P5.03 added session.renderer (null without --split-renderer) and session.docker.renderer.
# 1.3 since sessions share the compile caches: `shared` of session.volumes and session.renderer.volumes.
# 1.4 added settings.core.sdk_host; sdk_endpoint and the sdk entry of session.published follow it.
# DEC-20 applies: new fields are a minor version, a changed or removed field a major one.
PLAN_FORMAT_VERSION = "1.4"

DEFAULT_SESSION = "default"
# Docker container and network names allow [a-zA-Z0-9][a-zA-Z0-9_.-]*; the length leaves room for the prefix.
SESSION_NAME_MAX_LENGTH = 48
SESSION_NAME_PATTERN = re.compile(rf"[A-Za-z0-9][A-Za-z0-9_.-]{{0,{SESSION_NAME_MAX_LENGTH - 1}}}")
SESSION_PREFIX = "rby1-sim-"

# Set inside the engine images. On the host the image follows from the robot, never the other way round, so
# a leftover value in the user's shell must not pin the robot.
IMAGE_MODEL_VARIABLES = ("ROBOT_MODEL_NAME", "ROBOT_MODEL_VERSION")

# DEC-05: Core images up to this version have neither control JSON nor plant protocol v1.
LAST_CORE_WITHOUT_CONTROL_JSON = (0, 12, 0)

# `pull` asks only which image to fetch. Whether a run could honour the other settings is the run's question,
# so pull honours every key; select_image still refuses an engine or robot that has no pinned image (exit 4).
PULL_HONOURED: frozenset[schema.Needs] = frozenset(schema.Needs)

# The engine window needs the host's X server, which the container reaches only on Linux.
GUI_PLATFORMS = frozenset({"linux"})

ISAAC_ENGINE = "isaac"
MUJOCO_ENGINE = "mujoco"
# The engines a session can start (P4.05 adds the MuJoCo plant). core_mujoco, Core's own MuJoCo without a plant,
# has no session yet.
SESSION_ENGINES = frozenset({ISAAC_ENGINE, MUJOCO_ENGINE})
ENGINE_WINDOWS = MappingProxyType({ISAAC_ENGINE: "the Isaac Sim window", MUJOCO_ENGINE: "the MuJoCo viewer"})
# How to get a MuJoCo engine image while release.toml pins none (docs/image.md).
MUJOCO_BUILD_HINT = ("build one with python -m rby1_sim.image build --engine mujoco --model <robot>_v<version> "
                     "--core-image <rby1-sim Core image> and pass it with --image")


@dataclass(frozen=True)
class SessionPlan:
    command: str
    session: str
    platform: str
    config: ResolvedConfig
    release: Release
    # The image release.toml pins for the robot and engine; None for an engine it pins no images for (MuJoCo),
    # whose session needs a local build (--image).
    image: PinnedImage | None
    notices: tuple[str, ...]

    @property
    def engine(self) -> str:
        return self.config.profile.engine.name

    @property
    def container_name(self) -> str:
        return f"{SESSION_PREFIX}{self.session}"

    @property
    def sdk_endpoint(self) -> str:
        """Where a client on this host connects; on another host, the address of this one."""
        core = self.config.profile.core
        return str(GrpcAddress(client_host(core.sdk_host), core.sdk_port))


def core_has_control_json(core_version: str) -> bool:
    """Whether a Core of this version reads control JSON and speaks plant protocol v1 (DEC-05)."""
    try:
        parts = tuple(int(part) for part in core_version.split("."))
    except ValueError:
        # release.toml checks the form; a version this code cannot order is not one it may trust.
        return False
    return parts > LAST_CORE_WITHOUT_CONTROL_JSON


@dataclass(frozen=True)
class CoreCapability:
    """Whether the Core a session starts reads control JSON (and so speaks plant protocol v1, DEC-05), and why."""

    control_json: bool
    # Said in the notice and the exit-4 hint: which evidence decided.
    basis: str
    from_image: bool


# ``run`` with an image that is not on this host yet: the Core keys pass until the image check has pulled it and its
# labels can judge them (rby1_sim.cli.main).
PENDING_IMAGE_CORE = CoreCapability(True, "the image is not on this host yet", from_image=False)


def core_capability(release: Release, image_ref: str | None = None,
                    image_labels: Mapping[str, str] | None = None) -> CoreCapability:
    """What the Core of the started image can honour.

    The image's Core labels decide when it has them: Core derives ``control.sha256`` from its own build_info.json
    ``control_json`` (contract ``rby1.core.build_info`` 1.0 or 1.1), so a non-empty value means this Core installs
    control JSON, whatever its version string says (a P2 Core still reports 0.12.0). An image without Core labels,
    or one not on this host, falls back to release.toml's Core version, the rule before the labels existed.
    """
    if image_labels is not None and image_labels.get(L.CORE_VERSION):
        sha256 = image_labels.get(L.CONTROL_SHA256, "")
        version = image_labels[L.CORE_VERSION]
        if sha256:
            basis = f"{image_ref} carries Core {version} with control JSON (label {L.CONTROL_SHA256})"
        else:
            basis = f"{image_ref} carries Core {version} without control JSON (no label {L.CONTROL_SHA256})"
        return CoreCapability(bool(sha256), basis, from_image=True)
    version = release.core.version
    return CoreCapability(core_has_control_json(version), f"release.toml pins Core {version}", from_image=False)


def honoured_needs(release: Release, capability: CoreCapability | None = None) -> frozenset[schema.Needs]:
    """What ``rby1-sim`` honours with this release's Core: the P1 keys, its own P3 keys, the user gripper directory
    (P3.12b), the MuJoCo engine (P4), Core keys with a new Core.

    ``capability`` (:func:`core_capability`) is the started image's Core; without it, release.toml's Core decides.
    The P3 and P4 keys are honoured here because this command plans them; :func:`select_image` still refuses an
    engine without a session (core_mujoco).
    """
    capability = capability or core_capability(release)
    needs = {schema.Needs.P1, schema.Needs.P3, schema.Needs.P3_12B, schema.Needs.P4}
    if capability.control_json:
        needs.add(schema.Needs.CORE)
    return frozenset(needs)


def capability_notice(release: Release, capability: CoreCapability) -> str | None:
    """Said when the image's labels and release.toml's Core version disagree, so the user sees which one decided."""
    if not capability.from_image or capability.control_json == core_has_control_json(release.core.version):
        return None
    honoured = "honoured" if capability.control_json else "refused"
    return (f"Core keys (protection, control overrides) {honoured}: {capability.basis}, although release.toml pins "
            f"Core {release.core.version}")


def host_environ(environ: Mapping[str, str]) -> dict[str, str]:
    """The environment the profile resolver may read on the host (see IMAGE_MODEL_VARIABLES)."""
    return {key: value for key, value in environ.items() if key not in IMAGE_MODEL_VARIABLES}


def select_image(release: Release, model: registry.ModelId, engine: str) -> PinnedImage | None:
    """The pinned image of ``release`` for the robot and engine, None for MuJoCo (release.toml pins Isaac Sim images
    only, so a MuJoCo session starts a local build); a robot without a pinned image is a mismatch (exit 4)."""
    if engine not in SESSION_ENGINES:
        raise MismatchError(f"engine {engine!r} has no session in this release; use engine.name = 'isaac' or "
                            "'mujoco'")
    if engine == MUJOCO_ENGINE:
        return None
    for image in release.images:
        if (image.robot, image.version) == (model.robot, model.version):
            return image
    pinned = ", ".join(f"{image.robot}_{image.version}" for image in release.images)
    raise MismatchError(f"release.toml pins no {engine} image for {model.display_name} (pinned: {pinned}); "
                        "choose a pinned model with --model")


def plan_session(
    command: str,
    namespace: argparse.Namespace,
    environ: Mapping[str, str],
    release: Release,
    platform: str,
    *,
    warn: Callable[[str], None] | None = None,
    honoured: Collection[schema.Needs] | None = None,
) -> SessionPlan:
    """Resolve the settings of ``namespace`` (a parser with the profile flags) for the release and the host.

    ``honoured`` defaults to what ``run`` honours with the release's Core (:func:`honoured_needs`).
    Raises the profile's SimErrors: 2 for flag combinations, 3 for invalid files or values, 4 for keys this
    command or the release's Core cannot honour and for a robot the release has no image for.
    """
    options = {"honoured": honoured_needs(release) if honoured is None else honoured}
    if warn is not None:
        options["warn"] = warn
    config = resolve_config(namespace, host_environ(environ), **options)
    config = _default_robot_from_release(config, release)
    config, notices = _force_host_settings(config, platform)
    image = select_image(release, config.profile.robot.model, config.profile.engine.name)
    session = getattr(namespace, "session", DEFAULT_SESSION)
    return SessionPlan(command, session, platform, config, release, image, tuple(notices))


def _default_robot_from_release(config: ResolvedConfig, release: Release) -> ResolvedConfig:
    """Without --model or [robot], ``rby1-sim`` runs the robot of release.toml's default image (profile-schema.md)."""
    if config.sources["robot.model"].kind is not SourceKind.DEFAULT:
        return config
    default = release.default_image
    model = registry.parse_model(f"{default.robot}_{default.version}")
    source = Source(SourceKind.RELEASE)
    robot = dataclasses.replace(config.profile.robot, model=model)
    return _replace(config, {"robot.model": source, "robot.version": source},
                    profile=dataclasses.replace(config.profile, robot=robot))


def _force_host_settings(config: ResolvedConfig, platform: str) -> tuple[ResolvedConfig, list[str]]:
    """On a host without the container's X11 path the window cannot open: force headless and say so (P3.08)."""
    engine = config.profile.engine
    if platform in GUI_PLATFORMS or engine.headless:
        return config, []
    changes = {"headless": True}
    sources = {"engine.headless": Source(SourceKind.HOST, platform)}
    if config.sources["engine.render_hz"].kind is SourceKind.DEFAULT:
        # Follow the derived default's rule (0 headless) instead of keeping the GUI rate.
        changes["render_hz"] = 0.0
    window = ENGINE_WINDOWS.get(engine.name, "the engine window")
    notice = (f"engine.headless forced to true: {window} opens only on a Linux host, and this host is "
              f"{platform!r}; connect with the SDK, or run on Linux for the window")
    profile = dataclasses.replace(config.profile, engine=dataclasses.replace(engine, **changes))
    return _replace(config, sources, profile=profile), [notice]


def _replace(config: ResolvedConfig, sources: Mapping[str, Source], **changes) -> ResolvedConfig:
    merged = MappingProxyType({**config.sources, **sources})
    return dataclasses.replace(config, sources=merged, **changes)


# --- dry-run document ----------------------------------------------------------------------------------------------


def _jsonable(value: object) -> object:
    match value:
        case tuple() | list():
            return [_jsonable(item) for item in value]
        case Mapping():
            return {str(key): _jsonable(item) for key, item in value.items()}
    return value


def _settings(config: ResolvedConfig, exclude: Collection[str] = ("robot",)) -> dict:
    profile = config.profile
    return {field.name: _jsonable(dataclasses.asdict(getattr(profile, field.name)))
            for field in dataclasses.fields(profile) if field.name not in exclude}


def image_document(plan: SessionPlan) -> dict[str, object]:
    """The pinned image; for an engine without pins (MuJoCo) the image fields are null and the local image is the
    session's ``image_ref``."""
    image, release = plan.image, plan.release
    return {
        "engine": plan.engine,
        "ref": None if image is None else image.ref,
        "digest": None if image is None else image.digest,
        "pinned_ref": None if image is None else image.pinned_ref,
        "repo_tag": None if image is None else image.repo_tag,
        "core_version": release.core.version,
        "core_commit": release.core.commit,
        "sdk_version": release.sdk.version,
        "isaac_version": release.isaac.version if plan.engine == ISAAC_ENGINE else None,
    }


def plan_document(plan: SessionPlan, rby1_sim_version: str,
                  session_fields: Mapping[str, object] | None = None) -> dict[str, object]:
    """``rby1.sim.session-plan`` 1.4: what ``rby1-sim run`` would start, every value with its source.

    ``session_fields`` (:meth:`isolation.SessionLaunch.plan_fields`) adds how the session is isolated.
    """
    config = plan.config
    model = config.profile.robot.model
    return {
        "format": PLAN_FORMAT,
        "format_version": PLAN_FORMAT_VERSION,
        "command": plan.command,
        "rby1_sim_version": rby1_sim_version,
        "host": {"platform": plan.platform},
        "session": {
            "name": plan.session,
            "container": plan.container_name,
            "sdk_endpoint": plan.sdk_endpoint,
            **(session_fields or {}),
        },
        "robot": {"model": model.robot, "version": model.version, "display_name": model.display_name},
        "image": image_document(plan),
        "profile": None if config.profile_path is None else str(config.profile_path),
        "settings": _settings(config),
        "control_overrides": [{"source": layer.source, "patch": _jsonable(layer.patch)}
                              for layer in config.control_overrides],
        # run.* are options of the P1 entry point, which rby1-sim does not have.
        "sources": {key: source.label for key, source in sorted(config.sources.items())
                    if not key.startswith("run.")},
        "notices": list(plan.notices),
    }
