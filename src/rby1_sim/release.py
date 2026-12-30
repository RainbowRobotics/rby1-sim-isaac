# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Release pins of a checkout: ``release.toml`` (contract ``release.toml`` 1.1).

``release.toml`` at the repository root is the single source of the image digests, the
rby1 core and rby1-sdk versions and the asset hashes. Two files are derived from it and
checked in, so that they work without Python: ``docker/release.env`` (for shell scripts
that need the pins) and the "Supported images" table of ``README.md``.

    python -m rby1_sim.release --check   # exit 3 when a derived file or an asset is out of date
    python -m rby1_sim.release --write   # regenerate the derived files

Schema 1.1 (P3.07) adds two optional keys to ``[[images.isaac]]`` for images built by
``docker/isaac.Dockerfile`` (P3.06), whose labels describe the Core they contain: ``core_image``, the Core image
the engine image copied Core from, and ``control_sha256``, the control JSON it ships. ``rby1_sim.image.verify``
compares them with the image labels and its ``build_info.json``. A file that uses them says ``schema_version =
"1.1"``; a 1.0 reader refuses it (strict keys, DEC-20), and this reader still reads 1.0 files.
"""
from __future__ import annotations

import argparse
import hashlib
import re
import sys
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error
from rby1_sim.common.paths import SRC_DIR

if sys.version_info >= (3, 11):
    import tomllib
else:  # Python 3.10
    import tomli as tomllib

SCHEMA_MAJOR, SCHEMA_MINOR = 1, 1
RELEASE_FILE = "release.toml"
RELEASE_ENV = Path("docker") / "release.env"
README = Path("README.md")
README_BEGIN = "<!-- BEGIN GENERATED from release.toml by `python -m rby1_sim.release --write`; do not edit -->"
README_END = "<!-- END GENERATED from release.toml -->"

_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
_ROBOT = re.compile(r"^[a-z]+$")
_VERSION = re.compile(r"^\d+\.\d+$")
_SEMVER = re.compile(r"^\d+\.\d+\.\d+$")
_COMMIT = re.compile(r"^[0-9a-f]{7,40}$")
# A Core image by digest: what the engine image copied Core from (labels com.rainbow-robotics.rby1.core.image)
_CORE_IMAGE = re.compile(r"^[^@\s]+@sha256:[0-9a-f]{64}$")
# sha256 of the control JSON file bytes, as Core's build_info.json writes it (control_json.file_sha256)
_CONTROL_SHA256 = re.compile(r"^[0-9a-f]{64}$")
# DEC-13: repository tags of this repository's own releases, separate from the image tags
_REPO_TAG = re.compile(r"^sim-v\d+\.\d+\.\d+(?:-[0-9A-Za-z.]+)?$")
# The three tags cut for images published before release.toml existed (DEC-13), e.g. v0.12.0-isaac6.2.0
_LEGACY_REPO_TAG = re.compile(r"^v\d+\.\d+\.\d+-\S+$")
# <core version>-<robot>_v<model version>[-isaac<version>][-r<rebuild>] (README "Docker image tag convention")
_IMAGE_TAG = re.compile(r"^(?P<core>\d+\.\d+\.\d+)-(?P<robot>[a-z]+)_v(?P<version>\d+\.\d+)(?P<rest>-.+)?$")


@dataclass(frozen=True)
class Component:
    version: str
    commit: str = ""
    summary: str = ""


@dataclass(frozen=True)
class PinnedImage:
    robot: str
    version: str
    ref: str  # repository:tag, without a digest
    digest: str  # sha256:<hex> the tag resolves to on the registry
    repo_tag: str  # repository tag whose src/ and assets/ belong to the image (DEC-13)
    label: str = ""
    # Schema 1.1, images with labels (P3.06): "<ref>@sha256:<hex>" of the Core image and the control JSON sha256
    core_image: str = ""
    control_sha256: str = ""

    @property
    def labelled(self) -> bool:
        """True for an image whose labels and build_info.json are checked against these pins (P3.07)."""
        return bool(self.core_image)

    @property
    def key(self) -> str:
        return f"{self.robot}_{self.version}"

    @property
    def tag(self) -> str:
        return self.ref.rsplit(":", 1)[1]

    @property
    def pinned_ref(self) -> str:
        return f"{self.ref}@{self.digest}"


@dataclass(frozen=True)
class LegacyImage:
    tag: str
    isaac: str
    core: str
    label: str = ""
    note: str = ""
    unsupported: str = ""


@dataclass(frozen=True)
class Release:
    schema_version: str
    core: Component
    sdk: Component
    isaac: Component
    default_key: str
    images: tuple[PinnedImage, ...]
    assets: Mapping[str, str]
    repo_tags: Mapping[str, str]
    legacy_images: tuple[LegacyImage, ...]

    @property
    def default_image(self) -> PinnedImage:
        return next(image for image in self.images if image.key == self.default_key)

    def repo_tag_for(self, image_tag: str) -> str | None:
        """Repository tag whose src/ and assets/ belong to an image tag, if any (DEC-13)."""
        pinned = next((image.repo_tag for image in self.images if image.tag == image_tag), None)
        return pinned or self.repo_tags.get(image_release(image_tag))


def image_release(image_tag: str) -> str:
    """Image tag without ``-<robot>_v<version>``: ``0.12.0-m_v1.3-isaac6.2.0`` -> ``0.12.0-isaac6.2.0``."""
    match = _IMAGE_TAG.match(image_tag)
    if match is None:
        raise ConfigError(f"image tag '{image_tag}' does not follow <core>-<robot>_v<version>[-...]")
    return match["core"] + (match["rest"] or "")


def image_model(image_tag: str) -> str | None:
    """The robot an image tag names, ``m_v1.3`` for ``0.12.0-m_v1.3-isaac6.2.0``; None for any other form of tag."""
    match = _IMAGE_TAG.match(image_tag)
    return None if match is None else f"{match['robot']}_v{match['version']}"


# ------------------------------------------------------------------
# Loading (strict: unknown keys are errors, DEC-20)
# ------------------------------------------------------------------

def _table(document: Mapping, key: str, where: str, required: bool = True) -> Mapping:
    value = document.get(key, None if required else {})
    if not isinstance(value, Mapping):
        raise ConfigError(f"{where}: [{key}] must be a table")
    return value


def _string(table: Mapping, key: str, where: str, pattern: re.Pattern | None = None, required: bool = True) -> str:
    value = table.get(key)
    if value is None and not required:
        return ""
    if not isinstance(value, str) or (pattern is not None and not pattern.match(value)):
        expected = f"a string matching {pattern.pattern}" if pattern is not None else "a string"
        raise ConfigError(f"{where}: '{key}' must be {expected}, got {value!r}")
    return value


def _only_keys(table: Mapping, allowed: set[str], where: str) -> None:
    unknown = sorted(set(table) - allowed)
    if unknown:
        raise ConfigError(f"{where}: unknown key(s) {', '.join(unknown)}")


def _check_schema_version(document: Mapping, where: str) -> str:
    version = _string(document, "schema_version", where, re.compile(r"^\d+\.\d+$"))
    major, minor = (int(part) for part in version.split("."))
    if major != SCHEMA_MAJOR or minor > SCHEMA_MINOR:
        raise MismatchError(
            f"{where}: schema_version {version} is not readable by this checkout "
            f"(reads {SCHEMA_MAJOR}.0 to {SCHEMA_MAJOR}.{SCHEMA_MINOR}); use the rby1-sim release that wrote it"
        )
    return version


def _component(document: Mapping, key: str, where: str, keys: set[str]) -> Component:
    table = _table(document, key, where)
    _only_keys(table, keys, f"{where} [{key}]")
    return Component(
        version=_string(table, "version", f"{where} [{key}]", _SEMVER),
        commit=_string(table, "commit", f"{where} [{key}]", _COMMIT, required="commit" in keys),
        summary=_string(table, "summary", f"{where} [{key}]", required=False),
    )


# Keys of [[images.isaac]] and the schema minor that introduced them (contract version policy: additive keys
# need a minor bump, so an older reader refuses a file that uses them instead of skipping them).
_IMAGE_KEYS_BY_MINOR = {
    "robot": 0, "version": 0, "ref": 0, "digest": 0, "repo_tag": 0, "label": 0,
    "core_image": 1, "control_sha256": 1,
}


def _image_keys(minor: int, entry: Mapping, at: str) -> None:
    _only_keys(entry, set(_IMAGE_KEYS_BY_MINOR), at)
    newer = sorted(key for key in entry if _IMAGE_KEYS_BY_MINOR[key] > minor)
    if newer:
        raise ConfigError(f"{at}: key(s) {', '.join(newer)} need schema_version "
                          f"{SCHEMA_MAJOR}.{max(_IMAGE_KEYS_BY_MINOR[key] for key in newer)}")


def _pinned_images(images: Mapping, legacy_repo_tags: Mapping[str, str], where: str,
                   minor: int = SCHEMA_MINOR) -> tuple[PinnedImage, ...]:
    entries = images.get("isaac")
    if not isinstance(entries, list) or not entries:
        raise ConfigError(f"{where}: [[images.isaac]] must list at least one image")
    pinned = []
    for index, entry in enumerate(entries):
        at = f"{where} [[images.isaac]] #{index + 1}"
        if not isinstance(entry, Mapping):
            raise ConfigError(f"{at}: must be a table")
        _image_keys(minor, entry, at)
        ref = _string(entry, "ref", at, re.compile(r"^[^@\s]+/[^@\s:]+:[^@\s]+$"))
        tag = _IMAGE_TAG.match(ref.rsplit(":", 1)[1])
        if tag is None:
            raise ConfigError(f"{at}: tag of '{ref}' does not follow <core>-<robot>_v<version>[-...]")
        image = PinnedImage(
            robot=_string(entry, "robot", at, _ROBOT),
            version=_string(entry, "version", at, _VERSION),
            ref=ref,
            digest=_string(entry, "digest", at, _DIGEST),
            repo_tag=_pinned_repo_tag(entry, legacy_repo_tags, tag.string, at),
            label=_string(entry, "label", at, required=False),
            core_image=_string(entry, "core_image", at, _CORE_IMAGE, required=False),
            control_sha256=_string(entry, "control_sha256", at, _CONTROL_SHA256, required=False),
        )
        if image.control_sha256 and not image.core_image:
            raise ConfigError(f"{at}: control_sha256 describes the Core of a labelled image; set core_image too")
        if (tag["robot"], tag["version"]) != (image.robot, image.version):
            raise ConfigError(f"{at}: tag '{image.tag}' is not an image of robot '{image.robot}' v{image.version}")
        pinned.append(image)
    keys = [image.key for image in pinned]
    if len(set(keys)) != len(keys):
        raise ConfigError(f"{where}: an image is pinned twice ({', '.join(keys)})")
    return tuple(pinned)


def _pinned_repo_tag(entry: Mapping, legacy_repo_tags: Mapping[str, str], image_tag: str, at: str) -> str:
    """An image's own sim-vX.Y.Z tag, or the legacy tag of an image older than release.toml; one, not both."""
    own = _string(entry, "repo_tag", at, _REPO_TAG, required=False)
    legacy = legacy_repo_tags.get(image_release(image_tag), "")
    if own and legacy:
        raise ConfigError(f"{at}: '{image_tag}' has repo_tag '{own}' and a [legacy] repo_tags entry '{legacy}'; "
                          "keep one (legacy tags are only for images published before release.toml)")
    if not (own or legacy):
        raise ConfigError(f"{at}: '{image_tag}' needs repo_tag = \"sim-vX.Y.Z\" (DEC-13)")
    return own or legacy


def _legacy(document: Mapping, where: str) -> tuple[dict[str, str], tuple[LegacyImage, ...]]:
    table = _table(document, "legacy", where, required=False)
    _only_keys(table, {"repo_tags", "images"}, f"{where} [legacy]")
    repo_tags = _table(table, "repo_tags", f"{where} [legacy]", required=False)
    for release, repo_tag in repo_tags.items():
        if not isinstance(repo_tag, str) or not _LEGACY_REPO_TAG.match(repo_tag):
            raise ConfigError(f"{where} [legacy] repo_tags: '{release}' must map to a legacy repository tag "
                              f"matching {_LEGACY_REPO_TAG.pattern}; newer images set repo_tag in [[images.isaac]]")
    images = []
    for index, entry in enumerate(table.get("images", [])):
        at = f"{where} [[legacy.images]] #{index + 1}"
        _only_keys(entry, {"tag", "isaac", "core", "label", "note", "unsupported"}, at)
        image = LegacyImage(
            tag=_string(entry, "tag", at, _IMAGE_TAG),
            isaac=_string(entry, "isaac", at, _SEMVER),
            core=_string(entry, "core", at),
            label=_string(entry, "label", at, required=False),
            note=_string(entry, "note", at, required=False),
            unsupported=_string(entry, "unsupported", at, required=False),
        )
        if bool(image.unsupported) == (image_release(image.tag) in repo_tags):
            raise ConfigError(f"{at}: an image has a repository tag in repo_tags or an 'unsupported' reason, not both")
        images.append(image)
    return dict(repo_tags), tuple(images)


def parse(text: str, where: str = RELEASE_FILE) -> Release:
    try:
        document = tomllib.loads(text)
    except tomllib.TOMLDecodeError as error:
        raise ConfigError(f"{where}: {error}") from None
    schema_version = _check_schema_version(document, where)
    _only_keys(document, {"schema_version", "core", "sdk", "isaac", "images", "assets", "legacy"}, where)
    repo_tags, legacy_images = _legacy(document, where)
    images = _table(document, "images", where)
    _only_keys(images, {"default", "isaac"}, f"{where} [images]")
    pinned = _pinned_images(images, repo_tags, where, minor=int(schema_version.split(".")[1]))
    default_key = _string(images, "default", f"{where} [images]")
    if default_key not in {image.key for image in pinned}:
        raise ConfigError(f"{where} [images]: default '{default_key}' is not a pinned image")
    assets = _table(document, "assets", where)
    for path, digest in assets.items():
        if not isinstance(digest, str) or not _DIGEST.match(digest):
            raise ConfigError(f"{where} [assets]: '{path}' must be a sha256:<hex> digest")
    return Release(
        schema_version=schema_version,
        core=_component(document, "core", where, {"version", "commit", "summary"}),
        sdk=_component(document, "sdk", where, {"version", "commit"}),
        isaac=_component(document, "isaac", where, {"version"}),
        default_key=default_key,
        images=pinned,
        assets=dict(assets),
        repo_tags=repo_tags,
        legacy_images=legacy_images,
    )


def load(repo_root: Path) -> Release:
    path = repo_root / RELEASE_FILE
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        raise ConfigError(f"cannot read {path}: {error}") from None
    return parse(text, str(path))


# ------------------------------------------------------------------
# Derived files
# ------------------------------------------------------------------

def render_release_env(release: Release) -> str:
    """Shell-sourceable pins (plain KEY="value" lines, bash 3.2 compatible)."""
    lines = [
        "# Generated from release.toml by `python -m rby1_sim.release --write`: edit release.toml, not this file.",
        "# For shell scripts that need the pins on a host without Python; rby1-sim reads release.toml itself.",
        f'RELEASE_SCHEMA_VERSION="{release.schema_version}"',
        f'RELEASE_CORE_VERSION="{release.core.version}"',
        f'RELEASE_SDK_VERSION="{release.sdk.version}"',
        f'RELEASE_ISAAC_VERSION="{release.isaac.version}"',
        f'RELEASE_DEFAULT_IMAGE="{release.default_image.pinned_ref}"',
        # space-separated repository:tag@digest of every pinned image
        f'RELEASE_IMAGES="{" ".join(image.pinned_ref for image in release.images)}"',
    ]
    return "\n".join(lines) + "\n"


def _model(robot: str, version: str, label: str) -> str:
    return f"Model {robot.upper()} v{version}" + (f" ({label})" if label else "")


def render_supported_images(release: Release) -> str:
    """The README "Supported images" tables (between the generated-block markers)."""
    rows = []
    for index, image in enumerate(release.images):
        notes = ["default image"] if image.key == release.default_key else []
        repo_tag = f"`{image.repo_tag}`" + (f" ({', '.join(notes)})" if notes else "")
        core = release.core.commit + (f": {release.core.summary}" if index == 0 and release.core.summary else "")
        rows.append((f"`{image.tag}`", repo_tag, _model(image.robot, image.version, image.label),
                     release.isaac.version, core))
    for legacy in release.legacy_images:
        match = _IMAGE_TAG.match(legacy.tag)
        if legacy.unsupported:
            repo_tag = f"unsupported: {legacy.unsupported}"
        else:
            repo_tag = f"`{release.repo_tag_for(legacy.tag)}`" + (f" ({legacy.note})" if legacy.note else "")
        rows.append((f"`{legacy.tag}`", repo_tag, _model(match["robot"], match["version"], legacy.label),
                     legacy.isaac, legacy.core))
    table = ["| Tag | Repository tag | Model | Isaac Sim | rby1 core (`feature/isaac-sim`) |",
             "|-----|----------------|-------|-----------|------------|"]
    table += ["| " + " | ".join(row) + " |" for row in rows]
    if any(image.labelled for image in release.images):
        # Schema 1.1: images with labels also name the Core image they were built from (P3.06)
        digests = ["| Image | Digest | Core image |", "|---|---|---|"]
        digests += [f"| `{image.tag}` | `{image.digest}` | {f'`{image.core_image}`' if image.core_image else '—'} |"
                    for image in release.images]
    else:
        digests = ["| Image | Digest |", "|---|---|"]
        digests += [f"| `{image.tag}` | `{image.digest}` |" for image in release.images]
    if release.default_image.labelled:
        start = "`rby1-sim run` starts the one of its robot by that digest."
    else:
        start = "`rby1-sim run` refuses them (see above)."
    return "\n".join([
        README_BEGIN,
        *table,
        "",
        f"This checkout pins these images by digest (`{RELEASE_FILE}`); {start}",
        f"rby1 core {release.core.version}, rby1-sdk {release.sdk.version}, Isaac Sim {release.isaac.version}.",
        "",
        *digests,
        README_END,
    ]) + "\n"


def replace_generated_block(text: str, block: str, where: str = str(README)) -> str:
    begin, end = text.find(README_BEGIN), text.find(README_END)
    if begin < 0 or end < begin:
        raise ConfigError(f"{where}: generated-block markers are missing")
    end = text.index("\n", end) + 1 if "\n" in text[end:] else len(text)
    return text[:begin] + block + text[end:]


def expected_files(release: Release, repo_root: Path) -> dict[Path, str]:
    readme = (repo_root / README).read_text(encoding="utf-8")
    return {
        RELEASE_ENV: render_release_env(release),
        README: replace_generated_block(readme, render_supported_images(release)),
    }


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        for chunk in iter(lambda: file.read(1 << 20), b""):
            digest.update(chunk)
    return f"sha256:{digest.hexdigest()}"


# USD files the repository ships: every layer of the layered robots (P5.04), the forwarding files at their old flat
# paths and the modular gripper (P5.06 layout, plus its forwarding files at the old paths). Everything else under assets/ (for example user grippers in assets/gripper/<name>/,
# which .gitignore excludes and the README tells users to add) is not a release asset.
SHIPPED_ASSET_GLOBS = ("*.usd", "robots/*/*/isaac/*.usd", "robots/*/*/isaac/*.usda", "grippers/rb_gripper/**/*.usd",
                       "gripper/rb_gripper/**/*.usd")


def shipped_assets(assets_dir: Path) -> set[str]:
    return {path.relative_to(assets_dir).as_posix()
            for pattern in SHIPPED_ASSET_GLOBS for path in assets_dir.glob(pattern)}


def asset_problems(release: Release, assets_dir: Path) -> list[str]:
    """Differences between [assets] and the shipped USD files under assets_dir."""
    on_disk = shipped_assets(assets_dir)
    problems = [f"assets/{name}: not listed in [assets]" for name in sorted(on_disk - set(release.assets))]
    for name, digest in sorted(release.assets.items()):
        if not (assets_dir / name).is_file():
            problems.append(f"assets/{name}: listed in [assets] but missing")
        elif sha256_file(assets_dir / name) != digest:
            problems.append(f"assets/{name}: sha256 differs from [assets]")
    return problems


def check(repo_root: Path, assets: bool = True) -> list[str]:
    """Everything that disagrees with release.toml: stale derived files and, optionally, assets."""
    release = load(repo_root)
    problems = []
    for relative, content in expected_files(release, repo_root).items():
        path = repo_root / relative
        if not path.is_file() or path.read_text(encoding="utf-8") != content:
            problems.append(f"{relative}: out of date with {RELEASE_FILE} (run python -m rby1_sim.release --write)")
    if assets:
        problems += asset_problems(release, repo_root / "assets")
    return problems


def write(repo_root: Path) -> list[Path]:
    release = load(repo_root)
    written = []
    for relative, content in expected_files(release, repo_root).items():
        path = repo_root / relative
        if not path.is_file() or path.read_text(encoding="utf-8") != content:
            path.write_text(content, encoding="utf-8")
            written.append(relative)
    return written


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m rby1_sim.release", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--check", action="store_true", help="report files that disagree with release.toml")
    action.add_argument("--write", action="store_true", help="regenerate docker/release.env and the README table")
    parser.add_argument("--root", type=Path, default=Path(SRC_DIR).parent, help="repository root")
    args = parser.parse_args(argv)
    with exit_on_sim_error("[release]"):
        if args.write:
            for relative in write(args.root):
                print(f"[release] wrote {relative}")
            return 0
        problems = check(args.root)
        for problem in problems:
            print(f"[release] {problem}", file=sys.stderr)
        if problems:
            raise ConfigError(f"{len(problems)} file(s) disagree with {RELEASE_FILE}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
