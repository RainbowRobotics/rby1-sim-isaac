#!/usr/bin/env python3
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Find a newer rby1 Core image on Docker Hub and turn it into a ``release.toml`` bump (P3.15b).

The Core image repository ``rby1-sim`` holds one image per robot model, tagged ``<core>-<robot>_v<version>``
(release candidates carry ``-rc.N`` and are skipped). A Core version qualifies when every model that
``release.toml`` pins has a tag of it and each of those images is a labelled Core image (P2.25) of that model and
version; the newest qualifying version above ``[core] version`` is the bump.

The bump sets ``[core]`` version and commit from the image labels and pins each model's Core image by digest
(``core_image``, schema 1.1) together with its ``control_sha256``. The engine images stay pinned as they are:
they still have to be built from the new Core (images.yml builds from ``core_image``) and promoted by digest
(DEC-17), and a bump branch is not merged before that. When the Core was built against another rby1-sdk commit
than ``[sdk]`` pins, the plan says so and leaves the rby1-sdk pins alone: the assets need a re-sync by hand.

    python tools/ci/hub_bump.py poll [--plan FILE] [--github-output]       # asks Docker Hub, reads release.toml
    python tools/ci/hub_bump.py poll --tags-file T --labels-file L ...     # the same from files, no network
    python tools/ci/hub_bump.py apply --plan FILE                         # edits release.toml and derived files

``poll`` writes the plan (JSON, ``"bump": null`` when there is nothing newer) and, with ``--github-output``,
``bump``, ``version`` and ``branch`` for the workflow. Network access is read-only and anonymous: Docker Hub's tag
list and the registry's manifest and image config for the label check. Exit 3 when Docker Hub cannot be read or
a file is invalid, 4 when a candidate image contradicts its tag (DEC-08).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Callable, Mapping, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "src"))

from rby1_sim import release  # noqa: E402  (src/ is not installed in every CI job)
from rby1_sim.common.errors import ConfigError, MismatchError, exit_on_sim_error  # noqa: E402
from rby1_sim.image import labels as L  # noqa: E402

REPOSITORY = "rainbowroboticsofficial/rby1-sim"
HUB_TAGS_URL = "https://hub.docker.com/v2/namespaces/{namespace}/repositories/{name}/tags?page_size=100"
AUTH_URL = "https://auth.docker.io/token?service=registry.docker.io&scope=repository:{repository}:pull"
REGISTRY_URL = "https://registry-1.docker.io/v2/{repository}"
# The platform whose image config is read for the labels; every platform of a Core image carries the same ones.
LABEL_PLATFORM = ("linux", "amd64")
MAX_PAGES = 50  # 5000 tags: far more than the repository will hold; stops a 'next' loop
TIMEOUT_S = 30
BRANCH_PREFIX = "bump/rby1-sim-"
MANIFEST_TYPES = ", ".join((
    "application/vnd.oci.image.index.v1+json",
    "application/vnd.docker.distribution.manifest.list.v2+json",
    "application/vnd.oci.image.manifest.v1+json",
    "application/vnd.docker.distribution.manifest.v2+json",
))
_CORE_TAG = re.compile(r"^(?P<core>\d+\.\d+\.\d+)-(?P<robot>[a-z]+)_v(?P<version>\d+\.\d+)$")
_DIGEST = re.compile(r"^sha256:[0-9a-f]{64}$")
_COMMIT = re.compile(r"^[0-9a-f]{7,40}$")
_SHA256_HEX = re.compile(r"^[0-9a-f]{64}$")

# Strategy: how a request is answered. The network in CI; canned answers in the offline tests.
Fetch = Callable[[urllib.request.Request], bytes]


@dataclass(frozen=True)
class HubTag:
    name: str
    digest: str


@dataclass(frozen=True)
class CoreImage:
    key: str  # "<robot>_<version>", as release.toml keys its images
    reference: str  # "<repository>:<tag>@sha256:<hex>"
    control_sha256: str


@dataclass(frozen=True)
class Bump:
    core_version: str
    core_commit: str
    images: tuple[CoreImage, ...]
    sdk_commit: str  # the rby1-sdk commit the Core was built against (label sdk.commit)
    sdk_moved: bool  # True when it is not the commit [sdk] pins

    @property
    def branch(self) -> str:
        return BRANCH_PREFIX + self.core_version

    def document(self) -> dict:
        return {**asdict(self), "branch": self.branch}

    @classmethod
    def from_document(cls, document: Mapping) -> Bump:
        try:
            images = tuple(CoreImage(**image) for image in document["images"])
            return cls(str(document["core_version"]), str(document["core_commit"]), images,
                       str(document["sdk_commit"]), bool(document["sdk_moved"]))
        except (KeyError, TypeError) as error:
            raise ConfigError(f"not a bump plan: {error}") from None


def network_fetch(request: urllib.request.Request) -> bytes:
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as response:  # noqa: S310 (fixed https URLs)
            return response.read()
    except (urllib.error.URLError, OSError) as error:
        raise ConfigError(f"cannot read {request.full_url}: {error}") from None


def _json(fetch: Fetch, request: urllib.request.Request) -> Mapping:
    try:
        document = json.loads(fetch(request))
    except (json.JSONDecodeError, UnicodeDecodeError) as error:
        raise ConfigError(f"{request.full_url} did not answer JSON: {error}") from None
    if not isinstance(document, Mapping):
        raise ConfigError(f"{request.full_url} did not answer a JSON object")
    return document


def fetch_tags(repository: str, fetch: Fetch) -> list[HubTag]:
    """Every tag of ``repository`` that has a digest, from Docker Hub's paged tag list."""
    namespace, name = repository.split("/", 1)
    url: str | None = HUB_TAGS_URL.format(namespace=namespace, name=name)
    tags: list[HubTag] = []
    for _ in range(MAX_PAGES):
        if url is None:
            return tags
        if urllib.parse.urlsplit(url).netloc != "hub.docker.com":
            raise ConfigError(f"Docker Hub's next page points away from hub.docker.com: {url}")
        page = _json(fetch, urllib.request.Request(url))
        for entry in page.get("results") or ():
            if (isinstance(entry, Mapping) and isinstance(entry.get("name"), str)
                    and isinstance(entry.get("digest"), str) and _DIGEST.match(entry["digest"])):
                tags.append(HubTag(entry["name"], entry["digest"]))
        url = page.get("next") or None
    raise ConfigError(f"Docker Hub's tag list of {repository} has more than {MAX_PAGES} pages")


def fetch_labels(repository: str, digest: str, fetch: Fetch) -> dict[str, str]:
    """The labels of the image ``repository@digest`` (its linux/amd64 image of a multi-platform index)."""
    token = _json(fetch, urllib.request.Request(AUTH_URL.format(repository=repository))).get("token")
    if not isinstance(token, str) or not token:
        raise ConfigError(f"Docker Hub gave no pull token for {repository}")
    base = REGISTRY_URL.format(repository=repository)

    def registry(path: str, accept: str | None = None) -> Mapping:
        request = urllib.request.Request(f"{base}/{path}")
        # Not carried over a redirect: blob downloads are redirected to a storage host that must not see it.
        request.add_unredirected_header("Authorization", f"Bearer {token}")
        if accept:
            request.add_header("Accept", accept)
        return _json(fetch, request)

    manifest = registry(f"manifests/{digest}", MANIFEST_TYPES)
    if "manifests" in manifest:
        os_name, architecture = LABEL_PLATFORM
        chosen = [entry for entry in manifest["manifests"] if isinstance(entry, Mapping)
                  and (entry.get("platform") or {}).get("os") == os_name
                  and (entry.get("platform") or {}).get("architecture") == architecture]
        if not chosen:
            raise MismatchError(f"{repository}@{digest} has no {os_name}/{architecture} image")
        manifest = registry(f"manifests/{chosen[0]['digest']}", MANIFEST_TYPES)
    config_digest = (manifest.get("config") or {}).get("digest")
    if not isinstance(config_digest, str) or not _DIGEST.match(config_digest):
        raise ConfigError(f"{repository}@{digest}: the manifest names no image config")
    config = registry(f"blobs/{config_digest}")
    found = (config.get("config") or {}).get("Labels") or {}
    return {str(key): str(value) for key, value in found.items()}


def _version_key(version: str) -> tuple[int, ...]:
    return tuple(int(part) for part in version.split("."))


def candidate_versions(tags: Sequence[HubTag], pinned: release.Release) -> list[tuple[str, dict[str, HubTag]]]:
    """Core versions above ``[core] version`` with a tag for every pinned model, newest first."""
    wanted = {image.key for image in pinned.images}
    by_version: dict[str, dict[str, HubTag]] = {}
    for tag in tags:
        match = _CORE_TAG.match(tag.name)
        if match is None:
            continue  # release candidates and tags of another form
        key = f"{match['robot']}_{match['version']}"
        if key in wanted:
            by_version.setdefault(match["core"], {})[key] = tag
    current = _version_key(pinned.core.version)
    return sorted(((version, found) for version, found in by_version.items()
                   if _version_key(version) > current and set(found) == wanted),
                  key=lambda item: _version_key(item[0]), reverse=True)


def _core_image(repository: str, key: str, tag: HubTag, labels: Mapping[str, str], version: str) -> CoreImage:
    robot, model_version = key.split("_", 1)
    expected = {L.ROBOT: robot, L.MODEL_VERSION: model_version, L.CORE_VERSION: version}
    wrong = {name: labels.get(name, "") for name, value in expected.items() if labels.get(name, "") != value}
    if wrong:
        raise MismatchError(f"{repository}:{tag.name} is not the labelled Core image its tag says: "
                            + ", ".join(f"{name}={value!r}" for name, value in sorted(wrong.items())))
    control = labels.get(L.CONTROL_SHA256, "")
    if not _SHA256_HEX.match(control):
        raise MismatchError(f"{repository}:{tag.name}: label {L.CONTROL_SHA256} is {control!r}, not a sha256")
    return CoreImage(key, f"{repository}:{tag.name}@{tag.digest}", control)


def plan(pinned: release.Release, tags: Sequence[HubTag], labels_of: Callable[[HubTag], Mapping[str, str]],
         repository: str = REPOSITORY) -> Bump | None:
    """The bump to the newest qualifying Core version, None when there is none.

    A version whose images lack Core labels does not qualify (an engine image cannot be built from it); one whose
    labels contradict their tags, or whose models were built from different Core commits, is an error.
    """
    for version, found in candidate_versions(tags, pinned):
        labels = {key: labels_of(tag) for key, tag in found.items()}
        if not all(values.get(L.CORE_COMMIT) for values in labels.values()):
            print(f"[hub_bump] {version}: skipped, its images carry no Core labels", file=sys.stderr)
            continue
        images = tuple(_core_image(repository, image.key, found[image.key], labels[image.key], version)
                       for image in pinned.images)
        commits = {labels[key][L.CORE_COMMIT] for key in found}
        sdk_commits = {labels[key].get(L.SDK_COMMIT, "") for key in found}
        if len(commits) != 1 or len(sdk_commits) != 1:
            raise MismatchError(f"the {version} Core images were built from different commits: Core "
                                f"{sorted(commits)}, rby1-sdk {sorted(sdk_commits)}")
        core_commit, sdk_commit = commits.pop(), sdk_commits.pop()
        if not _COMMIT.match(core_commit) or not _COMMIT.match(sdk_commit):
            raise MismatchError(f"the {version} Core images label commits {core_commit!r} and {sdk_commit!r}")
        moved = not (sdk_commit.startswith(pinned.sdk.commit) or pinned.sdk.commit.startswith(sdk_commit))
        # release.toml pins abbreviated commits; image verification compares by prefix
        return Bump(version, core_commit[:7], images, sdk_commit, moved)
    return None


# --- release.toml edit (text, so that its comments and layout stay) -------------------------------------------------

def _set_key(block: str, key: str, value: str, after: str) -> str:
    """``block`` with ``key = "value"``: replaced where it is, else inserted after the line of key ``after``."""
    line = f'{key} = "{value}"'
    pattern = re.compile(rf'^{re.escape(key)} = "[^"\n]*"$', re.MULTILINE)
    if pattern.search(block):
        return pattern.sub(lambda _: line, block, count=1)
    anchor = re.compile(rf'^{re.escape(after)} = "[^"\n]*"$', re.MULTILINE).search(block)
    if anchor is None:
        raise ConfigError(f"no '{after}' line to put '{key}' after in:\n{block}")
    return block[:anchor.end()] + "\n" + line + block[anchor.end():]


def _sections(text: str) -> list[tuple[str, str]]:
    """``text`` cut before every table header: (header, chunk) pairs that join back to ``text``."""
    starts = [match.start() for match in re.finditer(r"^\[", text, re.MULTILINE)]
    bounds = [0, *starts, len(text)]
    chunks = [text[begin:end] for begin, end in zip(bounds, bounds[1:]) if end > begin]
    return [(chunk.split("\n", 1)[0].strip() if chunk.startswith("[") else "", chunk) for chunk in chunks]


def apply_to_text(text: str, bump: Bump) -> str:
    """``release.toml`` text with the bump applied; parses the result to prove it is a valid release file."""
    images = {image.key: image for image in bump.images}
    seen: set[str] = set()
    pieces = []
    for header, chunk in _sections(text):
        if header == "":
            chunk = re.sub(r'^schema_version = "1\.0"$', 'schema_version = "1.1"', chunk, flags=re.MULTILINE)
            # the header comment names the contract version too; a file without that comment is left as it is
            chunk = re.sub(r"^(#.*contract `release\.toml`) 1\.0\b", r"\1 1.1", chunk, count=1, flags=re.MULTILINE)
        elif header == "[core]":
            chunk = _set_key(chunk, "version", bump.core_version, after="version")
            chunk = _set_key(chunk, "commit", bump.core_commit, after="version")
            chunk = _set_key(chunk, "summary", f"{bump.core_version} core (bump from the Docker Hub Core images; "
                                               "write the summary before merging)", after="commit")
        elif header == "[[images.isaac]]":
            robot = re.search(r'^robot = "([a-z]+)"$', chunk, re.MULTILINE)
            version = re.search(r'^version = "(\d+\.\d+)"$', chunk, re.MULTILINE)
            key = f"{robot[1]}_{version[1]}" if robot and version else ""
            if key in images:
                chunk = _set_key(chunk, "core_image", images[key].reference, after="digest")
                chunk = _set_key(chunk, "control_sha256", images[key].control_sha256, after="core_image")
                seen.add(key)
        pieces.append(chunk)
    missing = sorted(set(images) - seen)
    if missing:
        raise ConfigError(f"release.toml pins no image for {', '.join(missing)}")
    result = "".join(pieces)
    parsed = release.parse(result, "release.toml (bumped)")
    if parsed.core.version != bump.core_version or any(image.core_image != images[image.key].reference
                                                       for image in parsed.images):
        raise ConfigError("the bumped release.toml does not hold the bump (unexpected layout)")
    return result


# --- command line ----------------------------------------------------------------------------------------------------

def _read_json(path: Path) -> object:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ConfigError(f"cannot read {path}: {error}") from None


def tags_from_file(path: Path) -> list[HubTag]:
    """A tag list file: Docker Hub's page format (``{"results": [...]}``) or a plain list of ``{name, digest}``."""
    document = _read_json(path)
    entries = document.get("results") if isinstance(document, Mapping) else document
    if not isinstance(entries, list):
        raise ConfigError(f"{path}: expected a list of tags or a Docker Hub page with 'results'")
    return [HubTag(entry["name"], entry["digest"]) for entry in entries
            if isinstance(entry, Mapping) and isinstance(entry.get("name"), str)
            and _DIGEST.match(str(entry.get("digest", "")))]


def labels_from_file(path: Path) -> Callable[[HubTag], Mapping[str, str]]:
    """A labels file: ``{"<tag>": {"<label>": "<value>", ...}, ...}``; a tag it lacks has no labels."""
    document = _read_json(path)
    if not isinstance(document, Mapping):
        raise ConfigError(f"{path}: expected an object of tag -> labels")
    return lambda tag: dict(document.get(tag.name) or {})


def _github_output(values: Mapping[str, str]) -> None:
    output = os.environ.get("GITHUB_OUTPUT")
    if not output:
        raise ConfigError("--github-output needs GITHUB_OUTPUT (set by GitHub Actions)")
    with open(output, "a", encoding="utf-8") as file:
        file.writelines(f"{key}={value}\n" for key, value in values.items())


def poll_command(args: argparse.Namespace, fetch: Fetch = network_fetch) -> int:
    pinned = release.load(args.root)
    tags = tags_from_file(args.tags_file) if args.tags_file else fetch_tags(args.repository, fetch)
    if args.labels_file:
        labels_of = labels_from_file(args.labels_file)
    elif args.tags_file:
        raise ConfigError("--tags-file needs --labels-file: offline, nothing else can say what the images hold")
    else:
        def labels_of(tag: HubTag) -> Mapping[str, str]:
            return fetch_labels(args.repository, tag.digest, fetch)
    bump = plan(pinned, tags, labels_of, args.repository)
    document = {"format": "rby1.sim.hub-bump", "format_version": "1.0", "repository": args.repository,
                "current": pinned.core.version, "bump": None if bump is None else bump.document()}
    text = json.dumps(document, indent=2) + "\n"
    if args.plan:
        args.plan.write_text(text, encoding="utf-8")
    print(text, end="")
    if bump is not None and bump.sdk_moved:
        print(f"[hub_bump] NOTE: Core {bump.core_version} was built against rby1-sdk {bump.sdk_commit}, not "
              f"{pinned.sdk.commit}: re-sync the assets and the rby1-sdk pins by hand", file=sys.stderr)
    if args.github_output:
        _github_output({"bump": "false"} if bump is None else
                       {"bump": "true", "version": bump.core_version, "branch": bump.branch,
                        "sdk_moved": str(bump.sdk_moved).lower()})
    return 0


def apply_command(args: argparse.Namespace) -> int:
    document = _read_json(args.plan)
    if not isinstance(document, Mapping) or document.get("format") != "rby1.sim.hub-bump":
        raise ConfigError(f"{args.plan} is not a rby1.sim.hub-bump plan")
    if document.get("bump") is None:
        raise ConfigError(f"{args.plan} holds no bump")
    bump = Bump.from_document(document["bump"])
    path = args.root / release.RELEASE_FILE
    path.write_text(apply_to_text(path.read_text(encoding="utf-8"), bump), encoding="utf-8")
    print(f"[hub_bump] {release.RELEASE_FILE}: Core {bump.core_version} ({bump.core_commit})")
    for relative in release.write(args.root):
        print(f"[hub_bump] wrote {relative}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=REPO_ROOT, help="repository root")
    commands = parser.add_subparsers(dest="command", required=True)
    poll = commands.add_parser("poll", help="find the newest qualifying Core version and write the plan")
    poll.add_argument("--repository", default=REPOSITORY, help=f"Core image repository (default {REPOSITORY})")
    poll.add_argument("--tags-file", type=Path, help="read the tag list from this file instead of Docker Hub")
    poll.add_argument("--labels-file", type=Path, help="read image labels from this file (with --tags-file)")
    poll.add_argument("--plan", type=Path, help="also write the plan to this file")
    poll.add_argument("--github-output", action="store_true", help="append bump, version, branch to $GITHUB_OUTPUT")
    apply = commands.add_parser("apply", help="apply a plan to release.toml and regenerate its derived files")
    apply.add_argument("--plan", type=Path, required=True, help="the plan poll wrote")
    return parser


def main(argv: list[str] | None = None, fetch: Fetch = network_fetch) -> int:
    args = build_parser().parse_args(argv)
    with exit_on_sim_error("[hub_bump]"):
        return poll_command(args, fetch) if args.command == "poll" else apply_command(args)


if __name__ == "__main__":
    sys.exit(main())
