# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""The docker command lines the image checks run, with a fake runner [오프]."""
from __future__ import annotations

import io
import json
import subprocess
import tarfile

import pytest

from rby1_sim.common.errors import ConfigError
from rby1_sim.image.docker import DockerCommandLine, digests_of, labels_of


def tar_of(name: str, data: bytes) -> bytes:
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as tar:
        info = tarfile.TarInfo(name)
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


class Runner:
    def __init__(self, answers: dict[str, tuple[int, bytes]]):
        self.answers, self.calls = answers, []

    def __call__(self, argv):
        self.calls.append(list(argv))
        code, out = self.answers.get(argv[1], (0, b""))
        return subprocess.CompletedProcess(argv, code, out, b"Error: No such image")


def test_inspect_reads_one_object() -> None:
    runner = Runner({"image": (0, json.dumps({"Id": "sha256:1"}).encode())})
    assert DockerCommandLine(run=runner).inspect("x:1") == {"Id": "sha256:1"}
    assert runner.calls == [["docker", "image", "inspect", "--format", "{{json .}}", "x:1"]]


def test_a_missing_image_is_an_environment_error() -> None:
    with pytest.raises(ConfigError, match="not on this host"):
        DockerCommandLine(run=Runner({"image": (1, b"")})).inspect("x:1")


def test_read_file_never_starts_the_image_and_always_removes_its_container() -> None:
    runner = Runner({"create": (0, b"cid\n"), "cp": (0, tar_of("build_info.json", b"{}"))})
    assert DockerCommandLine(run=runner).read_file("x:1", "/opt/rby1/core/app/build_info.json") == b"{}"
    assert [call[1] for call in runner.calls] == ["create", "cp", "rm"]
    assert runner.calls[0] == ["docker", "create", "--pull", "never", "--network", "none", "x:1"]
    assert runner.calls[1] == ["docker", "cp", "cid:/opt/rby1/core/app/build_info.json", "-"]
    assert "start" not in {call[1] for call in runner.calls}


def test_read_file_of_a_missing_file_is_none_and_still_cleans_up() -> None:
    runner = Runner({"create": (0, b"cid\n"), "cp": (1, b"")})
    assert DockerCommandLine(run=runner).read_file("x:1", "/nope") is None
    assert runner.calls[-1] == ["docker", "rm", "-f", "cid"]


def test_missing_docker_is_an_environment_error() -> None:
    def absent(argv):
        raise FileNotFoundError(argv[0])
    with pytest.raises(ConfigError, match="not found on PATH"):
        DockerCommandLine(run=absent).inspect("x:1")


def test_labels_and_digests_of_an_inspect_document() -> None:
    document = {"Id": "sha256:a", "RepoDigests": ["r/x@sha256:b"], "Config": {"Labels": {"k": "v"}}}
    assert labels_of(document) == {"k": "v"}
    assert digests_of(document) == {"sha256:a", "sha256:b"}
    assert labels_of({"Config": {"Labels": None}}) == {} and digests_of({}) == set()
