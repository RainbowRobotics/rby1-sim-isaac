# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
from __future__ import annotations

import json

import pytest

import rbylog
from rbylog import NO_TICK, Direction


def _writer() -> rbylog.RbylogWriter:
    writer = rbylog.RbylogWriter(rbylog.base_header("record", model="a"))
    writer.append(Direction.STATE, 0, 10, b"s0")
    writer.append(Direction.COMMAND, 0, 11, b"c0-first")
    writer.append(Direction.COMMAND, 0, 12, b"c0-last")
    writer.append(Direction.GRIPPER_TARGET, NO_TICK, 13, b"")
    writer.append(Direction.STATE, 1, 14, b"s1")
    return writer


@pytest.mark.parametrize("compression", ["none", "zstd"])
def test_round_trip_keeps_header_and_records(tmp_path, compression):
    if compression == "zstd" and not rbylog.zstd_available():
        pytest.skip("no zstd backend on this host")
    path = _writer().write(tmp_path / "x.rbylog", compression=compression)
    log = rbylog.read(path)
    assert log.header["compression"] == compression
    assert log.header["model"] == "a"
    assert log.header["record_counts"]["command"] == 2
    records = list(log.records())
    assert [r.payload for r in records] == [b"s0", b"c0-first", b"c0-last", b"", b"s1"]
    assert records[3].tick == NO_TICK


def test_header_is_readable_without_decompression(tmp_path):
    path = _writer().write(tmp_path / "x.rbylog", compression="none")
    data = path.read_bytes()
    assert data.startswith(rbylog.MAGIC)
    header_len = int.from_bytes(data[8:12], "little")
    assert json.loads(data[12 : 12 + header_len])["schema"] == rbylog.SCHEMA


def test_applied_command_is_the_last_of_its_tick(tmp_path):
    path = _writer().write(tmp_path / "x.rbylog", compression="none")
    assert rbylog.applied_commands(list(rbylog.read(path).records())) == {0: b"c0-last"}


def test_truncated_stream_is_rejected(tmp_path):
    path = _writer().write(tmp_path / "x.rbylog", compression="none")
    path.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(rbylog.RbylogError, match="truncated"):
        list(rbylog.read(path).records())


def test_bad_magic_is_rejected(tmp_path):
    path = tmp_path / "x.rbylog"
    path.write_bytes(b"NOTALOG!" + b"\0" * 8)
    with pytest.raises(rbylog.RbylogError, match="magic"):
        rbylog.read(path)


def test_payload_must_fit_u16(tmp_path):
    writer = rbylog.RbylogWriter(rbylog.base_header("record"))
    with pytest.raises(rbylog.RbylogError):
        writer.append(Direction.STATE, 0, 0, bytes(rbylog.MAX_PAYLOAD + 1))


def test_cli_field_and_decompress(tmp_path, capsys):
    if not rbylog.zstd_available():
        pytest.skip("no zstd backend on this host")
    src = _writer().write(tmp_path / "x.rbylog", compression="zstd")
    assert rbylog.main(["field", str(src), "record_counts.state"]) == 0
    assert capsys.readouterr().out.strip() == "2"
    assert rbylog.main(["decompress", str(src), str(tmp_path / "y.rbylog")]) == 0
    assert rbylog.read(tmp_path / "y.rbylog").header["compression"] == "none"
    assert rbylog.main(["field", str(src), "no.such"]) == 4
