# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Raw UDP log format of the P0 golden harness (``.rbylog``).

A log holds the plant <-> Core datagrams exactly as they crossed the bridge, so
golden comparisons never depend on a codec that may itself change (P0.02).

File layout, all integers little-endian::

    magic        8 bytes   b"RBYLOG\\x00\\x01"
    header_len   u32
    header       header_len bytes of UTF-8 JSON (always uncompressed, so `head` can read it)
    body         the record stream, compressed as header["compression"] says ("none" or "zstd")

Record::

    <u8 direction><u32 tick><u64 monotonic_ns><u16 length><length bytes>

Tick rules (one plant tick = one physics step = one state datagram):

- STATE: the plant tick index of the state, counted from 0 in this process.
- COMMAND / COMMAND_REJECTED / GRIPPER_TARGET: the tick of the latest state sent
  before the record, i.e. the state it answers. In lockstep, the command and
  gripper target with tick k are applied in the physics step that produces
  state k + 1. ``NO_TICK`` means no state had been sent yet.
- STATE_RESEND: the tick of the state that was sent again (strict-start ready
  emulation, see record_entry.py).

The module needs only the standard library, because it also runs inside the
simulator image and in the mock Core.
"""
from __future__ import annotations

import argparse
import enum
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from collections.abc import Iterator
from pathlib import Path
from typing import Any, NamedTuple

MAGIC = b"RBYLOG\x00\x01"
SCHEMA = "rby1.sim.rbylog"
SCHEMA_VERSION = "1.2"  # 1.1: window_end, stop_on_signal, scenario (P0.06); 1.2: resets (P1.08)
NO_TICK = 0xFFFFFFFF
MAX_PAYLOAD = 0xFFFF

_HEADER_LEN = struct.Struct("<I")
RECORD_HEAD = struct.Struct("<BIQH")


class Direction(enum.IntEnum):
    STATE = 1  # plant -> Core, as sent
    COMMAND = 2  # Core -> plant, accepted by the plant's parser
    STATE_RESEND = 3  # the previous state sent again while waiting for the first command
    GRIPPER_TARGET = 4  # float64 LE joint targets the plant applied; empty = no target
    COMMAND_REJECTED = 5  # Core -> plant, rejected by the plant's parser (raw bytes kept)


class Record(NamedTuple):
    direction: int
    tick: int
    ns: int
    payload: bytes


class RbylogError(Exception):
    """The file is not a well-formed .rbylog."""


# ---------------------------------------------------------------------------
# zstd backends: Python 3.14 stdlib, the `zstandard` package, or the zstd CLI.
# The simulator image has none of them, so it writes "none" and the harness
# compresses the file on the host.
# ---------------------------------------------------------------------------


_ZSTD_LEVEL = 19


def _zstd_backend() -> str | None:
    try:
        from compression import zstd  # type: ignore[import-not-found]  # noqa: F401  # Python >= 3.14

        return "stdlib"
    except ImportError:
        pass
    try:
        import zstandard  # type: ignore[import-not-found]  # noqa: F401

        return "zstandard"
    except ImportError:
        pass
    return "cli" if shutil.which("zstd") else None


def zstd_available() -> bool:
    return _zstd_backend() is not None


def _zstd_compress(data: bytes) -> bytes:
    backend = _zstd_backend()
    if backend == "stdlib":
        from compression import zstd  # type: ignore[import-not-found]

        return zstd.compress(data, level=_ZSTD_LEVEL)
    if backend == "zstandard":
        import zstandard  # type: ignore[import-not-found]

        return zstandard.ZstdCompressor(level=_ZSTD_LEVEL).compress(data)
    if backend == "cli":
        return subprocess.run(
            ["zstd", "-q", f"-{_ZSTD_LEVEL}", "-c"], input=data, capture_output=True, check=True
        ).stdout
    raise RbylogError("zstd compression needs Python >= 3.14, the zstandard package or the zstd CLI")


def _zstd_decompress(data: bytes) -> bytes:
    backend = _zstd_backend()
    if backend == "stdlib":
        from compression import zstd  # type: ignore[import-not-found]

        return zstd.decompress(data)
    if backend == "zstandard":
        import zstandard  # type: ignore[import-not-found]

        # A streaming reader: frames written by the CLI from a pipe carry no content size.
        with zstandard.ZstdDecompressor().stream_reader(data) as reader:
            return reader.read()
    if backend == "cli":
        return subprocess.run(["zstd", "-q", "-d", "-c"], input=data, capture_output=True, check=True).stdout
    raise RbylogError("this log is zstd-compressed; install the zstd CLI or the zstandard package")


# ---------------------------------------------------------------------------
# Writing
# ---------------------------------------------------------------------------


class RbylogWriter:
    """Collects records in memory and writes the file once, so the plant tick does no file I/O."""

    def __init__(self, header: dict[str, Any]) -> None:
        self.header = dict(header)
        self._body = bytearray()
        self.counts: dict[int, int] = {direction: 0 for direction in Direction}

    def append(self, direction: Direction, tick: int, ns: int, payload: bytes | bytearray | memoryview) -> None:
        length = len(payload)
        if length > MAX_PAYLOAD:
            raise RbylogError(f"payload of {length} bytes does not fit the u16 length field")
        self._body += RECORD_HEAD.pack(direction, tick, ns, length)
        self._body += payload
        self.counts[direction] += 1

    @property
    def body_size(self) -> int:
        return len(self._body)

    def write(self, path: str | os.PathLike[str], compression: str = "auto") -> Path:
        """Write the log atomically (temporary file + rename) and return its path."""
        if compression == "auto":
            compression = "zstd" if zstd_available() else "none"
        header = {**self.header, "compression": compression, "record_counts": self._named_counts()}
        body = _zstd_compress(bytes(self._body)) if compression == "zstd" else bytes(self._body)
        write_file(Path(path), header, body)
        return Path(path)

    def _named_counts(self) -> dict[str, int]:
        return {Direction(direction).name.lower(): count for direction, count in self.counts.items()}


def write_file(path: Path, header: dict[str, Any], body: bytes) -> None:
    header_bytes = json.dumps(header, sort_keys=True, separators=(",", ":")).encode()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=f".{path.name}.", delete=False) as tmp:
        tmp.write(MAGIC)
        tmp.write(_HEADER_LEN.pack(len(header_bytes)))
        tmp.write(header_bytes)
        tmp.write(body)
    # NamedTemporaryFile is 0600; a log is a shared artifact, so honour the umask like a plain open() would.
    umask = os.umask(0)
    os.umask(umask)
    os.chmod(tmp.name, 0o666 & ~umask)
    os.replace(tmp.name, path)


def base_header(kind: str, **fields: Any) -> dict[str, Any]:
    return {"schema": SCHEMA, "schema_version": SCHEMA_VERSION, "kind": kind, **fields}


# ---------------------------------------------------------------------------
# Reading
# ---------------------------------------------------------------------------


class Rbylog(NamedTuple):
    header: dict[str, Any]
    body: bytes  # decompressed record stream

    def records(self) -> Iterator[Record]:
        yield from iter_records(self.body)


def read_header_and_raw_body(path: str | os.PathLike[str]) -> tuple[dict[str, Any], bytes]:
    data = Path(path).read_bytes()
    if data[: len(MAGIC)] != MAGIC:
        raise RbylogError(f"{path}: not an .rbylog file (bad magic)")
    offset = len(MAGIC)
    if len(data) < offset + _HEADER_LEN.size:
        raise RbylogError(f"{path}: truncated before the header length")
    (header_len,) = _HEADER_LEN.unpack_from(data, offset)
    offset += _HEADER_LEN.size
    if len(data) < offset + header_len:
        raise RbylogError(f"{path}: truncated header")
    try:
        header = json.loads(data[offset : offset + header_len])
    except ValueError as exc:
        raise RbylogError(f"{path}: header is not JSON: {exc}") from exc
    if header.get("schema") != SCHEMA:
        raise RbylogError(f"{path}: schema {header.get('schema')!r} is not {SCHEMA!r}")
    if str(header.get("schema_version", "")).split(".")[0] != SCHEMA_VERSION.split(".")[0]:
        raise RbylogError(f"{path}: unsupported schema_version {header.get('schema_version')!r}")
    return header, data[offset + header_len :]


def read(path: str | os.PathLike[str]) -> Rbylog:
    header, raw = read_header_and_raw_body(path)
    compression = header.get("compression", "none")
    if compression == "zstd":
        body = _zstd_decompress(raw)
    elif compression == "none":
        body = raw
    else:
        raise RbylogError(f"{path}: unknown compression {compression!r}")
    return Rbylog(header, body)


def iter_records(body: bytes) -> Iterator[Record]:
    offset = 0
    size = len(body)
    while offset < size:
        if size - offset < RECORD_HEAD.size:
            raise RbylogError(f"record stream truncated in a record head at byte {offset}")
        direction, tick, ns, length = RECORD_HEAD.unpack_from(body, offset)
        offset += RECORD_HEAD.size
        if size - offset < length:
            raise RbylogError(f"record stream truncated in a payload at byte {offset}")
        yield Record(direction, tick, ns, bytes(body[offset : offset + length]))
        offset += length


def direction_name(direction: int) -> str:
    try:
        return Direction(direction).name.lower()
    except ValueError:
        return f"unknown_{direction}"


def applied_commands(records: list[Record]) -> dict[int, bytes]:
    """Command the plant applied for each answered tick: the last accepted one (its receive drain keeps the latest)."""
    applied: dict[int, bytes] = {}
    for record in records:
        if record.direction == Direction.COMMAND and record.tick != NO_TICK:
            applied[record.tick] = record.payload
    return applied


# ---------------------------------------------------------------------------
# Command line: info / compress / decompress
# ---------------------------------------------------------------------------


def _cmd_info(args: argparse.Namespace) -> int:
    log = read(args.log)
    counts: dict[str, int] = {}
    for record in log.records():
        name = direction_name(record.direction)
        counts[name] = counts.get(name, 0) + 1
    print(json.dumps({"header": log.header, "counted": counts}, indent=2, sort_keys=True))
    return 0


def _cmd_field(args: argparse.Namespace) -> int:
    """Print one header value: strings bare, everything else as JSON (for shell scripts)."""
    header, _ = read_header_and_raw_body(args.log)
    value: Any = header
    for key in args.key.split("."):
        if not isinstance(value, dict) or key not in value:
            print(f"rbylog: header has no {args.key!r}", file=sys.stderr)
            return 4
        value = value[key]
    print(value if isinstance(value, str) else json.dumps(value))
    return 0


def _rewrite(src: Path, dst: Path, compression: str) -> None:
    log = read(src)
    body = _zstd_compress(log.body) if compression == "zstd" else log.body
    write_file(dst, {**log.header, "compression": compression}, body)


def _cmd_compress(args: argparse.Namespace) -> int:
    _rewrite(Path(args.src), Path(args.dst or args.src), "zstd")
    return 0


def _cmd_decompress(args: argparse.Namespace) -> int:
    _rewrite(Path(args.src), Path(args.dst or args.src), "none")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    info = sub.add_parser("info", help="print the header and record counts")
    info.add_argument("log")
    info.set_defaults(func=_cmd_info)
    field = sub.add_parser("field", help="print one header value (dotted KEY, e.g. record_counts.state)")
    field.add_argument("log")
    field.add_argument("key")
    field.set_defaults(func=_cmd_field)
    for name, func in (("compress", _cmd_compress), ("decompress", _cmd_decompress)):
        p = sub.add_parser(name, help=f"{name} the record stream (in place unless DST is given)")
        p.add_argument("src")
        p.add_argument("dst", nargs="?")
        p.set_defaults(func=func)
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except (RbylogError, OSError, subprocess.CalledProcessError) as exc:
        print(f"rbylog: {exc}", file=sys.stderr)
        return 3


if __name__ == "__main__":
    sys.exit(main())
