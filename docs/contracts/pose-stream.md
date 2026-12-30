# Pose stream, contract version 1

The pose stream carries the world pose of every simulated body, one complete sample per physics step, from the
process that owns physics to processes that only draw it: the renderer of a GUI session, light viewers, recorders.
It is a public contract of this repository (plan task P5.02, [contract index](../decisions.md#contract-index)).
The reference codec is `rby1_sim.common.pose_stream`; the test vectors are
[`tests/contracts/pose_stream_v1_vectors.json`](../../tests/contracts/pose_stream_v1_vectors.json).

The key words MUST, MUST NOT, SHOULD and MAY are used as in RFC 2119.

## Frame

A frame is a 56-byte header followed by `N` poses. Every field is little-endian; there is no padding, no
compression and no checksum (UDP and the file system already check integrity).

| Offset | Size | Type | Field | Meaning |
|---:|---:|---|---|---|
| 0 | 4 | bytes | `magic` | ASCII `RB61` |
| 4 | 1 | u8 | `version` | Contract version, `1` |
| 5 | 1 | u8 | `reserved` | `0` |
| 6 | 2 | u16 | `body_count` | `N`, the number of poses, 1 … 2337 |
| 8 | 16 | bytes | `layout_id` | Identity of the body list, see [Layout](#layout) |
| 24 | 8 | u64 | `epoch` | Physics epoch: increases when the simulation is reset |
| 32 | 8 | u64 | `sequence` | Physics step of the sample within its epoch |
| 40 | 8 | u64 | `monotonic_ns` | When the step completed, sender's `CLOCK_MONOTONIC` [ns] |
| 48 | 8 | f64 | `sim_time` | Simulation time of the sample [s], finite, ≥ 0 |
| 56 | 28·N | f32[N][7] | `poses` | Row `i` is body `i` of the layout: `px py pz qx qy qz qw` |

The frame size is exactly `56 + 28·N` bytes. `N` is at most 2337, so that a frame fits one IPv4 UDP datagram
(65507 bytes).

A pose is the body frame in the world frame of the stage: the position in metres, then the orientation as a unit
quaternion with the scalar **last** (`x y z w`), the order of the PhysX tensor API, so a sender copies its
transforms without reordering. `|q|` MUST be 1 within 1e-3.

## Layout

The stream does not repeat the body names. The sender describes the ordered body list once, out of band (the
session's layout file, P5.03), and every frame names it by `layout_id`:

```text
layout_id = SHA-256(UTF-8(JSON array [session_id, [path_0, path_1, ..., path_N-1]]))[0:16]
```

- The JSON text has no whitespace (separators `,` and `:`), keeps non-ASCII characters as they are (no `\u`
  escapes) and escapes only what JSON requires.
- `session_id` is a string the sender chooses anew at every start (for example a UUID), so a restarted sender gets
  a new `layout_id` even with the same bodies.
- `path_i` is the USD prim path of body `i`.

The physics thread of P5.01 writes this description to `/tmp/rby1-sim/pose_layout.json` in the session container
(the session's shared run directory with `rby1-sim run --split-renderer`, [docs/cli.md](../cli.md#renderer-container)).
Its format is `rby1.sim.pose-layout` 1.0 (P5.03):

| Field | Content |
|---|---|
| `format`, `format_version` | `"rby1.sim.pose-layout"`, `"1.0"` |
| `session_id`, `layout_id` | As above; `layout_id` in lower-case hex |
| `body_count`, `frame_size` | `N` and `56 + 28·N` |
| `target` | `HOST:PORT` the frames are sent to |
| `bodies` | The body paths, in row order |
| `scene` | How to draw a visual copy, or `null`: `up_axis` (`"Z"`), `meters_per_unit`, and `references`, every USD reference of the physics stage's root layer, parents first, each `{"prim", "asset", "target_prim"}` (`target_prim` `null`: the asset's default prim). Asset paths are those of the physics process; the containers of a session share them. |

A reader MUST recompute `layout_id` from `session_id` and `bodies` and refuse a file where they disagree
(`rby1_sim.common.pose_publisher.read_layout`). New fields are minor versions (DEC-20): a reader of 1.0 accepts
1.x and ignores what it does not know. The draft of P5.01 (`0.1`, no `scene`) is read as 1.0 with `scene` `null`.
Going from the `0.1` draft to `1.0` is a major step: a reader of the P5.01 build accepts only `0.x` and refuses a
`1.0` file, so a renderer and a physics process must both be of P5.03 or later.
`rby1_sim.common.pose_receiver` is the reference receiver (`PoseLayout`, `PoseReceiver`: drain a socket, keep the
newest frame of the layout, count rejected frames by reason; `pose_matrices`: poses as USD 4x4 transforms).

A receiver MUST drop a frame whose `layout_id` is not the one of the layout it read, and SHOULD then read the
layout again. Accepting a new layout resets the frame order (see [Order and loss](#order-and-loss)).

## Order and loss

- One frame per UDP datagram. Delivery is best effort: frames can be lost, duplicated or reordered. The address
  and port are chosen by the session (P5.03), not by this contract.
- The pair `(epoch, sequence)` orders frames lexicographically. Within an epoch, `sequence` increases strictly; a
  new epoch MAY start `sequence` again from any value.
- A receiver uses a frame only when its `(epoch, sequence)` is greater than that of the last frame it used, and
  drops the others. Only the newest frame matters: there is no retransmission.
- The ordering state belongs to one `layout_id`. A receiver MUST forget the last used `(epoch, sequence)` when it
  accepts a new layout, and then uses the first valid frame of that layout whatever its `(epoch, sequence)`. A
  restarted sender has a new `layout_id` (see [Layout](#layout)) and MAY start again at epoch 0; without this rule a
  receiver would drop its frames as stale for good.
- A file MAY hold one frame (for example the initial pose of a session); it is the same bytes as the datagram.

## Validity

A sender MUST NOT send a frame that breaks a rule below. A receiver MUST drop such a frame whole and SHOULD count
it by rule; the reference decoder raises `PoseStreamError` with one of these reasons:

| Reason | Rule |
|---|---|
| `short` | Fewer than 56 bytes |
| `magic` | `magic` is not `RB61` |
| `version` | `version` is not 1 (see [Versions](#versions)) |
| `reserved` | `reserved` is not 0 |
| `body_count` | `body_count` is 0, above 2337, or not the count the receiver expects |
| `size` | The frame is not exactly `56 + 28·N` bytes |
| `layout` | `layout_id` is not the expected one |
| `sim_time` | `sim_time` is NaN, infinite or negative |
| `non_finite` | A pose value is NaN or infinite |
| `quaternion` | A quaternion norm is outside 1 ± 1e-3 |

## Versions

The version byte is the contract's major version: a reader of version 1 MUST refuse every other version and say
which version it read and which it supports. Version 1 has a fixed layout, so it has no minor versions; any
change of a field, its unit, its order or the header size is a new version
([contract version policy](../decisions.md#contract-version-policy)). `reserved` stays 0 in version 1.

A pre-release format of the stream had no version byte (the layout id followed the magic directly). It is not
version 1, and a version 1 reader rejects its frames.

## Example

Frame of one body at `(1, 2, 3)` m with the identity orientation, epoch 1, step 7, 0.014 s, layout of session
`example` with the body `/World/RBY1/base`, as the codec writes it:

```python
from rby1_sim.common.pose_stream import PoseFrame, decode, encode, layout_id

layout = layout_id("example", ["/World/RBY1/base"])
frame = PoseFrame(layout, epoch=1, sequence=7, monotonic_ns=1_000_000, sim_time=0.014,
                  poses=[[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]])
datagram = encode(frame)            # 84 bytes
assert decode(datagram, layout_id=layout, body_count=1).sequence == 7
```

A receiver keeps the rule of [Order and loss](#order-and-loss) with `FrameOrder`: `FrameOrder(layout).accept(frame)`
says whether to use a decoded frame, and `use_layout(new_layout)` resets it when the receiver accepts a new layout.

The physics loop uses `PoseFrameEncoder`, which writes into a buffer allocated once and returns a read-only view
of it, so publishing a step allocates no frame buffer.
