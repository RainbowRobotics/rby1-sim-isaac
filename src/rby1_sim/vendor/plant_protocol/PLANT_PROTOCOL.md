# RB-Y1 plant protocol v1.0

| | |
|---|---|
| Contract | `rby1.sim.plant_protocol` 1.0 (contract index of the decision register, DEC-20) |
| Owner | Core (private repository). This directory is the single source. It is installed in simulator images as `<exe_dir>/sim/protocol/` (`/opt/rby1/core/app/sim/protocol/`, DEC-10). The sim repository vendors a snapshot and CI checks that the two match. |
| Status | **Approved, v1, 2026-12-19.** Binding. The project owner approved this spec, including the section 16 proposals, in place of the two sign-offs (DEC-66 as amended). |
| Files | `PLANT_PROTOCOL.md` (this spec), `plant_protocol_v1_vectors.json` (hex vectors), `plant_protocol.py` (reference codec, stdlib only, P2.14), `validate_vectors.py` (offline checker, stdlib only), `generate_vectors.py` (draft encoder that wrote the vectors). These five files ship. |
| Evidence | Public sources (rby1-sdk, sim repository) are cited inline as `file:line`. Core-internal sources are cited as `[Cnn]`/`[Pnn]` tags only; their `file:line` table lives in the Core repository at `sim/PLANT_PROTOCOL_PROVENANCE.md`, outside this directory, so it is neither installed nor vendored (**S0.02 proposal**, [section 16](#16-s002-proposals-to-confirm) #12). |
| Decisions | DEC-03, DEC-05, DEC-06, DEC-07, DEC-08, DEC-20, DEC-30, DEC-31, DEC-52, DEC-57 |
| Implemented by | Core: P2.14 (codec), P2.15 (torque mode, auto), P2.16 (epoch, duplicates), P2.17 (liveness, REJECT). Plant: P3.01 (link), P3.02 (torque plant, safety bound). Tests: P2.19, P3.01. |

**Approval (DEC-66).** The project owner approved v1 on 2026-12-19 and waived the separate Core and plant sign-offs. Changes to v1 go through the decision register.

| Side | Task | Signed by | Date | Remarks |
|---|---|---|---|---|
| Core | P2.14 | project owner (approval, sign-off waived) | 2026-12-19 | — |
| Plant | P3.01 | project owner (approval, sign-off waived) | 2026-12-19 | — |

Keywords MUST, MUST NOT, SHOULD and MAY are used as in RFC 2119. Items marked
**(S0.02 proposal)** are choices this spec makes where the plan and the register
are silent. They became binding with the 2026-12-19 approval. [Section 16](#16-s002-proposals-to-confirm) lists them.

---

## 1. Scope and roles

The plant protocol connects Core in `isaac` mode with a physics plant: the Isaac
Sim task, the Python MuJoCo plant, or a test mock. Core runs the control manager
and, in torque mode, the virtual joint driver. The plant integrates physics only.

The protocol has two kinds of UDP datagrams:

- **RT packets**: the existing rby1-sdk real-time packets
  (`rby1-sdk/include/rby1-sdk/net/real_time_control_protocol.h:38-42`). Their
  byte layout does not change. Torque mode only gives some fields a new meaning
  ([section 6](#6-rt-packets)).
- **Control datagrams**: new, with magic `RBYS`: HELLO, ACK, REJECT, PAUSE and
  RESUME ([section 5](#5-control-datagrams-rbys)).

Core works in one of two **modes** per process:

| Mode | Plant | Servo | What Core sends |
|---|---|---|---|
| `legacy` | 4bb8828 or P1 plant (Python PD in the plant) | plant | Byte-identical to b76a5ce: target, feedback gain, feedforward [C14] |
| `torque` | P3 torque plant | Core virtual driver | `mode = 0`, `target = 0`, `fbg = 0`, `ff = τ_drive + τ_fric` (P2.15, DEC-03) |

Out of scope: the gripper bridge (UDP 5007/5008, `config.py:43-44` in the sim
repository), the gRPC SDK API, and the pose stream (`RB61`, P5.02).

## 2. Conventions

- **Byte order.** Every multi-byte integer and every float is little-endian.
  The SDK writes RT fields with `memcpy` in host order
  (`real_time_control_protocol.cpp:25,61`). All supported targets (amd64, arm64)
  are little-endian, and the 4bb8828 Python codec packs with `<`
  [P01]. Big-endian hosts are not supported.
- **Floats** are IEEE-754 binary64. Receivers MUST NOT normalise them: NaN
  payloads, ±inf and −0.0 travel bit for bit (validation is a separate step,
  [section 11](#11-safety-bound-and-plant-fault)).
- **CRC.** CRC-8/NRSC-5: polynomial 0x31, init 0xFF, no reflection, xorout 0x00,
  check value `crc8("123456789") = 0xF7`. This is the SDK `kCRC8Table` and
  `CalculateCRC8` (`real_time_control_protocol.h:12-36`), so both packet kinds
  share one implementation.
- **One message per datagram.** A datagram holds exactly one RT packet or one
  control datagram, with nothing before or after it. New receivers decode each
  datagram on its own and drop it if its length is not exactly what the framing
  says. (b76a5ce already behaves this way in practice: its scanner consumes the
  whole receive buffer on every call [C06].)
- **Size.** No datagram is longer than 4096 bytes, the receive buffer of both
  sides ([C01], `rby1_udp_bridge.py:84`). The largest v1
  datagram is the Model M RT state packet, 874 bytes.
- **Text fields** are printable ASCII (0x20–0x7E), padded with NUL to the field
  width. After the first NUL every byte MUST be NUL. They are not
  NUL-terminated when the text fills the field.
- **Reserved** fields and bits MUST be sent as 0. In protocol 1.0 a receiver
  MUST treat a non-zero reserved field as a protocol error (strict parsing,
  register "Contract version policy").
- **Joint order** is Core `RobotModel::kRobotJointNames`
  (`rby1-sdk/include/rby1-sdk/model.h:31-35` for A, `:94-98` for M). The plant
  maps its own joint indices to this order (`rby1_task.py:896`,
  `cpp_joint_names`).
- **Units.** Position rad (wheels: multi-turn, unwrapped by the plant,
  `rby1_task.py:739-764`), velocity rad/s, current A, torque N·m, time s,
  timestep ns.

## 3. Transport, ports and bind addresses

| Socket | Owner | Direction | Default | Carries |
|---|---|---|---|---|
| State socket | Core binds | plant → Core | UDP 5005 [C01] | RT state packets, HELLO, PAUSE, RESUME |
| Command socket | plant binds | Core → plant | UDP 5006 [C01] | RT command packets, ACK, REJECT |

- **ACK and REJECT go out on the command socket**, to the configured command
  peer, not to the source address of the HELLO. Core's sender is a fixed-peer
  UDP client [C02]. An ACK that arrives therefore also
  proves that Core can reach the plant's command port.
- **Core state-socket bind address (DEC-57, P2.06).** Core binds the state
  socket on `127.0.0.1` by default (b76a5ce binds `INADDR_ANY`,
  [C03]). `--plant-bind ADDR` sets another address. If
  `--plant-bind` is absent and `--plant-host` is not a loopback address, Core
  binds `0.0.0.0`. Container and remote-plant setups pass `--plant-bind 0.0.0.0`
  explicitly (the `rby1-sim` CLI does this, P4.08/P4.09). This stops other hosts
  on the network from injecting state packets. It does not stop `app_main isaac`
  from running.
- **`--plant-host`** is only the peer that RT commands, ACK and REJECT are sent
  to (b76a5ce hard-codes `127.0.0.1` [C11]).
  It is never used as a bind address.
- **Ports** come from `--state-port` and `--cmd-port` (P2.06). Harnesses use the
  port allocation of DEC-18, never 5005–5008.
- **Plant command-socket bind address.** The 4bb8828 plant binds `0.0.0.0`
  (`rby1_udp_bridge.py:57`). A P3 plant SHOULD bind `127.0.0.1` by default and
  bind other addresses only when told to (**S0.02 proposal**, mirrors DEC-57).
- One Core serves one plant. A Core state port receives from at most one plant
  process at a time (DEC-18 port locks).
- Senders use unconnected sockets (`sendto`) and ignore `ECONNREFUSED`: before
  the peer binds its port, the kernel answers datagrams with ICMP port
  unreachable, which is normal during start-up in any order.

## 4. Dispatch

A receiver classifies each datagram by its first bytes:

| First bytes | Kind | Handling |
|---|---|---|
| `24 24` | RT packet | [Section 6](#6-rt-packets) |
| `52 42 59 53` (`RBYS`) | Control datagram | [Section 5](#5-control-datagrams-rbys) |
| anything else | — | Drop, count, warn at most once per second |

A control datagram is dropped silently (counted, warned at 1 Hz) and never
answered, because its identity fields cannot be trusted, when:

- its length is not `11 + body_len` (inconsistent framing), or
- its CRC is wrong, or
- its `body_len` is below 12, so the frozen identity prefix (5.1) cannot be read.

A framing-consistent datagram with a valid CRC and `body_len` ≥ 12 whose
`body_len` is not the size defined for its type and version is a protocol error,
not a framing error: Core answers such a HELLO with `REJECT(PROTO)` (check 3 of
5.4). Every other receiver drops it (counted); only Core ever answers anything.

## 5. Control datagrams (RBYS)

### 5.1 Header (all control datagrams)

| Offset | Size | Type | Field | Value |
|---|---|---|---|---|
| 0 | 4 | bytes | `magic` | `52 42 59 53` (`"RBYS"`) |
| 4 | 1 | u8 | `proto_major` | 1 |
| 5 | 1 | u8 | `proto_minor` | 0 |
| 6 | 1 | u8 | `msg_type` | 0x01 HELLO, 0x02 ACK, 0x03 REJECT, 0x04 PAUSE, 0x05 RESUME |
| 7 | 1 | u8 | `flags` | 0 (reserved) |
| 8 | 2 | u16 | `body_len` | Body length in bytes (excludes header and CRC) |
| 10 | `body_len` | — | body | Per message type |
| 10 + `body_len` | 1 | u8 | `crc` | CRC-8 over bytes `[0, 10 + body_len)` |

Datagram length = `11 + body_len`, exactly.

**Frozen prefix.** In every HELLO, ACK, REJECT, PAUSE and RESUME of every
protocol major version, body bytes 0–11 are `plant_instance_id` (u64) followed
by `epoch` (u32). A Core of any version can therefore answer a HELLO of an
unknown version with `REJECT(PROTO)` addressed to the right plant instance.

### 5.2 HELLO (plant → Core, 0x01, body 108 bytes, datagram 119 bytes)

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 10 | 8 | u64 | `plant_instance_id` | Random, non-zero, chosen once per plant process |
| 18 | 4 | u32 | `epoch` | Starts at 1, +1 on every plant reset and every relink ([section 9](#9-link-state-machines)) |
| 22 | 4 | u32 | `dt_ns` | Physics step. 2 000 000 for all current models (`model.h:72,108`, `config.py:19-24`) |
| 26 | 4 | u32 | `capabilities` | Bit 0 `TORQUE_PLANT` (MUST be 1). Bit 1 `ENGINE_FRICTION` (the plant can apply engine friction from the control JSON). Bits 2–31 reserved |
| 30 | 1 | u8 | `dof` | Number of joints in RT packets (24 A, 26 M) |
| 31 | 1 | u8 | `model_version_major` | 1 for v1.3 |
| 32 | 1 | u8 | `model_version_minor` | 3 for v1.3 |
| 33 | 4 | ascii | `robot` | SDK model name: `A`, `M`, `UB` (`model.h:20,90,120` `kModelName`) |
| 37 | 1 | u8 | `reserved0` | 0 |
| 38 | 32 | bytes | `joint_names_sha256` | SHA-256 of the joint names in Core order, joined with `\n` (0x0A), ASCII, no trailing newline |
| 70 | 32 | bytes | `control_json_sha256` | SHA-256 of the control JSON the plant loaded, or all zero if it loaded none |
| 102 | 16 | ascii | `plant_kind` | Free label for logs: `isaac`, `mujoco`, `mock`, … |
| 118 | 1 | u8 | `crc` | |

Joint list digests (also in the vector file):

| Robot | DoF | `joint_names_sha256` |
|---|---|---|
| A | 24 | `636ff80bb89679850848843d11e3fb1e25d0a073037e5f0158b29bc9a0abe3ec` |
| M | 26 | `f19d2c4bfeb4844fa7ca58f2a474a9cc99ad6346b5b3f2a9ee97e83adaec3f44` |
| UB | 18 | `98f9c8b79b4cb59c417f2858f5c7fa527f2fbe822470e0069d74c148d505579a` (UB has no `isaac` mode today, DEC-58) |

The plant claims the model version it is configured for. Core derives its own
from `ROBOT_MODEL_VERSION` (`"v1.3"`, `"v1.0"` when empty; [C16]). That rule
exists for A and M only: the UB build defines no model-version macro [C16]. A
UB Core, should it ever get an `isaac` mode (DEC-58), compares against 1.0,
matching the register's `ub_1.0.json` control file name, and P2.14 MUST define
that value explicitly rather than read a missing macro.

### 5.3 ACK (Core → plant, 0x02, body 76 bytes, datagram 87 bytes)

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 10 | 8 | u64 | `plant_instance_id` | Echo of the HELLO |
| 18 | 4 | u32 | `epoch` | Echo of the HELLO |
| 22 | 8 | u64 | `core_instance_id` | Random, non-zero, chosen once per Core process. A new value in a later ACK means Core restarted |
| 30 | 1 | u8 | `mode` | 1 = torque. 0 is reserved (legacy mode never sends ACK) |
| 31 | 1 | u8 | `servo_model` | 0 `v1`, 1 `firmware` (DEC-29) |
| 32 | 1 | u8 | `friction_model` | 0 `engine`, 1 `torque`, 2 `none` (DEC-03) |
| 33 | 1 | u8 | `observation_current` | 0 `firmware`, 1 `ideal` (DEC-30) |
| 34 | 1 | u8 | `protection_enabled` | 0 or 1 (DEC-31) |
| 35 | 3 | bytes | `reserved0` | 0 |
| 38 | 32 | bytes | `control_json_sha256` | SHA-256 of the control JSON Core loaded, after overrides |
| 70 | 16 | ascii | `core_version` | Core `RBY1_VERSION` [C17], for example `0.13.0` |
| 86 | 1 | u8 | `crc` | |

The plant MUST configure engine friction from `friction_model`: with `engine`
it applies the JSON coefficients in the engine, with `torque` and `none` it sets
engine joint friction to zero (DEC-03, friction enum of the register). If it
cannot, it exits 4. If both control JSON digests are non-zero and differ, both
sides log a warning with both digests and go on. This is not a reject reason.

### 5.4 REJECT (Core → plant, 0x03, body 140 bytes, datagram 151 bytes)

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 10 | 8 | u64 | `plant_instance_id` | Echo of the HELLO (frozen prefix) |
| 18 | 4 | u32 | `epoch` | Echo of the HELLO (frozen prefix) |
| 22 | 1 | u8 | `reason` | 1 `MODEL`, 2 `VERSION`, 3 `DOF`, 4 `JOINTS`, 5 `DT`, 6 `PROTO` (register enumerations) |
| 23 | 1 | u8 | `core_proto_major` | Protocol version Core speaks |
| 24 | 1 | u8 | `core_proto_minor` | |
| 25 | 1 | u8 | `expected_dof` | Core values, filled in whatever the reason |
| 26 | 1 | u8 | `expected_model_version_major` | |
| 27 | 1 | u8 | `expected_model_version_minor` | |
| 28 | 4 | ascii | `expected_robot` | |
| 32 | 2 | bytes | `reserved0` | 0 |
| 34 | 4 | u32 | `expected_dt_ns` | |
| 38 | 32 | bytes | `expected_joint_names_sha256` | |
| 70 | 16 | ascii | `core_version` | |
| 86 | 64 | ascii | `detail` | Canonical text of the cause, table below |
| 150 | 1 | u8 | `crc` | |

Core checks a HELLO in this order and rejects with the first failure:

| # | Check | Reason | Canonical `detail` |
|---|---|---|---|
| 1 | `proto_major` = Core major | `PROTO` | `protocol major version mismatch` |
| 2 | `proto_minor` ≤ Core minor | `PROTO` | `protocol minor version newer than core` |
| 3 | `flags`, `reserved0` are 0, `body_len` = 108 | `PROTO` | `reserved field not zero` (also for a wrong `body_len` ≥ 12 with consistent framing and a valid CRC; `body_len` < 12 is dropped, section 4) |
| 4 | no capability bit above bit 1 | `PROTO` | `unknown capability bit` |
| 5 | `TORQUE_PLANT` set | `PROTO` | `torque plant capability missing` |
| 6 | Core mode is not `legacy` (forced or latched) | `PROTO` | `core runs legacy plant protocol` |
| 7 | `robot` = Core model | `MODEL` | `robot model mismatch` |
| 8 | model version = Core model version | `VERSION` | `model version mismatch` |
| 9 | `dof` = `kRobotDOF` | `DOF` | `dof mismatch` |
| 10 | `joint_names_sha256` = Core digest | `JOINTS` | `joint name list mismatch` |
| 11 | `dt_ns` = Core control period in ns | `DT` | `timestep mismatch` |
| 12 | `ENGINE_FRICTION` set if Core `friction_model` = `engine` | `PROTO` | `engine friction capability missing` |

So a Model A plant against a Model M Core gets `MODEL`, not `DOF`. A plant that
supports several minor versions MAY send a new HELLO with a lower
`proto_minor` after a `REJECT(PROTO)` that names a lower Core minor, within the
REJECT linger time ([section 10](#10-lockstep-timing)).

### 5.5 PAUSE and RESUME (plant → Core, 0x04 and 0x05, body 16 bytes, datagram 27 bytes)

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 10 | 8 | u64 | `plant_instance_id` | Current link |
| 18 | 4 | u32 | `epoch` | Current link |
| 22 | 4 | u32 | `seq` | Counter shared by PAUSE and RESUME within a link, starting at 1. A resent PAUSE keeps its `seq` |
| 26 | 1 | u8 | `crc` | |

Core ignores PAUSE and RESUME that do not match the current link, and any with
a `seq` lower than the last one it accepted. Core never answers them.

## 6. RT packets

### 6.1 Layout (unchanged)

The layouts are those of the SDK (`real_time_control_protocol.h:38-42`,
builders `real_time_control_protocol.cpp:5-88`). `len` counts the bytes after
the `len` field, through the footer, so a datagram is `4 + len` bytes.

**State packet (plant → Core)**, `len = 12 + 33·N`, datagram `16 + 33·N`
(874 bytes for M, 808 for A):

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | `24 24` |
| 2 | 2 | `len` (u16) |
| 4 | 1 | `N` (u8) |
| 5 | 8 | `t` (f64) |
| 13 | N | `R[N]` (u8) |
| 13 + N | 8N | `P[N]` position (f64) |
| 13 + 9N | 8N | `V[N]` velocity (f64) |
| 13 + 17N | 8N | `C[N]` current (f64) |
| 13 + 25N | 8N | `T[N]` torque (f64) |
| 13 + 33N | 1 | CRC-8 over bytes `[0, 13 + 33N)` |
| 14 + 33N | 2 | `25 25` |

**Command packet (Core → plant)**, `len = 5 + 21·N`, datagram `9 + 21·N`
(555 bytes for M, 513 for A):

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | `24 24` |
| 2 | 2 | `len` (u16) |
| 4 | 1 | `N` (u8) |
| 5 | N | `Mode[N]` (u8) |
| 5 + N | 8N | `Target[N]` (f64) |
| 5 + 9N | 4N | `FBG[N]` (u32) |
| 5 + 13N | 8N | `FF[N]` (f64) |
| 5 + 21N | 1 | `Finished` (u8) |
| 6 + 21N | 1 | CRC-8 over bytes `[0, 6 + 21N)` |
| 7 + 21N | 2 | `25 25` |

New receivers MUST check, per datagram: header, `len` against the datagram
length, footer, CRC, and `N` against `kRobotDOF`. The 4bb8828 plant also accepts
an optional `KP[N] KD[N]` tail [P05]. Core never sends it
and v1 plants MUST NOT rely on it.

### 6.2 `R` byte

| Mode | Plant sends | Core uses it |
|---|---|---|
| legacy | 0 or 1 (4bb8828 always 1: `rby1_task.py:909`, packed as u8 [P02]) | Stored, never used: `fet_` is written [C08] but joint state uses Core's own servo flags [C12] |
| torque | Plant joint status bits, below | Yes: mode detection ([section 8](#8-mode-selection)) and plant faults ([section 11](#11-safety-bound-and-plant-fault)) |

Torque-mode `R` bits (**S0.02 proposal**):

| Bit | Name | Meaning |
|---|---|---|
| 0 | `READY` | 1: the joint exists in the plant and takes commands |
| 1 | `BOUND` | The command for this joint broke its safety bound ([section 11](#11-safety-bound-and-plant-fault)) |
| 2 | `NONFINITE` | The command for this joint was NaN or ±inf |
| 3–6 | — | Reserved, 0 |
| 7 | `TORQUE_MARK` | Always 1 in torque mode |

A normal torque-mode joint therefore reads `0x81`. A packet is
*torque-marked* if every `R` byte has bit 7 set, *legacy-marked* if every `R`
byte is 0 or 1, and malformed otherwise (dropped). This lets a restarted Core
tell a torque plant that is still running from a legacy plant before any HELLO
arrives ([section 8](#8-mode-selection)). Legacy-mode plants (4bb8828, P1) MUST
send `R` ∈ {0, 1}.

### 6.3 `Finished` byte: `tick_echo` in torque mode

In legacy mode Core always sends 0 [C14]. In
torque mode the byte carries `tick_echo = k mod 256`, where `k` is the
zero-based index, within the current epoch, of the state packet this command
answers (state 0 after the ACK has `k = 0`). The plant accepts a command only if
its `tick_echo` equals the index of the state it is waiting on, and drops other
commands (counted). Without it, a command resent for a duplicate state would be
taken as the next tick's command and shift the lockstep by one step for good
([section 10.3](#103-duplicates-and-t)). (**S0.02 proposal**; the plan fixes
mode, target, fbg and ff but not this byte.)

`tick_echo` is the index of the state being answered, not of the next one.
Within a link the first non-duplicate state after the ACK is index 0; Core
answers it with `tick_echo` 0 and only then increments its counter. Wrap-around
at 256 is harmless because the plant never has more than one state outstanding.

### 6.4 Codec note: the SDK functions cannot carry torque-mode bytes

The rby1-sdk builders and parsers take `bool` for `R`, `Mode` and `Finished`
(`real_time_control_protocol.h:48-52,61-65`): `BuildRobotStateRTPacket` writes
0/1 for `R`, `BuildRobotCommandRTPacket` writes 0/1 for `Finished`, and
`ParseRobotStateRTProtocol` maps `R` to `byte == 1`
(`real_time_control_protocol.cpp:152`), so `0x81` reads as `false`. b76a5ce
Core parses state through exactly that function [C08]. Core and plant codecs
therefore MUST read and write the `R`, `Mode` and `Finished` bytes raw (P2.14).
They MAY reuse the SDK framing, `ValidateRTProtocol` and `CalculateCRC8`, and
the f64/u32 arrays, whose layout is unchanged. The vector cross-check of S0.02
built the RT vectors with the SDK builders and then patched the `R` and
`Finished` bytes and the CRC; it confirms the SDK layout, not that the SDK API
can produce torque-mode packets.

## 7. Field semantics

### 7.1 State packet

| Field | Plant sends in torque mode | Core uses in torque mode | Core uses in legacy mode (as b76a5ce) |
|---|---|---|---|
| `t` | Sim time of the sample [s], strictly increasing in an epoch, 2 ms apart. The 4bb8828 plant sends `pre_step` time + `physics_dt` (`rby1_task.py:601`) | Duplicate and order checks ([10.3](#103-duplicates-and-t)) | Ignored: parsed, then unused [C08] |
| `R` | Status bits ([6.2](#62-r-byte)) | Mode marker, plant faults | Ignored |
| `P` | Joint position [rad], wheels unwrapped | **Yes, the only physical input** | Joint position |
| `V` | Raw 1-step difference [rad/s] (P3.02), informative | **Not used.** Core estimates every joint velocity from `P` (DEC-34, P2.22b) | Used for the joints whose robot drive reports a velocity itself (wheels, Dynamixel heads); the body joints and the RBMotor heads (A v1.2, M v1.2/v1.3) are overwritten by Core's 5-sample estimator, the robot HAL's set (DEC-34; b76a5ce kept the plant's value for every head) [C13] |
| `C` | 0.0 (Isaac exposes no motor current, `rby1_task.py:612`) | **Not used** | Reported as is |
| `T` | Torque the plant applied in the step that produced this sample, `ff` after the safety check [N·m], informative | **Not used** | Reported as is (4bb8828 sends its clipped PD torque, `rby1_task.py:683,737`) |

### 7.2 What Core reports through the SDK

`JointState.current` and `JointState.torque` (and `RobotState.current/torque`):

| Mode | `observation.current` | current [A] | torque [N·m] |
|---|---|---|---|
| torque | `firmware` (default) | P2.11b observation model: τ_drive → board `±MAX_CUR` clamp → ADC saturation → mA truncation → 5-tap average → transmit conversion → `digit / amp2current` | `current × Kt·N`, the Core path of the robot |
| torque | `ideal` | Previous tick's τ_drive / (Kt·N), no clamp, truncation or filter | Previous tick's τ_drive |
| torque | either | 0 with power off, servo off or a latched trip (DEC-30) | 0 in the same states |
| legacy | — | Plant `C`, unchanged [C12] | Plant `T`, unchanged [C12] |

τ_drive excludes friction (DEC-03). Kt and N come from the shared constant
header of P2.11b, which also defines the values for joints that only have the
ideal path (wheels, Dynamixel heads).

### 7.3 Command packet in torque mode

| Field | Value | Plant handling |
|---|---|---|
| `Mode[i]` | 0 for every joint, wheels included (control type +1 in the Core table [C14]) | Ignored; logged once if not 0 |
| `Target[i]` | +0.0 | Ignored; logged once if not 0 |
| `FBG[i]` | 0 | **MUST be 0.** Any other value means the peer is a legacy Core: the plant stops and exits 4 (second guard of DEC-05) |
| `FF[i]` | τ_drive + τ_fric [N·m] | Applied as the joint effort for one step, without clipping, after the safety check ([section 11](#11-safety-bound-and-plant-fault)) |
| `Finished` | `tick_echo` ([6.3](#63-finished-byte-tick_echo-in-torque-mode)) | Matched against the awaited state index |

### 7.4 Protection status (Core side, not on the wire)

The plant protocol carries no Core protection state. Protection runs in the
Core virtual driver (DEC-31, P2.11c) and shows in the SDK `JointState`:

- `motor_state` uses the bit positions of the robot's RBMotor status word
  [C18]: bit 0 FET, 1 RUN, 2 INIT,
  8 JAM, 9 CUR, 10 BIG, 11 INP. P2.11c sets FET/RUN/INIT from the servo state
  and latches JAM/CUR/BIG/INP on a trip. Other bits stay 0. On the robot
  ServoOn refuses while JAM/CUR/BIG/INP is set
  [C19].
- right_arm_6 and left_arm_6 on the wrist-end board report bits 6 and 7 as 0
  (DEC-52).
- A trip raises a Core MajorFault. Recovery is PowerOff → PowerOn → ServoOn →
  ResetFault, as on the robot. In torque mode the plant sees only the resulting
  torques: the brake model hold, or zero torque for right_arm_6/left_arm_6 on
  the wrist-end board (DEC-51).

P2.11c owns these rules. This section only records that they do not touch the
wire format. The plant's own fault bits are the `R` bits of
[section 6.2](#62-r-byte).

## 8. Mode selection

`--plant-protocol auto|legacy|torque`, default `auto` (DEC-05). Core decides once
per process and latches the result.

| Core setting | First relevant datagram | Result |
|---|---|---|
| `auto` | Valid HELLO that passes [5.4](#54-reject-core--plant-0x03-body-140-bytes-datagram-151-bytes) | Latch **torque**, send ACK |
| `auto` | HELLO that fails a check | Send REJECT. Stay undecided; exit 4 after the linger time |
| `auto` | Legacy-marked RT state | Latch **legacy**. Print one warning that names the plant protocol and the release that changes the default to `torque`. Process the packet as b76a5ce |
| `auto` | Torque-marked RT state | Drop, stay undecided, warn at 1 Hz. This is a torque plant whose link was lost (Core restarted); it relinks with a HELLO |
| `legacy` | RT state | As b76a5ce |
| `legacy` | HELLO | `REJECT(PROTO, "core runs legacy plant protocol")`; Core keeps running |
| `torque` | HELLO | As `auto` |
| `torque` | RT state before a link | Drop, warn at 1 Hz naming `--plant-protocol auto` and `legacy`. If only legacy-marked state arrives for 10 s and no HELLO, exit 4. Torque-marked state: wait without limit (DEC-07 open point, **S0.02 proposal**) |

After latching:

- **legacy**: a later HELLO gets `REJECT(PROTO, "core runs legacy plant
  protocol")`; Core keeps running. Packets stay byte-identical; no liveness and
  no `t` checks (compatibility matrix).
- **torque**: legacy-marked RT state is dropped with a 1 Hz warning; after 10 s
  of only legacy-marked state Core exits 4.

Core never sends a control datagram except as the answer to a HELLO, so a
legacy plant never receives one.

## 9. Link state machines

A **link** is the pair (`plant_instance_id`, `epoch`) of the last HELLO Core
acknowledged.

### 9.1 Plant

| State | Sends | Leaves on |
|---|---|---|
| `LINK` | HELLO every `T_RESEND`, nothing else. Does not step physics. Drops RT commands. | Matching ACK → `START`. Matching REJECT → exit 4. No ACK: keep waiting without limit and print a hint after `T_LINK_HINT`, then every 10 s. This holds for the first link always (any start order works) and for relinks with `--core-restart-ok` (default; see below) |
| `START` | State 0 (current physics state, `k = 0`, no step before it), resent byte-identical every `T_RESEND` | Command with `tick_echo` 0 → apply, step, send state 1 → `RUN` |
| `RUN` | After each step, state `k`. While waiting for command `k`, resend state `k` byte-identical every `T_RESEND` | Matching command → apply, step, `k+1`. GUI pause → `PAUSED`. No valid RT command at all for `T_RELINK` → `LINK` with `epoch+1`. Bound violation → `FAULT`. World reset → `LINK` with `epoch+1` |
| `PAUSED` | PAUSE once, then again every `T_PAUSE_KEEPALIVE` with the same `seq`. No stepping | GUI resume → RESUME, back to `RUN` (resend state `k` if still waiting) |
| `FAULT` | State `k` with fault bits, every `T_RESEND`. No stepping. Commands are read and ignored | World reset (P3.10) → `LINK` with `epoch+1`, or exit |

- Physics never steps without a new command (DEC-07). The 4bb8828 plant steps
  before the first command (`rby1_task.py:491-499`) and waits without limit
  after it (`_command_wait_timeout = None`, `rby1_task.py:329`); v1 plants do
  neither.
- An ACK or REJECT matches if its `plant_instance_id` and `epoch` equal the
  current HELLO. The plant ignores all others (duplicates, stale ones, ones
  meant for another plant).
- On a relink the ACK's `core_instance_id` tells whether Core restarted; the
  plant logs it.
- With `--core-restart-ok` (default, P3.01) a relink waits for the ACK without
  limit and prints a hint every 10 s. Without it the plant exits 5 when a relink
  gets no ACK within `T_PLANT_LOST`.

### 9.2 Core (torque mode)

| Event | Action |
|---|---|
| HELLO passes, no link yet, or new `plant_instance_id`, or same instance with higher `epoch` | New link. Run the Reset hook once (driver, velocity estimators, inactive hold, observation filter state; P2.16, DEC-06). `k = 0` (index of the next new state). No last `t` and no cached command: the first state after the link is always new. Send ACK |
| HELLO identical to the current link | Send the same ACK again. No reset |
| HELLO, same instance, lower `epoch` | Drop (stale), warn |
| RT state, link exists | Rules of [section 10.3](#103-duplicates-and-t) |
| RT state before ACK (no link) | Drop ([section 8](#8-mode-selection)) |

The first observed `P` after a Reset fills the driver delay ring (DEC-06). A new
plant instance takes over the link without delay, because one state port serves
one plant ([section 3](#3-transport-ports-and-bind-addresses)).

### 9.3 Sequences

Start-up (any start order, P2.19(e)):

```text
plant                                   Core
  | HELLO(id, e=1)  ------------------>  |   (repeated every 20 ms until ACK;
  | HELLO(id, e=1)  ------------------>  |    Core may not be up yet)
  |  <------------------  ACK(id, 1)     |   latch torque, Reset hook, k = 0
  | STATE k=0 (no step)  ------------->  |   tick
  |  <---------  CMD tick_echo=0         |
  | apply ff, step                       |
  | STATE k=1  ----------------------->  |   tick
  |  <---------  CMD tick_echo=1         |
```

Reset (P3.10): `world.reset`, then `HELLO(id, e+1)` until ACK, then state 0 of
the new epoch. `t` may restart from 0; order checks are per epoch.

Core restart (P2.19(f)): the plant resends state `k`; after `T_RELINK` without
a command it sends `HELLO(id, e+1)`. The new Core drops the torque-marked
state packets that arrive first, ACKs the HELLO, runs the Reset hook and fills
the delay ring with the current pose, so the robot holds where it is.

## 10. Lockstep timing

### 10.1 Constants

| Name | Value | Side | Source |
|---|---|---|---|
| `T_RESEND` | 20 ms | plant: HELLO resend before ACK, state resend while waiting, FAULT resend | DEC-05, DEC-07 |
| `T_RELINK` | 1000 ms without any valid RT command (any `tick_echo`), not paused | plant: back to `LINK` with `epoch+1`. A Core that was only stalled then runs the Reset hook | **S0.02 proposal** |
| `T_LINK_HINT` | 2 s, then every 10 s | plant: no ACK yet → print a hint ("no ACK from Core at HOST:PORT yet: Core not started, or a Core image older than plant protocol v1"), keep waiting. No timeout, no exit (DEC-05 'whatever the start order', P2.19(e)) | **S0.02 proposal** |
| `T_PLANT_LOST` | 10 s, `--lockstep-timeout-ms` (default 10000) | Core, torque mode only | DEC-07, P2.06 |
| `T_PAUSE_KEEPALIVE` | 1 s | plant: PAUSE resend while paused | **S0.02 proposal** |
| `T_REJECT_LINGER` | 200 ms | Core: keeps answering HELLO with REJECT, then exits 4 | **S0.02 proposal** |
| Forced-torque legacy wait | 10 s | Core: `--plant-protocol torque` and only legacy-marked state → exit 4 | **S0.02 proposal** (DEC-07 leaves it to S0.02) |
| Legacy DoF mismatch | 10 consecutive packets | Core: exit 4 instead of the b76a5ce warning loop [C07] | P2.17 |

Log warnings that can repeat are limited to 1 Hz.

### 10.2 Liveness

- Core checks liveness in torque mode only (DEC-07). b76a5ce has no timeout at
  all: `select` waits without limit [C04].
- Core is *waiting* from the moment it sends a command until the next
  non-duplicate state. Only waiting time counts. Any valid datagram of the link
  (state, duplicate state, PAUSE, RESUME, HELLO) restarts the count.
- A PAUSE stops the count until RESUME or a new state. A GUI pause may last as
  long as it needs (DEC-07).
- `T_PLANT_LOST` reached → Core logs critical and exits 5 (DEC-08).

### 10.3 Duplicates and `t`

Per link, Core keeps the last processed `t` and the bytes of the last command it
sent. Both start empty when the link is made, so a duplicate exists only after
Core has answered at least one state of the link. For each RT state packet:

| Condition | torque mode | legacy mode |
|---|---|---|
| `t` bit-identical to the last processed `t` | Duplicate: resend the cached command bytes, no tick | Tick as b76a5ce |
| First state of the link (no last `t`), or `t` greater | New sample: tick; the command carries `tick_echo = k mod 256` (`k` = index of this state); then `k ← k+1` | Tick |
| `t` smaller, or NaN | Protocol fault: drop, Core MajorFault, log critical | Log only, tick (plan item C-12) |
| Fault bits set in `R` | Raise MajorFault and name the joints (once per epoch), then apply the rows above | — |

The plant resends byte-identical packets, so `t` alone identifies a duplicate.
Today every valid packet causes a tick [C09].

## 11. Safety bound and plant fault

The plant applies `ff` without clipping (DEC-03), but first checks every joint
(P3.02):

```text
bound_i = torque_limit_i + fc_i + fv_i * v_max_i,   v_max_i = 1.5 * URDF velocity limit_i
fault if  !isfinite(ff_i)  or  |ff_i| > bound_i
```

`torque_limit`, `fc` (Coulomb) and `fv` (viscous) come from the control JSON
(P2.07). A joint without friction coefficients uses 0. The engine's own effort
limit MUST be at least `bound_i` (P3.02, PhysX `maxForce`), so the engine never
clips silently as the 4bb8828 plant does (`rby1_task.py:683`).

On a fault (**S0.02 proposal**) the plant:

1. does not apply that command and does not step;
2. sets `BOUND` or `NONFINITE` in the `R` byte of each offending joint and
   resends state `k` with the same `t` every `T_RESEND` (`FAULT` state);
3. prints the joint name, the value and the bound;
4. stays in `FAULT` until a reset (`epoch+1`) or exit.

Core raises a MajorFault when it sees the bits ([10.3](#103-duplicates-and-t)).
Recovery is `rby1-sim reset` (P3.10: Core power off and on, plant `epoch+1`).

## 12. Errors and exit codes

All codes follow DEC-08.

| Situation | Side | Code |
|---|---|---|
| Normal shutdown | both | 0 |
| Unknown flag, bad `--plant-protocol` value | both | 2 |
| Port in use, bad control JSON | both | 3 |
| HELLO rejected while Core is undecided (`auto`) or in `torque` without a link | Core | 4 after `T_REJECT_LINGER` |
| HELLO rejected while Core has a link | Core | No exit: REJECT, the link stays |
| `legacy` Core (forced or latched) receives a HELLO | Core | No exit: `REJECT(PROTO)`, Core keeps serving its legacy plant |
| REJECT received (matching) | plant | 4, message names the reason and the Core values |
| No ACK (first link or relink with `--core-restart-ok`) | plant | No exit: waits, hints every 10 s |
| `FBG ≠ 0` in a command | plant | 4 |
| ACK `friction_model` the plant cannot apply | plant | 4 |
| `--plant-protocol torque`, only legacy-marked state for 10 s | Core | 4 |
| 10 consecutive RT packets with the wrong `N` | Core | 4 |
| Plant lost (`T_PLANT_LOST`) | Core | 5 |
| Relink without ACK and without `--core-restart-ok` | plant | 5 |
| `t` regression, plant fault bits | Core | No exit: MajorFault |
| Malformed datagram | both | No exit: drop, count |

## 13. Compatibility

Compatibility matrix (DEC-05, register):

| Core | Plant | Result | Why it holds |
|---|---|---|---|
| ≤ 0.12.0 | 4bb8828 or P1 | Unchanged | Neither sends RBYS |
| ≤ 0.12.0 | P3 torque plant | No ACK: the plant never steps and keeps printing the `T_LINK_HINT` hint, which names the minimum Core image. It exits 4 only on a real REJECT or `FBG ≠ 0` (second guard, if a legacy Core ever sends a command) | The plant sends only HELLO before ACK. Old Core scans byte by byte for `24 24` [C05]; `RBYS` fails at offset 0, and a false RT packet deeper inside needs a matching footer at the claimed `len`, a matching CRC and `N = kRobotDOF` (about 2⁻⁴⁰ per offset). The vector checker runs the real scanner logic over every vector |
| New | 4bb8828 or P1 | `auto` latches legacy (legacy-marked `R`), byte-identical packets, one warning, no liveness or `t` checks | Core sends RBYS only in answer to HELLO |
| New | New | Torque, any start order; relink after Core restart | HELLO before any state; torque-marked state never latches legacy |

The 4bb8828 plant parser returns `None` for every ACK and REJECT: it checks
`24 24` first [P03], shipped as a compiled module in 0.12.0
images). Its receive thread stops on `ValueError`
(`rby1_udp_bridge.py:248-249`), which only a truncated packet with a valid CRC
can raise [P04]; RBYS datagrams never reach that code.

Rollback is `--plant-protocol legacy` together with a legacy plant (S0.03).

## 14. Versioning

Per the contract version policy (DEC-20):

- The version travels in every control datagram header. RT packets carry none
  and stay as they are.
- **Major** mismatch → `REJECT(PROTO)` (Core) and exit 4 (both). Body bytes 0–11
  are frozen across majors (5.1).
- **Minor** changes are additive only: new message types, new fields appended
  to a body (so `body_len` grows), new capability bits, new enum values.
  A reader at minor *m* accepts minor ≤ *m*; it requires `body_len` to be
  exactly the size defined for the received minor. A HELLO with a newer minor
  is rejected with `REJECT(PROTO)` naming the Core minor; the plant may retry
  at a lower minor.
- **Major bump** for anything else: removing, moving or resizing a field,
  changing a meaning, unit or default, changing the `R` bits or `tick_echo`,
  changing timing constants that the other side relies on.
- A change edits this file, the vectors and the register in one change, in the
  Core repository first, and the sim snapshot follows (register "How to change
  a decision").

## 15. Test vectors

`plant_protocol_v1_vectors.json` holds 41 draft vectors and 29 scenarios:

- every control message type: valid HELLO (M v1.3, A v1.2, epoch 2), HELLOs
  that hit each REJECT check, a framing-consistent wrong `body_len` (REJECT) and
  one below 12 (dropped), framing errors (bad CRC, truncated), ACKs, one REJECT
  per canonical cause, PAUSE, RESUME;
- RT packets: torque-mode state 0 (M and A), torque-mode commands (including
  `tick_echo` wrap at k = 300), a fault state (`BOUND` on right_arm_5), and the
  legacy state and inactive-hold command as b76a5ce and 4bb8828 build them;
- scenarios: a human label and a machine-readable `core_config` (model,
  version, DoF, timestep, joint list, protocol version, `--plant-protocol`,
  friction/servo/observation settings, decided mode, current link), input
  vector, expected reply vector (or none) and expected action. A reply that
  depends on the servo (an RT command after a tick) is described, not fixed.

Each vector has `id`, `kind`, `direction`, `expect`, `length`, `hex`, `fields`
and `notes`. `expect` is one of `valid`; `bad_crc` and `bad_length` (dropped
silently); `reserved_not_zero` and `body_len_mismatch` (protocol errors, which
Core answers with `REJECT(PROTO)` when the datagram is a HELLO, section 4).
`fields` are the values the generator encoded, written by hand per vector, not
a decode of the bytes; RT fields use the names of the 6.1 tables (`R`, `Mode`,
`Finished`, …) and keep those bytes raw. Floats are compared bit for bit.

Check them offline (exit 0 pass, 3 unreadable input, 4 a check failed, 70
internal error; DEC-08):

```sh
python3 sim/protocol/validate_vectors.py [VECTORS_JSON [SPEC_MD]]
```

The checker shares no code with `generate_vectors.py`. It:

- parses the byte tables of this file (5.1–5.5, 6.1), the message type and
  reason codes, the `R` bit table and the 5.4 check order, and requires them to
  equal the layouts it decodes with, so a spec edit without a code edit (or the
  reverse) fails;
- recomputes every CRC and length, decodes every field and compares it with the
  recorded values, requires canonical (reason, detail) pairs in every REJECT and
  torque- or legacy-marked `R` in every state packet;
- runs the Core ≤ 0.12.0 scanner logic and the 4bb8828 parser guards over every
  control vector;
- evaluates every HELLO scenario on its own (5.4 order, 9.2 link rules) against
  `core_config` and requires the reply to match: drop, ACK or
  REJECT(reason, detail), the echoed (`plant_instance_id`, `epoch`), REJECT
  `expected_*` and ACK settings equal to that Core, and the exit behaviour of
  section 12 in the action text;
- requires that no non-HELLO input is answered with a control datagram.

It does not check the servo-dependent parts of RT scenarios (tick and `k`
bookkeeping); P2.16 and P3.01 test those. `generate_vectors.py` rewrites the
file deterministically.

P2.14 MUST reproduce every vector byte for byte with the C++ codec and the
Python reference, and P3.01 with the plant codec. The Python reference is
`plant_protocol.py` in this directory (standard library only); a plant MAY
import it instead of writing its own codec.

## 16. S0.02 proposals to confirm

The plan and the register leave these open. This spec chooses as follows; the
sign-off confirms or changes them, and the register gets a DEC row for each that
stays.

| # | Topic | Choice | Reason |
|---|---|---|---|
| 1 | Command/state association | `tick_echo` in the `Finished` byte (6.3) | Resent commands would otherwise shift the lockstep |
| 2 | Mode marker | Torque-mode `R` bit 7 (6.2) | A restarted Core in `auto` would otherwise latch legacy on a running torque plant |
| 3 | Plant fault signalling | `R` bits 1–2 and `FAULT` state (11) | No new message type, Core sees the fault on the next packet |
| 4 | Relink after Core loss | `T_RELINK` = 1 s, then `epoch+1` | Core restart takes longer; a 1 s Core stall is abnormal in lockstep |
| 5 | No ACK on the first link | Wait without limit, hint after 2 s and every 10 s (`T_LINK_HINT`); exit 4 only on REJECT or `FBG ≠ 0` | DEC-05 allows any start order (Core may start minutes later); a timeout with exit 4 would misreport a Core that has not started as a version mismatch. Harnesses bound the wait themselves |
| 6 | Forced torque before HELLO | Drop; 10 s of legacy-marked state → exit 4 | DEC-07 leaves it to S0.02 |
| 7 | REJECT linger | 200 ms, exit 4 only without a link | The plant receives the REJECT even while it resends HELLO |
| 8 | PAUSE keepalive | 1 s, same `seq` | A lost PAUSE would otherwise cause a false plant-lost |
| 9 | Plant command-socket bind | `127.0.0.1` by default | Mirrors DEC-57 on the plant side |
| 10 | HELLO check order and canonical `detail` texts | 5.4 | Deterministic REJECT bytes for tests |
| 11 | Instance ids | Random u64 per process (plant and Core) | Tells restart from reset; filters stale ACKs |
| 12 | Publication boundary | Core-internal `file:line` evidence moves to `sim/PLANT_PROTOCOL_PROVENANCE.md` (Core repository, outside `sim/protocol/`); the shipped spec cites it by `[Cnn]`/`[Pnn]` tag only | The spec ships in public images and is vendored into the public sim repository with a byte-compare; keeping private paths out of that directory needs no install exclusion and keeps the byte-compare. The alternative, approving publication of the private paths, is the sign-off's call |

---

## Appendix A. Hex excerpts

Excerpts of `plant_protocol_v1_vectors.json`. The JSON file is authoritative.

`hello_m13_e1` (119 bytes, expect `valid`): Model M v1.3 Isaac plant, first link (epoch 1).

```text
0000  52 42 59 53 01 00 01 00 6c 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 80 84 1e 00 03 00 00 00 1a 01
0020  03 4d 00 00 00 00 f1 9d 2c 4b fe b4 84 4f a7 ca
0030  58 f2 a4 74 a9 cc 99 ad 63 46 b5 b3 f2 a9 ee 97
0040  e8 3a da ec 3f 44 4d ed 56 f6 ce a2 5a 28 56 ab
0050  d2 d1 41 44 b5 d3 38 3c 6f b0 c0 f4 50 e9 8e 0e
0060  d3 8e d9 db 0b 8e 69 73 61 61 63 00 00 00 00 00
0070  00 00 00 00 00 00 87
```

`hello_a12_e1` (119 bytes, expect `valid`): Model A v1.2 plant without engine friction, control JSON digest not given (all zero).

```text
0000  52 42 59 53 01 00 01 00 6c 00 88 77 66 55 44 33
0010  22 11 01 00 00 00 80 84 1e 00 01 00 00 00 18 01
0020  02 41 00 00 00 00 63 6f f8 0b b8 96 79 85 08 48
0030  84 3d 11 e3 fb 1e 25 d0 a0 73 03 7e 5f 01 58 b2
0040  9b c9 a0 ab e3 ec 00 00 00 00 00 00 00 00 00 00
0050  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0060  00 00 00 00 00 00 6d 75 6a 6f 63 6f 00 00 00 00
0070  00 00 00 00 00 00 8a
```

`hello_bad_crc` (119 bytes, expect `bad_crc`): CRC byte inverted: dropped silently.

```text
0000  52 42 59 53 01 00 01 00 6c 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 80 84 1e 00 03 00 00 00 1a 01
0020  03 4d 00 00 00 00 f1 9d 2c 4b fe b4 84 4f a7 ca
0030  58 f2 a4 74 a9 cc 99 ad 63 46 b5 b3 f2 a9 ee 97
0040  e8 3a da ec 3f 44 4d ed 56 f6 ce a2 5a 28 56 ab
0050  d2 d1 41 44 b5 d3 38 3c 6f b0 c0 f4 50 e9 8e 0e
0060  d3 8e d9 db 0b 8e 69 73 61 61 63 00 00 00 00 00
0070  00 00 00 00 00 00 78
```

`ack_m13_e1` (87 bytes, expect `valid`): Answer to hello_m13_e1: torque mode, servo v1, friction engine, observation firmware, protection on.

```text
0000  52 42 59 53 01 00 02 00 4c 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 10 32 54 76 98 ba dc fe 01 00
0020  00 00 01 00 00 00 4d ed 56 f6 ce a2 5a 28 56 ab
0030  d2 d1 41 44 b5 d3 38 3c 6f b0 c0 f4 50 e9 8e 0e
0040  d3 8e d9 db 0b 8e 30 2e 31 33 2e 30 00 00 00 00
0050  00 00 00 00 00 00 7c
```

`reject_model` (151 bytes, expect `valid`): Answer of an M v1.3 Core to hello_a12_e1.

```text
0000  52 42 59 53 01 00 03 00 8c 00 88 77 66 55 44 33
0010  22 11 01 00 00 00 01 01 00 1a 01 03 4d 00 00 00
0020  00 00 80 84 1e 00 f1 9d 2c 4b fe b4 84 4f a7 ca
0030  58 f2 a4 74 a9 cc 99 ad 63 46 b5 b3 f2 a9 ee 97
0040  e8 3a da ec 3f 44 30 2e 31 33 2e 30 00 00 00 00
0050  00 00 00 00 00 00 72 6f 62 6f 74 20 6d 6f 64 65
0060  6c 20 6d 69 73 6d 61 74 63 68 00 00 00 00 00 00
0070  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0080  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0090  00 00 00 00 00 00 ea
```

`reject_proto_legacy` (151 bytes, expect `valid`): Answer to hello_m13_e1 from a Core started with --plant-protocol legacy (or latched legacy by auto).

```text
0000  52 42 59 53 01 00 03 00 8c 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 06 01 00 1a 01 03 4d 00 00 00
0020  00 00 80 84 1e 00 f1 9d 2c 4b fe b4 84 4f a7 ca
0030  58 f2 a4 74 a9 cc 99 ad 63 46 b5 b3 f2 a9 ee 97
0040  e8 3a da ec 3f 44 30 2e 31 33 2e 30 00 00 00 00
0050  00 00 00 00 00 00 63 6f 72 65 20 72 75 6e 73 20
0060  6c 65 67 61 63 79 20 70 6c 61 6e 74 20 70 72 6f
0070  74 6f 63 6f 6c 00 00 00 00 00 00 00 00 00 00 00
0080  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0090  00 00 00 00 00 00 63
```

`pause_m13_e1` (27 bytes, expect `valid`): GUI pause. Resent with the same seq about every 1 s while paused.

```text
0000  52 42 59 53 01 00 04 00 10 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 01 00 00 00 1e
```

`resume_m13_e1` (27 bytes, expect `valid`): GUI resume.

```text
0000  52 42 59 53 01 00 05 00 10 00 ef cd ab 89 67 45
0010  23 01 01 00 00 00 02 00 00 00 85
```

`rt_command_torque_m_k0` (555 bytes): first 32 and last 8 bytes. Torque mode command answering state k = 0: mode 0, target 0, fbg 0, ff = tau_drive + tau_fric, tick_echo 0.

```text
0000  24 24 27 02 1a 00 00 00 00 00 00 00 00 00 00 00
0010  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
....
0223  00 00 08 40 00 1e 25 25
```

`rt_state_torque_m_k0` (874 bytes): first 32 and last 8 bytes. Torque mode state0 after ACK: R = 0x81, current 0, torque echo 0 (nothing applied yet).

```text
0000  24 24 66 03 1a 00 00 00 00 00 00 d0 3f 81 81 81
0010  81 81 81 81 81 81 81 81 81 81 81 81 81 81 81 81
....
0362  00 00 00 00 00 6b 25 25
```

## Appendix B. Existing behaviour this spec relies on

Public sources: rby1-sdk at the submodule commit of Core b76a5ce, and the sim
plant at 4bb8828 (`origin/dev` of the public sim repository). Core-internal
evidence (Core b76a5ce and the private plant codec `udp_protocol.py`, which 0.12.0
images ship as a compiled module) is listed by tag only. The `file:line` of each
tag is in the Core repository at `sim/PLANT_PROTOCOL_PROVENANCE.md`, which is not
installed and not vendored ([section 16](#16-s002-proposals-to-confirm) #12).

| Behaviour | Location |
|---|---|
| CRC-8 table and function | `rby1-sdk/include/rby1-sdk/net/real_time_control_protocol.h:12-36` |
| RT state and command layouts | `real_time_control_protocol.h:38-42`, builders `rby1-sdk/src/net/real_time_control_protocol.cpp:5-88` |
| SDK builders and parsers take `bool` for `R`, `Mode` and `Finished` | `real_time_control_protocol.h:48-52,61-65` |
| `ValidateRTProtocol` (header, `len`, footer, CRC) | `real_time_control_protocol.cpp:90-123` |
| SDK state parser maps `R` to `byte == 1` | `real_time_control_protocol.cpp:152` |
| Control period 2 ms | `rby1-sdk/include/rby1-sdk/model.h:72,108` |
| Joint names A, M | `model.h:31-35`, `model.h:94-98` |
| Plant ports and physics rate | sim `src/config.py:19-24,38-39` |
| Plant binds the command socket on `0.0.0.0` | sim `src/rby1_udp_bridge.py:57` |
| Plant receive buffer 4096 bytes | sim `src/rby1_udp_bridge.py:84` |
| Plant receive thread ends on `ValueError` | sim `src/rby1_udp_bridge.py:248-249` |
| Plant waits without limit once the stream started; steps without command before it | sim `src/rby1_task.py:329`, `:491-499` |
| State `t` = pre-step sim time + `physics_dt` | sim `src/rby1_task.py:601` |
| Plant sends current 0 and torque = applied drive torque | sim `src/rby1_task.py:612-613`, `:737` |
| Plant clips PD torque to the engine effort limit | sim `src/rby1_task.py:683` |
| Plant applies `fbg/10` clipped to [0, 1] | sim `src/rby1_task.py:623` |
| Wheel unwrap in the plant | sim `src/rby1_task.py:739-764` |
| Plant `R` always 1 | sim `src/rby1_task.py:909` |
| Plant reset: gRPC power off, `world.reset`, pause; Core gets no reset signal | sim `src/simulation.py:216-246` |

| Tag | Core-internal behaviour |
|---|---|
| C01 | Core default ports 5005/5006 and 4096-byte receive buffer |
| C02 | Core command sender is a fixed-peer UDP client |
| C03 | Core binds the state socket on `INADDR_ANY` |
| C04 | Core receive has no timeout |
| C05 | Core scans the receive buffer byte by byte for `24 24` and validates with the SDK |
| C06 | The scanner consumes the whole receive buffer on every call |
| C07 | DoF mismatch only warns, in a loop |
| C08 | Core parses state with the SDK parser (`bool` `R`); `t` is discarded; `R` is stored in `fet_` and not used |
| C09 | Every valid state packet triggers one tick |
| C10 | Sender address stored, never used |
| C11 | Peer IP fixed to 127.0.0.1 (A and M) |
| C12 | Joint state from Core servo flags; plant current and torque reported raw |
| C13 | Core 5-sample velocity estimator overwrites body joint velocity |
| C14 | Command packet build: mode from control type, fbg cast, `finished = false` |
| C15 | Inactive hold table (fbg 10, wheels velocity mode) |
| C16 | Model version macro: A and M only, `"v1.0"` when `ROBOT_MODEL_VERSION` is empty; UB defines none |
| C17 | Core version `RBY1_VERSION` |
| C18 | RBMotor status word bit positions |
| C19 | ServoOn refused on JAM/CUR/BIG/INP |
| P01 | Old plant codec packs little-endian (`<`) |
| P02 | Old plant codec packs `R` as u8 |
| P03 | Old plant parser guards: header `24 24`, footer, CRC; returns `None` otherwise |
| P04 | Old plant parser raises `ValueError` only for a truncated packet with a valid CRC |
| P05 | Old plant parser accepts an optional `KP[N] KD[N]` tail |
