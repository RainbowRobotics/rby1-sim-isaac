# Control JSON in the plant

rby1 Core owns the simulator control JSON (contract `rby1.sim.control` 1.x, see the
[contract index](decisions.md#contract-index)). Core runs its virtual joint drivers with it, and the plant
reads the joint physics from the same file, so both sides use one set of numbers. This page describes the
plant side, `rby1_sim.models.control` (plan task P3.05).

Status: the module reads, checks, merges and hashes the document, and the torque plant (P3.02, see
[Torque plant](#torque-plant)) applies its joint physics and safety bound. The `rby1-sim run` command that starts
`app_main` with the same document (P3.08) is a later task. Until then the profile keys that feed the merge exit 4
([profile availability](profile-schema.md#availability)).

## Where the document comes from

| Item | Path |
|---|---|
| Control JSON of the image's robot | `<exe_dir>/sim/control/<robot>_<version>.json`, for example `/opt/rby1/core/app/sim/control/m_1.3.json` ([DEC-10](decisions.md#install-paths)) |
| Schema the image's Core was built with | `<exe_dir>/sim/control/schema/rby1.sim.control.v1.schema.json` |
| Schema snapshot in this package | `src/rby1_sim/models/control_contract/rby1.sim.control.v1.schema.json` |

The image's schema is used when the image has one, so a newer contract minor version in a newer image is read
with its own schema. That holds for every document read in the image, also one outside `sim/control/` (a user's
copy, the effective file the plant writes for `app_main`). Without an image (the host, the tests) the vendored
snapshot is used.

An image without `sim/control/<robot>_<version>.json` is an older Core image than this release needs (Core 0.12.0
and older): exit 4. A file named explicitly that cannot be read exits 3, as in Core.

## Checks

The plant applies the rules of Core's loader, in the same order, and reports the same rule and JSON pointer.
One reason per defect; exit codes follow [DEC-08](decisions.md#exit-codes).

| Step | Rule | Exit |
|---|---|---|
| Strict parse: UTF-8 without byte order mark, no duplicate key, no `NaN`/`Infinity`, no number beyond binary64, no unpaired surrogate, nothing after the value | `parse` | 3 |
| Contract version: another major, or a newer minor than the schema reads | `version` | 4 |
| Schema (`additionalProperties: false`, enums, bounds, the robot family's joints) | `schema:<keyword>` | 3 |
| `robot` and `model_version` are the simulated robot's | `model` | 4 |
| `joint_order` is the robot's joint order (the registry's `cpp_joint_names`) | `joints` | 4 |
| `dt` is the control period, 0.002 s | `dt` | 3 |
| Each override: strict parse, an object, no identity key (`schema`, `schema_version`, `robot`, `model_version`, `dt`, `joint_order`) | `parse`, `override` | 3 |
| The merged document against the schema | `schema:<keyword>` | 3 |
| Dynamixel heads (UB, and v1.0/v1.1 of Model A and M) have protection off (DEC-32) | `protection_model` | 3 |
| Core's start-up: `servo_model` is one Core implements (`v1`; `firmware` comes with P2.32) | `servo_model` | 4 |

Core's start-up also builds its joint driver, observation model and protection once from the document and exits
3 when one of them refuses its parameters. Those checks use constants compiled into Core, so the plant does not
repeat them; `app_main` reports them.

The validator is `rby1_sim.models.json_schema_subset`: it interprets the schema for the JSON Schema 2020-12
keywords the contract uses and refuses a schema with any other keyword (exit 4: use an rby1_sim release made
for that Core image). The image needs no `jsonschema` package.

## Overrides

Each layer is an RFC 7386 merge patch over the previous result, in this order
([precedence](profile-schema.md#precedence)):

1. profile `[control_override]`;
2. profile `[protection]` (`enabled` → `protection.enabled`, `joints.<joint>` → `joints.<joint>.protection.enabled`);
3. each `--control-override`, in command-line order;
4. `--no-protection`.

Reader step 9 checks each layer on its own before any image is involved: every key exists, no identity key,
values have the schema's type, enum and bounds, numbers are finite, joints belong to the selected robot. Profile
`[control_override]` may also set public keys only ([DEC-40](decisions.md#servo-observation-and-protection)), as
the profile is the public typed configuration. `--control-override` follows Core, which accepts any schema key in
an override: the identified overrides of the system-identification workflow (P6.01, P6.03) carry
`provenance.identification`. All errors are reported at once (exit 3).
What needs the image's document (a deleted required key, protection of a Dynamixel head) is checked when the
document is loaded.

## Effective document and hash

The defaults are filled after the overrides, and the sha256 covers the canonical form of the result (key order,
whitespace, number spelling and explicitly written defaults do not change it). Core logs the same hash at
start-up:

```
[App] Control JSON: /opt/rby1/core/app/sim/control/m_1.3.json (effective sha256 ca79a5fc...)
```

`app_main` takes one `--control-override`, the plant may have several layers, and merge patches cannot always
be folded into one (a deletion followed by a re-creation). So with overrides the plant writes the effective
document and passes it whole with `--control-json`; without overrides it passes the file it read.

```python
from pathlib import Path

from rby1_sim.models import control, registry

effective = control.load_control(registry.M_1_3, overrides=config.control_overrides)
print(effective.sha256)                               # equals Core's log line
args = effective.core_arguments(Path("/tmp/rby1-sim"))  # ["--control-json", ...] for app_main
for joint in effective.joints():                      # Core's joint order
    friction = effective.engine_friction(joint.name)  # 0 unless friction.model is "engine" (DEC-03)
    armature = joint.armature                         # applied in every friction model
```

`safety_torque_bound(name, urdf_velocity_limit)` is the P3.02 bound on a commanded torque:
`torque_limit + dynamic_friction + viscous_friction * 1.5 * v_max`.

## Torque plant

In torque mode (`--plant-protocol torque`, P3.02) Core runs the servo and the plant only applies and guards the
joint torque Core sends. `rby1_sim.models.torque_plant` holds the plant's side of this document:

| What | Where it comes from | When |
| --- | --- | --- |
| Joint effort | the command's feedforward, unchanged; no PD, no friction torque of the plant | every step |
| Armature | `joint.armature` | scene setup, every friction model |
| Engine friction (PhysX static, dynamic, viscous) | `engine_friction(name)`: the joint's values for friction model `engine`, else 0 (DEC-03) | scene setup |
| Safety bound | `safety_torque_bound(name, v)` with `v` the joint's URDF velocity limit, read from the URDF installed with Core (`core_urdf_velocity_limits`) | after each world reset |
| Engine effort limit (drive `maxForce`) | the safety bound rounded up to float32, read back after it is set | after each world reset |

The URDF is the one Core loads as its default dynamics model,
`<exe_dir>/models/rby1<robot>/urdf/model_v<version>.urdf` (`core_default_urdf`, DEC-68 proposal); a Core install
without it, or without a joint of the document, ends the run with exit 4. The asset's joint speed limit
(`physxJoint:maxJointVelocity`) is not used for the bound, because it is not always the URDF's: on Model A v1.2
`right_arm_6`, `left_arm_6` and the wheels have higher limits in the asset, which would loosen the bound. The plant
prints a warning naming each joint whose asset limit differs from the URDF by more than 0.1 %. A joint the URDF
gives no velocity limit (the Model M wheels are `continuous` joints without `<limit>`) takes the asset's limit, and
the plant names those joints at start-up.

A command whose torque is over the bound, or not finite, puts the link in FAULT (spec 11): physics does not step,
the plant resends the last state with the `BOUND` or `NONFINITE` bit of each joint concerned, and prints the joint
and value. Core resets the plant to recover. Code that drives the world itself calls
`RBY1Task.prepare_torque_step()` before each `World.step` and `core_link.hold_fault()` instead while it returns
`False`; a `World.step` in FAULT raises in the task's `pre_step` before PhysX steps. The velocity the plant reports
in torque mode is the raw one-step difference of the joint position (spec 7.1); Core filters it as on the robot
(DEC-34).

HELLO carries the effective sha256 and claims engine friction exactly when the friction model is `engine`. The
plant applies the engine friction when it builds the scene and cannot change it while it runs, so an ACK with
another friction model ends the run with exit 4 (DEC-69 proposal): give Core and the plant the same document and
overrides. A different sha256 alone is a warning (spec 5.3).

```python
from rby1_sim.models import control, registry
from rby1_sim.models.torque_plant import SafetyBound, core_urdf_velocity_limits, engine_joint_physics

effective = control.load_control(registry.M_1_3)
physics = engine_joint_physics(effective)                 # armature and engine friction per joint
velocity_limits = core_urdf_velocity_limits(effective)    # rad/s per joint, from Core's installed URDF
bound = SafetyBound.from_control(effective, velocity_limits)
bound.check(torque)                                       # False: over the bound or not finite (no allocation)
bound.describe(torque)                                    # "right_arm_5 105 N*m (bound ... N*m)"
```

What PhysX does with the effort was measured in the simulator with `tools/torque_plant/measure_effort_clamp.py`
(Isaac Sim 6.2, `right_arm_5`, friction model `none`, CPU and GPU physics, 3 steps per trial):

- The effort reaches the joint as `float32(feedforward)`: the read-back joint effort equals it bit for bit.
  PhysX computes in float32, so a feedforward that float32 cannot represent exactly is rounded once there.
- The joint response is linear in the effort from 0 up to the safety bound, and up to 1.5 times the torque
  limit with the bound raised for the test (relative change per N·m within 2e-7).
- The drive `maxForce` does not clip an effort set this way: with `maxForce` set back to the torque limit, an
  effort above it moved the joint exactly as much as with the raised limit. The plant raises it anyway, so the
  result does not depend on this engine behaviour.
- A torque 1.5 times the torque limit is over the safety bound of `right_arm_5` in the shipped document (its
  friction terms add less than half the limit), so the plant faults instead of applying it.

The P3.02 acceptance is therefore (DEC-70): (a) in production, torques from 0 up to just below the safety bound reach
the joint unclamped and linear; (b) with the bound raised for the test, 1.5 times the torque limit reaches the joint
unclamped; (c) in production, 1.5 times the torque limit gives FAULT `BOUND` and no step. The tool judges the three
parts in the `acceptance` of its report (linear within 1e-5; the measured deviation is 1.5e-7) and exits 4 when one
fails; a trial of (a) or (b) that ends in FAULT fails its part. `--judge REPORT.json` judges a saved report again
without Isaac Sim, with the exit codes below; a report without all the trials exits 4. The stored runs
(CPU and GPU label, and a later CPU run) pass when judged again this way; they were not run again.

PhysX also limits each joint's speed to `physxJoint:maxJointVelocity`, which the plant leaves as the asset
sets it (see the warning above for joints where it differs from the URDF).

```bash
# inside an image of the matching model, with a Core release mounted at /opt/rby1/core/app; Isaac Sim loads the
# default ground plane from its asset server, so run the container on a private network with no published ports;
# kit_python.sh (docker/isaac/) keeps the tool's exit code, which Isaac Sim's python.sh turns into 1
<checkout>/docker/isaac/kit_python.sh tools/torque_plant/measure_effort_clamp.py --app-dir <checkout>/src \
    --out effort_clamp.json
```

The tool exits 0 when every trial ran and the acceptance passed or does not apply (`--friction engine`), 3 on an
invalid control JSON (or report to judge), 4 on a model or control JSON that does not match or a failed acceptance,
70 on another error during the setup or the trials and 130 on Ctrl-C; the report keeps the trials run so far in each
case.

`tests/control/core_logged_sha256.json` holds hashes that a Core `app_main` logged for fixture documents with
single and multiple overrides; the tests require the plant to compute the same.

## The vendored snapshot

The schema and Core's shared test fixtures (`tests/control/fixtures/`, test data, not robot parameters) are a
byte-identical snapshot of Core's. `tools/ci/control_snapshot.json` lists each file with its sha256, and CI
(`release-consistency`) fails when a vendored file is edited, missing or unlisted. Do not edit them here.

```bash
python tools/ci/control_snapshot.py                         # the files match the list (CI)
python tools/ci/control_snapshot.py --source <core-checkout>  # ... and Core's files, byte for byte
python tools/ci/control_snapshot.py --source <exe_dir>/sim/control   # an image: the schema only
python tools/ci/control_snapshot.py --update --source <core-checkout> --commit <sha>  # new snapshot
```

After a new snapshot, run the tests: the fixture manifest pins the validator to Core's findings.
