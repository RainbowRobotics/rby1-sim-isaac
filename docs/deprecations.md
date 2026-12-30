# Deprecations

Items of the [public surface](RELEASING.md#public-surface) that still work but will be removed. Each keeps working
until at least one more release has shipped with it and 90 days have passed since the release that deprecated it
([deprecation window](RELEASING.md#deprecation-window), DEC-16). Removal is a major release. Before a major release,
the release checklist compares this table with the code.

The items below are deprecated on `dev` and ship with the first `sim-vX.Y.Z` release. Until that release is
published, "deprecated in" names it as "first release" and the earliest removal date is not fixed yet: it is the
publication date of that release plus 90 days.

| Item | Replacement | Deprecated in | Earliest removal | Removal version | Task |
|---|---|---|---|---|---|
| Flat module names in `src/`: `simulation` (as an import), `rby1_task`, `rby1_robot`, `config`, `rby1_udp_bridge`, `sim_gripper_bridge`, `gripper_servers`. `motor_profiles` and `rby1_controller` (and the servo constants of `config`) went with the Python servo, below: until this removal they stay as files that fail with an error naming the replacement | The `rby1_sim` modules ([migration_p1.md](migration_p1.md#1-package-layout)) | first release | first release + 90 days | 2.0.0 | P1.01 |
| `kp` and `kd` fields of a command returned by the UDP link (always `None`) | none: drop them | first release | first release + 90 days | 2.0.0 (with the flat module names) | P1.03 |
| `RBY1_PHYSICS_DEVICE` | profile `engine.physics_device`, `--physics-device` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_REALTIME` | profile `engine.realtime`, `--realtime` / `--no-realtime` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_UDP_INLINE_RECV` (no effect since P3.03: the torque plant has no legacy link) | profile `link.inline_recv` (no effect either) | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_TIMING_LOG` | profile `debug.timing_log` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_GRPC_RESET_SETTLE_SECONDS` | profile `core.reset_settle_s` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_SIM_GRIPPER_CMD_PORT` | profile `gripper.cmd_port`, `--gripper-cmd-port` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_SIM_GRIPPER_STATE_PORT` | profile `gripper.state_port`, `--gripper-state-port` | first release | first release + 90 days | 2.0.0 | P1.06 |
| `RBY1_SIM_GRIPPER_HOST` | none: unset it, the gripper state goes back to the program that sent the command (P3.12). Only the simulator's own entry point still has `--gripper-state-ip`; `rby1-sim run` does not | first release | first release + 90 days | 2.0.0 | P1.06 |
| `docker/run.sh` and `docker/run_sdk.sh`, with their variables `IMAGE_NAME`, `HEADLESS`, `PROFILE`, `GRIPPER_NAME`, `SIM_GRIPPER`, `PROTECTION`, `CONTAINER_NAME`, `CPUSET`, `READY_TIMEOUT` and `IMAGE_CHECK` | `rby1-sim run` and its flags ([migration_p3.md](migration_p3.md#the-launch-scripts)) | first release | first release + 90 days | 2.0.0 | P3.13 |
| A user gripper in `assets/gripper/<name>/` next to the package (any name but the shipped `rb_gripper`) | `--gripper-dir DIR` (profile `gripper.dir`) or an entry point in the group `rby1_sim.devices` ([README](../README.md#custom-gripper-assets)) | first release | first release + 90 days | 2.0.0 | P3.12b |
| Flat robot USD paths `assets/model_v_1_2_a.usd`, `assets/model_v_1_2_m.usd`, `assets/model_v_1_3_m.usd` (text layers that only forward to the layered asset) | `assets/robots/<robot>/<version>/isaac/interface.usda` ([README](../README.md#robot-model-data-and-the-rby1-core)) | first release | first release + 90 days | 2.0.0 | P5.04 |
| Old gripper USD paths `assets/gripper/rb_gripper/rb_gripper_left.usd`, `rb_gripper_right.usd` (text layers that only forward to the new folder; checkouts only, not in the images) | `assets/grippers/rb_gripper/isaac/rb_gripper_left.usd`, `rb_gripper_right.usd` ([README](../README.md#custom-gripper-assets)) | first release | first release + 90 days | 2.0.0 | P5.06 |

Each item warns once per process, naming the item, its replacement and the removal version:

- An environment variable of the simulator (`RBY1_*`) prints a `DEPRECATED:` line on stderr.
- `docker/run.sh` and `docker/run_sdk.sh` print a `FutureWarning` with the `rby1-sim run` command line of this start,
  which has the flags that replace their variables.
- A user gripper found in the old `assets/gripper/<name>/` layout prints a `DEPRECATED:` line (the plant on stderr,
  `rby1-sim run` as a notice) that names the `--gripper-dir` to pass instead.
- A flat robot USD path or an old gripper USD path cannot warn: Isaac Sim or another USD tool opens it, not the
  simulator. Its layer `doc` string says that it is deprecated and names the replacement, and the simulator itself
  loads the replacement.
- A flat module name emits a Python `FutureWarning` that names the package module and rby1-sim 2.0.0, at the line
  that imported the old name. Python shows a `FutureWarning` by default, wherever the import is;
  `python -W error::FutureWarning` turns every use into an error, to find them before the removal.

## Announced breaking changes

These change in a major release without a deprecation window; they are announced in advance instead (DEC-64).
P3 is developed on `next` ([RELEASING.md](RELEASING.md#branches)). "Done on `next`" ships with the first release
after `next` is fast-forwarded into `dev`; the release checklist names them in its breaking changes.

| Change | Replacement | Task | Status |
|---|---|---|---|
| The servo environment variables (`RBY1_SERVO_PROFILE`, `RBY1_FF_DELAY`, `RBY1_PD_VELOCITY_WINDOW`, `RBY1_FRICTION_MODEL`, `RBY1_FRICTION_VELOCITY_EPS`) become errors (exit 3). `RBY1_FRICTION_MODEL=physx` is friction model `engine`. | Control JSON keys; the error names the key, gives a `--control-override` example where one override carries the old meaning, and says when the old default needs none | P3.03 | done on `next` |
| The Python servo leaves the plant: `rby1_sim.servo_legacy`, the servo modules behind the flat names `motor_profiles` and `rby1_controller` and the servo constants of the flat `config` (`PD_CONTROL_DT`, `SERVO_PROFILE`, the delay tables, ...), the legacy UDP link of the plant and `--plant-protocol legacy` in the plant (exit 4). Until 2.0.0 removes the flat names (above), importing `motor_profiles` or `rby1_controller` raises ModuleNotFoundError and a removed `config` constant raises AttributeError; both name the replacement. | rby1 core runs the servo (servo model `v1`); the frozen v1 reference for tests is `tools/golden/reference_servo.py`; for the legacy protocol, a repository tag before the torque plant ([ROLLBACK.md](ROLLBACK.md)) | P3.03 | done on `next` |
| The default of `engine.physics_device` (`--physics-device`) changes from `"gpu"` to `"cpu"` in rby1-sim 2.0.0. Both values run the PhysX dynamics on the CPU, with the same results bit for bit; `"cpu"` keeps the USD readback of the physics state on, `"gpu"` turns it off. | Set `"cpu"` now to use the new default and to stop the `FutureWarning` that a run with `"gpu"` (set or by default) prints | DEC-23 | announced; the default stays `"gpu"` until 2.0.0 |
| Standalone mode (built-in PD trajectory without Core) is removed: `src/simulation.py` without `--udp` exits 2. | The SDK example `examples/demo_trajectory.py`, which drives the same trajectory through Core; `docker/run.sh` without `--udp` starts Core and plays it (P3.13) | P3.04 (DEC-22) | done on `next` |
| `PRIVACY_CONSENT=Y` in the environment of `docker/run.sh` and `docker/run_sdk.sh` is no consent any more: it has no effect, and a notice says so. Isaac Sim sends NVIDIA usage data only in a run with the flag, also from the pip path, whose Kit sent it by default. The P0 harness takes the flag only as well: `P0_PRIVACY_CONSENT=1` has no effect. | `--privacy-consent` on each run ([migration_p3.md](migration_p3.md#nvidia-usage-data)) | DEC-88 | done on `next` |
| The launch scripts start an isolated session: no host networking (the SDK port is on `127.0.0.1` unless `--sdk-host` opens it), no mounted checkout (`RBY1_ISAAC_DIR` of another checkout and `APP_MAIN_IN_CONTAINER` exit 3), Docker volumes instead of `ISAAC_HOST_DIR`, and no images of earlier releases (exit 4). | [migration_p3.md](migration_p3.md) | P3.13 | done on `next` |
