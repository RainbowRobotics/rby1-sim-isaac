# Decision and contract register

Status: draft (S0.01), 2026-12-17. Normative once merged to dev.

This file is the single register of design decisions and cross-repository
contracts for the RB-Y1 simulator redesign. The redesign moves the servo model
into a virtual joint driver in Core and turns the Isaac Sim and MuJoCo plants
into torque-only plants. Code, tests, docs and commit messages cite decisions
by ID (`DEC-07`) and tasks by task ID (`P2.11c`).

## How to read this register

- **IDs.** Every binding decision has one `DEC-xx` ID. Internal records that set
  no contract are listed without an ID under
  [Internal decisions](#internal-decisions-summary-only). IDs are never reused.
  DEC-02 and DEC-04 are retired and unused. DEC-01 to DEC-28 keep their
  original numbers. DEC-29 and later were allocated by S0.01 to decisions that
  had planning labels (`NEW-*`, `D-*`, `T3-*`). The *Origin* column keeps the old
  label so you can trace it, and [Appendix A](#appendix-a-planning-label-map)
  maps every old label.
- **Task IDs** (`S0.xx`, `P0.xx` to `P6.xx`, milestones `M0` to `M9`) refer to the
  redesign work plan. A task that lands in this repository cites its task ID in
  the commit message.
- **Status values**
  - `decided`: binding.
  - `decided, gated`: binding, but running it (tag, push, release, rename,
    robot run) needs a separate approval at that point.
  - `S0 proposal`: the plan does not say, so S0.01 chose the simplest
    option. It becomes binding when this file merges to dev, unless a review
    changes it.
  - `<task> proposal` (for example `P1.10 proposal`): a rule a task needed
    that neither the plan nor a decided entry covers. It is not binding until
    the plan owner approves it; until then the task's code follows it.
  - `open`: a question whose answer is pending. The row says who answers it and
    what waits for it. Nothing may be read as allowed because of it.
  - `out of scope`: recorded so nobody reopens it by accident.
- **Amendments.** `Amended DATE`, `Settled DATE` or `Erratum DATE` inside a row
  marks a change the project owner approved in place, as DEC-66 did first. The
  [decisions of 2026-12-22](#decisions-of-2026-12-22) are listed together.
- **Private details.** Some decisions concern private repositories, people or
  credentials. This file summarizes them without private detail. It never
  holds protection thresholds, data measured on a robot, or credentials
  ([DEC-28](#data-golden-and-provenance), [DEC-33](#servo-observation-and-protection)).

## Decision register

### Process, release and versioning

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-13 | Repository tags are `sim-vX.Y.Z` and are separate from image tags. `release.toml` pins the compatible image digests. Three legacy tags give existing images a checkout to use: `v0.10.7-isaac6.1.0-r1` → e241554, `v0.11.0-isaac6.2.0` → bcc288f, `v0.12.0-isaac6.2.0` → 4bb8828. All three exist since 2026-12-22. **Erratum 2026-12-22**: this row used to map `v0.11.0-isaac6.2.0` to b4547a7, which has no Model M v1.3 USD and so does not match the 0.11.0 Model M v1.3 image. | decided, gated | S0.05, P1.04 | DEC-13 |
| DEC-15 | The planned new repository name is `rby1-simulator`. The rename happens only in P6.09, after a separate approval. The old name is never reused. | decided, gated | P6.09 | DEC-15 |
| DEC-16 | Wrappers, shims and links to legacy paths stay for N+1 releases or 90 days, whichever is later. Each deprecation warning names the release that removes the item. The `rby1_sim` package uses semver, independent of the Core version. Every release gets a git tag and a CHANGELOG entry. Settled 2026-12-22: the compatibility shims warn with `FutureWarning`, which Python shows by default, and name rby1-sim 2.0.0 as the release that removes them. | decided | S0.04, P3.06, P3.12b, P6.12 | DEC-16 |
| DEC-20 | Contracts are versioned by the [contract version policy](#contract-version-policy). This file is the only decision register. | decided | all | DEC-20 |
| DEC-49 | Before the restructure lands, `main` is fast-forwarded to 4bb8828 and `release/0.12` is branched from it. This gives `main` users a tree that matches the 0.12.0 images. Done on 2026-12-22. | decided | S0.05 | NEW-main-ff |
| DEC-61 | The next Core main release comes after P2-core-done and the real-robot regression (P2.30). | decided, gated | P2.30, M6 | T3-02 |
| DEC-64 | Behaviour changes are announced before they merge. P1 changes go into README and CHANGELOG before the P1 dev merge. P2 release notes and the consumer re-validation table come before the rc. The P3 migration page and consumer notices come two weeks before `next` merges into `dev`. | decided | P1.15, P2.24b, P2.28, P3.19 | NEW-P1-changes, NEW-P2-changes, NEW-P3-changes |
| DEC-65 | Each of these needs its own approval: tags, `main` updates, each merge into Core `dev`, releases, Docker Hub pushes, PyPI publication, making a repository public, the repository rename, archiving a repository, and deploying the manual live. Any run on a real robot (P2.02b, P2.30, and the read-only S0.10) happens only after the target address and port are checked and the operator confirms it explicitly. | decided | S0.05, S0.10, P2.02b, P2.30, M0–M9 | NEW-release-gates, NEW-cleanup-gates, NEW-robot-runs, NEW-core-branch-merges |
| DEC-66 | Both sides sign the plant protocol v1 spec (S0.02) before it is implemented: Core (P2.14) and plant (P3.01). Amended 2026-12-19: the project owner approved v1, including its section 16 proposals, in place of the two sign-offs; later changes go through this register. | decided | S0.02 | NEW-protocol-signoff |
| DEC-67 | How "CI checks that the two match" (plant protocol spec, section 1) is met for the vendored snapshot. The public simulator CI cannot read the private Core repository, so it checks the snapshot against its own sha256 pins and runs the snapshot's test vectors (`tools/ci/plant_protocol_snapshot.py check`). The byte comparison with Core runs in two places: in the Core repository's CI, as a job that checks out the simulator release pinned for that Core branch and runs `plant_protocol_snapshot.py compare --dir sim/protocol`; and at every simulator release, against the pinned Core image (`compare --image`, [RELEASING](RELEASING.md)). Until the Core job exists, the release step is the only byte comparison. Approved 2026-12-22: the Core CI job is added. | decided | P3.01, P2.14 | P3.01 review |

### Licensing and publishing

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-12 | Code is licensed Apache-2.0, with SPDX headers and copyright Rainbow Robotics. The earlier policy of keeping the UDP codec private is withdrawn, so the codec is public. `LICENSE` and `NOTICE` were added on 2026-12-22 ([license review](license-review.md)). | decided | S0.05, P1.02, P1.12, P6.08 | DEC-12 |
| DEC-42 | Our own assets (USD, meshes, textures) are also Apache-2.0. Nothing carries a "license pending" marker. | decided | S0.05, P2.10 | NEW-asset-license |
| DEC-62 | Third-party files keep their own licenses and are listed in a NOTICE file that we write (for example, Roboto). A customer-specific logo asset in Core stays out of simulator images. Existing commits are published under Apache-2.0, and history is not rewritten. | decided | S0.05, P1.12, P2.10, P2.25b | NEW-notices-logo, T3-12, T3-13, T3-14 |
| DEC-17 | The private Core repository holds no Docker Hub token. Core CI uploads image tarballs and digests as private artifacts. A promotion workflow in a public repository pushes by digest. That workflow runs in an environment with required reviewers and first checks the public boundary. | decided | S0.07, P2.26, P3.15 | DEC-17 |
| DEC-24 | Isaac-based images stay on Docker Hub, and pulling them stays the default install. NVIDIA and third-party notices are added from P3.06 on. A local overlay build is documented as an alternative. Until the CI path (P3.15) is green, each manual push is approved on its own and built from a clean tree, without a registry cache, with stripped binaries. No new public Isaac image is pushed before DEC-72 is answered. | decided, gated | P3.06, P3.15, M5 | DEC-24 |
| DEC-26 | Release-candidate images go to the public Docker Hub with `-rc.N` tags. Their binaries are stripped, and each push is approved. | decided, gated | P2.26, M4 | DEC-26, T3-02 |
| DEC-43 | Published binaries are stripped. Debug symbols and build-id lists are stored as release assets of the matching version tag in the private Core repository. | decided | P2.25, P2.26 | NEW-debug-symbols |
| DEC-45 | The NVIDIA EULA needs explicit one-time consent: `--accept-nvidia-eula`, stored in the user config. The flag alone is the consent; there is no interactive prompt (confirmed 2026-12-22). Scripts stop setting `ACCEPT_EULA` and `PRIVACY_CONSENT` on their own. P5.07 note (S0 proposal, experimental): the pip path asks for its own consent to the NVIDIA Omniverse License Agreement, stored as `nvidia_omniverse_eula_accepted`; the engine images' consent does not cover it, nor the reverse. Only with it does the launcher set `OMNI_KIT_ACCEPT_EULA=YES`, for the plant process only. Plain `docker run`: DEC-94. | decided | P1.10, P3.06, P5.07 | NEW-eula |
| DEC-88 | NVIDIA usage data is sent only after an explicit opt-in with `--privacy-consent`, given per run and never stored. `PRIVACY_CONSENT` in the caller's environment is not consent, as `ACCEPT_EULA` is not; the tools say so when it is set. The same holds for the pip path. Kit's anonymous usage data is on in Isaac Sim's app files and ignores `PRIVACY_CONSENT` when the plant runs under `python.sh`, so without the opt-in the tools and the engine image set `OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1`. The plant and the renderer set it themselves when it is unset, which covers a plant started by hand, and override consents stored in `~/.nvidia-omniverse/config/privacy.toml`. Kit's own variable set to `0` is how the tools pass the opt-in on; for a plant started by hand it is the only one. | decided 2026-12-22 | P1.10, P3.06, P3.13, P5.07 | P1.14 gate |
| DEC-46 | PyPI `rby1-sim` becomes the default install path, with git install as the fallback. It is first published at M5, after approval and after the publisher credentials exist. | decided, gated | P3, M5 | NEW-pypi, T3-22 |
| DEC-72 | NVIDIA's license terms for the Isaac Sim base image layers inside the engine images. Publishing stays as DEC-24 has it: Isaac images go to Docker Hub, each push approved. Replacing them with an image that each user builds locally from the `Dockerfile` was reviewed and is deferred. No legal answer on redistribution was obtained, so no document of this repository may say that redistribution is permitted. See finding 10 of the [license review](license-review.md). | decided 2026-12-22, switch deferred | P3.15, P6.08, M5 | P6.08 review |
| DEC-81 | The public Core image is built for simulation only: without the modes that drive a robot (`new`, `hw`), and without `RUNPATH` entries from the build host in its binaries. | decided | P2.25, P2.26 | P2.25 review |
| DEC-47 | arm64 Isaac images are marked experimental. Core arm64 builds start on hosted arm64 runners. If a cold build takes more than 2 hours, the private repository moves to a larger or self-hosted runner. Public repositories use hosted runners only. | decided | S0.07, P2.26, P2.27 | NEW-arm64-policy, NEW-arm64-runner |
| DEC-48 | Native macOS and Windows support waits until test hardware is available. Until then the Docker route is documented as the fallback. | decided | P4.08, P4.09 | NEW-p4-09-scope |
| DEC-25 | rby1-lab is public on purpose. It vendors only the public control JSON, never robot run IDs or raw metrics. | decided | P6.05 | DEC-25 |

### Runtime contracts

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-05 | Core and plant follow the [compatibility matrix](#compatibility-matrix). With `--plant-protocol auto`, a plant that sends no HELLO gets legacy mode: packets stay byte-identical and a warning is printed. This lasts one release. After that, the default becomes `torque`, with notice in advance. Until a torque plant receives ACK, it resends only HELLO. | decided | S0.02, P2.15, P2.19 | DEC-05 |
| DEC-06 | Reset and epoch: Reset fills the delay ring with the first observed q, not with zero. A HELLO with epoch+1 resets the driver, the velocity estimators, the inactive hold and the observation filter state. When Core restarts, the plant stops physics and waits for a new HELLO/ACK. | decided | S0.02, P2.16, P3.01, P3.10 | DEC-06 |
| DEC-07 | Lockstep timing: the plant never steps without a new command, and it resends the same state after about 20 ms. PAUSE and RESUME suspend the liveness checks. The plant is declared lost after 10 s, counted only while waiting, and a GUI pause may last as long as it needs. Core checks liveness only in torque mode. S0.02 defines how state is handled before HELLO in forced torque mode. | decided | S0.02, P1.07, P2.17, P3.01 | DEC-07 |
| DEC-08 | All repositories use the same [exit codes](#exit-codes). | decided | P1.05, P1.07, P2.05, P2.17, P3.06, P3.08, P3.09 | DEC-08 |
| DEC-09 | The default SDK port stays 50051, because ROS 2 recognizes the simulator by this address. If the port is taken, startup fails and suggests `--sdk-port`. | decided | P1.10, P3.09 | DEC-09 |
| DEC-18 | Harnesses and sessions use the [port allocation](#port-allocation). Every harness takes an atomic lock per port and checks `ss` before it binds. | decided | P0.01, P2.19, P3.09, P5.07 | DEC-18 |
| DEC-22 | Standalone (no-Core) mode is removed. Its built-in trajectory becomes the SDK example `examples/demo_trajectory.py`. | decided | P3.04 | DEC-22 |
| DEC-57 | In `isaac` mode, Core binds the plant state-receive UDP socket on 127.0.0.1 by default. `--plant-bind` sets another address. `--plant-host` sets only the peer that commands are sent to. If `--plant-bind` is absent and `--plant-host` is not a loopback address, Core binds all addresses (INADDR_ANY). Container and remote-plant setups pass `--plant-bind 0.0.0.0` explicitly. This stops other hosts on the network from injecting state packets. It does not stop `app_main isaac` from running. | decided | P2.06 | T3-09 |
| DEC-87 | The SDK port of a session is published on 127.0.0.1. `--sdk-host` (profile `core.sdk_host`) publishes it on another address of the host, for a client on another PC. gRPC has no authentication, so `rby1-sim` prints a warning when other machines can reach the address. Only the SDK port follows the option: the gripper command port stays on 127.0.0.1 and the plant's UDP ports in the container. Port locks stay per port number. The experimental pip path keeps 127.0.0.1. | decided 2026-12-22 | P3.09, P3.13 | P1.14 gate |
| DEC-79 | A first start on a host with 6 or fewer CPUs can compile shaders for longer than the launcher's 300 s start limit. While the plant reports compile progress, the launch scripts, `rby1-sim run` and the pip launcher extend the ready timeout, to at most 1500 s in all. The plant links when the compile ends, at the latest 1200 s after its start, or once 240 s have passed and nothing new was compiled for 90 s. | decided | P1.10, P3.09, P3.13 | cold start |
| DEC-80 | Sessions share the `compute-cache` and `kit-cache` volumes of their Isaac Sim version (`rby1-isaac-cache-<version>-*`; the renderers have a shared set of their own), so only the first session pays for the shader compile. The other cache volumes stay per session. `rby1-sim run --session-caches` opts out. | decided | P3.09 | P3.09 review |
| DEC-82 | A FAULT of the MuJoCo plant holds until a reset or a stop, as on the Isaac Sim plant; `--fault-hold-s` sets a limit when one is wanted. `rby1-sim run` keeps passing Core a longer `--lockstep-timeout-ms` for a long `core.reset_settle_s`, as a second guard next to the plant's PAUSE. Both confirm the current behaviour. | decided | P3.10, P4.03 | P3.10 review |
| DEC-84 | Core ends in order on SIGINT (Ctrl-C) instead of crashing in its shutdown. The code is shared with the robot, so the change is on the list of the real-robot check (P2.02b). | decided | P2.02b | P3.16 F2 |
| DEC-86 | Core's version goes above 0.12.0 with the next Core release. Until then a Core with control JSON reports the same version as one without; rollback drill 5 and the physics overrides of the Isaac Sim plant wait for it. | decided, gated | P2.28, P3.16 | P3.16 F1 |

### Servo, observation and protection

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-03 | Friction placement follows the [friction enum](#friction-model). In `torque` mode, the Core driver adds friction after the torque clip, and the plant applies `ff = τ_drive + τ_fric` without clipping it. Reported torque and current leave friction out (they report τ_drive). | decided | P2.11, P2.15, P3.02 | DEC-03 |
| DEC-21 | Servo group names in the control JSON stay the same as in the system-identification tooling, so identified parameters map one-to-one. | decided | P2.07, P6.01 | DEC-21 |
| DEC-29 | Servo model `v1` (the default) reproduces the 4bb8828 Python PD exactly, with bit-identical goldens. The one exception is the Reset rule in DEC-06. A firmware-style PID comes later as the opt-in `servo_model: firmware`, after P2-core-done. Any change to servo meaning needs a `servo_model` bump, regenerated goldens and a reviewed diff. | decided | P2.11, P2.12, P2.32 | NEW-servo-fidelity |
| DEC-30 | By default, reported current and torque go through the firmware observation path (`observation.current: firmware`): clamp, ADC saturation, integer truncation and a 5-tap average. `ideal` reports the previous tick's τ_drive, as current in A (τ_drive/(Kt·N)) and torque in N·m. Torque is computed from current along the same Core path as on the robot. With power off, servo off or a latched trip, both read 0. | decided | S0.02, P2.11b, P2.15 | NEW-current-report |
| DEC-31 | Joint protection (INP, BIG, JAM, CUR) is reproduced and **on by default** in torque and sim modes. A trip raises a Core MajorFault. Recovery is the same as on the robot: PowerOff → PowerOn → ServoOn → ResetFault. There are three ways to turn it off: `--control-override '{"protection":{"enabled":false}}'`, the profile key `protection.enabled = false`, or `rby1-sim run --no-protection`. If the P2.11e gate finds a false trip, it is escalated, and only a recorded decision can switch that check off by default. | decided | P2.11c, P2.11e, P3.08, P3.13 | NEW-protection-trips |
| DEC-32 | Protection covers every joint except Dynamixel heads. Wheels follow DEC-50. | decided | P2.11c | NEW-protection-scope |
| DEC-33 | Protection thresholds and timings are compiled into the Core virtual driver as per-board defaults with `provenance: assumed`. The public control JSON holds no threshold numbers, only `protection.enabled` and per-joint on/off. No private overlay file exists. Public docs and release notes say which checks apply to each joint, but not the values. | decided | P2.07, P2.11c, P2.11d, P2.28 | NEW-protection-private |
| DEC-34 | One shared function defines which joint velocities Core estimates on the robot (5-sample difference). The robot, Isaac and built-in MuJoCo paths all use it. Built-in MuJoCo goes from 15 samples to 5. In torque mode, Core estimates every joint velocity from q. Wheels and Dynamixel heads use an assumed 5-sample estimate. **Erratum 2026-12-22**, for `legacy` ticks (plant protocol spec 7.1, column `V`): Core estimates exactly the joints it estimates on the robot, so the heads with the body-joint motor board (Model A v1.2, Model M v1.2 and v1.3) belong to that set. Core used to report the plant's velocity for every head. The plant's velocity stays in use for the wheels and the Dynamixel heads, whose robot drives report one. The packets do not change, and the vendored spec already has the corrected text. | decided | P2.22, P2.22b, P3.02 | NEW-velocity-mismatch |
| DEC-35 | Three optional fidelity features are off by default: q sample age (0 ticks), idle-state 4 ms frames, and int24 position quantization. | decided | P2.11b, P2.20b, P2.32 | NEW-q-sample-age, NEW-idle-frames, NEW-position-quantization |
| DEC-36 | The simulated Core supports `GetJointPositionPIDGain`, `SetJointPositionPIDGain` and `GetComponentPositionPIDGains`, with the same Idle rule as the robot. Set scales kp and kd by their ratio to the baseline. In v1, I is stored but has no effect. | decided | P2.33 | NEW-pid-gain-api |
| DEC-37 | The simulated gripper reports present position and current in the robot's format. | decided | P3.12 | NEW-gripper-state |
| DEC-38 | Fixes to how Core decodes some motor status frame fields are out of scope. Virtual driver tests do not check those fields. | out of scope | — | NEW-rbmotor-parser, T3-24 |
| DEC-39 | Control JSON numbers: v1 values are decimals that float32 represents exactly, and C++ uses them as written. New identified values are read as float64. | decided | P2.07, P2.09 | NEW-float32-json |
| DEC-40 | Control JSON schema v1 is approved together with DEC-03, DEC-20, DEC-21, DEC-29 to DEC-36 and DEC-39. It uses JSON Schema 2020-12, allows no additional properties and marks each key as public or not. | decided | P2.07 | NEW-control-json-schema |
| DEC-41 | Servo v1 keeps its torque clip. The firmware current clip applies only with `servo_model: firmware`. | decided | P2.11b, P2.32 | NEW-v1-clip |
| DEC-50 | Wheels have their protection flag on but no trip conditions, so they never trip. `build_info.json` marks them `unsupported`. | decided | P2.11c | D-W |
| DEC-51 | right_arm_6 and left_arm_6 sit on the wrist-end board in Model A (all versions), Model M v1.0–1.2 and UB. There they check BIG even when the feedback gain is 0, as on the robot. After a trip they become torque-free, as in the firmware, so gravity or an external force can move them. Whether these joints have a mechanical brake is not confirmed. Every other protected joint stops under the brake model. | decided | P2.11b, P2.11c, P2.28 | D-BRK, T3-18 |
| DEC-52 | On the robot, the wrist-end board firmware always sets motor_state bit 7. Simulation reports it as 0, and the docs list this as a known difference. | decided | P2.11b, P2.28 | D-B7 |
| DEC-53 | For right_arm_6 and left_arm_6 on the wrist-end board, `GetJointPositionPIDGain` returns a factory value read from a robot as its baseline. Customers can already read this value through the SDK. It can differ from the firmware compile default. Public docs mention the difference without numbers. This is the first recorded exception to DEC-28 (the other is DEC-73). | decided | P2.11d, P2.33 | D-PID |
| DEC-54 | On Model M v1.3, right_arm_6 and left_arm_6 use the same motor and board profile as right_arm_4/5 and left_arm_4/5 (`provenance: assumed`). That means 1 kHz observation, the same checks (BIG is skipped when the feedback gain is 0) and the brake model after a trip. | decided | P2.11b, P2.11c | D-M13 |
| DEC-55 | On Model M v1.3, right_arm_6 and left_arm_6 have a brake. Core will report `has_brake = true` for these two joints on M v1.3 only, which changes the API response. Other variants stay as they are. The manual is corrected at the same time. | decided | P2.34, P6.06 | D-M13b, T3-10 |
| DEC-56 | On Model M v1.3, right_arm_6 and left_arm_6 keep the current Core torque constant until a measurement shows it should change. **Amended 2027-01-02:** the project owner confirmed that these two joints share the drive of right_arm_4/5 and left_arm_4/5 (DEC-54), so Core uses the torque constant of those joints for them, without waiting for a measurement. The torque these joints report for the same current drops, and the simulated Core reports more current for the same torque. Cores up to 0.12.0 keep the former constant. | decided | P2.11b | NEW-m13-kt, T3-11 |
| DEC-60 | The Idle early return in Core `Disable()` and `ResetFault()` applies only in `isaac` mode. `new` (robot) and `sim` modes go back to the queued path. | decided | P2.35 | T3-08 |
| DEC-68 | The torque plant's safety bound (plant protocol spec 11) takes each joint's URDF velocity limit from the URDF that Core loads as its default dynamics model, `<exe_dir>/models/rby1<robot>/urdf/model_v<version>.urdf` (UB: `model.urdf`). It does not use the engine asset's joint speed limit, because on Model A v1.2 the asset is looser than the URDF for right_arm_6, left_arm_6 and the wheels, which would loosen the bound. A Core install without that URDF, or without a joint of the control JSON, exits 4. When the asset limit differs from the URDF by more than 0.1 %, the plant prints a warning and leaves the asset limit, which PhysX enforces, unchanged. A joint that the URDF gives no velocity limit takes the asset's limit, and the plant names it at start-up. This applies to the Model M wheels, which are `continuous` joints without `<limit>`. | P3.02 proposal | P3.02, P4 | P3.02 review |
| DEC-69 | If Core's ACK names a different friction model from the plant's control JSON, the Isaac torque plant exits 4 (spec 5.3: "if it cannot"). The plant applies engine friction when it builds the scene and does not switch it at run time. Isaac Sim 6.2 has a run-time setter (`set_dof_friction_properties` in the PhysX tensor API), but it has not been tried here. Switching at run time is a possible later change, and needs a simulator check first. The plant claims `ENGINE_FRICTION` exactly when its own friction model is `engine`. | P3.02 proposal | P3.02 | P3.02 review |
| DEC-70 | Acceptance of P3.02 for "1.5×limit not clamped (right_arm_5)". The spec 11 bound of right_arm_5 in the shipped Model M v1.3 control JSON is below 1.5 × its torque limit, so in production the plant reports FAULT instead of applying that torque. The acceptance is therefore: (a) in production, torques from 0 up to just below the bound reach the joint unclamped and linear; (b) with the bound raised for the test, 1.5 × the limit reaches the joint unclamped; (c) 1.5 × the limit gives FAULT `BOUND` in production. `tools/torque_plant/measure_effort_clamp.py` judges the three parts ([control-json.md](control-json.md#torque-plant)). Approved 2026-12-22. | decided | P3.02 | P3.02 review |
| DEC-71 | Robot USD layers (P5.04): `assets/robots/<robot>/<version>/isaac/` holds a frozen base `robot.usd`, `urdf.usda` (mass, center of mass, inertia and joint limits of the URDF-described prims; written only by `tools/sync_urdf_to_usd.py`), `physics.usda` (drives, joint speed limits, articulation, collision offsets, physics materials) and `interface.usda` (only subLayers, strongest first). Ownership is by attribute name (`tools/usd_layers.py`); a layer that authors another's attribute fails `--check`. Armature and joint friction are in no layer (control JSON at run time, DEC-03). `physics.usda` keeps the measured servo saturation as `maxForce`, because the bound is computed from the Core-owned control JSON and the Core URDF (P3.02), which this repository does not hold, and the torque plant sets the engine limit to the safety bound after each reset. The plan row had asked for "maxForce = safety bound" in the USD; approved 2026-12-22 as written here. DEC-95 adds a fifth layer, `collision.usda`. | decided | P5.04, P5.05 | P5.04 |
| DEC-95 | The collision shapes of the USD assets have one source, `assets/robots/collision_shapes.json`, and a layer of their own, `collision.usda`, between the frozen base and the other overlays (`interface.usda` lists `urdf.usda`, `physics.usda`, `collision.usda`, `robot.usd`, strongest first). Only `tools/build_collision_layer.py` writes it, and its `--check` compares it with the table. `robot.usd` stays frozen: its bytes are pinned and it cannot be rebuilt, so a change of its colliders would leave no record of what changed and why. The layer may override one value of the base, the `radius` of the mecanum roller spheres, which DEC-71 otherwise does not allow for an overlay. Each radius makes its sphere touch the wheel's 76 mm circle, r = R - sqrt(c² + y²/2) for a sphere at y on a roller axis at 45 deg and c from the wheel's axis, so the wheel's rolling radius varies by 0.16 mm over a revolution instead of 2.30 mm and its largest value, the standing height, stays. Radii alone are changed because the plant gives the wheel friction to these spheres by path and the wheels' collision groups list them by path: moving the roller centers as well would bring the variation to 0.14 mm, and would touch joints and inertias for it. The bodies get boxes and capsules under `<body>/collision_shapes`. They come from the robots' simulation URDFs, and for the wrist and the built-in gripper of Model M v1.3, which those do not describe, from boxes around the visual meshes. On average over the links, 0.2 % of the visible surface is then more than 20 mm outside every collider on Model A v1.2 and less than 0.1 % on Model M, where the base alone leaves 3.8 %, 0.8 % (v1.2) and 4.3 % (v1.3). The base's colliders of such a body are switched off as a whole, because most of them are instances; `link_torso_1`, `link_torso_2`, the base of Model M, the wheels and the casters keep theirs. The modular gripper gets boxes the same way: `isaac/rb_gripper_<side>.usd`, the file `gripper.json` names, became a text layer of the same tool over the unchanged crate, now `rb_gripper_<side>_base.usd`. It had no colliders at all. A user gripper brings its own. The shapes go into the USD only and not into the rby1-sdk URDF: rby1-sdk knows capsules alone, so a box there would take a link out of its self-collision check. Self-collision in the simulator stays off, because links without a joint between them overlap already in the zero pose (`link_torso_2` and `link_torso_4`, `link_*_arm_0` and `link_*_arm_2`, on Model M v1.3 also `link_*_arm_4` and `link_*_arm_6`, and the two fingers of a hand) and would need filtered pairs first. The MuJoCo engine uses no USD and keeps the collision shapes of its MJCF. | P5.04 proposal | P5.04, P5.06 | collision shapes |
| DEC-96 | The Isaac Sim plant adds 3e-4 kg·m² of armature to each mecanum roller joint of Model M, instead of 5e-3. A roller's own inertia is about 2e-5; at the contact the former value acted like 23 kg that the ground had to spin up each time a roller took over the load. Amended 2027-01-02: the first version of this row took the armature for the main cause of the lost sideways distance at 0.2 m/s; that was the speed limit of the rollers (DEC-98), which the measurements of that time contained. Without the limit the armature hardly matters at 0.2 m/s, but at 0.4 m/s sideways the former value loses 14 % of the distance and turns the base by 0.19 rad, where 3e-4 loses 7 % and turns it by 0.03 rad. 2e-4 gives the same results as 3e-4. | decided | P5.04 | P5.04 |
| DEC-97 | The casters of Model A have no friction in the Isaac Sim plant (0.3 before). They are cylinders fixed to the base, so friction does not make them roll: it drags them over the ground, and the base hardly turned in place. Measured in simulation on Model A v1.2, 5 s at 0.5 rad/s: the base turns by 92 % of the commanded angle instead of 16 %; driving forward stays within 0.2 % of the command. Casters that swivel would need their geometry from CAD and stay a later option. Approved 2027-01-02. | decided | P5.04 | P5.04 |
| DEC-98 | The roller joints of Model M may turn at 20000 deg/s in the Isaac Sim plant, instead of 1000. A base that drives sideways at v spins the rollers at sqrt(2) v / 14.7 mm, so the former limit was reached at 0.18 m/s: at 0.2 m/s the rollers dragged part of the time, and at 0.4 m/s the base covered half of the commanded distance. The new limit corresponds to 3.6 m/s and is there only for the solver. Measured in simulation on Model M v1.3, sideways: 96 % of the distance at 0.2 m/s (88 % before) and 93 % at 0.4 m/s (49 % before). Approved 2027-01-02. | decided | P5.04 | P5.04 |
| DEC-73 | Baselines of the position PID API (DEC-36) that the plan left open. Dynamixel heads keep the values the servo manufacturer documents for power-up (`provenance: assumed`). Wheels get the values read from a robot, as DEC-53 does for the wrist-end board: customers can read them through the SDK on a robot, so this is the second recorded exception to DEC-28, and public docs give no numbers. | decided | P2.33 | P2.33 review |
| DEC-85 | A control JSON override from an identification that marks a joint's values `identified` also removes `assumed_from` for them, so a value never carries both origins. | decided | P2.07, P6.01 | P6.01 review |

### Engines, images and platforms

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-10 | In engine images, Core lives at `/opt/rby1/core`. The old path remains as a symlink for the DEC-16 window. See [install paths](#install-paths). | decided | P3.06, P4.05 | DEC-10 |
| DEC-11 | The Python MuJoCo plant pins `mujoco==3.2.0`, the version built into Core. The two are upgraded together. | decided | P4.05, P4.06 | DEC-11 |
| DEC-23 | The Isaac PhysX device stays GPU until the P5.09 CPU/GPU comparison settles it. **Settled 2026-12-22** by [P5.09](acceptance/p5.09.md): the product runs PhysX **CPU** dynamics, as it always has on Isaac Sim 6.2, where `physics_device = "gpu"` only suppresses the USD readback. The setting keeps its two values and is corrected to say what they do: `"gpu"` only turns off the USD readback, `"cpu"` keeps it, and the plant reports the device of its physics scene. The default changes from `"gpu"` to `"cpu"` in rby1-sim 2.0.0; that is a public-format change, so a `FutureWarning` announces it from the first release on (DEC-64, [deprecations](deprecations.md#announced-breaking-changes)). | decided | P5.09 | DEC-23 |
| DEC-58 | Support matrix: Model A v1.0/1.1 and Model M v1.0/1.1 are supported with `provenance: assumed`. Model M v1.2/v1.3 are `assumed` too: their servo values reuse the Model A v1.2 values, and no Model M robot has been identified yet, so only Model A v1.2 is `identified`. A Model M identification changes them to `identified`. UB is supported only on the Core built-in MuJoCo, with `provenance: assumed` and joint limits taken from the SDK URDF. The CLI refuses combinations it does not support. | decided | P2.08b | NEW-UB, T3-05 |
| DEC-59 | Robot packages contain no simulator files. Control JSON and protocol files ship only in simulator images. | decided | P2.10 | NEW-robot-pkg-sim-files, T3-06 |
| DEC-92 | `--fifo-priority` of the Isaac Sim physics thread is documented as not recommended: on SCHED_FIFO the thread can keep the CPU from the PhysX worker it waits for, and gaps from 12 ms up to 282 ms were measured. The option stays, off by default. The MuJoCo plant's option of the same name has no such worker and stays optional. [Why, and what works](cli.md#real-time-priority-of-the-physics-thread). | decided 2026-12-27 | P5.01, P4.03 | P5.01 measurements |
| DEC-93 | An engine image started with plain `docker run` is a whole simulator: its entry point starts the plant and Core, and the container ends when either ends, with that side's code; a stop that was asked for is 143 or 130, also when the plant was in FAULT. Nothing restarts by itself. `rby1-sim run` sets `RBY1_SIM_CORE=external` and keeps starting Core itself, for its log and `core restart`; Core's command line (`rby1_sim.config.core_command`) and the code rules (`rby1_sim.common.session_end`) are shared. The README leads with the published release until an engine image of this version is. [How to use it](docker.md). | decided 2026-12-30 | P3.06, P4.05 | docker run |
| DEC-94 | On the plain `docker run` path, `-e ACCEPT_EULA=Y` typed by the user is the consent to the NVIDIA Isaac Sim license, in addition to the one of DEC-45 for `rby1-sim run`, which still ignores the variable in the caller's shell. The Isaac image exits 3 without it. No image sets it. The tools of this repository pass it on only after a consent flag of their own, and none takes it from the shell. This says nothing about redistribution (DEC-72). | decided 2026-12-30 | P3.06 | docker run |

### Acceptance rules

How a plan row is read where its text left room. Each rule names the tool that applies it.

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-74 | P3.10, torque after a reset: a reset must be as gentle as a fresh session. The peak torque of each joint is compared with the same moment of a fresh session, with the plan row's 5 % margin, instead of with the steady hold, which a fresh session does not meet either. `tools/acceptance/reset_torque.py`, [result](acceptance/p3.10.md). | decided | P3.10 | P3.10 review |
| DEC-75 | P3.16 (c), closed-loop tracking against the P0 band: \|P3 − median(P0)\| ≤ max(2 × P0 spread, 5 % of \|median\|, 1e-5 rad) per metric. Torque is reported and not gated. `tools/acceptance/closed_loop.py band`, [result](acceptance/p3.md#item-c-closed-loop-metrics-against-the-p0-band). | decided | P3.16 | P3.16 (c) |
| DEC-76 | P4.07, gravity torque against the URDF: the 0.05 N·m gate applies after the tilt of the simulated base on its wheels is fitted and taken out. The fitted tilt has its own bound, so a mass error cannot hide in it. `tools/sil`, [gates](../tools/sil/README.md#gates). | decided | P4.07 | P4.07 review |
| DEC-77 | P5.01, no stall of 50 ms: a stall is a gap between two physics steps of one epoch. The gap across a reset is reported and not gated, because a reset stops physics on purpose. `tools/acceptance/physics_stall.py`, [result](acceptance/p5.md#p501-the-physics-thread). | decided | P5.01 | P5.01 review |
| DEC-89 | P5.07, headless Isaac plant from pip: the run passes at 495 steps/s or more, with `--physics-thread`, on a host with little other load. The default loop is reported and not gated. [Result](isaac-pip.md#p507-isaac-plant-from-pip-headless). | decided 2026-12-22 | P5.07 | P5.07 acceptance |
| DEC-90 | P1.14 item 8 (rby1-lerobot `isaac_sim_e2e.py`, 13 checks): judged on Model M v1.3, where all 13 must pass. On Model M v1.2 one check fails because `right_arm_4` jumps, and it fails the same way on the 4bb8828 simulator, so it is no regression of P1; it is tracked as an rby1-lerobot task. | decided 2026-12-22 | P1.14 | P1.14 gate |
| DEC-91 | Which timing metrics of a simulation run count. The runs use `--physics-thread`. The 90 % rise time and the impedance 50 % delay are judged only when the plant's real-time factor is 0.99 or more and the wall time of the real-time command loop is close to its nominal time. Overshoot and the chirp ratio up to 3 Hz also count from late records. "Rise minus command latency" is never a verdict, because it hides a slower servo. The factor comes from the plant's own steps against wall time, never from Core's state stream; a record without it is not evaluable. **Derived, not part of the decision:** (1) the loop's limit, within 0.001 of nominal; (2) an upper limit of 1.01 on the plant's factor, against an unpaced run; (3) an impedance run that does not use the real-time loop is judged on the physics thread and the factor alone, although the decision asks for all three conditions. The failure of P3.16 (d) rests on (3), and the owner has not confirmed it. Growing command latency, which the loop's time does not show, is reported as a caution and does not gate. `tools/acceptance/timing_rule.py`, [rule, data and re-judged records](acceptance/timing-rule.md). | decided 2026-12-27 | P1.14, P3.16 | P1.14 gate, P3.16 (d) |
| DEC-78 | Chirp comparisons above 3 Hz are advisory, as plan section 7 (L3) says: they are reported and never fail a run. | decided | P3.17, P4.07 | P3.17 review |
| DEC-83 | 15 tests of the reference release are not ported, because their features are not implemented here: a scene and object API, a generic joint device and a setting of the viewer stiffness. They stay in the suite as expected failures that name this decision ([PORTING.md](../tests/mujoco_plant/PORTING.md)). | decided | P4.10 | P4.10 review |

### Data, golden and provenance

| ID | Decision | Status | Tasks | Origin |
|---|---|---|---|---|
| DEC-19 | Goldens are stored as a JSON header plus a little-endian float64 payload. See [golden format](#golden-format). | decided | P0.05, P2.12, P2.18 | DEC-19 |
| DEC-28 | Values measured on real robots stay private. Public repositories get only aggregates that were approved for release. Constants taken from firmware (protection thresholds, current constant, maximum current, PID defaults) stay out of the public JSON and are Core compile defaults. The recorded exceptions are DEC-53 and DEC-73. | decided | P0.08, P0.09, P2.07, P2.11d, P3.17 | DEC-28 |
| DEC-44 | Closed-loop golden logs and robot baseline results are kept for good in a private repository, as release assets with a sha256 MANIFEST. This repository holds only the servo golden vectors and the MANIFEST hashes. Public CI tests use only the servo vectors. | decided | P0.09, P0.09b, P1.08 | NEW-golden-storage, GOLDEN |
| DEC-63 | Values taken from firmware are used without further confirmation, with `provenance: assumed`. Firmware PID v2 assumes 64-bit double. If a later read-out from a robot disagrees, only the profile mapping is updated. | decided | P2.11c, P2.32, S0.10 | T3-15, T3-16, T3-17, T3-19, T3-20 |

### Internal decisions (summary only)

These decisions have no public contract. They are listed so the register is
complete.

| ID | Summary | Origin |
|---|---|---|
| DEC-01 | Two parallel work streams (Core and simulator), with one GPU owner at a time. | DEC-01 |
| DEC-14 | The private system-identification repository gets a `dev` branch (gated, S0.05). | DEC-14 |
| DEC-27 | Commit identity is set per clone. Generated artifacts (README tables, `build_info.json`, OCI labels, package metadata) never contain commit author emails. The public-boundary check looks only at file contents. | DEC-27 |
| — | Coordination with other teams was settled within the project, and no outside sign-off is needed. | NEW-v26-delegate, REQUESTS, T3-01, T3-03, T3-04, T3-07, T3-21, T3-23, NEW-core-merge, NEW-core-ci-ownership, NEW-core-dev-order, NEW-sim-image-publisher, NEW-stakeholder-reply |
| — | Core merge procedure for P2.02: local builds of all variants, fast-forward only, explicit approval. | NEW-p202-approval, NEW-p202-ffonly, NEW-p201-local-build |
| — | Clearance to reuse existing session, doctor and MuJoCo test code. | NEW-s006-reuse, NEW-provenance |
| — | Operator tasks: credential hygiene, host capacity and test hardware. | NEW-hub-credentials, NEW-host-capacity, NEW-test-equipment |

### Decisions of 2026-12-22

The project owner approved 30 pending decisions as recommended, and S0.05 (the legacy tags, the `main`
fast-forward, `release/0.12` and the license files). The numbers are those of the list that was approved. The rows
above hold the content; code that a row still needs follows in its tasks.

| # | Topic | Outcome |
|---|---|---|
| 1, 2 | PID baselines of Dynamixel heads and wheels | DEC-73 |
| 3 | Head velocity on legacy ticks | Erratum to DEC-34 |
| 4 | Hardening of the public Core image | DEC-81 |
| 5 | Exit codes of the launch wrappers, consent by the flag alone | Current behaviour confirmed: [exit codes](#exit-codes), DEC-45 |
| 6 | Warning class of the compatibility shims | DEC-16 |
| 7 | Core's shutdown on SIGINT | DEC-84 |
| 8 | Chirp rows above 3 Hz | DEC-78 |
| 9 | P3.02 acceptance on right_arm_5 | DEC-70 |
| 10 | Core CI job for the plant protocol snapshot | DEC-67 |
| 11 | P3.10 torque acceptance | DEC-74 |
| 12 | USD `maxForce` | DEC-71 |
| 13 | Start limit during the first shader compile | DEC-79 |
| 14 | Isaac Sim cache volumes | DEC-80 |
| 15 | Child exit codes outside DEC-08 | Current mapping confirmed: [exit codes](#exit-codes) |
| 16 | Origin of identified override values | DEC-85 |
| 17 | P3.16 (c) floors, torque | DEC-75 |
| 18 | P4.07 gravity gate | DEC-76 |
| 19 | P5.01 stall gate | DEC-77 |
| 20 | Reading of the parameter sweep (P6.03) | Accepted; one more run on a host with little load |
| 21 | Core version | DEC-86 |
| 22 | — | Concerns another repository; not recorded here |
| 23 | Redistribution of the Isaac Sim base image | DEC-24 stays, DEC-72: the switch to local builds is deferred; no legal answer was obtained |
| 24, 28 | Tests of the reference release that are not ported | DEC-83 |
| 25 | PhysX device | DEC-23, settled |
| 26, 27 | MuJoCo FAULT hold, longer lockstep timeout for long settles | Current behaviour confirmed: DEC-82 |
| 29 | Manual: merge and live deployment | After the release; each keeps its own approval (DEC-65) |
| 30 | License consent for the P5.07 acceptance run | The operator gives their own consent for that run; it stands for nobody else (DEC-45) |

Four more questions, from the P1.14 and P5.07 runs, were approved as recommended on the same day:

| # | Topic | Outcome |
|---|---|---|
| 31 | Robot model of P1.14 item 8 | DEC-90 |
| 32 | SDK port for a client on another PC | DEC-87 |
| 33 | NVIDIA usage data | DEC-88 |
| 34 | P5.07 threshold and loop | DEC-89 |

Five more, from the timing measurements of 2026-12-22, were approved as recommended on 2026-12-27:

| # | Topic | Outcome |
|---|---|---|
| 36 | Timing rule of the acceptance runs | DEC-91 |
| 37 | The physics thread as the default loop | Only after a 30 min run with a window and a reset test pass; until then the default stays |
| 38 | Step rate with the gripper | Reduce the cost per step, then measure P5.01 again |
| 39 | `--fifo-priority` | DEC-92 |
| 40 | — | Concerns the private Core repository; not recorded here |

These approvals do not cover pushes, merges into `dev`, Docker Hub images, a robot run, the publication of the
system-identification reference table, or the repository rename and archive. Those keep their gates (DEC-65).
DEC-68, DEC-69 and the P3.08 rule under [exit codes](#exit-codes) were not on the list and stay proposals.

## Compatibility matrix

DEC-05. "New" means a Core or plant that implements plant protocol v1 (S0.02).

| Core | Plant | Result |
|---|---|---|
| ≤ 0.12.0 | 4bb8828 or P1 plant | Unchanged. |
| ≤ 0.12.0 | P3 torque plant | No ACK arrives, so the plant refuses to start and names the minimum Core image. As a second guard, the plant rejects commands with feedback gain ≠ 0. Exit 4. |
| New | 4bb8828 or P1 plant | `auto` selects legacy mode: byte-identical packets and a warning, with no liveness or `t` checks. The default changes to `torque` after one release, announced in advance. |
| New | New | Torque mode, whatever the start order. The plant reconnects when Core restarts. |

## Port allocation

DEC-09 and DEC-18. Harnesses publish on 127.0.0.1 only; a session does too, unless `--sdk-host` moves its SDK port
(DEC-87).

| Use | gRPC (host) | UDP (host) | Notes |
|---|---|---|---|
| Default session and other users of the host | 50051 | 5005 (state, plant → Core), 5006 (command, Core → plant), 5007/5008 (gripper command/state) | Harnesses never bind these. |
| P0 golden harness | 50651–50653 | container-internal only | Bridge network |
| P1 gates | 50661–50663 | container-internal only | |
| P2 SIL (Core) | 50671–50679 | 15005–15019 | |
| P3/P5 sessions | 50681–50690 (S0 proposal: upper bound, so the range stays clear of 50691) | gripper 55007/55008, then +10 per session (55017/55018, …) | |
| P5 pip path | 50691 | 56005/56006 | |

Rules:

- Before binding, a harness takes an atomic lock per port and checks
  `ss -tlpn` and `ss -ulpn`. If either one shows the port in use, the harness
  stops with exit 3.
- The lock is a directory created with `mkdir` (atomic): `<lock_root>/<port>`.
  All harnesses on one host must use the same `<lock_root>`. It is read from
  `RBY1_SIM_PORT_LOCK_DIR`. (S0 proposal) If that variable is unset, the default
  is `${XDG_RUNTIME_DIR:-/tmp}/rby1-sim/port-locks`. The owner removes the
  lock on exit. A stale lock (its PID is no longer running) may be removed.
- (P3.09) The lock directory holds one owner record, the file `owner`, written
  whole and renamed into place right after the `mkdir`. Its lines are
  `container=<name>` (the container that holds or will hold the port),
  `pid=<pid>` (the process that took the lock) and `created=<UTC time>`. The P0
  harness and `rby1-sim run` write and read the same record. A lock is stale
  only when its record names a container that is not running and a PID that is
  not running. A lock without a record counts as held for 10 s after its
  directory changed, and a record with neither a container nor a PID counts as
  held: both give exit 3, never a takeover. `rby1-sim` serialises takeovers of
  one port with a second lock, `<lock_root>/.<port>.takeover`.
- (P3.09) Sessions take their gripper pair from their SDK port: the n-th port
  of 50681–50690 gets 55007 + 10·(n−1) and the next port. The default SDK port
  50051 keeps 5007/5008. A session locks its gripper state port too.

## Exit codes

DEC-08. Every entry point uses these codes: `app_main`, `rby1-sim`, the
`docker/*.sh` wrappers, harnesses and tools.

| Code | Meaning | Examples |
|---|---|---|
| 0 | Success | Normal shutdown |
| 2 | Usage error | Unknown flag or value, misspelled subcommand, `app_main bogus` |
| 3 | Environment or configuration error | Port already in use, invalid control JSON or override, invalid timestep, missing Docker or GPU runtime, invalid profile |
| 4 | Version, model or protocol mismatch | Image model ≠ `--model`, DoF mismatch, HELLO rejected (`MODEL`, `VERSION`, `DOF`, `JOINTS`, `DT`, `PROTO`), image/checkout mismatch, an old checkout invoking a new image |
| 5 | Peer lost or fault | Core or plant lost, liveness timeout, unrecoverable fault |
| 70 | Internal error | Bug or unexpected exception |

Rules:

- Wrappers pass a child's exit code through unchanged.
- (P1.10, confirmed 2026-12-22) The codes the `docker/*.sh` wrappers
  emit other than a child's own code:
  - `docker/run.sh`: a failure of `docker run` itself to create the container
    (its code 125: no GPU runtime, a daemon error) or of `docker pull` for an
    image not yet on the host is an environment error, so it exits 3. TERM or
    INT removes the container and exits 143 or 130 (128 + signal). The Isaac
    image entry point reports every simulator failure as 1 (Isaac Sim
    `python.sh`); `docker/run.sh` replaces that 1 with the simulator's own code
    (read from the status file the simulator writes) until the image entry
    point keeps it (P3.06; the images built by `docker/isaac.Dockerfile` do, see [docs/image.md](image.md)).
  - `docker/run_sdk.sh`: the code of the side that ended the session
    (simulator or `app_main`). A simulator that exits 0 before its ready line,
    or no ready line within `READY_TIMEOUT` of the container start, exits 5
    (no plant to drive).
- (Confirmed 2026-12-22) A child can end with a code outside the table. The
  entry points keep today's mapping for these: Docker's 125 becomes 3; the
  Isaac image's 1 is replaced by the simulator's own code; a child killed by a
  signal is passed on as 128 + the signal; and `rby1-sim run` exits 143 after
  `rby1-sim stop`.
- (P3.08 proposal, not yet decided) A command or option whose
  behaviour a later plan stage brings (`rby1-sim doctor` before P3.11,
  `rby1-sim stop` before P3.10, `rby1-sim pull --build-local` before P3.06)
  exits 4, for the same reason as a profile key of a later stage: this release
  cannot honour it and a newer one will. The message names the stage. The
  command still parses its final arguments first, so a typo exits 2. See
  [cli.md](cli.md#exit-codes).
- (P3.13) `docker/run.sh` and `docker/run_sdk.sh` start `rby1-sim run` and exit
  with its code. The P1.10 rules above now hold there: Docker's 125 is 3, a
  simulator that ends with 0 before it was ready is 5, and engine images keep
  the simulator's own code. What a session cannot do as the scripts did exits
  by the table: a removed variable 3, a flag that names another host 2, an
  image without a simulator 4. See [migration_p3.md](migration_p3.md#exit-codes).
- (S0 proposal) No other code is emitted on purpose. Python entry points catch
  unexpected exceptions and exit 70 instead of 1. A process killed by a signal
  follows the shell convention (128 + signal number). Consumers treat any
  code not in this table as an internal error.

## Enumerations

### Friction model

DEC-03. This is the control JSON key `friction.model`.

| Value | Where friction is applied | Reported torque/current |
|---|---|---|
| `engine` | By the physics engine, from the JSON coefficients (PhysX joint friction, MuJoCo `frictionloss`/`damping`) | τ_drive |
| `torque` | By the Core driver, after the torque clip, as `τ_fric = −(τ_c·tanh(v/ε) + b·v)`. The plant applies `ff = τ_drive + τ_fric` without clipping it. | τ_drive (friction left out) |
| `none` | Nowhere | τ_drive |

- (S0 proposal) The default is `engine`, which matches the 4bb8828 default.
- The legacy environment value `RBY1_FRICTION_MODEL=physx` meant `engine`.
  It was accepted with a warning until P3.03 removed the servo environment
  variables; now it is an error that names the override key
  (`friction.model`, example value `engine`).
- The JSON accepts no `physx` alias.

### Other enumerations

| Key or flag | Values (default first) | Decision |
|---|---|---|
| `servo_model` | `v1`, `firmware` | DEC-29 |
| `observation.current` | `firmware`, `ideal` | DEC-30 |
| `protection.enabled` | `true`, `false` | DEC-31 |
| `--plant-protocol` | `auto`, `legacy`, `torque` | DEC-05 |
| HELLO reject reason | `MODEL`, `VERSION`, `DOF`, `JOINTS`, `DT`, `PROTO` | DEC-05, DEC-08 |
| Support level (robot, version, engine) | `identified`, `assumed`, `unsupported` | DEC-58 |
| Value provenance in `build_info.json` | `identified`, `measured`, `assumed` (S0 proposal: one shared vocabulary) | DEC-33, DEC-53, DEC-63 |

Unknown enum values are errors (exit 3).

## Install paths

DEC-10. `<exe_dir>` is the directory that contains `app_main`. Core resolves
its data files relative to `<exe_dir>`.

| Item | Path | Notes |
|---|---|---|
| Core install root (engine images) | `/opt/rby1/core` | Isaac and MuJoCo images |
| `app_main` | `/opt/rby1/core/app/app_main` | `<exe_dir>` = `/opt/rby1/core/app` |
| Control JSON | `<exe_dir>/sim/control/` | (S0 proposal) One file per (robot, version): `a_1.0.json` … `m_1.3.json`, `ub_1.0.json` |
| Plant protocol spec and hex vectors | `<exe_dir>/sim/protocol/` | The single source. This repository vendors a snapshot, and CI checks that the two match. |
| Build info | `<exe_dir>/build_info.json` | (S0 proposal: location) |
| Third-party licenses | `<exe_dir>/licenses/` | `THIRD_PARTY_NOTICES.md`, the license texts in `third-party/`, an SPDX SBOM in `sbom.spdx.json`; the Core image build writes them (Core after 0.12.0) |
| Legacy Core path | `/opt/rby1-sim-isaac/sdk` → symlink to `/opt/rby1/core` | Kept for the DEC-16 window |
| Legacy mounted source | `/opt/rby1-sim-isaac/app` | If the entry point finds it, it prints a migration hint and exits 4 |
| `rby1-sim` image | Layout unchanged, `CMD ./app_main` kept | |
| Debug symbols | Not in any image | DEC-43 |

Repository layout and user side:

| Item | Path | Notes |
|---|---|---|
| Python package | `src/rby1_sim/` | `src/simulation.py` stays the image entry point during P1 |
| Reference servo (v1, frozen) | `tools/golden/` | Kept outside the package and not shipped at runtime |
| Servo golden vectors and MANIFEST | `tests/golden/servo/`, `tests/golden/MANIFEST.json` | (S0 proposal) |
| Release pins | `release.toml` (repository root) | `docker/release.env` is generated from it |
| Robot USD | `assets/robots/<robot>/<version>/isaac/interface.usda` over `urdf.usda`, `physics.usda`, `collision.usda` and the frozen `robot.usd` | DEC-71 (P5.04), DEC-95. The old flat `assets/model_v_*.usd` only forward to it during the DEC-16 window |
| Pose stream contract | `docs/contracts/pose-stream.md`, codec `rby1_sim.common.pose_stream`, vectors `tests/contracts/pose_stream_v1_vectors.json` | P5.02 |
| Demo trajectory | `examples/demo_trajectory.py` | DEC-22 |
| User config (EULA consent, profiles) | `${XDG_CONFIG_HOME:-$HOME/.config}/rby1-sim/` | (S0 proposal) EULA consent (DEC-45, P1.10): `consent.toml`, top-level `nvidia_isaac_sim_eula_accepted = true` and `nvidia_isaac_sim_eula_accepted_at`; pip path (P5.07, S0 proposal, experimental): top-level `nvidia_omniverse_eula_accepted = true` and `nvidia_omniverse_eula_accepted_at`, a separate consent that the image key does not imply; profiles: `profiles/NAME.toml` |
| Shipped gripper | `assets/grippers/<name>/` (`gripper.json` 1.0, `isaac/`, `mujoco/`) | P5.06. `isaac/<name>_<side>.usd` adds the collision shapes to `isaac/<name>_<side>_base.usd` (DEC-95). The old `assets/gripper/rb_gripper/` USDs only forward to it during the DEC-16 window |
| User grippers | Entry point group `rby1_sim.devices`, `--gripper-dir`, or `assets/grippers/<name>/` of a checkout (P5.06) | Old `assets/gripper/<name>/` still works during the DEC-16 window |

## Golden format

DEC-19. Servo golden vectors (P0.05), Core servo traces (P2.18) and the C++
golden generator (P2.12b) all use this container. After P2.12b, the C++
generator is the source of goldens.

**Files.** (S0 proposal) Each vector is a pair of files with the same stem:
`<robot>_<version>/<scenario>__<variant>.json` (header) and
`<robot>_<version>/<scenario>__<variant>.f64` (payload).

**Header (JSON, UTF-8).** Required keys:

| Key | Meaning |
|---|---|
| `schema`, `schema_version` | `"rby1.servo.golden"`, `"1.0"` |
| `robot`, `model_version` | For example `"m"`, `"1.3"` |
| `scenario`, `variant` | Scenario ID (`S00` … `S19`, `S12b`) and variant label |
| `servo_model`, `friction_model` | Enumerations above |
| `dt`, `ticks` | Tick length [s] and number of ticks |
| `columns` | Ordered list of `{name, width, unit}`. `width` is the number of joints, or 1. |
| `byte_order`, `dtype`, `layout` | `"little"`, `"float64"`, `"column-major"` (each column is contiguous and tick-major inside) |
| `payload_sha256` | sha256 of the `.f64` file |
| `generator` | `{commit, source_blob_shas, numpy_version, cpu_flags}` |

**Payload.** Raw IEEE-754 binary64 in little-endian order, with no padding,
compression or framing. Size = `ticks × Σ width × 8` bytes. NaN payloads, ±inf
and −0.0 are kept bit for bit.

**Comparison.** Vectors without friction must match bit for bit (the gate is
1e-9 N·m, and the ulp difference is recorded). Vectors with friction must
match within 1e-12 N·m.

**MANIFEST.** `MANIFEST.json` lists every golden file with its size and sha256,
and CI checks it. Closed-loop logs kept privately (DEC-44) appear only as
hashes.

**Recorder logs (`.rbylog`).** This is the golden harness recording format
(P0.02), documented with the tool. It has a JSON header (image digest, source
blob SHAs, model, physics device, environment variables from an allowlist only)
followed by zstd-compressed little-endian records
`<u8 direction><u32 tick><u64 monotonic_ns><u16 length><bytes>`.

## Contract version policy

DEC-20.

- Every contract has a name and a `MAJOR.MINOR` version.
- **Major mismatch:** the reader refuses with exit 4. The message names both
  versions and what to install.
- **Minor:** only additive changes, which stay backward compatible. A reader at
  minor *m* accepts any document with the same major and minor ≤ *m*.
- (S0 proposal) Parsing stays strict, so unknown keys are errors. A reader
  given a document with a newer minor than its own refuses with exit 4 and
  names the minimum reader version.
- **Major bump needed** for any of these: removing or renaming a field,
  changing a field's meaning, unit or default behaviour, or changing servo
  meaning (DEC-29).
- Binary protocols carry their version in the handshake. A plant protocol
  mismatch is answered with `REJECT(PROTO)` (S0.02).

### Contract index

| Contract | Version | Owner | Defined in |
|---|---|---|---|
| Plant protocol (HELLO/ACK/REJECT/PAUSE/RESUME, epoch) | 1.0 | Private Core repository. The spec ships in `<exe_dir>/sim/protocol/`. | S0.02, P2.14, P3.01 |
| Control JSON `rby1.sim.control` | 1.0 | Private Core repository. The schema and the shared test fixtures are vendored here as a byte-identical snapshot (`tools/ci/control_snapshot.py`, [control-json.md](control-json.md)). | P2.07, P2.09, P3.05 |
| Support matrix `rby1.sim.support` | 1.0 | Private Core repository, generated with the control JSON seed files. The matrix and its schema ship in `<exe_dir>/sim/control/` and are vendored here. | P2.08b, P1.04, P3.08 |
| Servo golden `rby1.servo.golden` | 1.0 | This repository until P2.12b, then the Core generator | P0.05, P2.12b |
| Typed profile `rby1.sim.profile` | 1.1 (1.1 adds `core.sdk_host`) | This repository | S0.08, P1.06 |
| `release.toml` | 1.1 (1.1 adds `core_image` and `control_sha256` to `[[images.isaac]]`) | This repository | P1.04, P3.07 |
| Engine image labels (`com.rainbow-robotics.rby1.*`, [docs/image.md](image.md#labels)) | 1.0 | Core labels: private Core repository; engine labels: this repository | P2.25, P3.06, P3.07 |
| `build_info.json` | 1.1 (1.1 adds `mujoco_version`; readers here accept 1.0 and 1.1) | Private Core repository | P2.10, P4.06, P3.07 |
| Pose stream (`RB61` + version byte, [spec](contracts/pose-stream.md)) | 1 | This repository | P5.02 |
| Gripper asset `rby1.sim.gripper` (`gripper.json` `schema_version`, `rby1_sim.devices.gripper_manifest`, [README](../README.md#custom-gripper-assets)) | 1.0 | This repository | P5.06 |
| Pose layout file `rby1.sim.pose-layout` (`/tmp/rby1-sim/pose_layout.json` in the session, [spec](contracts/pose-stream.md#layout)) | 1.0 (1.0 adds `scene`; 0.1 was the P5.01 draft) | This repository | P5.01, P5.03 |
| Physics thread status `rby1.sim.physics-status` (`/tmp/rby1-sim/physics.json` in the session, [cli.md](cli.md#run)) | 0.1 draft (has `physics_dynamics` since DEC-23 and the additive `phases` in `epoch_stats` and `total_stats`): the renderer does not read it; open after P5.03 | This repository | P5.01, P5.03 |
| Renderer status `rby1.sim.renderer-status` (`/tmp/rby1-sim/renderer.json` in the session, [cli.md](cli.md#renderer-container)) | 1.0 | This repository | P5.03 |
| Exit codes | — | All repositories | DEC-08 |
| CLI (`app_main` flags, `rby1-sim` commands) | Release semver | Core, this repository | P2.06, P2.28, P3.08 |
| Session plan `rby1.sim.session-plan` (`rby1-sim run --dry-run`, [cli.md](cli.md#dry-run-document)) | 1.4 (1.1 adds `settings.gripper.dir` and `session.gripper_asset`, 1.2 `session.renderer` and `session.docker.renderer`, 1.3 `shared` on each volume, 1.4 `settings.core.sdk_host`) | This repository | P3.08, P3.09, P3.12b, P5.03 |
| Session ready file `rby1.sim.ready` (`ready.json`, [cli.md](cli.md#sessions)) | 1.3 (1.1 adds `headless`, 1.2 `renderer`, 1.3 `physics_dynamics`: `cpu`, `gpu` or null; `epoch` follows every new link) | This repository | P3.09, P3.10, P5.03 |
| Session status `rby1.sim.status` (`rby1-sim status --json`, [cli.md](cli.md#status)) | 1.3 (1.1 adds `renderer`, 1.2 `physics_dynamics`, 1.3 `published`) | This repository | P3.10 |
| Doctor report `rby1.sim.doctor` (`rby1-sim doctor --json`, [cli.md](cli.md#doctor)) | 1.0 | This repository | P3.11 |
| Gripper bridge `rb_gripper` (UDP, `src/rby1_sim/devices/rb_gripper_protocol.py`) | 1.1. The state packet's `revision` field (formerly reserved) carries the minor: 0 = 1.0, 16 bytes; 1 = 1.1, 32 bytes with closeness rate and closing force appended. 1.1 also adds command flag bit 3 (reply to sender). | This repository | P3.12 |

The SDK real-time UDP packet header does not change and is not versioned here.

## How to change a decision

1. Edit this file on a feature branch, in the same change as the code, schema,
   vectors or spec it affects.
2. Never change the meaning of a decided row in place. Mark the old row
   `superseded by DEC-NN` and add a new row with the next free ID. Fixing a
   typo or clarifying wording without changing the meaning can be done in
   place.
3. In the change description, state the reason, the affected tasks and
   contracts, the compatibility impact (major or minor, per the
   [contract version policy](#contract-version-policy)), and the
   announcement and deprecation plan (DEC-64, DEC-16).
4. A change to a contract owned by the private Core repository must be
   mirrored there before either side merges.
5. A change that turns a default off, widens what is published (DEC-28,
   DEC-33), or touches a real-robot code path needs an explicit approval
   recorded in the change.
6. IDs are never reused. Retired and superseded IDs stay in this file.

## Appendix A. Planning label map

Labels used before this register existed, and the IDs that replace them.

| Old label | ID |
|---|---|
| NEW-servo-fidelity | DEC-29 |
| NEW-current-report | DEC-30 |
| NEW-protection-trips | DEC-31 |
| NEW-protection-scope | DEC-32 |
| NEW-protection-private | DEC-33 |
| NEW-velocity-mismatch | DEC-34 |
| NEW-q-sample-age, NEW-idle-frames, NEW-position-quantization | DEC-35 |
| NEW-pid-gain-api | DEC-36 |
| NEW-gripper-state | DEC-37 |
| NEW-rbmotor-parser, T3-24 | DEC-38 |
| NEW-float32-json | DEC-39 |
| NEW-control-json-schema | DEC-40 |
| NEW-v1-clip | DEC-41 |
| NEW-asset-license | DEC-42 |
| NEW-debug-symbols | DEC-43 |
| NEW-golden-storage, GOLDEN | DEC-44 |
| NEW-eula | DEC-45 |
| NEW-pypi, T3-22 | DEC-46 |
| NEW-arm64-policy, NEW-arm64-runner | DEC-47 |
| NEW-p4-09-scope | DEC-48 |
| NEW-main-ff | DEC-49 |
| D-W | DEC-50 |
| D-BRK, T3-18 | DEC-51 |
| D-B7 | DEC-52 |
| D-PID | DEC-53 |
| D-M13 | DEC-54 |
| D-M13b, T3-10 | DEC-55 |
| NEW-m13-kt, T3-11 | DEC-56 |
| T3-09 | DEC-57 |
| NEW-UB, T3-05 | DEC-58 |
| NEW-robot-pkg-sim-files, T3-06 | DEC-59 |
| T3-08 | DEC-60 |
| T3-02 | DEC-61, DEC-26 |
| NEW-notices-logo, T3-12, T3-13, T3-14 | DEC-62 |
| T3-15, T3-16, T3-17, T3-19, T3-20 | DEC-63 |
| NEW-P1-changes, NEW-P2-changes, NEW-P3-changes | DEC-64 |
| NEW-release-gates, NEW-cleanup-gates, NEW-robot-runs, NEW-core-branch-merges | DEC-65 |
| NEW-protocol-signoff | DEC-66 |
| NEW-arm64 (short form) | DEC-47 |
| NEW-p4-09 (short form) | DEC-48 |
| NEW-pypi-ownership | DEC-46 |
| NEW-real-fw-params, NEW-wheel-fw | DEC-63 (wheels: DEC-50) |
| NEW-v26-delegate, REQUESTS, T3-01, T3-03, T3-04, T3-07, T3-21, T3-23, NEW-core-merge, NEW-core-ci-ownership, NEW-core-dev-order, NEW-sim-image-publisher, NEW-stakeholder-reply | Internal, no ID (coordination settled within the project) |
| NEW-p202-approval, NEW-p202-ffonly, NEW-p201-local-build | Internal, no ID (P2.02 merge procedure) |
| NEW-s006-reuse, NEW-provenance | Internal, no ID (code reuse clearance) |
| NEW-hub-credentials, NEW-host-capacity, NEW-test-equipment | Internal, no ID (operator tasks) |

Each early planning draft used its own local `D1`–`D10` labels, so the same
label can mean different things in different drafts:

| Draft | Mapping |
|---|---|
| P0/P1 draft | D2 → DEC-12, D3 → DEC-15, D4 → DEC-16, D6 → DEC-13, D7 → DEC-13, D8 → DEC-49, D10 → DEC-64 |
| P2 draft | D1 → DEC-29, D2 → DEC-03, D3 → S0.02 (DEC-05 to DEC-07), D4 → DEC-05, D5 → DEC-40, D6 → real-time rules of P2.11 (no DEC ID) |
| P3–P6 draft | D1 → DEC-03, D2 → DEC-09, D3 → DEC-23, D4 → DEC-11, D5 → DEC-10, D6 → DEC-22, D7 → DEC-45, D8 → DEC-46, D9 → DEC-14, D10 → DEC-12, DEC-15, DEC-16 |
