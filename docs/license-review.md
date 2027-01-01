# License review before the LICENSE commit (P6.08)

Status: **S0.05 is done** (2026-12-22, approved by the project owner). `LICENSE`, `NOTICE` and the other points of
[What S0.05 added](#what-s005-added) are in the repository. **One question is not answered here: whether the
Isaac Sim base image may be redistributed** (finding 10). The project keeps publishing the images as DEC-24
decided (DEC-72); that is not a statement that redistribution is permitted.

This is the final review of how this repository and its engine images are licensed. It was written ahead of S0.05,
on 2026-12-20, against the tree that added this memo and a locally built engine image of the same line (model M
v1.3). It records what S0.05 had to add and what the CI check enforces.

The decisions behind it are in [decisions.md](decisions.md):

- DEC-12: code is Apache-2.0, with SPDX headers and copyright Rainbow Robotics.
- DEC-42: our own assets are Apache-2.0 as well.
- DEC-62: third-party files keep their own licenses and are listed in a `NOTICE` that we write. A
  customer-specific logo in Core stays out of simulator images. Existing commits are published as they are.

## The CI check

`tools/ci/check_license.py` (CI job `license`) enforces these rules:

- `LICENSE` holds the Apache License 2.0 text and `NOTICE` exists.
- `pyproject.toml` declares `license = "Apache-2.0"`.
- Every tracked source file has an `SPDX-FileCopyrightText` line and `SPDX-License-Identifier: Apache-2.0` in its
  first ten lines. Sources are Python, shell and C/C++ files, files with a shebang, and, since this review,
  Dockerfiles (`Dockerfile`, `*.Dockerfile`) and GitHub workflows (`.github/workflows/*.yml`). Build and CI
  definitions ship in the image or run with repository rights, so they are covered too.
- A file with another license identifier must be listed in `NOTICE`.
- A vendored snapshot declares its license in its `SNAPSHOT.toml` instead, because its files must stay
  byte-identical to their source.

Until S0.05 the job failed on exactly two findings, `LICENSE` and `NOTICE` missing. Since S0.05 it passes.

## Findings

| # | Area | Finding | Action |
|---|---|---|---|
| 1 | Source headers | 265 header lines read `Copyright (c) 2026 Rainbow Robotics`, all with `Apache-2.0`. The vendored plant protocol snapshot is covered by its `SNAPSHOT.toml` (Apache-2.0, Rainbow Robotics). | None |
| 2 | Files derived from NVIDIA samples | Eight files carry `Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES`, all under Apache-2.0: `src/rby1_sim/common/constants.py`, `common/udp_link.py`, `devices/sim_dynamixel_bus.py`, `isaac/app.py`, `isaac/force_ui.py`, `isaac/robot.py`, `isaac/task.py`, `tools/golden/reference_servo.py`. Only `udp_link.py` also names Rainbow Robotics. Apache-2.0 section 4(b) asks that modified files carry a notice that they were changed. | **Done** (S0.05): `SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics` under the NVIDIA line of the other seven, and a `NOTICE` line saying that portions derive from NVIDIA Isaac Sim examples (Apache-2.0). The NVIDIA line stays. |
| 3 | Assets and data without a header | Robot and gripper USD (17), JSON (180), golden servo vectors `.f64` (59), one PNG and one SVG in `docs/`, TOML schema fixtures (4), the two `release.toml` test fixtures, `.gitignore`, `.dockerignore`, `docker/release.env`, `tools/golden/requirements.txt`. DEC-42 puts our own assets under Apache-2.0, and the root `LICENSE` covers them; none is third-party. | None needed. An optional `REUSE.toml` ([REUSE 3.2](https://reuse.software/spec-3.2/)) could state the license per glob, so that each file carries its license in machine-readable form; this is a proposal, not decided. |
| 4 | Asset metadata | The two gripper USD files hold home-directory paths in their root-layer metadata. This is already exempted and tracked in `tools/ci/public_boundary.toml`, to be cleaned with the next asset re-save (P5.06). | None here |
| 5 | Python package | Checked offline: the wheel built from a copy of this tree with placeholder `LICENSE` and `NOTICE` files, by setuptools 84.2.1 (`pyproject` requires 77 or newer). It has `Metadata-Version: 2.4`, `License-Expression: Apache-2.0`, and `License-File: LICENSE` and `License-File: NOTICE`. Both files are in `dist-info/licenses/`. | None: setuptools picks both files up by default |
| 6 | Engine image, plant part | The `sim-tree` stage of `docker/isaac.Dockerfile` copies only `pyproject.toml`, `README.md` and `src/rby1_sim`. The image's `rby1_sim` dist-info therefore has no `licenses/` directory, and `/opt/rby1/sim/licenses/` holds only `NOTICE.md`. Apache-2.0 section 4(a) asks that a copy of the license goes with the distribution. | **Done** (S0.05): `LICENSE` and `NOTICE` go into `/work` in `sim-tree` (the dist-info then carries them) and into `/opt/rby1/sim/licenses/`; `tests/image/test_dockerfile.py` checks it. `docker/mujoco.Dockerfile` had the same gap and got the same fix |
| 7 | Engine image, Core part | Core's `app/assets/` ships Roboto Regular, Medium and Bold, version 2.137. The font name table reads "Copyright 2011 Google Inc." and "Licensed under the Apache License, Version 2.0". But `/opt/rby1/core/app/licenses/` holds only MuJoCo's third-party notices, with no Roboto entry. Yet `docker/isaac/NOTICE.md` points to that directory for Core's third-party notices, and DEC-62 names Roboto as an example. | **Done** (S0.05): a Roboto row in `docker/isaac/NOTICE.md`, and in `docker/mujoco/NOTICE.md`, whose image copies the same Core. Since P2.25b Core lists its fonts itself (finding 11), and the rows are gone |
| 8 | Customer logo | The image holds no customer-specific logo. A search for `*logo*` under `/opt/rby1` finds one file, the Rainbow Robotics logo. DEC-62 holds for this build, but no check keeps it so. | Proposal: an image check that refuses a list of asset hashes, stored as hashes like the private names in `public_boundary.toml`, so the public check does not name the customer |
| 9 | Engine image, SDK | `rby1-sdk` 0.10.2 declares `License: Apache-2.0` and ships `LICENSE` and `NOTICE` in its dist-info. | None |
| 10 | NVIDIA base | `docker/isaac/NOTICE.md` points to `/isaac-sim/LICENSE.txt`, `ThirdPartyNotices.txt` and `PACKAGE-LICENSES/`, and all three are in the 6.2.0 base. EULA consent stays explicit (DEC-45). Whether NVIDIA's terms let us redistribute the base layers inside the engine images we publish on Docker Hub was **not** checked (see "Not checked"). | **Not answered.** Publishing follows DEC-24; building the image locally from the `Dockerfile` instead is a deferred option. DEC-72 |
| 11 | Libraries in Core | `app_main` is linked statically with about 30 libraries, and the published images up to 0.12.0 carry no third-party notices of Core. | **Done** (P2.25b, 2027-01-02, in the Core repository): the Core image build writes `app/licenses/THIRD_PARTY_NOTICES.md`, the license texts and an SPDX 2.3 SBOM, and fails when one is missing or the list and the linked binary disagree. Both engine images copy them with Core, and their `NOTICE.md` point there. `python -m rby1_sim.image build` prints a note for an older Core |

## What S0.05 added

1. `LICENSE`: the unmodified Apache License 2.0 text, taken from
   <https://www.apache.org/licenses/LICENSE-2.0.txt> (11358 bytes, sha256
   `cfc7749b96f63bd31c3c42b5c471bf756814053e847c10f3eb003417bc523d30`). It is byte-identical with the copy that
   Debian's `base-files` installs as `/usr/share/common-licenses/Apache-2.0`. The check looks for its title,
   version line and terms heading.
2. `NOTICE`:
   - the copyright line `Copyright (c) 2026 Rainbow Robotics`;
   - the portions derived from NVIDIA Isaac Sim examples (finding 2);
   - every third-party file by path, with its license and copyright holder (none in the repository today; one
     entry per line, the path first).

   Third-party parts of the engine image go in `docker/isaac/NOTICE.md`, not in this `NOTICE`, because they are
   not in the repository: Roboto (finding 7), NVIDIA Isaac Sim and rby1-sdk.
3. The Rainbow Robotics copyright line in the seven NVIDIA-derived files (finding 2).
4. `LICENSE` and `NOTICE` in the image (finding 6).

`python tools/ci/check_license.py` reports no problems, so the `license` job is green.

**Third-party files, checked again on 2026-12-22.** No tracked file is missing from `NOTICE`: every source file
has an Apache-2.0 header, no file names another copyright holder than Rainbow Robotics and NVIDIA, and the USD
files hold no license or copyright text and embed no third-party file (they name the material `OmniPBR.mdl`,
which Isaac Sim ships, and carry an empty `isaac:license` attribute). Three files without the NVIDIA line hold
lines that moved there from the files of finding 2: `src/rby1_sim/models/registry.py`,
`src/rby1_sim/common/paths.py` and `src/rby1_sim/devices/gripper_servers/rb_gripper.py`. The lines are specific to
RB-Y1 (joint tables, the asset path, the gripper's units), so they keep the Rainbow Robotics header alone.

## Not checked

- Whether the Isaac Sim base image may be redistributed. The engine images are published on Docker Hub with the
  NVIDIA base layers inside them. Whether the license terms of the Isaac Sim container allow that, and under what
  conditions (attribution, EULA acceptance by the end user, a registry restriction), was not answered. The plan
  lists this as unverified, and this review does not settle it: the notice files in the base (finding 10) say what
  ships, not whether we may ship it. The recorded decision (2026-12-22, DEC-72) keeps DEC-24 and
  defers the switch to images that each user builds locally. No legal answer was obtained.
- Whether the NVIDIA samples these files came from had a `NOTICE` of their own. Apache-2.0 section 4(d) would
  carry it forward. The original sample versions are not identified in this repository.
- The origin of the icons in Core's `app/assets/`. Core's own third-party notices are Core's responsibility
  (finding 11).
- Legal review. This memo applies the recorded decisions; it is not legal advice.
