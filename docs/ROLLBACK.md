# Rollback procedure

Status: draft (S0.03), 2026-12-17. Normative once merged to dev.

This page says how to get back to a working simulator when a release, an image
or a Core change breaks something. It covers users (pick an older release or
use an escape hatch) and maintainers (publish a fix without rewriting history).
Decision IDs (`DEC-xx`) are defined in [docs/decisions.md](decisions.md). Task
IDs (`P3.16`) are tasks of the redesign work plan, as explained there. The procedure is rehearsed in P3.16 (see
[Rehearsal](#rehearsal-p316)).

## Principles

- **Never rewrite what was published.** No force-push to `dev` or `main`, no
  moved or deleted git tags, no overwritten Docker Hub tags and no tags deleted as part of a rollback, no
  deleted PyPI releases. A rollback is always a new commit, a new pin and a new
  release.
- **Older releases stay usable.** A repository tag and the image digests its
  `release.toml` pins form a pair that keeps working. Going back means choosing
  an older pair.
- **Escape hatches are temporary.** They get you running while a fix is made.
  Open an issue when you use one, so the cause gets fixed.
- **Publishing needs approval.** Each tag, `main` update, release, Docker Hub
  push and PyPI yank or upload made during a rollback needs its own approval
  (DEC-65).
- **A rollback never moves a robot.** Rolling back the simulator does not touch
  any robot. Robot-side steps follow the private Core repository and need the
  operator's explicit confirmation (DEC-65).

## Quick reference

| Situation | First step | Section |
|---|---|---|
| A new simulator release misbehaves | Check out the previous repository tag, or install the previous package version | [Go back to a previous release](#go-back-to-a-previous-release) |
| `rby1-sim run`, `run.sh` or `run_sdk.sh` refuses the image (exit 4) | Check out the repository tag the message names and use its scripts | [Go back to a previous release](#go-back-to-a-previous-release) |
| A new Core misbehaves with an older plant in torque mode | Start Core with `--plant-protocol legacy` | [Escape hatches](#escape-hatches), [Core](#core-private-repository) |
| Joint protection trips during normal use | Turn protection off for that run and report the trip | [Escape hatches](#escape-hatches) |
| A published image is broken | Publish a fixed image under a new tag and re-pin `release.toml` | [Docker Hub images](#docker-hub-images), [Re-pin](#re-pin-releasetoml) |
| A published PyPI release is broken | Yank it and publish a fixed version | [PyPI](#pypi) |
| A change on `dev` is broken | Fix forward with a new commit | [Branches](#branches) |

## For users

### Go back to a previous release

The images hold Core. `src/` and `assets/` come from your checkout, so the image
and the checkout must belong to the same release.

1. Find the last release that worked for you in the CHANGELOG or in the
   README section "Supported images".
2. Check out its repository tag:

   ```bash
   git fetch --tags
   git checkout sim-vX.Y.Z          # releases after the restructure (DEC-13)
   git checkout v0.12.0-isaac6.2.0  # images published before it (legacy tags, DEC-13)
   ```

   The legacy tags are `v0.10.7-isaac6.1.0-r1`, `v0.11.0-isaac6.2.0` and
   `v0.12.0-isaac6.2.0`. The `release/0.12` branch matches the 0.12.0 images
   (DEC-49).
3. Run as usual. From P1.04 on, the launch scripts take the image digests from
   the `release.toml` of the checkout, so the tag alone selects the matching
   images. Before P1.04, use the image tag listed for your repository tag in
   "Supported images".
4. Once the package is on PyPI (DEC-46), install the matching version:

   ```bash
   pip install "rby1-sim==X.Y.Z"
   ```

   An exact `==` pin also installs a yanked version, so you can stay on a
   release while you wait for its fix.

### Escape hatches

| Hatch | Where | Effect | Use it when |
|---|---|---|---|
| `IMAGE_CHECK=0` | `docker/run.sh`, `docker/run_sdk.sh` | Up to `v0.12.0-isaac6.2.0` it silences the image/checkout mismatch warning. Since P3.13 it is `rby1-sim run --allow-mismatch`: an engine image that fails the label check starts anyway. It never starts an image without a simulator. | You test an image of your own on purpose. The pair is unsupported. Expect position errors and joint-limit faults. |
| `--plant-protocol legacy` | `app_main` (P2.06) | Core uses the legacy plant protocol: byte-identical packets, no liveness or `t` checks, no observation model and no protection (DEC-05). `auto` already picks legacy for a plant that sends no HELLO. `legacy` forces it. | A new Core misbehaves in torque mode and you run it with a 4bb8828 or P1 plant. A P3 torque plant cannot use legacy mode: it refuses to start (exit 4). |
| Protection off | `--control-override '{"protection":{"enabled":false}}'` (P2.06, P2.11c), profile key `protection.enabled = false` and `rby1-sim run --no-protection` (P3.08), wrapper variable `PROTECTION=0` (P3.13) | INP, BIG, JAM and CUR checks stop tripping (DEC-31). | A trip stops a test that does not trip on the robot. Report it with the trip log as a false trip. Switching that check off by default needs a recorded decision (DEC-31, [Turning a default off](#turning-a-default-off)). |

Each hatch is available from the task named in its row. Flags and variables of
later phases do not exist in older releases.

Since P3.03 the plant on `next` has no Python servo and no legacy link: legacy mode needs the plant of a repository
tag before the torque plant (the last P1/P2 release tag) together with Core's `--plant-protocol legacy`. The
system-identification workflow stays pinned to that legacy tag until its torque-mode port (P6.03) is done; P6.03
does not block the torque plant.

## For maintainers

### Branches

- **Simulator `dev` and `main`.** No force-push. Fix forward with new commits.
  (S0 proposal) Reverting a single non-merge commit counts as a fix-forward
  commit. Merge commits are not reverted, as on Core `dev`.
- **`next`.** P3 is developed on `next` and fast-forwarded into `dev` only after
  the rc images are public and P3.16 passes with their public digests. If P3.16
  fails, `next` is not merged. Nothing on `dev` has to be undone.
- **Release branches.** A fix for a maintained release line goes on its
  `release/X.Y` branch (S0 proposal). The fix is cherry-picked to `dev` if it
  applies there.

### Git tags

Repository tags (`sim-vX.Y.Z` and the legacy tags) are never moved or deleted.
A bad release is replaced by a new patch release. Tagging needs approval
(DEC-65).

### Re-pin `release.toml`

Use this when the images a release pins are broken and the images of an earlier
release are good.

1. Branch from the tip of the line that shipped the bad release (`dev` or
   `release/X.Y`).
2. In `release.toml`, set the image digests back to the last known-good
   digests. Copy them from the `release.toml` of the last good tag. Pin by
   digest, never by tag alone.
3. Regenerate `docker/release.env` and the README image table:
   `python -m rby1_sim.release --write`, then `python -m rby1_sim.release --check`
   (with `src/` on `PYTHONPATH`). The release-consistency CI job must pass.
4. Make sure the checkout still matches the re-pinned images. If `src/` or
   `assets/` changed since the good release in a way the old images do not
   support, re-pinning is not enough. Revert those changes in the same branch,
   or tell users to check out the old tag instead.
5. Add a CHANGELOG entry: "Rollback: images pinned back to those of
   `sim-vA.B.C`", with the reason and the issue link.
6. (S0 proposal) Release it as the next patch version, after approval. Mark
   the bad release "do not use" in the CHANGELOG and in "Supported images".

### Docker Hub images

- **Tags are immutable.** A published tag is never overwritten, and a rollback
  never deletes one. This also holds for release-candidate tags.
- **Release candidates have their own tags** (`-rc.N`, DEC-26). A failed rc is
  replaced by `-rc.N+1`. Final tags are pushed by digest through the promotion
  workflow (DEC-17). An rc tag never turns into a different image under the
  same name.
- **A broken final image** is fixed by a new tag: the next version, or a
  `-r<rebuild>` suffix for a rebuild of the same release (README "Docker image
  tag convention"). Then re-pin `release.toml` and mark the broken tag "do not
  use" in "Supported images" and the release notes.
- Every push needs approval (DEC-24, DEC-26, DEC-65). Until the CI path (P3.15)
  is green, manual pushes follow the DEC-24 rules. Removing old tags is Hub
  cleanup (P6.11, separately approved), never part of a rollback.

### PyPI

- **Yank, never delete** ([PEP 592](https://peps.python.org/pep-0592/)).
  Installers skip a yanked version unless it is pinned exactly with `==`. The
  yank reason names the fixed version.
- PyPI never accepts a re-upload of a file name, so the fix always gets a new
  version number.
- Yanking and publishing need approval (DEC-46, DEC-65).

### Core (private repository)

Core lives in the private Core repository. This section records the rules this
repository relies on.

- **Runtime fallback.** If torque mode has a defect, Core runs in legacy mode
  with `--plant-protocol legacy` together with a 4bb8828 or P1 plant
  (compatibility matrix in [docs/decisions.md](decisions.md#compatibility-matrix)).
  `auto` picks legacy for such plants for one release. After that the default
  becomes `torque`, with notice in advance (DEC-05). (S0 proposal) Legacy mode
  stays in Core for at least the DEC-16 window after the default changes. Its
  removal is announced like any behaviour change (DEC-64).
- **No force-push on Core `dev`.** Merges are not reverted, because a later
  revert of the revert is costly and error-prone. Defects are fixed forward
  with new commits.
- **Robot builds.** Each push to Core `dev` also produces robot packages.
  Packages from a range are installed on robots only after that range passes
  the robot smoke test (P2.02b). If the smoke test fails, the range stays
  uninstalled until a fix-forward commit passes the same smoke test.
- **Robots.** A temporary Core deployment on a robot is undone with the private
  Core repository's procedure. The target address is checked and the operator
  confirms explicitly before anything runs (DEC-65).
- Core images on Docker Hub follow [Docker Hub images](#docker-hub-images).

### Turning a default off

An escape hatch changes one run. Changing a default as a rollback, for example
turning a protection check off by default or changing the `--plant-protocol`
default, is a decision change. It needs a new `DEC` row and an explicit approval
recorded in the change (DEC-31, and step 5 of "How to change a decision" in
[docs/decisions.md](decisions.md#how-to-change-a-decision)).

## Rehearsal (P3.16)

P3.16 item (h) rehearses this procedure in simulation before `next` merges into
`dev`. Nothing is published to production registries and no robot is used.
(S0 proposal) The drills are:

1. **Previous release.** In a clean clone, check out the previous repository
   tag, pull its pinned digests and run a headless smoke test.
2. **Re-pin.** On a scratch branch, re-pin `release.toml` to the previous
   digests and regenerate the derived files. The release-consistency job
   passes. The branch is not tagged or merged.
3. **Core legacy fallback.** Repeat the P2.19b legacy check with the
   release-candidate Core and `--plant-protocol legacy`.
4. **Refusals.** A P3 torque plant with a Core ≤ 0.12.0 refuses with exit 4. A
   mismatched image/checkout pair refuses with exit 4, and starts with
   `IMAGE_CHECK=0`.
5. **Protection off.** `rby1-sim run --no-protection` starts with protection off,
   and the startup log shows it.
6. **Registries.** `release.toml` pins digests, not tags. A PyPI yank is
   rehearsed on a test index if a test account exists. Otherwise this step is
   recorded as not run.

Results go into the P3.16 report ([acceptance/p3.md](acceptance/p3.md)). A failed drill blocks the
`next` → `dev` merge.
