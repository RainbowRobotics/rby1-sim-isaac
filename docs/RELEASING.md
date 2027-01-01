# Releasing

Status: draft (S0.04), 2026-12-17. Normative once merged to dev.

This document defines how this repository versions, tags and publishes the
`rby1_sim` package and its pinned images, how long deprecated features keep
working, and which steps need a maintainer's approval. It replaces work-plan
task P1.16. Decision IDs (`DEC-xx`) refer to the
[decision register](decisions.md). Items the work plan does not settle are
marked "(S0 proposal)": they become binding when this file merges to dev,
unless a review changes them.

If you only use the simulator, the parts that matter to you are
[Versioning](#versioning), [Deprecation](#deprecation) and
[CHANGELOG](#changelog).

## What a release is

A release is one version `X.Y.Z` of the `rby1_sim` package. Each release has
all of the following (DEC-13, DEC-16):

| Artifact | Where | Notes |
|---|---|---|
| Git tag `sim-vX.Y.Z` | This repository | Never moved or deleted. |
| CHANGELOG entry `## [X.Y.Z] - YYYY-MM-DD` | `CHANGELOG.md` (repository root) | See [CHANGELOG](#changelog). |
| `release.toml` | Repository root, at the tagged commit | Pins the compatible image digests. `docker/release.env` and the README image table are generated from it (P1.04). |
| GitHub release | This repository | (S0 proposal) Body is the CHANGELOG entry. No binary assets. |
| Images | Docker Hub | Referenced by digest from `release.toml`. Image tags are separate from repository tags (DEC-13). |
| PyPI distribution `rby1-sim` | PyPI | From the first release at milestone M5 on (DEC-46). Until then, install from the git tag. |

Names: the PyPI distribution is `rby1-sim`, the import package is `rby1_sim`,
and the git tags are `sim-vX.Y.Z`. The Docker Hub repository `rby1-sim` is a
different thing: it holds the Core image with built-in MuJoCo, built in the
private Core repository (DEC-17).

## Versioning

### Package version

`rby1_sim` uses [Semantic Versioning 2.0.0](https://semver.org/). Its version
is independent of the Core version (DEC-16). A sim release does not
need a new Core release, and a Core release does not force a sim release.
`release.toml` states which Core and engine images a release works with.

| Bump | When |
|---|---|
| MAJOR | A change to the [public surface](#public-surface) that breaks existing use: something removed or renamed, a changed meaning, unit or default behaviour, or a major bump of a contract this repository owns (DEC-20). It also covers pinning an image whose documented default behaviour differs in a way users see. |
| MINOR | Backward-compatible additions: new commands, flags, profile keys, supported (robot, version, engine) combinations, or a minor contract bump. Also any release that starts a deprecation. |
| PATCH | Fixes that change no documented behaviour, documentation, and re-pinning to image digests that fix bugs only. This includes the re-pin from a release-candidate digest to the final Core digest (see [Release order](#release-order-across-repositories)). |

- (S0 proposal) The first release under this scheme is `sim-v1.0.0`.
- (S0 proposal) The version is declared once, in `pyproject.toml`
  (`[project] version`). `rby1_sim.__version__` reads it from the installed
  package metadata.
- The tag name, the package version, the top CHANGELOG entry and
  `release.toml` must agree. The release-consistency CI job (P1.12) fails if
  they do not.

### Public surface

These are covered by semver and by the [deprecation](#deprecation) rules:

- The `rby1-sim` CLI: commands, flags, output marked machine-readable
  (`--json`, `--print-config`), and [exit codes](decisions.md#exit-codes)
  (DEC-08).
- The documented Python API of `rby1_sim`.
- The typed profile schema (S0.08) and the profile and override keys it
  accepts.
- The `docker/*.sh` wrappers: their flags and environment variables.
- The engine images as [docker.md](docker.md) describes them: port 50051, the
  arguments, `ACCEPT_EULA`, `RBY1_SIM_CORE`, `rby1-reset`, the `ready` line, the
  meaning of `healthy`, and the exit codes.
- Contracts owned by this repository, listed in the
  [contract index](decisions.md#contract-index): typed profile,
  `release.toml`, pose stream, gripper asset `schema_version`.
- Install paths and extension points: [install paths](decisions.md#install-paths),
  the `rby1_sim.devices` entry point group, and `--gripper-dir`.

Not covered: undocumented modules, `tools/`, test harnesses, and CI files.

### Repository tags

- New releases are tagged `sim-vX.Y.Z` (DEC-13). (S0 proposal) Tags are
  annotated, and the tag message is `rby1-sim X.Y.Z`.
- A tag is never moved, deleted or reused. A broken release is fixed by a
  new release, never by re-tagging (see [ROLLBACK.md](ROLLBACK.md), S0.03).
- Three legacy tags give the existing images a matching checkout (DEC-13):
  `v0.10.7-isaac6.1.0-r1` → e241554, `v0.11.0-isaac6.2.0` → bcc288f,
  `v0.12.0-isaac6.2.0` → 4bb8828. All three exist since 2026-12-22.
  (S0 proposal) No new tags of the old `v<core version>-isaac<version>` form
  are created after these.
- (S0 proposal) This repository publishes no release-candidate tags.
  Release candidates exist only as Core images with `-rc.N` tags (DEC-26).

### Images and `release.toml`

- `release.toml` pins every image a release uses by digest
  (`<repository>@sha256:<digest>`), not by tag. P1.04 defines its schema
  (contract `release.toml` 1.0; 1.1 since P3.07 adds the Core image and
  control JSON pins, see [image.md](image.md)).
- Every pinned digest must already exist on Docker Hub when the release is
  tagged. The release-consistency check fetches each digest from the registry
  again to confirm this (P1.04).
- During development, `release.toml [dev] core_image` may point at a local
  Core image (P3). (S0 proposal) A release commit must not set any `[dev]`
  value, and release-consistency fails if one is set.
- Image tags on Docker Hub are never overwritten or deleted. A fix is a new
  image with a new tag and digest.
- Published binaries are stripped. Debug symbols are not shipped in any image
  (DEC-43).

### Branches

| Branch | Role |
|---|---|
| `dev` | Integration branch. Feature branches are tested and fast-forwarded into `dev`. The `Unreleased` CHANGELOG section lives here. |
| `next` | P3 integration branch. Fast-forwarded into `dev` only after P2-publish-done (public Core rc images, arm64, consumer re-validation P2.24b) and after the P3 exit checks pass, including P3.16 against the public rc digest. |
| `main` | Points at the newest release. Updated only by fast-forward to a release commit, with approval. On 2026-12-22 `main` was fast-forwarded once to 4bb8828, the tree that matches the 0.12.0 images (S0.05, DEC-49); it stays there until the first `sim-v` release. |
| `release/X.Y` | Back-port line for an older release. `release/0.12` was branched from 4bb8828 on 2026-12-22, when `main` was fast-forwarded there (DEC-49). |

## Deprecation

A deprecation is how an item on the [public surface](#public-surface) is
retired without breaking users at once. This covers wrappers, shims, aliases
and links to legacy paths (DEC-16). Examples planned so far:

- the flat-module import shim (P1.01),
- the `docker/run.sh` and `docker/run_sdk.sh` mappings of old flags and
  environment variables (P3.13),
- the `sim_gripper_bridge` shim (P3.12),
- the fallback to `assets/gripper/<name>/` for user grippers (P3.12b),
- the image path `/opt/rby1-sim-isaac/sdk`, kept as a symlink to
  `/opt/rby1/core` (DEC-10, P3.06).

### Deprecation window

Say an item is first deprecated in release N. It keeps working until **both**
of these have happened:

1. at least one more release (N+1) has shipped with it, and
2. 90 days have passed since release N was published.

It may be removed only in a release published after that point. Removing an
item is a breaking change, so the removal release is a MAJOR release
(DEC-16, P6.12).

The removal version is chosen when the item is deprecated. (S0 proposal)
It is the next MAJOR version after release N. If that MAJOR release ships
before the window has ended, the item stays in it. The CHANGELOG
then announces the following MAJOR version as the new removal version. An
item is never removed earlier than the version its warning names.

Changes the work plan schedules as breaking changes of a MAJOR release do not
go through this window. They are announced in advance instead (DEC-64).
Examples: the servo environment variables become errors that name the
replacement override key (P3.03), and standalone mode is removed (DEC-22).

### Warning format

Every use of a deprecated item prints one warning per process. The warning
names the item, the release that deprecated it, the removal version, the
earliest removal date (release N plus 90 days) and the replacement:

```text
DEPRECATED: `<item>` is deprecated since rby1-sim X.Y.Z and will be removed in
rby1-sim A.0.0 (not before YYYY-MM-DD). Use `<replacement>` instead.
See <migration page>.
```

- Python code raises `FutureWarning`, which Python shows by default, unlike
  `DeprecationWarning` (DEC-16). (S0 proposal) Shell wrappers and the image entry
  point write the same text to stderr.
- A deprecation warning never changes the exit code.

### Tracking

- Each deprecation gets a line under `### Deprecated` in the CHANGELOG entry of
  release N. The removal gets a line under `### Removed` in the removal
  release.
- (S0 proposal) Open deprecations are listed in `docs/deprecations.md`. The
  table has these columns: item, replacement, deprecated in, earliest removal
  date, removal version, task. The first change that deprecates something
  creates the file. Before a MAJOR release, the release checklist compares
  this table with the code.

## CHANGELOG

`CHANGELOG.md` at the repository root records every release.

- (S0 proposal) Format: [Keep a Changelog 1.1.0](https://keepachangelog.com/en/1.1.0/),
  with the sections `Added`, `Changed`, `Deprecated`, `Removed`, `Fixed` and
  `Security`, plus a `Compatibility` section. `Compatibility` lists the
  pinned Core and engine images (version and digest), the minimum Core
  version for the plant protocol ([compatibility matrix](decisions.md#compatibility-matrix),
  DEC-05) and the support matrix (DEC-58). It also says when an image is
  experimental (arm64 Isaac, DEC-47) or a release candidate.
- An `## [Unreleased]` section sits at the top on `dev`. A change visible to
  users adds its entry in the same commit that makes the change.
- Entries cite decision and task IDs where they help (`DEC-31`, `P3.08`).
- Behaviour changes are announced before they merge (DEC-64):
  - P1 changes go into README and CHANGELOG before the P1 merge into `dev`.
  - P2 release notes and the consumer re-validation table are ready before
    the Core release candidate.
  - The P3 migration page and consumer notices come two weeks before `next`
    merges into `dev`.
- Public text contains no values measured on a robot except aggregates
  approved for release (DEC-28), no protection thresholds or timings
  (DEC-33), and no credentials. Notes on protection say which checks
  apply to which joint, without values (DEC-28, DEC-33). Generated files and
  release notes contain no commit author emails (DEC-27).

## Approval gates

Each action below needs its own explicit approval from a maintainer. One
approval covers one action on one named commit, tag or digest. An approval
does not carry over to a rebuilt artifact or a different commit (DEC-65).

| Action | Gate | Decision |
|---|---|---|
| Creating or pushing a tag (release or legacy) | Maintainer approval | DEC-13, DEC-65 |
| Updating `main` (fast-forward only) | Maintainer approval | DEC-49, DEC-65 |
| Publishing a GitHub release | Maintainer approval | DEC-65 |
| Pushing an image to Docker Hub, including `-rc.N` images and creating a Hub repository | Maintainer approval. In CI, this is the required-reviewer approval of the promotion workflow (DEC-17). | DEC-17, DEC-24, DEC-26 |
| Publishing to PyPI | Maintainer approval. The first upload also needs the publisher credentials to exist. | DEC-46, DEC-65 |
| Yanking a PyPI version | (S0 proposal) Maintainer approval | — |
| Renaming the repository to `rby1-simulator` | Maintainer approval, task P6.09. The old name is never reused. | DEC-15 |
| Making a repository public | Maintainer approval | DEC-65 |
| Archiving a repository, cleaning up Docker Hub, deploying the manual live | Maintainer approval | DEC-65 |

Further rules:

- Until the image CI path (P3.15) is green, each manual Isaac image push is
  approved on its own. It is built from a clean tree, without a registry
  cache, and with stripped binaries (DEC-24).
- Once P3.15 is green, images are pushed by digest only through the
  promotion workflow in a public repository. Until then, the manual-push rule
  above applies. The promotion workflow checks the public boundary first. The
  private Core repository holds no Docker Hub token (DEC-17).
- (S0 proposal) Each approval is recorded together with the SHA or digest it
  covers: as the environment review in the promotion workflow for image
  pushes, and in the GitHub release draft for everything else.
- Merging into `dev` needs no release approval. It still needs green CI.

## Release order across repositories

The engine images copy Core from a Core image (P3.06), and `release.toml`
pins both. So a sim release depends on a Core release:

1. **Core release candidate (M4).** Core CI builds the `-rc.N` images, and
   the public promotion workflow pushes them to Docker Hub by digest, with
   approval (DEC-17, DEC-26).
2. **P3 into `dev`.** `next` is fast-forwarded into `dev` only after
   P2-publish-done (rc public, arm64, P2.24b) and after P3.16 passes against
   the public rc digest.
3. **Core main release (M6).** This comes after the Core feature work is done
   and after its real-robot regression (DEC-61).
4. **Sim release (M5).** It is built on the Core main image digest. The
   engine images are built from it and pushed, and `release.toml` pins those
   digests.

M6 comes before M5. If a sim release has to ship before M6, its
`release.toml` pins the rc digest, and the CHANGELOG `Compatibility` section
says so. After M6, a PATCH release re-pins to the Core main digest.

## Release procedure

Step 1 is ordinary work on `dev`. Each step from 3 on that is marked
**(gate)** waits for its own approval.

1. **Prepare on `dev`.**
   - CI is green: lint, unit, codec, assets, release-consistency,
     public-boundary and SPDX (P1.12).
   - `LICENSE` is Apache-2.0, and `NOTICE` lists every third-party file with
     its own license (DEC-12, DEC-42, DEC-62).
   - If the release changes the plant, images or servo behaviour, the manual
     GPU gate for its phase has passed (P1.14 or P3.16; where a gate needed
     a ruling, it is under
     [Acceptance rules](decisions.md#acceptance-rules), for example DEC-90
     for item 8 of P1.14). Its summary is in the CHANGELOG.
   - The announcements due under DEC-64 are out.
   - The vendored plant protocol snapshot is byte-identical with the pinned
     Core image (P3.01, DEC-67). CI here only checks it against its own
     sha256 pins, because the Core repository is private:
     `python tools/ci/plant_protocol_snapshot.py compare --image IMAGE`
     exits 0, or 4 and lists the files that differ. After a Core protocol
     change, `update --image IMAGE --source TEXT` copies the new files and
     pins. The Core repository's CI gets a job that runs the same comparison
     on every change, from a checkout of this repository at the pinned release:
     `python3 -I tools/ci/plant_protocol_snapshot.py compare --dir CORE/sim/protocol`.
2. **Choose the version** by the [bump rules](#package-version). If it is a
   MAJOR release, check that every deprecation it removes is past its window.
3. **Build and push images (gate).** Build the engine images on the pinned
   Core digest. Push them by digest through the promotion workflow (before
   P3.15 is green: a manual push under the rule in
   [Approval gates](#approval-gates)). Record the digests. Skip this step
   if no image changes. Isaac images are pushed as DEC-24 and DEC-72 say.
   The Core image must carry the notices of its third-party software
   (`app/licenses/THIRD_PARTY_NOTICES.md`, Core after 0.12.0);
   `python -m rby1_sim.image build` prints a note when they are missing.
4. **Release commit on `dev`.** (S0 proposal) Commit message
   `release: sim-vX.Y.Z`. The commit:
   - sets the version in `pyproject.toml`;
   - turns `## [Unreleased]` into `## [X.Y.Z] - YYYY-MM-DD` and opens a new
     empty `Unreleased` section;
   - updates the `release.toml` pins, with no `[dev]` values;
   - regenerates `docker/release.env` and the README image table (P1.04);
   - updates `docs/deprecations.md`.

   CI must be green on this commit, including the registry lookup of every
   digest.
5. **Fast-forward `main` (gate).** Run `git merge --ff-only` to the release
   commit. If `main` cannot fast-forward, stop and report.
6. **Tag (gate).** Create the annotated tag `sim-vX.Y.Z` on the release
   commit and push it. Check it with `git ls-remote --tags origin`.
7. **GitHub release (gate).** Publish it from the tag, with the CHANGELOG
   entry as the body.
8. **PyPI (gate, from M5 on).** CI builds the sdist and wheel from the tag and
   uploads them. This comes last, because a version uploaded to PyPI can never
   be uploaded again.
9. **Verify.** On a clean machine or container:
   - install the release (`pip install rby1-sim==X.Y.Z`, or from the git
     tag before M5);
   - pull the pinned digests;
   - run `rby1-sim doctor`.

   Record any failure and handle it as described under
   [If a release is bad](#if-a-release-is-bad).

## Patch and back-port releases

- A PATCH release of the newest line follows the same procedure from `dev`.
- (S0 proposal) A fix for an older line is cherry-picked onto `release/X.Y`.
  If that branch does not exist, create it from the line's newest tag. The fix
  is tagged `sim-vX.Y.(Z+1)` from that branch, and `main` does not move. The
  fix lands on `dev` first, unless it does not apply there.
- Back-port releases use the same approval gates.

## If a release is bad

[ROLLBACK.md](ROLLBACK.md) (S0.03) has the full procedure. In short:

- Users go back to the previous tag. Its `release.toml` still pins the
  previous digests.
- Nothing published is overwritten: tags stay, Docker Hub tags stay, and PyPI
  versions are only yanked.
- The fix ships as a new PATCH release.
- [Escape hatches](ROLLBACK.md#escape-hatches): `IMAGE_CHECK=0` lets a run
  start with an image of another release than the checkout, and
  `--plant-protocol legacy` selects legacy mode while Core still offers it
  (DEC-05).

## Related decisions

| Topic | IDs |
|---|---|
| Versioning, tags, deprecation | DEC-13, DEC-16, DEC-20, DEC-49 |
| Announcements | DEC-64, DEC-05 |
| Approval gates | DEC-65, DEC-15, DEC-46 |
| Image publishing | DEC-17, DEC-24, DEC-26, DEC-43, DEC-47 |
| Release order | DEC-61, DEC-26 |
| Public boundary in release text | DEC-27, DEC-28, DEC-33 |
| Licensing of published files | DEC-12, DEC-42, DEC-62 |
