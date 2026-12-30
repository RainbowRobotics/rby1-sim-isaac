#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# Push the bump branch of a hub_bump.py plan (P3.15b), once per Core version, from a checkout of the base branch.
#
#   PLAN=bump.json REMOTE=https://github.com/OWNER/REPO [TOKEN=...] tools/ci/hub_bump_push.sh
#
# A branch that exists already is left alone (a later poll must not undo work pushed onto it) and the script says so.
# Otherwise it applies the plan, commits as github-actions[bot] and pushes. TOKEN, when set, is sent as an HTTP
# header for this script's git calls only: it is never written to the checkout's git config.
#
# Writes pushed=true|false and branch=<name> to $GITHUB_OUTPUT and a line to $GITHUB_STEP_SUMMARY when they are set.
# Exit codes (DEC-08): 0 the branch was pushed or already existed; 3 a git step failed (remote unreachable, no
# permission, push refused) or the plan cannot be applied; 4 the plan names an unexpected branch or contradicts
# release.toml. git's own status is printed, not passed through, so the workflow sees DEC-08 codes only.
set -euo pipefail

: "${PLAN:?PLAN names the plan hub_bump.py poll wrote}"
: "${REMOTE:?REMOTE names the repository to push to}"
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
python=${PYTHON:-python3}

field() {
  "$python" -c 'import json, sys; bump = json.load(open(sys.argv[1]))["bump"]; print(bump[sys.argv[2]] if bump else "")' \
    "$PLAN" "$1"
}

say() {
  echo "[hub_bump] $*"
  if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then echo "$*" >>"$GITHUB_STEP_SUMMARY"; fi
}

output() {
  if [ -n "${GITHUB_OUTPUT:-}" ]; then echo "$1" >>"$GITHUB_OUTPUT"; fi
}

# fail <status> <message>: a git failure is an environment problem, DEC-08 exit 3
fail() {
  echo "[hub_bump] ERROR: $2 (git exit $1)" >&2
  exit 3
}

remote_git() {
  if [ -n "${TOKEN:-}" ]; then
    git -c "http.extraheader=AUTHORIZATION: basic $(printf 'x-access-token:%s' "$TOKEN" | base64 | tr -d '\n')" "$@"
  else
    git "$@"
  fi
}

branch=$(field branch)
if [ -z "$branch" ]; then
  say "the plan holds no bump; nothing to push"
  output "pushed=false"
  exit 0
fi
case $branch in
  bump/rby1-sim-[0-9]*.[0-9]*.[0-9]*) ;;
  *) echo "[hub_bump] ERROR: unexpected branch name '$branch' in $PLAN" >&2; exit 4 ;;
esac
output "branch=$branch"

# git ls-remote --exit-code: 0 found, 2 not found, anything else is an error (network, permissions)
status=0
remote_git ls-remote --exit-code --heads "$REMOTE" "refs/heads/$branch" >/dev/null || status=$?
if [ "$status" -eq 0 ]; then
  say "\`$branch\` exists already; left as it is"
  output "pushed=false"
  exit 0
elif [ "$status" -ne 2 ]; then
  fail "$status" "cannot list the branches of $REMOTE"
fi

"$python" "$here/hub_bump.py" apply --plan "$PLAN"
version=$(field core_version)
commit=$(field core_commit)
sdk_commit=$(field sdk_commit)
sdk_moved=$(field sdk_moved)
sdk_note="rby1-sdk: unchanged ($sdk_commit)."
if [ "$sdk_moved" = "True" ]; then
  sdk_note="rby1-sdk: the Core was built against $sdk_commit, not the pinned commit. Re-sync the assets
(tools/sync_urdf_to_usd.py) and the rby1-sdk pins (tools/ci/sdk_pin.py) by hand."
fi

git switch --quiet --create "$branch" || fail $? "cannot create the branch $branch in the checkout"
message=$(cat <<EOF
build(release): pin the rby1 Core $version images from Docker Hub

Docker Hub has labelled rby1-sim Core images of $version ($commit) for every
model release.toml pins. This pins them by digest (core_image) with their
control JSON hash; tools/ci/hub_bump.py wrote it (P3.15b).

$sdk_note

Before merging: build the engine images from these Core images (images.yml),
promote them by digest (DEC-17), pin their digests here, and replace the
[core] summary.
EOF
)
git -c user.name="github-actions[bot]" -c user.email="41898282+github-actions[bot]@users.noreply.github.com" \
  commit --quiet --all --message "$message" || fail $? "cannot commit the bump"
remote_git push --quiet "$REMOTE" "HEAD:refs/heads/$branch" || fail $? "cannot push $branch to $REMOTE"
say "pushed \`$branch\`: rby1 Core $version ($commit)"
output "pushed=true"
