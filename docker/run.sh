#!/usr/bin/env bash
# Run RBY1 Isaac Sim GUI container (Standalone mode)
# - Isaac Sim GUI is displayed on the host display via X11
# - RBY1 robot is automatically spawned and operated via internal PD control
#
# Usage:
#   ./docker/run.sh                       # standalone, no gripper (default)
#   ./docker/run.sh --image 0.12.0-m_v1.2-isaac6.2.0
#   ./docker/run.sh --image rainbowroboticsofficial/rby1-sim-isaac:0.12.0-m_v1.2-isaac6.2.0
#   ./docker/run.sh --gripper --gripper-name rb_gripper
#   ./docker/run.sh --gripper --no-sim-gripper
#   GRIPPER_NAME=rb_gripper ./docker/run.sh
#
# Optional environment variables:
#   IMAGE_NAME       docker image (default: DEFAULT_IMAGE below)
#   IMAGE_CHECK      0 = do not warn when the image is of another release than this checkout
#   HEADLESS         1 = no GUI windows (simulation --headless, core RBY1_HEADLESS=1); recommended for SDK runs
#   CPUSET           pin the container to CPU cores (docker --cpuset-cpus); give it 16+ cores
#   CACHE_CHOWN      1 = chown the cache folders to 1234 (sudo) instead of granting uid 1234 an ACL
#   RBY1_*           simulator settings passed into the container when set: RBY1_SERVO_PROFILE,
#                    RBY1_FF_DELAY, RBY1_PHYSICS_DEVICE, RBY1_FRICTION_MODEL, RBY1_FRICTION_VELOCITY_EPS,
#                    RBY1_PD_VELOCITY_WINDOW, RBY1_UDP_INLINE_RECV, RBY1_TIMING_LOG, RBY1_REALTIME (see README)
#   ISAAC_HOST_DIR  persistent cache/config directory (default: ${HOME}/docker/isaac-sim)
#   CONTAINER_NAME   container name (default: rby1-sim-isaac)
#   GRIPPER_NAME     default gripper folder under assets/gripper; overridden by --gripper-name
#   RBY1_ISAAC_DIR   path to rby1-sim-isaac repo (containing src/, assets/).
#                    If unset, the repo root (../) relative to this script is used.
#
# Prerequisites:
#   - NVIDIA driver + nvidia-container-toolkit installed
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# Image set the src/ and assets/ of this checkout are written for: the default image and the reference of the image
# check below. A release changes only this line (README "Supported images" lists the matching repository tags).
# Syncing assets/ to the URDF of a new rby1 core and bumping this line belong in the same commit; otherwise the
# checkout no longer matches its own default image and the check cannot see it.
DEFAULT_IMAGE="rainbowroboticsofficial/rby1-sim-isaac:0.12.0-a_v1.2-isaac6.2.0"

# Repository tag for an image reference: the image tag without the model part,
# e.g. ".../rby1-sim-isaac:0.11.0-m_v1.3-isaac6.2.0" -> "v0.11.0-isaac6.2.0".
# Prints nothing when the tag carries no rby1 core version (digest only, custom tag).
_repo_tag_for_image() {
    local ref="${1%%@*}"   # drop a digest
    ref="${ref##*/}"       # name[:tag]; a registry port is always before a '/'
    [[ "${ref}" == *:* ]] || return 0
    if [[ "${ref#*:}" =~ ^([0-9]+\.[0-9]+\.[0-9]+)-[a-z]+_v[0-9.]+(-.+)?$ ]]; then
        echo "v${BASH_REMATCH[1]}${BASH_REMATCH[2]}"
    fi
}

_IMAGE_NAME_ENV="${IMAGE_NAME:-}"
CONTAINER_NAME="${CONTAINER_NAME:-rby1-sim-isaac}"

# Parse --image argument (remaining args are forwarded to simulation.py)
_IMAGE_EXPLICIT=0
EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --image)
            [[ $# -ge 2 && -n "$2" && "$2" != -* ]] || { echo "[run] ERROR: a tag must be specified after --image." >&2; exit 1; }
            IMAGE_NAME="$2"
            _IMAGE_EXPLICIT=1
            shift 2
            ;;
        *)
            EXTRA_ARGS+=("$1")
            shift
            ;;
    esac
done

IMAGE_NAME="${IMAGE_NAME:-${DEFAULT_IMAGE}}"
# Expand a bare version tag (e.g. "0.12.0-m_v1.2-isaac6.2.0") to the full registry image name.
if [[ "${IMAGE_NAME}" != */* && "${IMAGE_NAME}" != *:* ]]; then
    IMAGE_NAME="rainbowroboticsofficial/rby1-sim-isaac:${IMAGE_NAME}"
fi
if [[ $_IMAGE_EXPLICIT -eq 0 && -z "${_IMAGE_NAME_ENV}" ]]; then
    echo "[run] WARNING: No image tag specified. Using default (${IMAGE_NAME})." >&2
    echo "[run]          To specify: --image <TAG> or IMAGE_NAME=<TAG>" >&2
fi

# Path to rby1-sim-isaac repo (containing src/, assets/).
# If unset, automatically uses the repo root relative to this script.
RBY1_ISAAC_DIR="${RBY1_ISAAC_DIR:-${REPO_ROOT}}"
RBY1_ISAAC_DIR="$(cd "${RBY1_ISAAC_DIR}" && pwd)"
if [[ ! -d "${RBY1_ISAAC_DIR}/src" ]]; then
    echo "[run] ERROR: ${RBY1_ISAAC_DIR}/src directory not found." >&2
    exit 1
fi
if [[ ! -d "${RBY1_ISAAC_DIR}/assets" ]]; then
    echo "[run] ERROR: ${RBY1_ISAAC_DIR}/assets directory not found." >&2
    exit 1
fi

# The image holds only the rby1 core, the UDP protocol module and the rby1_sdk wheel; src/ and assets/ come from
# the checkout, so both must be of the same release (URDF masses and joint limits, UDP protocol, Isaac Sim API).
# A mismatch only warns: the run goes on. DEFAULT_IMAGE describes the checkout of this script only, so the check is
# skipped when RBY1_ISAAC_DIR mounts another one. Physical paths (pwd -P), so that the same checkout reached through
# a symlink still counts as this one.
_expected_tag="$(_repo_tag_for_image "${DEFAULT_IMAGE}")"
if [[ "${IMAGE_CHECK:-1}" != "0" && -n "${_expected_tag}" ]]; then
    if [[ "$(cd "${RBY1_ISAAC_DIR}" && pwd -P)" != "$(cd "${REPO_ROOT}" && pwd -P)" ]]; then
        echo "[run] NOTE: image check skipped: RBY1_ISAAC_DIR (${RBY1_ISAAC_DIR}) is another checkout" \
             "than the one of this script." >&2
    else
        _image_tag="$(_repo_tag_for_image "${IMAGE_NAME}")"
        if [[ -z "${_image_tag}" ]]; then
            echo "[run] NOTE: no rby1 core version in the tag of ${IMAGE_NAME};" \
                 "this checkout is for ${_expected_tag}." >&2
        elif [[ "${_image_tag}" != "${_expected_tag}" ]]; then
            # Shell-quoted so that the suggested command can be pasted as is, also for a path with spaces.
            printf -v _dir_q '%q' "${RBY1_ISAAC_DIR}"
            echo "[run] WARNING: ${IMAGE_NAME} needs rby1-sim-isaac ${_image_tag}," >&2
            echo "[run]          but ${RBY1_ISAAC_DIR} is for ${_expected_tag}" \
                 "(expect position errors, joint-limit faults)." >&2
            echo "[run]          To match: git -C ${_dir_q} fetch --tags" \
                 "&& git -C ${_dir_q} checkout ${_image_tag}" >&2
            echo "[run]          No such tag = unsupported image (README \"Supported images\")." \
                 "To silence: IMAGE_CHECK=0" >&2
        fi
    fi
fi

# Isaac Sim cache/config directory (persists shader cache etc. on the host)
ISAAC_HOST_DIR="${ISAAC_HOST_DIR:-${HOME}/docker/isaac-sim}"

# Resolve relative paths before passing them to Docker bind mounts.
ISAAC_HOST_DIR="$(realpath -m -- "${ISAAC_HOST_DIR}")"

CACHE_DIRS=(
    "${ISAAC_HOST_DIR}"
    "${ISAAC_HOST_DIR}/cache"
    "${ISAAC_HOST_DIR}/cache/main"
    "${ISAAC_HOST_DIR}/cache/main/ov"
    "${ISAAC_HOST_DIR}/cache/main/warp"
    "${ISAAC_HOST_DIR}/cache/computecache"
    "${ISAAC_HOST_DIR}/cache/kit"
    "${ISAAC_HOST_DIR}/config"
    "${ISAAC_HOST_DIR}/data"
    "${ISAAC_HOST_DIR}/data/documents"
    "${ISAAC_HOST_DIR}/data/Kit"
    "${ISAAC_HOST_DIR}/logs"
    "${ISAAC_HOST_DIR}/pkg"
)
for cache_dir in "${CACHE_DIRS[@]}"; do
    [[ -d "${cache_dir}" ]] && continue
    # Find the nearest existing parent, including for a new cache root.
    cache_parent="$(dirname -- "${cache_dir}")"
    while [[ ! -e "${cache_parent}" ]]; do
        cache_parent="$(dirname -- "${cache_parent}")"
    done
    if [[ -w "${cache_parent}" && -x "${cache_parent}" ]]; then
        mkdir -p -- "${cache_dir}"
    else
        sudo mkdir -p -- "${cache_dir}"
    fi
done

# Check only managed directories; use sudo if a private parent blocks access.
for cache_dir in "${CACHE_DIRS[@]}"; do
    cache_stat="$(stat -L -c '%u:%g:%a' -- "${cache_dir}" 2>/dev/null)" ||
        cache_stat="$(sudo stat -L -c '%u:%g:%a' -- "${cache_dir}")"
    IFS=: read -r cache_uid cache_gid cache_mode <<< "${cache_stat}"
    if [[ "${cache_uid}:${cache_gid}" == "1234:1234" ]]; then
        if (( (8#${cache_mode} & 0700) != 0700 )); then
            sudo chmod u+rwx -- "${cache_dir}"
        fi
    elif [[ "${cache_uid}" == "$(id -u)" && "${CACHE_CHOWN:-0}" != "1" ]] && command -v setfacl >/dev/null 2>&1; then
        # Owned by the invoking user: grant the container user (1234) access with an ACL instead of sudo chown,
        # and keep access for the invoking user to files the container creates (default ACL entries).
        setfacl -m "u:1234:rwx,d:u:1234:rwx,d:u:$(id -u):rwx" -- "${cache_dir}"
    else
        echo "[run] Changing ownership of ${cache_dir} to 1234:1234 (requires sudo)"
        sudo chown 1234:1234 -- "${cache_dir}"
    fi
done

# HEADLESS=1: no Isaac Sim window (simulation.py --headless) and no rby1 core status window (RBY1_HEADLESS=1).
# X11 is still passed through when a display exists: cores built before RBY1_HEADLESS need it to start.
HEADLESS="${HEADLESS:-0}"
X11_ARGS=()
if [[ "${HEADLESS}" == "1" ]]; then
    EXTRA_ARGS=("--headless" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}")
    X11_ARGS+=(-e "RBY1_HEADLESS=1")
fi
if [[ "${HEADLESS}" != "1" || -n "${DISPLAY:-}" ]]; then
    # Allow X11 local access (grant uid=1234 for container user + local socket)
    xhost +SI:localuser:\#1234 +local: >/dev/null 2>&1 || true
    X11_ARGS+=(-e "DISPLAY=${DISPLAY:-}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
    # Mount ~/.Xauthority only if it exists (docker would create a root-owned directory otherwise)
    if [[ -f "${HOME}/.Xauthority" ]]; then
        X11_ARGS+=(-v "${HOME}/.Xauthority:/isaac-sim/.Xauthority:rw")
    fi
fi

# Mount src/ and assets/ from the rby1-sim-isaac repo into the container
SRC_MOUNT=(-v "${RBY1_ISAAC_DIR}/src:/opt/rby1-sim-isaac/app:ro")
ASSETS_MOUNT=(-v "${RBY1_ISAAC_DIR}/assets:/opt/rby1-sim-isaac/assets:ro")
echo "[run] src    mount: ${RBY1_ISAAC_DIR}/src"
echo "[run] assets mount: ${RBY1_ISAAC_DIR}/assets"

# TTY option: default is -it (interactive). Set DOCKER_TTY=0 for non-interactive (background) use
TTY_FLAGS=(-it)
if [[ "${DOCKER_TTY:-1}" == "0" ]]; then
    TTY_FLAGS=()
fi

_has_arg() { local n="$1"; shift; for a in "$@"; do [[ "$a" == "$n" ]] && return 0; done; return 1; }
_has_arg_with_value() {
    local n="$1"
    shift
    for a in "$@"; do
        [[ "$a" == "$n" || "$a" == "$n="* ]] && return 0
    done
    return 1
}

if [[ -n "${GRIPPER_NAME:-}" ]] \
   && ! _has_arg_with_value "--gripper-name" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}" \
   && ! _has_arg "--no-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"; then
    EXTRA_ARGS+=("--gripper-name" "${GRIPPER_NAME}")
    echo "[run] gripper asset selected from GRIPPER_NAME=${GRIPPER_NAME}"
fi

# Passing a gripper name through this runner is treated as a request to load a gripper.
if _has_arg_with_value "--gripper-name" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}" \
   && ! _has_arg "--gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}" \
   && ! _has_arg "--no-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"; then
    EXTRA_ARGS=("--gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}")
    echo "[run] gripper enabled because --gripper-name was provided"
fi

# Enable sim-gripper bridge by default only when a gripper is loaded.
# To disable, set SIM_GRIPPER=0 environment variable.
# If the user explicitly passed --sim-gripper / --no-sim-gripper, respect that.
if [[ "${SIM_GRIPPER:-1}" != "0" ]] \
   && _has_arg "--gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"\
   && ! _has_arg "--sim-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"\
   && ! _has_arg "--no-sim-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"\
   && ! _has_arg "--no-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}"; then
    EXTRA_ARGS=("--sim-gripper" "${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}") 
    echo "[run] sim-gripper bridge enabled by default (disable with: SIM_GRIPPER=0)"
fi

echo "[run] Starting Isaac Sim GUI container..."
echo "      Image: ${IMAGE_NAME}"
echo ""

# CPUSET=<cpus> pins the container (Isaac Sim + rby1 core) to CPU cores. Give it many cores (16+): Kit runs a task
# thread per core, and pinning to 8 cores measured rtf 0.63 instead of 0.86-0.91 unpinned on a loaded 64-core host.
# Simulator settings (see README "Run options"), passed only when set on the host.
RBY1_ENV_ARGS=()
for var in RBY1_SERVO_PROFILE RBY1_FF_DELAY RBY1_PHYSICS_DEVICE RBY1_FRICTION_MODEL RBY1_FRICTION_VELOCITY_EPS \
           RBY1_PD_VELOCITY_WINDOW RBY1_UDP_INLINE_RECV RBY1_TIMING_LOG RBY1_REALTIME; do
    if [[ -n "${!var:-}" ]]; then
        RBY1_ENV_ARGS+=(-e "${var}=${!var}")
    fi
done

CPU_ARGS=()
if [[ -n "${CPUSET:-}" ]]; then
    CPU_ARGS=(--cpuset-cpus "${CPUSET}")
fi

docker run \
    --name "${CONTAINER_NAME}" \
    ${CPU_ARGS[@]+"${CPU_ARGS[@]}"} \
    --rm "${TTY_FLAGS[@]}" \
    --gpus all \
    --network=host \
    --ipc=host \
    -e "ACCEPT_EULA=Y" \
    -e "PRIVACY_CONSENT=Y" \
    -e "PYTHONUNBUFFERED=1" \
    ${RBY1_ENV_ARGS[@]+"${RBY1_ENV_ARGS[@]}"} \
    ${X11_ARGS[@]+"${X11_ARGS[@]}"} \
    "${SRC_MOUNT[@]}" \
    "${ASSETS_MOUNT[@]}" \
    -v "${ISAAC_HOST_DIR}/cache/main:/isaac-sim/.cache:rw" \
    -v "${ISAAC_HOST_DIR}/cache/computecache:/isaac-sim/.nv/ComputeCache:rw" \
    -v "${ISAAC_HOST_DIR}/cache/kit:/isaac-sim/kit/cache:rw" \
    -v "${ISAAC_HOST_DIR}/logs:/isaac-sim/.nvidia-omniverse/logs:rw" \
    -v "${ISAAC_HOST_DIR}/config:/isaac-sim/.nvidia-omniverse/config:rw" \
    -v "${ISAAC_HOST_DIR}/data:/isaac-sim/.local/share/ov/data:rw" \
    -v "${ISAAC_HOST_DIR}/pkg:/isaac-sim/.local/share/ov/pkg:rw" \
    -u 1234:1234 \
    "${IMAGE_NAME}" \
    ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}
