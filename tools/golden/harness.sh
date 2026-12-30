#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
#
# P0 golden harness (P0.01): run a pinned 0.12.0 simulator image and its Core in ONE container on a private
# Docker bridge network. Core keeps its hard-coded ports (gRPC 50051, UDP 5005/5006, gripper 5007/5008) inside the
# container; only gRPC is published, as 127.0.0.1:<5065x>. Nothing binds the host's 50051 or 5005-5008, so other
# sessions on the host are not disturbed (DEC-18).
#
#   harness.sh up MODEL [options]            start sim + Core, leave them running; prints "name=... port=..."
#   harness.sh record MODEL --out FILE ...   record a window of raw UDP traffic (record_entry.py), then stop;
#                                            with --scenario G1..G7 a closed-loop scenario drives Core meanwhile (P0.06)
#   harness.sh replay MASTER --out FILE ...  replay a strict-start master into a fresh plant (replay_core.py)
#   harness.sh down NAME|--all               stop harness containers and release their port locks
#   harness.sh status                        list harness containers
#   harness.sh host-ports                    print host sockets on 50051 and 5005-5008 (compare before/after)
#
# MODEL is a, m or m_v1.3. See harness.md for every option and for the acceptance procedure.
# Exit codes follow DEC-08: 2 usage, 3 environment (port busy, disk, image missing, no consent),
# 4 mismatch (joint count, master unusable), 5 peer lost (plant or Core did not come up), 70 internal.

set -euo pipefail

HARNESS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd -- "${HARNESS_DIR}/../.." && pwd)"
readonly HARNESS_DIR REPO_DIR

# The simulator sources are frozen at this commit for P0 (DEC-29); the images below are the 0.12.0 release.
readonly SOURCE_COMMIT=4bb8828370bf3be8ef714099dd6f1acecaef0c21
readonly IMAGE_REPO=rainbowroboticsofficial/rby1-sim-isaac

P0_WORK="${P0_WORK:-${XDG_CACHE_HOME:-${HOME}/.cache}/rby1-sim/p0}"
LOCK_ROOT="${RBY1_SIM_PORT_LOCK_DIR:-${XDG_RUNTIME_DIR:-/tmp}/rby1-sim/port-locks}"
# How long a lock directory without an owner file counts as being created (PortLock.OWNERLESS_GRACE_S).
LOCK_GRACE_S=10
NETWORK="${P0_NETWORK:-rby1-p0}"
# Another stream gives its own prefix so two harness users never write into the same Isaac cache volumes.
CACHE_PREFIX="${P0_CACHE_PREFIX:-rby1-p0-cache}"
MIN_FREE_GB="${P0_MIN_FREE_GB:-8}"
START_TIMEOUT="${P0_START_TIMEOUT:-900}"   # the first start compiles shaders into an empty cache volume
CORE_TIMEOUT="${P0_CORE_TIMEOUT:-120}"
PYTHON="${P0_PYTHON:-python3}"             # host Python for rbylog/decode (standard library is enough for rbylog)
SDK_PYTHON="${P0_SDK_PYTHON:-${PYTHON}}"   # host Python with rby1-sdk for --scenario (tested with 0.10.2)
SCENARIO_TIMEOUT="${P0_SCENARIO_TIMEOUT:-300}"
readonly CACHE_VOLUMES=(main:/isaac-sim/.cache compute:/isaac-sim/.nv/ComputeCache kit:/isaac-sim/kit/cache
                        data:/isaac-sim/.local/share/ov/data)
readonly CONTAINER_OUT=/tmp/p0
readonly SDK_APP=/opt/rby1-sim-isaac/sdk/app/app_main
# Isaac Sim's python.sh reports every failure as exit 1; the tools inside the container run under this checkout's
# docker/isaac/kit_python.sh instead (mounted here), so their DEC-08 codes reach the cases below.
readonly KIT_PYTHON=/opt/rby1-tools/kit_python.sh
# --physx-profile l2 (P0.07): enhanced determinism and a pinned CPU worker count. PhysX results do not depend on
# the worker count, so it is pinned for reproducible runs and recorded headers, not for a different answer.
readonly L2_PHYSX_THREADS=4

die() { local code=$1; shift; echo "harness: $*" >&2; exit "${code}"; }
info() { echo "harness: $*" >&2; }

model_image() {  # MODEL -> "tag digest default_port"
    case "$1" in
        a)      echo "0.12.0-a_v1.2-isaac6.2.0 sha256:cefc623416196be6489da91f47bc0090859a890eb2a64b9061027822b20b6625 50651" ;;
        m)      echo "0.12.0-m_v1.2-isaac6.2.0 sha256:d7dc7dcc1efd285a571e9e9b4cec956a5ed561400145f40e3293aecf54960118 50652" ;;
        m_v1.3) echo "0.12.0-m_v1.3-isaac6.2.0 sha256:d39ce2244b60c7d694f52353118d51c8ecb4ff5018cfc38e7cd6af5fa95438b1 50653" ;;
        *)      return 1 ;;
    esac
}

# ---------------------------------------------------------------------------------------------------------------
# Preflight
# ---------------------------------------------------------------------------------------------------------------

require_tools() {
    command -v docker >/dev/null || die 3 "docker not found"
    command -v ss >/dev/null || die 3 "ss (iproute2) not found"
    docker info >/dev/null 2>&1 || die 3 "cannot reach the Docker daemon (if your shell predates the docker group: sg docker -c '...')"
}

check_disk() {
    local root avail
    root="$(docker info --format '{{.DockerRootDir}}' 2>/dev/null || echo /)"
    [[ -d "${root}" ]] || root=/
    avail="$(df -BG --output=avail "${root}" | tail -1 | tr -dc '0-9')"
    (( avail >= MIN_FREE_GB )) || die 3 "only ${avail} GB free under ${root}; need ${MIN_FREE_GB} GB (P0_MIN_FREE_GB)"
}

# DEC-45 asks for consent stored once in the user config (P1.10). This P0 developer harness stores nothing: it asks
# on every call instead, and keeps the privacy (telemetry) consent apart so EULA consent never implies it. That one
# takes the flag only (DEC-88): an exported variable would opt in every later run.
check_consent() {
    [[ "${ACCEPT_NVIDIA_EULA}" == 1 || "${P0_ACCEPT_NVIDIA_EULA:-0}" == 1 ]] ||
        die 3 "the NVIDIA Isaac Sim EULA needs explicit consent (DEC-45): pass --accept-nvidia-eula or set P0_ACCEPT_NVIDIA_EULA=1"
    [[ -z "${P0_PRIVACY_CONSENT:-}" ]] ||
        info "P0_PRIVACY_CONSENT in your environment is not taken as consent (DEC-88); pass --privacy-consent"
    if [[ "${PRIVACY_CONSENT_GIVEN}" == 1 ]]; then
        PRIVACY_CONSENT_VALUE=Y TELEMETRY_OFF_VALUE=0
    else
        # Kit ignores PRIVACY_CONSENT outside NVIDIA's own start scripts and sends anonymous data unless told not to.
        PRIVACY_CONSENT_VALUE=N TELEMETRY_OFF_VALUE=1
    fi
}

port_in_use() {
    [[ -n "$(ss -Htln "sport = :$1")$(ss -Huln "sport = :$1")" ]]
}

# DEC-18: an atomic mkdir lock per port, shared by every harness and rby1-sim session on the host (the same owner
# record as rby1_sim.cli.host.PortLock). The owner file names the container, which outlives this script after
# "up"; the lock is stale once neither that container nor the pid is alive. A lock this script cannot judge (no
# owner file yet, or one without either line) counts as held: the creator writes the file right after its mkdir.
lock_port() {
    local port=$1 name=$2 dir="${LOCK_ROOT}/$1"
    mkdir -p -- "${LOCK_ROOT}"
    if ! mkdir -- "${dir}" 2>/dev/null; then
        local owner_container="" owner_pid=""
        if [[ -f "${dir}/owner" ]]; then
            owner_container="$(sed -n 's/^container=//p' "${dir}/owner")"
            owner_pid="$(sed -n 's/^pid=//p' "${dir}/owner")"
            [[ -n "${owner_container}${owner_pid}" ]] ||
                die 3 "port ${port} is locked by an owner this harness cannot check (${dir}/owner)"
        elif (( $(date +%s) - $(stat -c %Y -- "${dir}" 2>/dev/null || echo 0) <= LOCK_GRACE_S )); then
            die 3 "port ${port} is being locked by another process (${dir})"
        fi
        if [[ -n "${owner_container}" && -n "$(docker ps -q --filter "name=^${owner_container}\$")" ]]; then
            die 3 "port ${port} is locked by running container ${owner_container}"
        fi
        if [[ -n "${owner_pid}" ]] && kill -0 "${owner_pid}" 2>/dev/null; then
            die 3 "port ${port} is locked by pid ${owner_pid}"
        fi
        info "removing stale lock ${dir}"
        rm -rf -- "${dir}"
        mkdir -- "${dir}" || die 3 "cannot lock port ${port}"
    fi
    # Written whole and renamed, so a reader never sees a partial record.
    printf 'container=%s\npid=%s\ncreated=%s\n' "${name}" "$$" "$(date -u +%FT%TZ)" >"${dir}/.owner.tmp"
    mv -f -- "${dir}/.owner.tmp" "${dir}/owner"
    # Checked after taking the lock, so two harnesses cannot both see the port free.
    if port_in_use "${port}"; then
        rm -rf -- "${dir}"
        die 3 "port ${port} is already bound on the host (ss); choose another with --port (50651-50659)"
    fi
}

unlock_port() {
    local dir="${LOCK_ROOT}/$1"
    [[ -f "${dir}/owner" ]] && grep -qx "container=$2" "${dir}/owner" && rm -rf -- "${dir}"
    return 0
}

ensure_image() {
    docker image inspect "$1" >/dev/null 2>&1 ||
        die 3 "image $1 is not present locally; pull it by digest first (docker pull $1)"
}

ensure_network() {
    docker network inspect "${NETWORK}" >/dev/null 2>&1 ||
        docker network create --driver bridge --label rby1.p0.harness=1 "${NETWORK}" >/dev/null
}

# Named volumes keep the shader cache between runs without host directories, so no sudo chown is needed. A new
# volume is root-owned; the image itself (as root, no network) hands it to the container user 1234.
ensure_cache_volumes() {
    local image=$1 entry volume
    for entry in "${CACHE_VOLUMES[@]}"; do
        volume="${CACHE_PREFIX}-${entry%%:*}"
        docker volume inspect "${volume}" >/dev/null 2>&1 && continue
        docker volume create --label rby1.p0.harness=1 "${volume}" >/dev/null
        docker run --rm --pull never --network none -u 0 -v "${volume}:/v" --entrypoint /bin/chown "${image}" \
            1234:1234 /v
    done
}

cache_mounts() {
    local entry
    for entry in "${CACHE_VOLUMES[@]}"; do
        printf '%s\n' -v "${CACHE_PREFIX}-${entry%%:*}:${entry#*:}"
    done
}

# The commit of the sources a plant runs. A snapshot of other sources (P0_SRC_DIR) names its commit with
# P0_SRC_COMMIT; the header must not claim 4bb8828 for it.
plant_source_commit() {
    if [[ -n "${P0_SRC_DIR:-}" ]]; then echo "${P0_SRC_COMMIT:-unknown}"; else echo "${SOURCE_COMMIT}"; fi
}

# P0 runs an immutable snapshot of the sources, never a working tree, so every log names the exact code it ran.
ensure_src() {
    RUN_SOURCE_COMMIT="$(plant_source_commit)"
    SRC_DIR="${P0_SRC_DIR:-${P0_WORK}/src_${SOURCE_COMMIT:0:7}}"
    [[ -f "${SRC_DIR}/src/simulation.py" && -d "${SRC_DIR}/assets" ]] && return 0
    [[ -z "${P0_SRC_DIR:-}" ]] || die 3 "P0_SRC_DIR=${P0_SRC_DIR} has no src/simulation.py and assets/"
    git -C "${REPO_DIR}" cat-file -e "${SOURCE_COMMIT}^{commit}" 2>/dev/null ||
        die 3 "commit ${SOURCE_COMMIT:0:7} is not in ${REPO_DIR}; fetch it or set P0_SRC_DIR"
    local tmp
    tmp="$(mktemp -d "${P0_WORK}/.src.XXXXXX")"
    git -C "${REPO_DIR}" archive "${SOURCE_COMMIT}" src assets | tar -x -C "${tmp}"
    mv -T -- "${tmp}" "${SRC_DIR}"
    info "extracted ${SOURCE_COMMIT:0:7} src/ and assets/ to ${SRC_DIR}"
}

# ---------------------------------------------------------------------------------------------------------------
# Container lifecycle
# ---------------------------------------------------------------------------------------------------------------

container_running() { [[ -n "$(docker ps -q --filter "name=^$1\$")" ]]; }

wait_for_log() {  # NAME PATTERN TIMEOUT WHAT [OTHER_PATTERN...]: any one pattern matches
    local name=$1 timeout=$3 what=$4 start=${SECONDS} logs pattern
    local patterns=("$2" "${@:5}")
    while (( SECONDS - start < timeout )); do
        # Captured, not piped into grep -q: with pipefail, SIGPIPE would turn a match into a failure.
        logs="$(docker logs "${name}" 2>&1 || true)"
        for pattern in "${patterns[@]}"; do
            [[ "${logs}" == *"${pattern}"* ]] && return 0
        done
        if ! container_running "${name}"; then
            printf '%s\n' "${logs}" | tail -40 >&2
            die 5 "container ${name} stopped before ${what}"
        fi
        sleep 2
    done
    docker logs --tail 40 "${name}" >&2 || true
    die 5 "timed out after ${timeout} s waiting for ${what}"
}

stop_container() {  # NAME [PORT]: PORT covers a container that failed to start and so has no label
    local name=$1 port=${2:-}
    [[ -n "${port}" ]] ||
        port="$(docker inspect --format '{{index .Config.Labels "rby1.p0.port"}}' "${name}" 2>/dev/null || true)"
    if [[ -n "$(docker ps -aq --filter "name=^${name}\$")" ]]; then
        docker stop -t 10 "${name}" >/dev/null 2>&1 || true
        # --rm removes it with its anonymous volumes; remove it here if it never started.
        docker rm -f -v "${name}" >/dev/null 2>&1 || true
    fi
    [[ -n "${port}" ]] && unlock_port "${port}" "${name}"
    info "stopped ${name}"
}

# Globals set by parse_run_options; one container per invocation.
reset_run_options() {
    DEVICE=gpu DEVICE_GIVEN=0 PORT="" NAME="" GRIPPER=0 GRIPPER_NAME=rb_gripper STRICT_START=0 REALTIME=1 START_CORE=1
    RECORD_TICKS="" RECORD_SECONDS="" OUT="" ACCEPT_NVIDIA_EULA=0 PRIVACY_CONSENT_GIVEN=0 EXTRA_ENV=() PUBLISH=1
    SCENARIO="" PHYSX_ARGS=() ALLOW_PLANT_CHANGE=0
}

parse_run_options() {
    while (( $# )); do
        case "$1" in
            --device) DEVICE=$2; DEVICE_GIVEN=1; shift ;;
            --port) PORT=$2; shift ;;
            --name) NAME=$2; shift ;;
            --gripper) GRIPPER=1 ;;
            --gripper-name) GRIPPER=1; GRIPPER_NAME=$2; shift ;;
            --strict-start) STRICT_START=1 ;;
            --realtime) REALTIME=$2; shift ;;
            --no-core) START_CORE=0 ;;
            --ticks) RECORD_TICKS=$2; shift ;;
            --seconds) RECORD_SECONDS=$2; shift ;;
            --out) OUT=$2; shift ;;
            --scenario) SCENARIO=$2; shift ;;
            --physx-profile)
                case "$2" in
                    master) PHYSX_ARGS=() ;;
                    l2) PHYSX_ARGS=(--physx-enhanced-determinism --physx-threads "${L2_PHYSX_THREADS}") ;;
                    *) die 2 "--physx-profile takes master or l2" ;;
                esac
                shift ;;
            --physx-threads)
                [[ "$2" =~ ^[0-9]+$ ]] || die 2 "--physx-threads takes a count >= 0"
                PHYSX_ARGS+=(--physx-threads "$2"); shift ;;
            --physx-enhanced-determinism) PHYSX_ARGS+=(--physx-enhanced-determinism) ;;
            --allow-plant-change) ALLOW_PLANT_CHANGE=1 ;;
            --env)
                [[ "$2" =~ ^RBY1_[A-Z0-9_]+=.*$ ]] || die 2 "--env takes RBY1_NAME=value, got '$2'"
                EXTRA_ENV+=(-e "$2"); shift ;;
            --accept-nvidia-eula) ACCEPT_NVIDIA_EULA=1 ;;
            --privacy-consent) PRIVACY_CONSENT_GIVEN=1 ;;
            -h|--help) sed -n '2,/^set -euo/p' "${BASH_SOURCE[0]}" | sed '$d'; exit 0 ;;
            *) die 2 "unknown option '$1'" ;;
        esac
        shift
    done
    [[ "${DEVICE}" == cpu || "${DEVICE}" == gpu ]] || die 2 "--device takes cpu or gpu"
    [[ "${REALTIME}" == 0 || "${REALTIME}" == 1 ]] || die 2 "--realtime takes 0 or 1"
    if [[ -n "${PORT}" ]]; then
        if ! [[ "${PORT}" =~ ^[0-9]+$ ]] || (( PORT < 50651 || PORT > 50659 )); then
            die 2 "--port must be in the P0 range 50651-50659 (DEC-18)"
        fi
    fi
}

# Starts the plant container. With RECORD_ARGS set, the plant runs under record_entry.py; otherwise under the
# image's own simulation.py. Sets CONTAINER and PORT.
start_plant() {  # MODEL [record_entry args...]
    local model=$1; shift
    local fields tag digest default_port image
    fields="$(model_image "${model}")" || die 2 "unknown model '${model}' (a, m, m_v1.3)"
    read -r tag digest default_port <<<"${fields}"
    image="${IMAGE_REPO}@${digest}"
    PORT="${PORT:-${default_port}}"
    CONTAINER="${NAME:-rby1-p0-${model//./}-$(od -An -N3 -tx1 /dev/urandom | tr -d ' \n')}"

    require_tools
    check_consent
    check_disk
    mkdir -p -- "${P0_WORK}"
    ensure_image "${image}"
    ensure_src
    [[ -z "$(docker ps -aq --filter "name=^${CONTAINER}\$")" ]] || die 3 "container name ${CONTAINER} is in use"
    local publish=() port_label="" where="no published port"
    if (( PUBLISH )); then
        lock_port "${PORT}" "${CONTAINER}"
        publish=(-p "127.0.0.1:${PORT}:50051")
        port_label=${PORT} where="gRPC 127.0.0.1:${PORT}"
    fi
    STARTED=1
    ensure_network
    ensure_cache_volumes "${image}"

    local sim_args=(--udp --headless --model "${model}" --physics-device "${DEVICE}")
    (( GRIPPER )) && sim_args+=(--gripper --gripper-name "${GRIPPER_NAME}" --sim-gripper)
    local entry=(--entrypoint /opt/rby1-sim-isaac/entrypoint.sh "${image}" "${sim_args[@]}")
    if (( $# )); then
        entry=(--entrypoint "${KIT_PYTHON}" "${image}" /opt/p0/record_entry.py "$@"
               ${PHYSX_ARGS[@]+"${PHYSX_ARGS[@]}"} -- "${sim_args[@]}")
    fi
    local mounts=()
    mapfile -t mounts < <(cache_mounts)
    [[ -n "${INPUT_DIR:-}" ]] && mounts+=(-v "${INPUT_DIR}:/p0in:ro")

    docker run -d --rm --pull never --name "${CONTAINER}" \
        --label rby1.p0.harness=1 --label "rby1.p0.model=${model}" --label "rby1.p0.port=${port_label}" \
        --network "${NETWORK}" "${publish[@]}" --gpus all --shm-size 2g -u 1234:1234 \
        -e ACCEPT_EULA=Y -e "PRIVACY_CONSENT=${PRIVACY_CONSENT_VALUE}" \
        -e "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=${TELEMETRY_OFF_VALUE}" -e PYTHONUNBUFFERED=1 -e PYTHONDONTWRITEBYTECODE=1 \
        -e RBY1_HEADLESS=1 -e "RBY1_REALTIME=${REALTIME}" \
        -e "P0_IMAGE_REF=${IMAGE_REPO}:${tag}" -e "P0_IMAGE_DIGEST=${digest}" -e "P0_SOURCE_COMMIT=${RUN_SOURCE_COMMIT}" \
        ${EXTRA_ENV[@]+"${EXTRA_ENV[@]}"} \
        -v "${SRC_DIR}/src:/opt/rby1-sim-isaac/app:ro" -v "${SRC_DIR}/assets:/opt/rby1-sim-isaac/assets:ro" \
        -v "${HARNESS_DIR}:/opt/p0:ro" -v "${REPO_DIR}/docker/isaac/kit_python.sh:${KIT_PYTHON}:ro" "${mounts[@]}" \
        "${entry[@]}" >/dev/null
    info "started ${CONTAINER} (${tag}, ${DEVICE}, ${where})"
}

start_core() {  # MODEL
    docker exec -d -u 1234:1234 -e RBY1_HEADLESS=1 "${CONTAINER}" /bin/bash -c \
        "mkdir -p ${CONTAINER_OUT} && exec ${SDK_APP} isaac >${CONTAINER_OUT}/core.log 2>&1"
    local rc=0
    docker exec "${CONTAINER}" "${KIT_PYTHON}" /opt/p0/sdk_probe.py --address 127.0.0.1:50051 --model "$1" \
        --timeout "${CORE_TIMEOUT}" >&2 || rc=$?
    case "${rc}" in
        0) ;;
        4) die 4 "Core reports a joint count that does not match model $1" ;;
        *) docker exec "${CONTAINER}" tail -20 "${CONTAINER_OUT}/core.log" >&2 || true
           die 5 "Core did not answer on gRPC inside ${CONTAINER} (probe exit ${rc})" ;;
    esac
}

fetch() {  # CONTAINER_PATH HOST_PATH: copy out and compress on the host (the image has no zstd)
    mkdir -p -- "$(dirname -- "$2")"
    docker cp "${CONTAINER}:$1" "$2" >/dev/null
    if command -v zstd >/dev/null || "${PYTHON}" -c 'import zstandard' 2>/dev/null; then
        "${PYTHON}" "${HARNESS_DIR}/rbylog.py" compress "$2"
    fi
}

on_exit() {
    local rc=$?
    if (( STARTED )) && [[ -n "${CONTAINER:-}" ]] && (( rc != 0 || STOP_ON_EXIT )); then
        stop_container "${CONTAINER}" "$( (( PUBLISH )) && echo "${PORT}" || true)"
    fi
    [[ -n "${INPUT_DIR:-}" ]] && rm -rf -- "${INPUT_DIR}"
    exit "${rc}"
}

# ---------------------------------------------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------------------------------------------

cmd_up() {
    (( $# )) || die 2 "usage: harness.sh up MODEL [options]"
    local model=$1; shift
    reset_run_options
    parse_run_options "$@"
    # up runs the image's own entry point; only the recorder can pin PhysX.
    (( ${#PHYSX_ARGS[@]} == 0 )) || die 2 "the PhysX options need the recorder (record or replay), not up"
    (( ALLOW_PLANT_CHANGE == 0 )) || die 2 "--allow-plant-change is a replay option"
    STOP_ON_EXIT=0
    start_plant "${model}"
    # 4bb8828 free-runs before Core starts (step-rate line); a P1.07 plant holds at state 0 and says so.
    wait_for_log "${CONTAINER}" "rtf=" "${START_TIMEOUT}" "the plant to step or wait for Core" \
        "[RBY1UdpBridge] waiting for rby1 core"
    (( START_CORE )) && start_core "${model}"
    echo "name=${CONTAINER} port=${PORT}"
}

scenario_field() { "${PYTHON}" "${HARNESS_DIR}/scenarios/run_scenario.py" "${SCENARIO}" --field "$1"; }

# Closed-loop scenario (P0.06): the host runs the scenario through rby1-sdk against the published gRPC port while
# the plant records; an optional helper runs inside the container (the gripper bridge ports are not published).
# The window then ends at the next state (SIGUSR1 to record_entry.py), so no fixed padding is recorded.
run_scenario() {  # MODEL
    local model=$1 helper rc=0
    helper="$(scenario_field helper)"
    if [[ -n "${helper}" ]]; then
        docker exec -d -u 1234:1234 "${CONTAINER}" /bin/bash -c \
            "exec ${KIT_PYTHON} /opt/p0/scenarios/${helper} --app-dir /opt/rby1-sim-isaac/app >${CONTAINER_OUT}/helper.log 2>&1"
    fi
    timeout "${SCENARIO_TIMEOUT}" "${SDK_PYTHON}" "${HARNESS_DIR}/scenarios/run_scenario.py" "${SCENARIO}" \
        --address "127.0.0.1:${PORT}" --model "${model}" --events "${OUT%.rbylog}.scenario.json" \
        --container "${CONTAINER}" >&2 || rc=$?
    case "${rc}" in
        0) ;;
        2|3) die "${rc}" "scenario ${SCENARIO} could not start (run_scenario exit ${rc})" ;;
        *) docker exec "${CONTAINER}" tail -20 "${CONTAINER_OUT}/core.log" >&2 || true
           die 5 "scenario ${SCENARIO} failed (run_scenario exit ${rc}); the recording is discarded" ;;
    esac
    if [[ -n "${helper}" ]]; then
        local start=${SECONDS}
        until docker exec "${CONTAINER}" grep -qF "[p0-helper] done" "${CONTAINER_OUT}/helper.log" 2>/dev/null; do
            (( SECONDS - start < 60 )) || die 5 "scenario helper ${helper} did not finish"
            sleep 1
        done
        docker cp "${CONTAINER}:${CONTAINER_OUT}/helper.log" "${OUT%.rbylog}.helper.log" >/dev/null 2>&1 || true
    fi
    local logs
    logs="$(docker logs "${CONTAINER}" 2>&1 || true)"
    [[ "${logs}" != *"[p0-record] complete"* && "${logs}" != *"[p0-record] incomplete"* ]] ||
        die 4 "the recording window (cap) ended before scenario ${SCENARIO}; raise --seconds"
    docker exec "${CONTAINER}" /bin/bash -c "kill -USR1 \"\$(cat ${CONTAINER_OUT}/record.pid)\"" ||
        die 70 "cannot signal the recorder"
}

cmd_record() {
    (( $# )) || die 2 "usage: harness.sh record MODEL --out FILE (--seconds S | --ticks N | --scenario G#) [options]"
    local model=$1; shift
    reset_run_options
    parse_run_options "$@"
    [[ -n "${OUT}" ]] || die 2 "record needs --out FILE"
    (( ALLOW_PLANT_CHANGE == 0 )) || die 2 "--allow-plant-change is a replay option"
    local args=(--out "${CONTAINER_OUT}/record.rbylog")
    if [[ -n "${SCENARIO}" ]]; then
        local models sha
        models="$(scenario_field models)" || die 2 "unknown scenario '${SCENARIO}'"
        [[ " ${models} " == *" ${model} "* ]] || die 2 "scenario ${SCENARIO} is not defined for model ${model}"
        [[ "$(scenario_field gripper)" == 1 ]] && GRIPPER=1
        if [[ "$(scenario_field needs_reset_trigger)" == 1 && -z "${P0_SRC_DIR:-}" ]]; then
            die 2 "scenario ${SCENARIO} resets the simulator, which the ${SOURCE_COMMIT:0:7} plant cannot do headless; set P0_SRC_DIR to P1.08 or later sources (and P0_SRC_COMMIT)"
        fi
        [[ -n "${RECORD_TICKS}${RECORD_SECONDS}" ]] || RECORD_SECONDS="$(scenario_field cap_seconds)"
        sha="$("${PYTHON}" "${HARNESS_DIR}/scenarios/run_scenario.py" "${SCENARIO}" --sha256)"
        args+=(--stop-on-signal --pid-file "${CONTAINER_OUT}/record.pid" --scenario "${SCENARIO^^}"
               --scenario-sha256 "${sha}")
    fi
    [[ -n "${RECORD_TICKS}${RECORD_SECONDS}" ]] || die 2 "record needs --seconds S, --ticks N or --scenario G#"
    if [[ -n "${RECORD_SECONDS}" ]]; then args+=(--record-seconds "${RECORD_SECONDS}"); else args+=(--record-ticks "${RECORD_TICKS}"); fi
    (( STRICT_START )) && args+=(--strict-start)
    STOP_ON_EXIT=1
    start_plant "${model}" "${args[@]}"
    wait_for_log "${CONTAINER}" "[p0-record] first state sent" "${START_TIMEOUT}" "the first plant state"
    start_core "${model}"
    [[ -n "${SCENARIO}" ]] && run_scenario "${model}"
    wait_for_log "${CONTAINER}" "[p0-record] complete" "${START_TIMEOUT}" "the end of the recording window"
    fetch "${CONTAINER_OUT}/record.rbylog" "${OUT}"
    docker cp "${CONTAINER}:${CONTAINER_OUT}/core.log" "${OUT%.rbylog}.core.log" >/dev/null 2>&1 || true
    # The plant's own rtf lines (and the per-step split with --env RBY1_TIMING_LOG=1) explain a failed timing gate.
    docker logs "${CONTAINER}" >"${OUT%.rbylog}.plant.log" 2>&1 || true
    if [[ -n "${SCENARIO}"&& "$(master_field "${OUT}" window_end)" != signal ]]; then
        die 4 "the window of ${OUT} did not end with scenario ${SCENARIO}"
    fi
    info "wrote ${OUT}"
}

master_field() { "${PYTHON}" "${HARNESS_DIR}/rbylog.py" field "$1" "$2"; }

cmd_replay() {
    (( $# )) || die 2 "usage: harness.sh replay MASTER --out FILE [--device D] [--physx-profile P] [--allow-plant-change]"
    local master=$1; shift
    [[ -f "${master}" ]] || die 3 "master ${master} not found"
    reset_run_options
    REALTIME=0 PUBLISH=0
    parse_run_options "$@"
    [[ -n "${OUT}" ]] || die 2 "replay needs --out FILE"
    # A replay must run the master's plant; a different setting would read as nondeterminism in P0.07.
    (( ${#EXTRA_ENV[@]} == 0 )) || die 2 "replay takes its simulator settings from the master; --env is not accepted"
    [[ "$(master_field "${master}" strict_start)" == true ]] || die 4 "the master was not recorded with --strict-start"
    [[ "$(master_field "${master}" complete)" == true ]] || die 4 "the master window is incomplete"
    local model ticks sha master_device fields settings
    model="$(master_field "${master}" model)"
    fields="$(model_image "${model}")" || die 4 "the master's model '${model}' has no pinned image"
    [[ "$(master_field "${master}" image.digest)" == "$(cut -d' ' -f2 <<<"${fields}")" ]] ||
        die 4 "the master was recorded with another image than the pinned ${model} image"
    # The replay plant runs the master's sources. A declared plant change leaves the commit to replay_config.py
    # check, which lists it with the other provenance differences.
    local plant_commit
    plant_commit="$(plant_source_commit)"
    if (( ! ALLOW_PLANT_CHANGE )) && [[ "$(master_field "${master}" source_commit)" != "${plant_commit}" ]]; then
        die 4 "the master was recorded from other sources than this replay's plant (${plant_commit:0:7});" \
            "set P0_SRC_DIR and P0_SRC_COMMIT to the master's snapshot, or pass --allow-plant-change"
    fi
    master_device="$(master_field "${master}" physics_device)"
    [[ "${master_device}" == cpu || "${master_device}" == gpu ]] || die 4 "the master has no physics device"
    if (( DEVICE_GIVEN )) && [[ "${DEVICE}" != "${master_device}" ]]; then
        info "cross-device replay: master ${master_device}, replay ${DEVICE} (recorded in the replay header)"
    else
        DEVICE=${master_device}
    fi
    settings="$("${PYTHON}" "${HARNESS_DIR}/replay_config.py" env "${master}")" ||
        die 4 "the master's simulator settings cannot be reproduced"
    local setting
    while IFS= read -r setting; do
        [[ -n "${setting}" ]] && EXTRA_ENV+=(-e "${setting}")
    done <<<"${settings}"
    ticks="$(master_field "${master}" record_counts.state)"
    sha="$(sha256sum -- "${master}" | cut -d' ' -f1)"
    if [[ "$(master_field "${master}" gripper.enabled)" == true ]]; then
        GRIPPER=1 GRIPPER_NAME="$(master_field "${master}" gripper.name)"
    fi
    mkdir -p -- "${P0_WORK}"
    INPUT_DIR="$(mktemp -d "${P0_WORK}/.in.XXXXXX")"
    chmod 755 -- "${INPUT_DIR}"
    "${PYTHON}" "${HARNESS_DIR}/rbylog.py" decompress "${master}" "${INPUT_DIR}/master.rbylog"
    chmod 644 -- "${INPUT_DIR}/master.rbylog"

    local master_physx
    master_physx="$("${PYTHON}" "${HARNESS_DIR}/replay_config.py" physx "${master}")" ||
        die 4 "cannot read the master's PhysX profile"
    local args=(--out "${CONTAINER_OUT}/replay_plant.rbylog" --record-ticks "${ticks}" --strict-start --replay-of "${sha}"
                --replay-master-device "${master_device}" --replay-master-physx "${master_physx}")
    (( GRIPPER )) && args+=(--replay-gripper /p0in/master.rbylog)
    STOP_ON_EXIT=1
    start_plant "${model}" "${args[@]}"
    wait_for_log "${CONTAINER}" "[p0-record] first state sent" "${START_TIMEOUT}" "the first plant state"
    local rc=0
    docker exec "${CONTAINER}" "${KIT_PYTHON}" /opt/p0/replay_core.py --master /p0in/master.rbylog \
        --out "${CONTAINER_OUT}/replay_core.rbylog" >&2 || rc=$?
    (( rc == 0 )) || die "${rc}" "replay_core failed (exit ${rc})"
    wait_for_log "${CONTAINER}" "[p0-record] complete" 120 "the replay plant window"
    fetch "${CONTAINER_OUT}/replay_core.rbylog" "${OUT}"
    fetch "${CONTAINER_OUT}/replay_plant.rbylog" "${OUT%.rbylog}.plant.rbylog"
    info "wrote ${OUT} and ${OUT%.rbylog}.plant.rbylog"
    # A changed plant (P0_SRC_DIR, P1/P3) differs from the master in provenance by design; the check lists it.
    local check_args=()
    (( ALLOW_PLANT_CHANGE )) && check_args+=(--allow-plant-change)
    "${PYTHON}" "${HARNESS_DIR}/replay_config.py" check ${check_args[@]+"${check_args[@]}"} "${master}" \
        "${OUT%.rbylog}.plant.rbylog" >&2 ||
        die 4 "the replay plant's configuration differs from the master's; the logs are kept for diagnosis"
}

cmd_down() {
    (( $# )) || die 2 "usage: harness.sh down NAME|--all"
    require_tools
    local names=()
    if [[ "$1" == --all ]]; then
        mapfile -t names < <(docker ps -a --filter label=rby1.p0.harness=1 --format '{{.Names}}')
    else
        names=("$@")
    fi
    local name
    for name in ${names[@]+"${names[@]}"}; do
        [[ "$(docker inspect --format '{{index .Config.Labels "rby1.p0.harness"}}' "${name}" 2>/dev/null)" == 1 ]] ||
            die 2 "${name} is not a harness container"
        stop_container "${name}"
    done
}

cmd_status() {
    require_tools
    docker ps -a --filter label=rby1.p0.harness=1 --format 'table {{.Names}}\t{{.Status}}\t{{.Ports}}'
}

cmd_host_ports() {
    ss -Htuln '( sport = :50051 or sport = :5005 or sport = :5006 or sport = :5007 or sport = :5008 )' | sort
}

main() {
    STARTED=0 STOP_ON_EXIT=0 CONTAINER="" INPUT_DIR=""
    trap on_exit EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    local command=${1:-}
    (( $# )) && shift
    case "${command}" in
        up) cmd_up "$@" ;;
        record) cmd_record "$@" ;;
        replay) cmd_replay "$@" ;;
        down) cmd_down "$@" ;;
        status) cmd_status ;;
        host-ports) cmd_host_ports ;;
        -h|--help|help) sed -n '2,/^set -euo/p' "${BASH_SOURCE[0]}" | sed '$d' ;;
        *) die 2 "unknown command '${command}' (up, record, replay, down, status, host-ports)" ;;
    esac
}

main "$@"
