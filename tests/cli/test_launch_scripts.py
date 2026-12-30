# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``docker/run.sh`` and ``docker/run_sdk.sh`` as ``rby1-sim run`` (P3.13): the mapping table, line by line.

:data:`MAPPED` and :data:`REFUSED` are old command lines with what becomes of them.
:func:`test_every_flag_and_variable_of_the_old_scripts_is_in_the_table` reads the scripts of 4bb8828 from git
history and fails when one of their flags or variables is in neither. The shell half is tests/launch.
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path

import pytest
from cli_host import NoLocalImages
from test_runner import PLANT_LINES, ScriptedDocker, _runner

from rby1_sim import release
from rby1_sim.cli import docker, launch_scripts, runner
from rby1_sim.cli import main as cli
from rby1_sim.cli.launch_scripts import Host, Script, translate
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError, SimError, UsageError
from rby1_sim.config import legacy_env
from rby1_sim.image import labels as L

REPO = Path(__file__).resolve().parents[2]
OLD_SCRIPTS = "4bb8828"
PINS = release.parse((REPO / "tests" / "fixtures" / "release-1.0.toml").read_text(encoding="utf-8"))
HUB = "rainbowroboticsofficial/rby1-sim-isaac"
# A local engine image: the labels say so, whatever its name.
ENGINE = "rby1-sim-isaac-local:0.12.0-m_v1.3-isaac6.2.0"
ENGINE_LABELS = {L.ENGINE: "isaac", L.ROBOT: "m", L.MODEL_VERSION: "1.3"}
ON_ENGINE = ("--image", ENGINE, "--model", "m_v1.3")
PROTECTION_OFF = ("--control-override", '{"protection":{"enabled":false}}')


def labelled_release() -> release.Release:
    """The next release: the same pins with engine images, which name their Core image and their own sim-v tag."""
    text = (REPO / "tests" / "fixtures" / "release-1.0.toml").read_text(encoding="utf-8")
    pins, legacy = text.split("\n[legacy]\n")
    pins = pins.replace('schema_version = "1.0"', 'schema_version = "1.1"').replace(":0.12.0-", ":0.13.0-")
    core = f'repo_tag = "sim-v1.0.0"\ncore_image = "example/rby1-sim@sha256:{"c" * 64}"\n'
    return release.parse(re.sub(r"(?m)^(digest = .*\n)", lambda match: match[1] + core, pins) + "\n[legacy]\n" + legacy)


@dataclass
class LocalImages(NoLocalImages):
    """The images on the host, by reference, with their labels."""

    labels: Mapping[str, Mapping[str, str]] = field(default_factory=lambda: {ENGINE: ENGINE_LABELS})

    def inspect(self, reference: str) -> dict:
        if reference not in self.labels:
            return super().inspect(reference)
        return {"Id": "sha256:1", "Config": {"Labels": dict(self.labels[reference])}}


def host(environ: Mapping[str, str] | None = None, *, pins: release.Release = PINS,
         images: LocalImages | None = None) -> Host:
    return Host(environ or {}, pins, images or LocalImages(), REPO)


@dataclass(frozen=True)
class Case:
    """An old command line; ``expected`` is what follows ``run`` without the default session and :data:`ON_ENGINE`."""

    args: Sequence[str] = ()
    env: Mapping[str, str] = field(default_factory=dict)
    expected: Sequence[str] = ()
    notice: str = ""


# Old command line -> rby1-sim run. Every case starts the local engine image.
MAPPED: dict[str, Case] = {
    "nothing": Case(),
    "HEADLESS=1": Case(env={"HEADLESS": "1"}, expected=["--headless"]),
    "HEADLESS=0": Case(env={"HEADLESS": "0"}),
    "a flag wins over its variable": Case(["--no-headless"], {"HEADLESS": "1"}, ["--headless", "--no-headless"]),
    "--headless": Case(["--headless"], expected=["--headless"]),
    "--gripper": Case(["--gripper"], expected=["--gripper"]),
    "--no-gripper wins over GRIPPER_NAME": Case(["--no-gripper"], {"GRIPPER_NAME": "rb_gripper"}, ["--no-gripper"]),
    "--gripper-name alone loads it": Case(["--gripper-name", "rb_gripper"],
                                          expected=["--gripper", "--gripper-name", "rb_gripper"]),
    "GRIPPER_NAME": Case(env={"GRIPPER_NAME": "rb_gripper"}, expected=["--gripper-name", "rb_gripper", "--gripper"]),
    "SIM_GRIPPER=0": Case(["--gripper"], {"SIM_GRIPPER": "0"}, ["--no-sim-gripper", "--gripper"]),
    "SIM_GRIPPER=1": Case(["--gripper"], {"SIM_GRIPPER": "1"}, ["--sim-gripper", "--gripper"]),
    "SIM_GRIPPER=1 and --no-sim-gripper": Case(["--gripper", "--no-sim-gripper"], {"SIM_GRIPPER": "1"},
                                               ["--gripper", "--no-sim-gripper"]),
    "SIM_GRIPPER=0 and --sim-gripper": Case(["--gripper", "--sim-gripper"], {"SIM_GRIPPER": "0"},
                                            ["--gripper", "--sim-gripper"]),
    "--no-sim-gripper": Case(["--gripper", "--no-sim-gripper"], expected=["--gripper", "--no-sim-gripper"]),
    "gripper ports": Case(["--gripper", "--gripper-cmd-port", "6007", "--gripper-state-port", "6008"],
                          expected=["--gripper", "--gripper-cmd-port", "6007", "--gripper-state-port", "6008"]),
    "--gripper-state-ip of this host": Case(["--gripper", "--gripper-state-ip", "127.0.0.1"], expected=["--gripper"]),
    "--state-ip of this host": Case(["--state-ip=localhost"]),
    "--state-port, --cmd-port": Case(["--state-port", "5005", "--cmd-port", "5006"],
                                     expected=["--state-port", "5005", "--cmd-port", "5006"]),
    "--model of the image": Case(["--model", "m_v1.3"], expected=["--model", "m_v1.3"]),
    "--physics-device": Case(["--physics-device", "cpu"], expected=["--physics-device", "cpu"]),
    "--render-hz": Case(["--render-hz", "10"], expected=["--render-hz", "10"]),
    "--kit-args takes any value": Case(["--kit-args", "--udp"], expected=["--kit-args=--udp"]),
    "CPUSET": Case(env={"CPUSET": "0-15"}, expected=["--cpuset-cpus", "0-15"]),
    "PROTECTION=0": Case(env={"PROTECTION": "0"}, expected=PROTECTION_OFF),
    "PROTECTION=1": Case(env={"PROTECTION": "1"},
                         expected=["--control-override", '{"protection":{"enabled":true}}']),
    "PROTECTION before the user's overrides": Case(["--control-override", "{}"], {"PROTECTION": "0"},
                                                   [*PROTECTION_OFF, "--control-override", "{}"]),
    "READY_TIMEOUT": Case(env={"READY_TIMEOUT": "600"}, expected=["--ready-timeout", "600"]),
    "PRIVACY_CONSENT is no consent": Case(env={"PRIVACY_CONSENT": "Y"}),
    "--privacy-consent": Case(["--privacy-consent"], expected=["--privacy-consent"]),
    "--sdk-host": Case(["--sdk-host", "::1"], expected=["--sdk-host", "::1"]),
    "--accept-nvidia-eula": Case(["--accept-nvidia-eula"], expected=["--accept-nvidia-eula"]),
    "IMAGE_CHECK=0": Case(env={"IMAGE_CHECK": "0"}, expected=["--allow-mismatch"]),
    "IMAGE_CHECK=1": Case(env={"IMAGE_CHECK": "1"}),
    "RBY1_ISAAC_DIR is this checkout": Case(env={"RBY1_ISAAC_DIR": f"{REPO}/docker/.."}),
    "APP_MAIN_IN_CONTAINER is the default": Case(
        env={"APP_MAIN_IN_CONTAINER": "/opt/rby1-sim-isaac/sdk/app/app_main"}),
    "ISAAC_HOST_DIR": Case(env={"ISAAC_HOST_DIR": "/data/isaac"}, notice="ISAAC_HOST_DIR=/data/isaac has no effect"),
    "CACHE_CHOWN": Case(env={"CACHE_CHOWN": "1"}, notice="CACHE_CHOWN=1 has no effect"),
    "DOCKER_TTY": Case(env={"DOCKER_TTY": "0"}),
    "DISPLAY is read by rby1-sim": Case(env={"DISPLAY": ":0"}),
    "RBY1_SIM_GRIPPER_HOST is this host": Case(env={"RBY1_SIM_GRIPPER_HOST": "127.0.0.1"}),
    "RBY1_* settings are read by rby1-sim": Case(env={
        "RBY1_PHYSICS_DEVICE": "cpu", "RBY1_REALTIME": "0", "RBY1_UDP_INLINE_RECV": "1", "RBY1_TIMING_LOG": "1",
        "RBY1_GRPC_RESET_SETTLE_SECONDS": "1", "RBY1_SIM_GRIPPER_CMD_PORT": "6007",
        "RBY1_SIM_GRIPPER_STATE_PORT": "6008"}),
    "an empty variable is unset": Case(env={"HEADLESS": "", "PROFILE": "", "CPUSET": "", "GRIPPER_NAME": ""}),
}

NOT_THIS_HOST = "192.0.2.7"  # TEST-NET-1 (RFC 5737)
# Old command line -> (error, what the message names).
REFUSED: dict[str, tuple[Case, type[SimError], str]] = {
    **{variable.name: (Case(env={variable.name: value}), ConfigError, f"{variable.name}='{value}'")
       for variable, value in zip(legacy_env.REMOVED_SERVO_ENV_VARS, ("no_delay", "equal", "10", "torque", "0.01"),
                                  strict=True)},
    "RBY1_ISAAC_DIR": (Case(env={"RBY1_ISAAC_DIR": "/"}), ConfigError, "mounts no checkout"),
    "APP_MAIN_IN_CONTAINER": (Case(env={"APP_MAIN_IN_CONTAINER": "/tmp/app_main"}), ConfigError, "--core-image"),
    "RBY1_SIM_GRIPPER_HOST": (Case(env={"RBY1_SIM_GRIPPER_HOST": NOT_THIS_HOST}), ConfigError, "this host only"),
    "--gripper-state-ip": (Case(["--gripper-state-ip", NOT_THIS_HOST]), UsageError, "this host only"),
    "--state-ip": (Case(["--state-ip", NOT_THIS_HOST]), UsageError, "cannot use a core on another machine"),
    "--state-ip without a value": (Case(["--state-ip"]), UsageError, "--state-ip needs a value"),
    "--image without a value": (Case(["--image", "--gripper"]), UsageError, "--image needs a value"),
    "PROFILE and --profile": (Case(["--profile", "a.toml"], {"PROFILE": "b.toml"}), UsageError, "not both"),
    "HEADLESS": (Case(env={"HEADLESS": "yes"}), ConfigError, "HEADLESS='yes'"),
    "SIM_GRIPPER": (Case(env={"SIM_GRIPPER": "off"}), ConfigError, "SIM_GRIPPER='off'"),
    "PROTECTION": (Case(env={"PROTECTION": "off"}), ConfigError, "PROTECTION='off'"),
    "IMAGE_CHECK": (Case(env={"IMAGE_CHECK": "no"}), ConfigError, "IMAGE_CHECK='no'"),
    "READY_TIMEOUT": (Case(env={"READY_TIMEOUT": "soon"}), ConfigError, "READY_TIMEOUT='soon'"),
    "CPUSET": (Case(env={"CPUSET": "all"}), ConfigError, "CPUSET: 'all'"),
    "CONTAINER_NAME": (Case(env={"CONTAINER_NAME": "x-run"}), ConfigError, "CONTAINER_NAME=x-run"),
}


@pytest.mark.parametrize("script", Script)
@pytest.mark.parametrize("name", MAPPED)
def test_old_command_line_becomes(name: str, script: Script) -> None:
    case = MAPPED[name]
    translation = translate(script, ["--image", ENGINE, *case.args], host(case.env))
    argv = list(translation.argv)
    model = [] if "--model" in case.args else ["--model", "m_v1.3"]
    middle = ["--session", "isaac", "--image", ENGINE, *model]
    start = next(i for i in range(len(argv)) if argv[i:i + len(middle)] == middle)
    assert argv[0] == "run"
    assert argv[1:start] + argv[start + len(middle):] == list(case.expected)
    assert case.notice in "\n".join(translation.notices)
    # What the scripts add is a command line rby1-sim run takes.
    cli.build_parser().parse_args(argv)


@pytest.mark.parametrize("name", REFUSED)
def test_old_command_line_is_refused(name: str) -> None:
    case, error, text = REFUSED[name]
    with pytest.raises(error, match=re.escape(text)):
        translate(Script.RUN, ["--image", ENGINE, *case.args], host(case.env))


# --- completeness -----------------------------------------------------------------------------------------------------


def _old_file(path: str) -> str:
    result = subprocess.run(["git", "-C", str(REPO), "show", f"{OLD_SCRIPTS}:{path}"], capture_output=True, text=True,
                            check=False)
    if result.returncode != 0:
        reason = f"{OLD_SCRIPTS} is not in this checkout's history"
        if os.environ.get("RBY1_SIM_REQUIRE_GIT_HISTORY") == "1":
            pytest.fail(reason)
        pytest.skip(reason)
    return result.stdout


def test_every_flag_and_variable_of_the_old_scripts_is_in_the_table() -> None:
    scripts = _old_file("docker/run.sh") + _old_file("docker/run_sdk.sh")
    # ${NAME:-default} is how the scripts read the environment; the loop names what they passed on.
    variables = set(re.findall(r"\$\{([A-Z][A-Z0-9_]*):-", scripts))
    forwarded = re.search(r"for var in (.*?); do", scripts, re.DOTALL)
    variables |= set(forwarded[1].replace("\\", " ").split())
    variables |= set(re.findall(r'"(RBY1_SIM_GRIPPER_[A-Z_]+|RBY1_GRPC_[A-Z_]+)"',
                                _old_file("src/config.py") + _old_file("src/sim_gripper_bridge.py")
                                + _old_file("src/simulation.py") + _old_file("src/rby1_task.py")))
    assert {"HEADLESS", "ISAAC_HOST_DIR", "APP_MAIN_IN_CONTAINER", "RBY1_FF_DELAY"} <= variables  # the reader reads
    # run.sh took --image itself; every other argument went to simulation.py.
    old_flags = set(re.findall(r"^ +(--[a-z-]+)\)$", scripts, re.MULTILINE))
    old_flags |= set(re.findall(r'add_argument\(\s*"(--[a-z-]+)"', _old_file("src/simulation.py")))
    assert {"--image", "--udp", "--gripper-state-ip", "--render-hz"} <= old_flags

    cases = [*MAPPED.values(), *(case for case, _, _ in REFUSED.values())]
    covered_variables = {name for case in cases for name in case.env} | {
        "IMAGE_NAME", "PROFILE", "CONTAINER_NAME"}  # tests of their own below
    covered_flags = {token.partition("=")[0] for case in cases for token in case.args} | {"--image", "--udp"}
    assert variables - covered_variables == set()
    assert old_flags - covered_flags == set()


def test_the_help_names_every_variable_and_flag(host) -> None:
    text = host.run_script("run.sh", "--help")
    assert text.code == 0
    for name in (*(variable.name for variable in launch_scripts.VARIABLES), "IMAGE_NAME", "--udp",
                 *(variable.name for variable in legacy_env.REMOVED_SERVO_ENV_VARS)):
        assert name in text.stdout
    assert launch_scripts.REMOVED_IN in text.stdout


@pytest.mark.parametrize("script", Script)
def test_the_scripts_open_the_sdk_port_when_asked_and_take_no_consent_from_the_environment(host, script) -> None:
    host.environ["PRIVACY_CONSENT"] = "Y"
    host.images = LocalImages()
    with pytest.warns(FutureWarning):
        result = host.run_script(script.value, "--image", ENGINE, "--headless", "--dry-run", "--sdk-host", "0.0.0.0")
    assert result.code == 0, result.stderr
    assert result.stderr.count("WARNING:") == result.stderr.count("gRPC has no authentication") == 1
    assert result.stderr.count("PRIVACY_CONSENT in your environment is not taken as consent") == 1
    planned = result.json()
    assert planned["session"]["privacy_consent"] is False
    assert planned["session"]["published"][0]["host"] == "0.0.0.0:50051"
    # The document repeats what stderr said.
    assert [notice for notice in planned["notices"] if "gRPC has no authentication" in notice]


def test_every_variable_rby1_sim_reads_is_in_the_mapping() -> None:
    mapped = {variable.name for variable in launch_scripts.VARIABLES}
    assert {variable.name for variable in legacy_env.LEGACY_ENV_VARS} <= mapped


# --- session name, profile -----------------------------------------------------------------------------------------------


@pytest.mark.parametrize("args, env, session", [
    ([], {}, "isaac"),
    ([], {"CONTAINER_NAME": "rby1-sim-isaac"}, "isaac"),
    ([], {"CONTAINER_NAME": "rby1-sim-lab"}, "lab"),
    ([], {"CONTAINER_NAME": "lab"}, "lab"),
    (["--session", "mine"], {"CONTAINER_NAME": "lab"}, "mine"),
])
def test_container_name_is_the_session(args, env, session) -> None:
    translation = translate(Script.RUN_SDK, ["--image", ENGINE, *args], host(env))
    assert cli.build_parser().parse_args(translation.argv).session == session
    assert any("rby1-sim-lab" in notice for notice in translation.notices) == (env.get("CONTAINER_NAME") == "lab"
                                                                               and not args)


def test_profile_variable_and_a_robot_it_names(tmp_path: Path) -> None:
    profile = tmp_path / "p.toml"
    profile.write_text('schema_version = "1.0"\n')
    argv = translate(Script.RUN_SDK, ["--image", ENGINE], host({"PROFILE": str(profile)})).argv
    assert argv[1:3] == ("--profile", str(profile)) and argv[-2:] == ("--model", "m_v1.3")
    # The profile's robot is left for rby1-sim to compare with the image's label.
    profile.write_text('schema_version = "1.0"\n[robot]\nmodel = "a"\nversion = "1.2"\n')
    assert "--model" not in translate(Script.RUN_SDK, ["--image", ENGINE], host({"PROFILE": str(profile)})).argv


# --- images -------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("reference", [
    "0.12.0-m_v1.2-isaac6.2.0",
    f"{HUB}:0.12.0-m_v1.2-isaac6.2.0",
    "mirror.example:5000/rby1-sim-isaac:0.12.0-m_v1.2-isaac6.2.0",
    f"{HUB}@{next(image.digest for image in PINS.images if image.key == 'm_1.2')}",
])
@pytest.mark.parametrize("check", ["0", "1"])
def test_an_image_without_a_simulator_names_its_repository_tag(reference: str, check: str) -> None:
    with pytest.raises(MismatchError, match="git checkout v0.12.0-isaac6.2.0"):
        translate(Script.RUN_SDK, [], host({"IMAGE_NAME": reference, "IMAGE_CHECK": check}))


@pytest.mark.parametrize("tag, says", [
    ("0.11.0-m_v1.3-isaac6.2.0", "git checkout v0.11.0-isaac6.2.0"),
    ("0.10.7-a_v1.2-isaac6.1.0-r1", "git checkout v0.10.7-isaac6.1.0-r1"),
    ("0.10.7-a_v1.2-isaac6.1.0", "No repository tag supports it"),
    ("0.10.7-m_v1.2", "No repository tag supports it"),
    ("0.99.0-m_v1.2-isaac6.2.0", "not an image of this checkout"),
])
def test_images_of_other_releases_are_refused(tag: str, says: str) -> None:
    with pytest.raises(MismatchError, match=says):
        translate(Script.RUN, ["--image", tag], host())


def test_a_local_copy_of_an_old_image_is_refused_too() -> None:
    images = LocalImages({f"{HUB}:0.12.0-m_v1.2-isaac6.2.0": {}, "mine:latest": {}})
    with pytest.raises(MismatchError, match="git checkout v0.12.0-isaac6.2.0"):
        translate(Script.RUN, ["--image", "0.12.0-m_v1.2-isaac6.2.0"], host(images=images))
    with pytest.raises(MismatchError, match="mine:latest is not an engine image"):
        translate(Script.RUN, ["--image", "mine:latest"], host({"IMAGE_CHECK": "0"}, images=images))


@pytest.mark.parametrize("args", [[], ["--model", "m_1.3"], ["--model", "a"]])
def test_without_an_image_the_old_pin_is_refused(args: list[str]) -> None:
    with pytest.raises(MismatchError, match="git checkout v0.12.0-isaac6.2.0"):
        translate(Script.RUN_SDK, args, host())


def test_an_image_that_is_not_built_yet_is_left_to_rby1_sim() -> None:
    """The local build's name looks like an old release's tag; rby1-sim says that it is not on the host."""
    argv = translate(Script.RUN_SDK, ["--image", ENGINE], host(images=LocalImages({}))).argv
    assert argv[-4:] == ON_ENGINE


def test_a_pinned_engine_image_becomes_its_robot() -> None:
    """By the pin, so that rby1-sim pulls it by digest and checks its labels against release.toml."""
    pins = labelled_release()
    no_images = LocalImages({})
    assert translate(Script.RUN_SDK, [], host(pins=pins, images=no_images)).argv == ("run", "--session", "isaac")
    for reference in ("0.13.0-m_v1.2-isaac6.2.0", f"docker.io/{HUB}:0.13.0-m_v1.2-isaac6.2.0"):
        argv = translate(Script.RUN_SDK, ["--image", reference], host(pins=pins, images=no_images)).argv
        assert argv == ("run", "--session", "isaac", "--model", "m_v1.2")
    # Another build under the pinned tag is not the pinned image.
    with pytest.raises(MismatchError, match="not an image of this checkout"):
        translate(Script.RUN_SDK, ["--image", f"{HUB}:0.13.0-m_v1.2-isaac6.2.0@sha256:{'0' * 64}"],
                  host(pins=pins, images=no_images))
    with pytest.raises(MismatchError, match="git checkout v0.12.0-isaac6.2.0"):
        translate(Script.RUN_SDK, ["--image", "0.12.0-m_v1.2-isaac6.2.0"], host(pins=pins, images=no_images))


@pytest.mark.parametrize("args, env", [
    (["--image", "0.13.0-m_v1.2-isaac6.2.0", "--model", "{robot}"], {}),
    (["--model", "{robot}"], {"IMAGE_NAME": "0.13.0-m_v1.2-isaac6.2.0"}),
    (["--image", "0.13.0-m_v1.2-isaac6.2.0", "--profile", "{profile}"], {}),
    ([], {"IMAGE_NAME": "0.13.0-m_v1.2-isaac6.2.0", "PROFILE": "{profile}"}),
])
def test_a_pinned_engine_image_of_another_robot_is_refused(args, env, tmp_path: Path) -> None:
    """The pin becomes its robot, so an image that loses against --model or a profile would go unnoticed."""
    profile = tmp_path / "p.toml"

    def argv_for(robot: str, version: str) -> tuple[str, ...]:
        profile.write_text(f'schema_version = "1.0"\n[robot]\nmodel = "{robot}"\nversion = "{version}"\n')
        names = {"robot": f"{robot}_v{version}", "profile": str(profile)}
        return translate(Script.RUN_SDK, [arg.format(**names) for arg in args],
                         host({name: text.format(**names) for name, text in env.items()}, pins=labelled_release(),
                              images=LocalImages({}))).argv

    for robot, version in (("a", "1.2"), ("m", "1.3")):
        with pytest.raises(MismatchError, match=rf"built for robot m v1\.2, but .* asks for {robot} v{version}"):
            argv_for(robot, version)
    assert "--image" not in argv_for("m", "1.2")


def test_the_flag_names_the_robot_when_the_profile_names_another(tmp_path: Path) -> None:
    profile = tmp_path / "p.toml"
    profile.write_text('schema_version = "1.0"\n[robot]\nmodel = "a"\nversion = "1.2"\n')
    args = ["--image", "0.13.0-m_v1.2-isaac6.2.0", "--profile", str(profile), "--model", "m_1.2"]
    argv = translate(Script.RUN_SDK, args, host(pins=labelled_release(), images=LocalImages({}))).argv
    assert argv == ("run", "--session", "isaac", *args[2:])


@pytest.mark.filterwarnings("ignore::FutureWarning")
@pytest.mark.parametrize("by_profile", [False, True])
def test_another_engine_is_not_sent_to_an_isaac_release(host, by_profile: bool) -> None:
    """Without an image: the pins are Isaac Sim images, so rby1-sim says how to get one of the other engine."""
    profile = host.profile("mujoco.toml", 'schema_version = "1.0"\n[engine]\nname = "mujoco"\n')
    result = host.run_script("run_sdk.sh", "--dry-run",
                             *(["--profile", f"./{profile}"] if by_profile else ["--engine", "mujoco"]))
    assert result.code == ExitCode.MISMATCH
    assert "pins no mujoco engine images" in result.stderr and "git checkout" not in result.stderr


def test_the_engine_flag_wins_over_the_profile(tmp_path: Path) -> None:
    profile = tmp_path / "p.toml"
    profile.write_text('schema_version = "1.0"\n[engine]\nname = "mujoco"\n')
    with pytest.raises(MismatchError, match="git checkout v0.12.0-isaac6.2.0"):
        translate(Script.RUN_SDK, ["--profile", str(profile), "--engine", "isaac"], host())


def test_the_flag_wins_over_image_name_and_an_empty_one_is_the_default() -> None:
    env = {"IMAGE_NAME": "0.11.0-m_v1.3-isaac6.2.0"}
    assert ENGINE in translate(Script.RUN_SDK, ["--image", ENGINE], host(env)).argv
    with pytest.raises(UsageError, match="--image needs a value"):
        translate(Script.RUN, ["--image", ""], host())
    argv = translate(Script.RUN_SDK, ["--image", ""], host(pins=labelled_release())).argv
    assert argv == ("run", "--session", "isaac")


# --- the scripts as commands ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize("script, args, demo", [
    (Script.RUN, [], True), (Script.RUN, ["--gripper"], True), (Script.RUN, ["--udp"], False),
    (Script.RUN_SDK, [], False), (Script.RUN_SDK, ["--udp"], False),
])
def test_only_the_former_standalone_mode_plays_the_demo(script: Script, args: list[str], demo: bool) -> None:
    translation = translate(script, ["--image", ENGINE, *args], host())
    assert translation.demo is demo
    assert any("do not start app_main" in notice for notice in translation.notices) == (
        script is Script.RUN and not demo)


def test_run_sh_prints_the_warning_the_command_and_the_plan(host) -> None:
    host.images = LocalImages()
    with pytest.warns(FutureWarning) as caught:
        result = host.run_script("run.sh", "--image", ENGINE, "--headless", "--dry-run")
    assert result.code == 0, result.stderr
    (warning,) = caught
    assert "removed in rby1-sim 2.0.0" in str(warning.message)
    assert f"rby1-sim run --session isaac --image {ENGINE} --model m_v1.3 --headless --dry-run" in str(warning.message)
    assert "examples/demo_trajectory.py" in result.stderr
    plan = result.json()
    assert plan["session"]["container"] == "rby1-sim-isaac"
    assert plan["session"]["sdk_endpoint"] == "127.0.0.1:50051"
    assert plan["robot"]["display_name"] == "Model M v1.3"


def test_settings_reach_the_plan(host) -> None:
    host.environ |= {"RBY1_REALTIME": "0", "CPUSET": "0-15", "GRIPPER_NAME": "rb_gripper", "SIM_GRIPPER": "0",
                     "HEADLESS": "true"}
    host.images = LocalImages({ENGINE: {**ENGINE_LABELS, L.CORE_VERSION: "0.12.0", L.CONTROL_SHA256: "d" * 64}})
    host.environ["PROTECTION"] = "0"
    with pytest.warns(FutureWarning):
        result = host.run_script("run_sdk.sh", "--image", ENGINE, "--dry-run")
    assert result.code == 0, result.stderr
    plan = result.json()
    assert plan["settings"]["engine"]["headless"] is True and plan["settings"]["engine"]["realtime"] is False
    assert plan["settings"]["gripper"]["enabled"] is True and plan["settings"]["gripper"]["bridge"] is False
    assert [layer["patch"] for layer in plan["control_overrides"]] == [{"protection": {"enabled": False}}]
    run = plan["session"]["docker"]["run"]
    assert run[run.index("--cpuset-cpus") + 1] == "0-15"
    assert "RBY1_REALTIME will be removed in rby1-sim 2.0.0" in result.stderr


@pytest.mark.filterwarnings("ignore::FutureWarning")
@pytest.mark.parametrize("env, bridge", [({}, False), ({"SIM_GRIPPER": "1"}, True), ({"SIM_GRIPPER": "0"}, False)])
def test_sim_gripper_wins_over_the_profile(host, env: dict[str, str], bridge: bool) -> None:
    profile = host.profile("hand.toml", 'schema_version = "1.0"\n[gripper]\nenabled = true\nbridge = false\n')
    host.environ |= {"PROFILE": f"./{profile}", **env}
    host.images = LocalImages()
    result = host.run_script("run_sdk.sh", "--image", ENGINE, "--gripper", "--headless", "--dry-run")
    assert result.code == 0, result.stderr
    assert result.json()["settings"]["gripper"]["bridge"] is bridge


@pytest.mark.filterwarnings("ignore::FutureWarning")
def test_the_line_of_a_gripper_host_names_no_flag_to_use(host) -> None:
    """rby1-sim run has no --gripper-state-ip, so its deprecation line may not send the user there."""
    host.environ["RBY1_SIM_GRIPPER_HOST"] = "127.0.0.1"
    host.images = LocalImages()
    result = host.run_script("run_sdk.sh", "--image", ENGINE, "--headless", "--dry-run")
    assert result.code == 0, result.stderr
    (line,) = [line for line in result.stderr.splitlines() if "RBY1_SIM_GRIPPER_HOST" in line]
    assert "unset it" in line and "not rby1-sim run" in line and "use the" not in line


@pytest.mark.filterwarnings("ignore::FutureWarning")
def test_the_scripts_exit_with_the_codes_of_rby1_sim(host) -> None:
    host.images = LocalImages()
    assert host.run_script("run_sdk.sh").code == ExitCode.MISMATCH
    assert host.run_script("run_sdk.sh", "--image", ENGINE, "--bogus").code == ExitCode.USAGE
    refused = host.run_script("run_sdk.sh", "--image", ENGINE, "--headless")
    assert refused.code == ExitCode.CONFIG and "--accept-nvidia-eula" in refused.stderr
    # NVIDIA's variable in the shell is not the consent (DEC-45).
    host.environ["ACCEPT_EULA"] = "Y"
    assert host.run_script("run_sdk.sh", "--image", ENGINE, "--headless").code == ExitCode.CONFIG


# --- demo trajectory -------------------------------------------------------------------------------------------------------


def test_the_companion_starts_once_the_session_is_ready_and_does_not_end_it(tmp_path: Path) -> None:
    fake = ScriptedDocker(PLANT_LINES, plant_exits_after_ready=True, core_exit=None)
    session_runner, _, err = _runner(tmp_path, fake)
    session_runner.companion = launch_scripts.demo_companion("SOURCE")
    assert session_runner.run() == 0
    calls = [call for call in fake.calls if "SOURCE" in call]
    assert calls == [["exec", "rby1-sim-s1", "/isaac-sim/python.sh", "-c", launch_scripts._RUN_SOURCE, "SOURCE",
                      "--model", "a_1.2"]]
    probe = next(i for i, call in enumerate(fake.calls) if "/dev/tcp/" in call[-1])
    assert fake.calls.index(calls[0]) > probe
    assert "starting the demo trajectory" in err.getvalue()


def test_the_end_of_the_companion_is_said_once(tmp_path: Path) -> None:
    session_runner, _, err = _runner(tmp_path, ScriptedDocker())
    session_runner.companion = runner.Companion("the demo trajectory", lambda launch: ["exec"])
    session_runner.docker = docker.DockerCli(spawner=lambda argv, stdout: _Ended(5))
    session_runner._start_companion()
    session_runner._watch_companion()
    session_runner._watch_companion()
    assert err.getvalue().count("ended with exit code 5; the session keeps running") == 1


class _Ended:
    def __init__(self, returncode: int):
        self.returncode = returncode

    def poll(self) -> int:
        return self.returncode


def test_the_example_runs_from_an_argument() -> None:
    """The way the container runs it: ``python -c BOOTSTRAP SOURCE args``, with ``__file__`` and argv as it expects."""
    source = (REPO / launch_scripts.DEMO_SCRIPT).read_text(encoding="utf-8")
    result = subprocess.run([sys.executable, "-c", launch_scripts._RUN_SOURCE, source, "--help"], capture_output=True,
                            text=True, env={**os.environ, "PYTHONPATH": str(REPO / "src")}, check=False)
    assert result.returncode == 0, result.stderr
    assert "--allow-remote" in result.stdout


def test_the_dry_run_names_the_session_of_the_checkout_pins() -> None:
    """The live release.toml, whose pins a release bump changes: the script either runs or names a repository tag."""
    pins = release.load(REPO)
    if pins.default_image.labelled:
        assert translate(Script.RUN_SDK, [], host(pins=pins)).argv == ("run", "--session", "isaac")
    else:
        with pytest.raises(MismatchError, match=re.escape(f"git checkout {pins.default_image.repo_tag}")):
            translate(Script.RUN_SDK, [], host(pins=pins))
    assert json.loads(PROTECTION_OFF[1]) == {"protection": {"enabled": False}}
