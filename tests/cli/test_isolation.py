# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Session isolation as data (P3.09): names, network, published ports, volumes, X11, the plant's profile."""
from __future__ import annotations

import dataclasses
import datetime
import sys
from pathlib import Path

import pytest
from cli_host import NEW_CORE_RELEASE_TEXT, RELEASE_TEXT

from rby1_sim import release
from rby1_sim.cli import host, isolation, session
from rby1_sim.cli.main import build_parser
from rby1_sim.common.errors import ConfigError
from rby1_sim.config import core_command
from rby1_sim.config import profile as run_profile
from rby1_sim.devices import gripper_catalog

NOW = datetime.datetime(2026, 12, 22, tzinfo=datetime.timezone.utc)
HOST_PORTS_OF_OTHER_USERS = {50051, 5005, 5006, 5007, 5008}


def _launch(tmp_path: Path, *argv: str, environ: dict[str, str] | None = None, release_text: str = RELEASE_TEXT,
            image: str = "engine:local") -> isolation.SessionLaunch:
    args = build_parser().parse_args(["run", *argv])
    env = {"HOME": str(tmp_path), **(environ or {})}
    plan = session.plan_session("run", args, env, release.parse(release_text, "release.toml"), "linux")
    return isolation.plan_launch(plan, env, image, ready_timeout=args.ready_timeout, cpuset_cpus=args.cpuset_cpus)


def _plant_profile(tmp_path: Path, launch: isolation.SessionLaunch) -> run_profile.Profile:
    """The profile the plant resolves in the container from the session's profile file and arguments."""
    profile_file = tmp_path / "container-profile.toml"
    profile_file.write_text(launch.container_profile(), encoding="utf-8")
    parsed = run_profile.build_entry_parser("plant").parse_args(["--profile", str(profile_file),
                                                                 *launch.plant_args()[2:]])
    model = launch.plan.config.profile.robot.model
    image_environ = {"ROBOT_MODEL_NAME": model.robot.upper(), "ROBOT_MODEL_VERSION": model.version or ""}
    return run_profile.resolve_config(parsed, image_environ, warn=lambda _: None).profile


def _published_flags(args: list[str]) -> list[str]:
    return [args[index + 1] for index, arg in enumerate(args) if arg == "--publish"]


def test_two_sessions_share_no_name_or_port(tmp_path) -> None:
    first = _launch(tmp_path, "--session", "s1", "--sdk-port", "50681", "--headless")
    second = _launch(tmp_path, "--session", "s2", "--sdk-port", "50682", "--headless")
    assert (first.container, first.network) == ("rby1-sim-s1", "rby1-sim-s1")
    assert {first.container, first.network} & {second.container, second.network} == set()
    assert first.state_dir != second.state_dir
    assert _published_flags(first.run_args()) == ["127.0.0.1:50681:50051/tcp"]
    assert _published_flags(second.run_args()) == ["127.0.0.1:50682:50051/tcp"]


def test_only_loopback_publishing_and_no_host_namespaces_headless(tmp_path) -> None:
    args = _launch(tmp_path, "--sdk-port", "50681", "--headless").run_args()
    assert all(flag.startswith("127.0.0.1:") for flag in _published_flags(args))
    joined = " ".join(args)
    for forbidden in ("--network host", "--network=host", "--ipc", "--privileged", "--pid", "--cap-add", "sudo",
                      "xhost", "/tmp/.X11-unix", "DISPLAY"):
        assert forbidden not in joined
    assert args[args.index("--network") + 1] == "rby1-sim-default"
    host_ports = {int(flag.split(":")[1]) for flag in _published_flags(args)}
    assert host_ports & HOST_PORTS_OF_OTHER_USERS == set()


def test_default_sdk_port_is_50051_dec_09(tmp_path) -> None:
    assert _published_flags(_launch(tmp_path, "--headless").run_args()) == ["127.0.0.1:50051:50051/tcp"]


@pytest.mark.parametrize("sdk_host, publish, endpoint", [
    ("127.0.0.2", "127.0.0.2:50681", "127.0.0.2:50681"),
    ("::1", "[::1]:50681", "[::1]:50681"),
    ("192.0.2.10", "192.0.2.10:50681", "192.0.2.10:50681"),
    ("2001:db8::1", "[2001:db8::1]:50681", "[2001:db8::1]:50681"),
    # A client on this host cannot connect to "every address".
    ("0.0.0.0", "0.0.0.0:50681", "127.0.0.1:50681"),
    ("::", "[::]:50681", "[::1]:50681"),
])
def test_sdk_host_moves_the_sdk_port_and_nothing_else_dec_87(tmp_path, sdk_host, publish, endpoint) -> None:
    flags = ("--sdk-port", "50681", "--headless", "--gripper")
    launch, default = _launch(tmp_path, *flags, "--sdk-host", sdk_host), _launch(tmp_path, *flags)
    assert _published_flags(launch.run_args()) == [f"{publish}:50051/tcp", "127.0.0.1:55007:5007/udp"]
    assert launch.plan.sdk_endpoint == endpoint
    ready = launch.ready_document(pid=1, image={}, epoch=1, core_version=None, started_at=NOW)
    assert (ready["endpoint"], ready["gripper"]["cmd"]) == (endpoint, "127.0.0.1:55007")
    assert [port["host"] for port in ready["published"]] == [publish, "127.0.0.1:55007"]
    # The DEC-18 locks hold the port number of the host, whichever address it is published on.
    assert launch.locked_ports == default.locked_ports
    # The plant and Core do not learn about it, so an engine image from before the key still reads its profile.
    assert launch.container_profile() == default.container_profile()
    assert 'schema_version = "1.0"' in launch.container_profile()
    assert (launch.core_exec_args(), launch.plant_args()) == (default.core_exec_args(), default.plant_args())


@pytest.mark.parametrize("sdk_host, gripper, warns", [
    (None, True, False), ("127.0.0.2", True, False), ("::1", True, False), ("192.0.2.10", True, True),
    ("0.0.0.0", False, True), ("2001:db8::1", True, True)])
def test_an_sdk_port_open_to_others_is_warned_about(tmp_path, sdk_host, gripper, warns) -> None:
    warning = _launch(tmp_path, "--headless", *(["--sdk-host", sdk_host] if sdk_host else []),
                      *(["--gripper"] if gripper else [])).exposure_warning
    assert (warning is not None) == warns
    if warns:
        assert "gRPC has no authentication" in warning
        assert ("gripper ports stay on 127.0.0.1" in warning) == gripper


def test_cache_volumes_cover_the_image_cache_dirs_without_bind_mounts(tmp_path) -> None:
    launch = _launch(tmp_path, "--headless")
    mounts = [arg for index, arg in enumerate(launch.run_args()) if launch.run_args()[index - 1] == "--mount"]
    volumes = [mount for mount in mounts if mount.startswith("type=volume")]
    assert len(volumes) == len(isolation.CACHE_VOLUMES)
    assert {target for _, target in isolation.CACHE_VOLUMES} >= {"/isaac-sim/.cache", "/isaac-sim/kit/cache",
                                                                 "/isaac-sim/.nv/ComputeCache"}
    binds = [mount for mount in mounts if mount.startswith("type=bind")]
    assert binds == [f"type=bind,source={launch.profile_file},target={isolation.CONTAINER_PROFILE},readonly"]


@pytest.mark.parametrize("flags, values", [
    ((), ("PRIVACY_CONSENT=N", "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=1")),
    (("--privacy-consent",), ("PRIVACY_CONSENT=Y", "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA=0"))])
def test_usage_data_leaves_a_session_only_after_the_opt_in_dec_88(tmp_path, flags, values) -> None:
    args = build_parser().parse_args(["run", "--headless", "--split-renderer", *flags])
    env = {"HOME": str(tmp_path), "PRIVACY_CONSENT": "Y"}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    launch = isolation.plan_launch(plan, env, "engine:local", privacy_consent=args.privacy_consent)
    for run_args in (launch.run_args(), launch.renderer_run_args()):
        environment = [run_args[i + 1] for i, arg in enumerate(run_args) if arg == "--env"]
        assert set(values) <= set(environment)
    [notice] = launch.notices
    assert "PRIVACY_CONSENT in your environment is not taken as consent" in notice
    assert f"collection is {'on' if flags else 'off'}" in notice


def test_sessions_share_the_compile_caches_and_nothing_else(tmp_path) -> None:
    first = _launch(tmp_path, "--session", "s1", "--sdk-port", "50681", "--headless")
    second = _launch(tmp_path, "--session", "s2", "--sdk-port", "50682", "--headless")
    common = {v.name: v.target for v in first.volumes}.items() & {v.name: v.target for v in second.volumes}.items()
    assert common == {("rby1-isaac-cache-6.2.0-kit-cache", "/isaac-sim/kit/cache"),
                      ("rby1-isaac-cache-6.2.0-compute-cache", "/isaac-sim/.nv/ComputeCache")}
    assert {v.name for v in first.volumes if not v.shared} == {
        f"rby1-sim-s1-{part}" for part in ("cache", "ov-data", "ov-pkg", "logs", "config")}
    # No session owns a shared volume: it carries no session label.
    shared = next(v for v in first.volumes if v.shared)
    assert isolation.SESSION_LABEL not in " ".join(first.volume_create_args(shared))
    own = next(v for v in first.volumes if not v.shared)
    assert f"{isolation.SESSION_LABEL}=s1" in first.volume_create_args(own)


def test_session_caches_keep_the_volume_names_of_earlier_sessions(tmp_path) -> None:
    args = build_parser().parse_args(["run", "--session", "s1", "--headless", "--session-caches"])
    env = {"HOME": str(tmp_path)}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    launch = isolation.plan_launch(plan, env, "engine:local", session_caches=args.session_caches)
    assert {v.name for v in launch.volumes} == {f"rby1-sim-s1-{part}" for part, _ in isolation.CACHE_VOLUMES}
    assert not any(v.shared for v in launch.volumes)


def test_the_shared_caches_follow_the_images_isaac_version(tmp_path) -> None:
    args = build_parser().parse_args(["run", "--headless"])
    env = {"HOME": str(tmp_path)}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    launch = isolation.plan_launch(plan, env, "engine:local", isaac_version="7.0.1")
    assert "rby1-isaac-cache-7.0.1-kit-cache" in {v.name for v in launch.volumes}
    with pytest.raises(ConfigError, match="docker volume name"):
        isolation.plan_launch(plan, env, "engine:local", isaac_version="7.0,readonly")


def test_no_session_name_can_take_a_shared_volume() -> None:
    assert not isolation.SHARED_CACHE_PREFIX.startswith(session.SESSION_PREFIX)
    assert isolation.SHARED_CACHES <= {part for part, _ in isolation.CACHE_VOLUMES}


def test_gui_session_gets_one_cookie_read_only(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "gui", environ={"DISPLAY": "unix:1.0"})
    args = launch.run_args()
    assert "DISPLAY=:1" in args and f"XAUTHORITY={isolation.CONTAINER_XAUTHORITY}" in args
    assert f"type=bind,source={launch.cookie_file},target={isolation.CONTAINER_XAUTHORITY},readonly" in args
    assert "type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly" in args
    assert "xhost" not in " ".join(args)


def test_gripper_bridge_publishes_its_command_port_and_routes_state_to_the_host(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "g", "--sdk-port", "50682", "--headless", "--gripper",
                     "--gripper-cmd-port", "55017", "--gripper-state-port", "55018")
    args = launch.run_args()
    # The host port maps onto the plant's fixed command port, as the release's device_publish_flags did.
    assert _published_flags(args) == ["127.0.0.1:50682:50051/tcp", "127.0.0.1:55017:5007/udp"]
    assert args[args.index("--add-host") + 1] == "host.docker.internal:host-gateway"
    assert launch.plant_args()[-2:] == ["--gripper-state-ip", "host.docker.internal"]
    assert launch.locked_ports == (host.Port(50682, "tcp"), host.Port(55017, "udp"), host.Port(55018, "udp"))
    assert "--add-host" not in _launch(tmp_path, "--headless", "--gripper", "--no-sim-gripper").run_args()


@pytest.mark.parametrize("sdk_port, cmd_port, state_port", [
    (50681, 55007, 55008), (50682, 55017, 55018), (50690, 55097, 55098), (50051, 5007, 5008)])
def test_gripper_ports_follow_the_sdk_port_dec_18(tmp_path, sdk_port, cmd_port, state_port) -> None:
    launch = _launch(tmp_path, "--session", "s", "--sdk-port", str(sdk_port), "--headless", "--gripper")
    assert (launch.gripper.cmd, launch.gripper.state) == (cmd_port, state_port)
    assert _published_flags(launch.run_args())[1] == f"127.0.0.1:{cmd_port}:5007/udp"
    assert host.Port(state_port, "udp") in launch.locked_ports
    inside = _plant_profile(tmp_path, launch)
    # The plant receives on its fixed port and sends state to the session's host port.
    assert (inside.gripper.cmd_port, inside.gripper.state_port) == (5007, state_port)


def test_two_gripper_sessions_share_no_host_port(tmp_path) -> None:
    first = _launch(tmp_path, "--session", "s1", "--sdk-port", "50681", "--headless", "--gripper")
    second = _launch(tmp_path, "--session", "s2", "--sdk-port", "50682", "--headless", "--gripper")
    assert set(first.locked_ports) & set(second.locked_ports) == set()
    assert {port.number for port in first.locked_ports + second.locked_ports} & HOST_PORTS_OF_OTHER_USERS == set()


def test_gripper_ports_outside_the_allocation_must_be_given(tmp_path) -> None:
    with pytest.raises(ConfigError, match="--gripper-cmd-port and --gripper-state-port") as error:
        _launch(tmp_path, "--sdk-port", "50052", "--headless", "--gripper")
    assert error.value.exit_code == 3
    explicit = _launch(tmp_path, "--sdk-port", "50052", "--headless", "--gripper", "--gripper-cmd-port", "56007",
                       "--gripper-state-port", "56008")
    assert (explicit.gripper.cmd, explicit.gripper.state, explicit.gripper.source) == (56007, 56008, "settings")
    one = _launch(tmp_path, "--sdk-port", "50681", "--headless", "--gripper", "--gripper-state-port", "56008")
    assert (one.gripper.cmd, one.gripper.state) == (55007, 56008)


def test_plant_and_core_use_the_same_link_and_grpc_endpoints(tmp_path) -> None:
    """Core runs with its default link ports and gRPC port; the plant's profile must point at those (F1)."""
    profile = tmp_path / "user.toml"
    profile.write_text('schema_version = "1.0"\n\n[core]\ngrpc_address = "127.0.0.1:50999"\n', encoding="utf-8")
    launch = _launch(tmp_path, "--headless", "--sdk-port", "50681", "--profile", str(profile),
                     "--state-port", "15005", "--cmd-port", "15006")
    core = launch.core_exec_args()
    assert not {"--state-port", "--cmd-port", "--plant-host"} & set(core)
    inside = _plant_profile(tmp_path, launch)
    assert (inside.link.state_port, inside.link.cmd_port) == (isolation.CONTAINER_STATE_PORT,
                                                              isolation.CONTAINER_CMD_PORT) == (5005, 5006)
    assert inside.core.grpc_address == f"127.0.0.1:{isolation.CONTAINER_SDK_PORT}"
    assert [notice.split(" = ")[0] for notice in launch.notices] == ["link.state_port", "link.cmd_port",
                                                                     "core.grpc_address"]
    assert _launch(tmp_path, "--headless").notices == ()


def test_plant_reads_the_host_resolved_settings(tmp_path) -> None:
    """The container profile round-trips through the plant's own resolver (the image entry point)."""
    launch = _launch(tmp_path, "--model", "m_v1.3", "--headless", "--physics-device", "cpu", "--sdk-port", "50681",
                     "--kit-args", "--/app/window/width=1280 --no-window", environ={"RBY1_TIMING_LOG": "1"})
    profile_file = tmp_path / "profile.toml"
    profile_file.write_text(launch.container_profile(), encoding="utf-8")
    plant_args = launch.plant_args()
    assert plant_args[:2] == ["--profile", isolation.CONTAINER_PROFILE]
    parsed = run_profile.build_entry_parser("plant").parse_args(["--profile", str(profile_file), *plant_args[2:]])
    inside = run_profile.resolve_config(parsed, {"ROBOT_MODEL_NAME": "M", "ROBOT_MODEL_VERSION": "1.3"},
                                        warn=lambda _: None)
    outside = launch.plan.config.profile
    # core.sdk_port is the host's business: the plant keeps Core's own 50051.
    assert inside.profile == dataclasses.replace(outside, core=dataclasses.replace(outside.core, sdk_port=50051))
    assert inside.run.udp and inside.run.state_ip == "127.0.0.1"


def test_overrides_reach_the_plant_and_core_reads_the_merged_file(tmp_path) -> None:
    launch = _launch(tmp_path, "--headless", "--model", "m_v1.3", "--no-protection", release_text=NEW_CORE_RELEASE_TEXT)
    assert launch.plant_args()[-2:] == ["--control-override", '{"protection":{"enabled":false}}']
    assert launch.core_exec_args()[-2:] == ["--control-json", "/tmp/rby1-sim/control/m_1.3.effective.json"]
    plain = _launch(tmp_path, "--headless", "--model", "m_v1.3")
    assert plain.core_exec_args() == ["exec", "--workdir", "/opt/rby1/core/app", "rby1-sim-default", "./app_main",
                                      "isaac", "--headless"]


@pytest.mark.parametrize("path, expected", [
    ("/srv/state/state/profile.toml", "source=/srv/state/state/profile.toml"),
    ("/srv/state,v/profile.toml", '"source=/srv/state,v/profile.toml"'),
    ('/srv/state"v/profile.toml', '"source=/srv/state""v/profile.toml"'),
])
def test_mount_fields_are_csv_quoted(path, expected) -> None:
    assert isolation._mount("bind", path, "/x", readonly=True) == f"type=bind,{expected},target=/x,readonly"


def test_relative_xdg_state_home_is_ignored(tmp_path) -> None:
    launch = _launch(tmp_path, "--headless", environ={"XDG_STATE_HOME": "relative/state"})
    assert launch.state_dir == tmp_path / ".local" / "state" / "rby1-sim" / "default"
    absolute = _launch(tmp_path, "--headless", environ={"XDG_STATE_HOME": str(tmp_path / "xdg")})
    assert absolute.state_dir == tmp_path / "xdg" / "rby1-sim" / "default"


def test_ready_document(tmp_path) -> None:
    import datetime

    launch = _launch(tmp_path, "--session", "s1", "--sdk-port", "50681", "--headless")
    document = launch.ready_document(pid=42, image={"ref": "engine:local"}, epoch=1, core_version="0.12.0",
                                     started_at=datetime.datetime(2026, 12, 20, 12, 0, tzinfo=datetime.timezone.utc))
    assert (document["format"], document["format_version"]) == (isolation.READY_FORMAT, "1.3")
    assert document["physics_dynamics"] is None
    assert document["endpoint"] == "127.0.0.1:50681" and document["headless"] is True
    assert document["renderer"] is None
    assert (document["container"], document["network"], document["pid"], document["epoch"]) == \
        ("rby1-sim-s1", "rby1-sim-s1", 42, 1)
    assert document["gripper"] is None and document["started_at"] == "2026-12-20T12:00:00Z"
    gripper = _launch(tmp_path, "--session", "s2", "--sdk-port", "50682", "--headless", "--gripper")
    document = gripper.ready_document(pid=42, image={}, epoch=1, core_version="0.12.0",
                                      started_at=datetime.datetime(2026, 12, 20, tzinfo=datetime.timezone.utc))
    assert document["gripper"] == {"cmd": "127.0.0.1:55017", "state_port": 55018, "state_host": "host.docker.internal"}


# --- user grippers (P3.12b) -------------------------------------------------------------------------------------------

def _gripper_folder(parent: Path, name: str, mode: int = 0o644) -> Path:
    folder = parent / name
    folder.mkdir(parents=True)
    for file_name in ("gripper.json", f"{name}_left.usd", f"{name}_right.usd"):
        (folder / file_name).write_text("{}\n", encoding="utf-8")
        (folder / file_name).chmod(mode)
    return folder


def _locator(assets: Path):
    """The real lookup with this test's assets/ instead of the checkout's, and no installed plugins."""
    def locate(name, *, gripper_dir=None):
        return gripper_catalog.locate_gripper(name, gripper_dir=gripper_dir, assets_dir=assets, entry_points=[])
    return locate


def _launch_with(tmp_path: Path, assets: Path, *argv: str) -> isolation.SessionLaunch:
    args = build_parser().parse_args(["run", *argv])
    env = {"HOME": str(tmp_path)}
    plan = session.plan_session("run", args, env, release.parse(RELEASE_TEXT, "release.toml"), "linux")
    return isolation.plan_launch(plan, env, "engine:local", locate_gripper=_locator(assets))


def test_an_old_layout_user_gripper_is_mounted_for_the_plant(tmp_path) -> None:
    folder = _gripper_folder(tmp_path / "checkout" / "assets" / "gripper", "my_hand")
    launch = _launch_with(tmp_path, tmp_path / "checkout" / "assets", "--headless", "--gripper",
                          "--gripper-name", "my_hand")
    assert launch.gripper_asset == isolation.GripperAssetMount("my_hand", folder,
                                                               gripper_catalog.GripperOrigin.LEGACY_ASSETS.value)
    assert f"type=bind,source={folder},target=/run/rby1-sim/grippers/my_hand,readonly" in launch.run_args()
    assert launch.plant_args()[-2:] == ["--gripper-dir", "/run/rby1-sim/grippers"]
    assert any("DEPRECATED" in notice and "--gripper-dir" in notice for notice in launch.notices)
    assert launch.plan_fields()["gripper_asset"]["container_dir"] == "/run/rby1-sim/grippers/my_hand"
    # The plant in the container resolves the mounted folder as its gripper.dir, and keeps the name.
    plant = _plant_profile(tmp_path, launch)
    assert (Path(plant.gripper.dir).as_posix(), plant.gripper.name) == ("/run/rby1-sim/grippers", "my_hand")


def test_a_gripper_dir_folder_is_mounted_without_a_deprecation(tmp_path) -> None:
    folder = _gripper_folder(tmp_path / "grippers", "my_hand")
    launch = _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper", "--gripper-name", "my_hand",
                          "--gripper-dir", str(tmp_path / "grippers"))
    assert (launch.gripper_asset.host_dir, launch.gripper_asset.origin) == (folder, "--gripper-dir")
    assert not any("DEPRECATED" in notice for notice in launch.notices)
    assert "gripper.dir" in launch.plan.config.sources and launch.plan.config.profile.gripper.dir


@pytest.mark.parametrize("argv", [
    ("--gripper",),                                  # shipped, found in the checkout's assets
    ("--gripper", "--model", "m_v1.3"),              # built-in gripper: part of the robot USD
    ("--no-gripper", "--gripper-name", "my_hand"),   # no gripper loaded
])
def test_no_mount_for_shipped_built_in_or_absent_grippers(tmp_path, argv) -> None:
    launch = _launch(tmp_path, "--headless", *argv)
    assert launch.gripper_asset is None and launch.plan_fields()["gripper_asset"] is None
    assert "--gripper-dir" not in launch.plant_args()


def test_the_shipped_gripper_needs_no_host_assets(tmp_path) -> None:
    """A pip-installed rby1-sim has no assets/: the image carries rb_gripper."""
    launch = _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper")
    assert launch.gripper_asset is None


@pytest.mark.skipif(sys.platform == "win32", reason="Windows has no POSIX permission bits")
def test_a_missing_or_unreadable_user_gripper_exits_3(tmp_path) -> None:
    with pytest.raises(ConfigError, match="gripper 'my_hand' was not found"):
        _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper", "--gripper-name", "my_hand")
    _gripper_folder(tmp_path / "private", "my_hand", mode=0o600)
    with pytest.raises(ConfigError, match="uid 1234"):
        _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper", "--gripper-name", "my_hand",
                     "--gripper-dir", str(tmp_path / "private"))
    with pytest.raises(ConfigError, match="is not a directory"):
        _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper", "--gripper-dir",
                     str(tmp_path / "absent"))


def _launch_user_gripper(tmp_path: Path, parent: Path) -> isolation.SessionLaunch:
    return _launch_with(tmp_path, tmp_path / "no-assets", "--headless", "--gripper", "--gripper-name", "my_hand",
                        "--gripper-dir", str(parent))


@pytest.mark.skipif(sys.platform == "win32", reason="Windows has no POSIX permission bits")
def test_every_file_under_a_user_gripper_must_be_readable_by_the_container(tmp_path) -> None:
    """A USD references sub-layers, meshes and textures anywhere in the folder, not only the three named files."""
    folder = _gripper_folder(tmp_path / "grippers", "my_hand")
    (folder / "meshes" / "deep").mkdir(parents=True)
    texture = folder / "meshes" / "deep" / "finger.png"
    texture.write_bytes(b"png")
    texture.chmod(0o600)
    with pytest.raises(ConfigError, match=f"uid 1234\\) cannot read {texture}"):
        _launch_user_gripper(tmp_path, tmp_path / "grippers")
    texture.chmod(0o644)
    (folder / "meshes").chmod(0o750)
    try:
        with pytest.raises(ConfigError, match=f"cannot read {folder / 'meshes'};"):
            _launch_user_gripper(tmp_path, tmp_path / "grippers")
    finally:
        (folder / "meshes").chmod(0o755)
    assert _launch_user_gripper(tmp_path, tmp_path / "grippers").gripper_asset.host_dir == folder


def test_links_out_of_a_user_gripper_folder_are_refused(tmp_path) -> None:
    folder = _gripper_folder(tmp_path / "grippers", "my_hand")
    (tmp_path / "shared.usd").write_text("{}\n", encoding="utf-8")
    (folder / "inside.usd").symlink_to(folder / "my_hand_left.usd")  # resolves inside the mount: fine
    _launch_user_gripper(tmp_path, tmp_path / "grippers")
    (folder / "shared.usd").symlink_to(tmp_path / "shared.usd")
    (folder / "gone.usd").symlink_to(folder / "missing.usd")
    with pytest.raises(ConfigError, match="links point outside the folder or to nothing: .*gone.usd, .*shared.usd; only the folder"):
        _launch_user_gripper(tmp_path, tmp_path / "grippers")


@pytest.mark.skipif(sys.platform == "win32", reason="Windows has no POSIX permission bits")
def test_a_long_list_of_unreadable_files_is_shortened(tmp_path) -> None:
    folder = _gripper_folder(tmp_path / "grippers", "my_hand")
    for index in range(8):
        (folder / f"part{index}.usd").write_text("", encoding="utf-8")
        (folder / f"part{index}.usd").chmod(0o600)
    with pytest.raises(ConfigError, match=r"and 3 more; make the folder"):
        _launch_user_gripper(tmp_path, tmp_path / "grippers")


def test_the_physics_thread_reaches_the_plant_and_fifo_gets_its_container_limits(tmp_path) -> None:
    """P5.01: --physics-thread is passed through; --fifo-priority also asks Docker for the rtprio limit, and only
    for that: the plant runs as a non-root user, for whom an added capability would not be effective anyway."""
    plain = _launch(tmp_path, "--headless")
    assert "--physics-thread" not in plain.plant_args() and "SYS_NICE" not in plain.run_args()
    threaded = _launch(tmp_path, "--headless", "--physics-thread")
    assert threaded.plant_args()[-1:] == ["--physics-thread"] and "SYS_NICE" not in threaded.run_args()
    fifo = _launch(tmp_path, "--headless", "--physics-thread", "--fifo-priority", "80")
    assert fifo.plant_args()[-3:] == ["--physics-thread", "--fifo-priority", "80"]
    args = fifo.run_args()
    assert args[args.index("--ulimit") + 1] == "rtprio=80" and "--cap-add" not in args
    parsed = run_profile.build_entry_parser("plant").parse_args(fifo.plant_args()[2:])
    assert (parsed.physics_thread, parsed.fifo_priority, parsed.pose_stream) == (True, 80, None)


def test_fifo_priority_without_the_physics_thread_is_a_usage_error(tmp_path) -> None:
    from rby1_sim.common.errors import UsageError

    with pytest.raises(UsageError, match="--fifo-priority needs --physics-thread"):
        _launch(tmp_path, "--headless", "--fifo-priority", "80")


# --- renderer container (P5.03) -----------------------------------------------------------------------------------------

def _option_values(args: list[str], option: str) -> list[str]:
    return [args[index + 1] for index, arg in enumerate(args) if arg == option]


def test_renderer_joins_the_session_namespace_and_publishes_nothing(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "view", "--sdk-port", "50687", "--split-renderer",
                     environ={"DISPLAY": ":1"})
    renderer = launch.renderer
    assert renderer is not None and (renderer.container, renderer.mode) == ("rby1-sim-view-renderer", "window")
    args = launch.renderer_run_args()
    # The session container's name, derived from the session: no fixed container name to configure.
    assert _option_values(args, "--network") == ["container:rby1-sim-view"]
    assert _option_values(args, "--name") == ["rby1-sim-view-renderer"]
    assert "--publish" not in args and "--ulimit" not in args
    assert f"{isolation.SESSION_LABEL}=view" in _option_values(args, "--label")
    # Default settle 0.5 s on top of the stall allowance; the startup wait is the longest a session may take.
    assert args[args.index(launch.image_ref) + 1:] == ["renderer", "--run-dir", "/tmp/rby1-sim", "--render-hz", "30",
                                                       "--watchdog-s", "10.5", "--wait-s", "1500"]
    # Compile caches it shares with the renderers of other sessions but not with the plant, its own other volumes,
    # the plant's run directory, and the window.
    caches = {value.split(",")[1].removeprefix("source=") for value in _option_values(args, "--mount")
              if "-renderer-" in value}
    assert caches == {f"rby1-isaac-cache-6.2.0-renderer-{part}" if part in isolation.SHARED_CACHES
                      else f"rby1-sim-view-renderer-{part}" for part, _ in isolation.CACHE_VOLUMES}
    assert caches & {v.name for v in launch.volumes} == set()
    run_mount = "type=volume,source=rby1-sim-view-run,target=/tmp/rby1-sim"
    assert run_mount in _option_values(args, "--mount") and run_mount in _option_values(launch.run_args(), "--mount")
    assert _option_values(args, "--env")[-2:] == ["DISPLAY=:1", "XAUTHORITY=/run/rby1-sim/display.xauth"]


def test_the_plant_of_a_renderer_session_runs_headless_with_the_physics_thread(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "view", "--sdk-port", "50687", "--split-renderer",
                     environ={"DISPLAY": ":1"})
    args = launch.run_args()
    assert launch.gui and not launch.plant_gui
    assert "--ipc" not in args and not any("DISPLAY=" in value for value in _option_values(args, "--env"))
    assert args[-1] == "--physics-thread"
    profile = _plant_profile(tmp_path, launch)
    assert (profile.engine.headless, profile.engine.render_hz) == (True, 0.0)
    assert launch.plan.config.sources["run.physics_thread"].label == "cli --split-renderer"


def test_headless_renderer_draws_off_screen_without_x11(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "ci", "--sdk-port", "50688", "--headless", "--split-renderer")
    args = launch.renderer_run_args()
    assert launch.renderer.mode == "offscreen" and args[-1] == "--headless"
    assert "--ipc" not in args and not any("DISPLAY=" in value for value in _option_values(args, "--env"))
    # A headless session renders nothing itself (render_hz 0): its renderer draws at the GUI rate.
    assert launch.renderer.render_hz == run_profile.GUI_RENDER_HZ


def test_renderer_carries_the_launcher_labels_and_has_its_own_session_watchdog(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "ci", "--sdk-port", "50688", "--headless", "--split-renderer")
    record = host.RunnerRecord(4242, "ci", "test:4242")
    labels = _option_values(launch.renderer_run_args(launcher=record), "--label")
    assert f"{isolation.LAUNCHER_PID_LABEL}=4242" in labels
    assert f"{isolation.LAUNCHER_STARTED_LABEL}=test:4242" in labels
    # The same labels as the session container, which status reads for an orphan.
    plant = _option_values(launch.run_args(launcher=record), "--label")
    assert {label for label in plant if "launcher" in label} == {label for label in labels if "launcher" in label}
    # The dry run has no run yet, so no launcher labels.
    assert not any("launcher" in label for label in _option_values(launch.renderer_run_args(), "--label"))
    assert launch.renderer_watchdog_args() == ["exec", "--interactive", "rby1-sim-ci-renderer", "bash", "-c",
                                               isolation.WATCHDOG_SCRIPT]
    assert launch.watchdog_args()[2] == "rby1-sim-ci"


def test_renderer_watchdog_outlasts_the_reset_settle_and_waits_as_long_as_the_session(tmp_path) -> None:
    profile = tmp_path / "slow-reset.toml"
    profile.write_text('schema_version = "1.0"\n\n[core]\nreset_settle_s = 20.0\n', encoding="utf-8")
    launch = _launch(tmp_path, "--profile", str(profile), "--session", "ci", "--sdk-port", "50688", "--headless",
                     "--split-renderer", "--ready-timeout", "2400")
    # A reset silences the pose stream for the whole settle and the world reset; a fixed 10 s would end the
    # renderer (exit 5) and, without --keep-running-without-viewer, the session with it.
    assert launch.renderer.watchdog_s == isolation.RENDERER_STALL_ALLOWANCE_S + 20.0
    args = launch.renderer_run_args()
    assert _option_values(args, "--watchdog-s") == ["30"]
    # A user who gives cold caches more time must not lose the session to the renderer's own startup wait.
    assert _option_values(args, "--wait-s") == ["2400"]


@pytest.mark.parametrize("settle_s, timeout_ms", [(0.0, None), (0.5, None), (0.6, 10_100), (15.0, 24_500),
                                                  (30.0, 39_500), (60.0, 69_500)])
def test_core_plant_lost_limit_outlasts_a_longer_reset_settle(settle_s, timeout_ms) -> None:
    # The default settle keeps Core's default limit (and a Core command line without the option); a longer one
    # keeps the 9.5 s the default leaves for the world reset. 60 s, the schema maximum, stays within Core's 600000.
    assert core_command.plant_lost_timeout_ms(settle_s) == timeout_ms


def _settle_profile(tmp_path: Path, settle_s: float) -> Path:
    profile = tmp_path / f"settle-{settle_s:g}.toml"
    profile.write_text(f'schema_version = "1.0"\n\n[core]\nreset_settle_s = {settle_s}\n', encoding="utf-8")
    return profile


def test_a_long_reset_settle_raises_cores_plant_lost_limit_in_every_core_start(tmp_path) -> None:
    launch = _launch(tmp_path, "--profile", str(_settle_profile(tmp_path, 30.0)), "--headless")
    assert _option_values(launch.core_exec_args(), "--lockstep-timeout-ms") == ["39500"]
    # rby1-sim core restart starts Core with the same limit.
    assert _option_values(launch.core_exec_args("/x.json"), "--lockstep-timeout-ms") == ["39500"]
    assert launch.plan_fields()["docker"]["core"] == launch.core_exec_args()


def test_a_mujoco_session_raises_cores_plant_lost_limit_with_its_settle(tmp_path) -> None:
    # The MuJoCo plant settles too (--core-reset-settle-s, from core.reset_settle_s), so Core's limit follows it.
    launch = _launch(tmp_path, "--profile", str(_settle_profile(tmp_path, 30.0)), "--engine", "mujoco",
                     "--model", "m_v1.3")
    assert _option_values(launch.core_exec_args(), "--lockstep-timeout-ms") == ["39500"]


def test_renderer_arguments_are_what_the_renderer_parses(tmp_path) -> None:
    from rby1_sim.isaac import renderer

    launch = _launch(tmp_path, "--session", "ci", "--sdk-port", "50688", "--headless", "--split-renderer",
                     "--ready-timeout", "1834.5")
    options = renderer.parse_options(launch.renderer.entry_args()[1:])
    assert (options.watchdog_s, options.wait_s, options.headless, options.render_hz) == (10.5, 1834.5, True, 30.0)
    assert options.run_dir.as_posix() == isolation.CONTAINER_RUN_STATE_DIR


def test_run_volume_is_tmpfs_owned_by_the_image_user(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "ci", "--sdk-port", "50688", "--headless", "--split-renderer")
    args = launch.run_volume_create_args()
    assert args[:4] == ["volume", "create", "--driver", "local"] and args[-1] == "rby1-sim-ci-run"
    options = _option_values(args, "--opt")
    assert "type=tmpfs" in options and any("uid=1234" in option for option in options)


def test_renderer_and_its_run_volume_are_per_session(tmp_path) -> None:
    first = _launch(tmp_path, "--session", "s1", "--sdk-port", "50687", "--headless", "--split-renderer")
    second = _launch(tmp_path, "--session", "s2", "--sdk-port", "50688", "--headless", "--split-renderer")
    names = [{launch.renderer.container, launch.run_volume.name,
              *(volume.name for volume in launch.renderer.volumes if not volume.shared)} for launch in (first, second)]
    assert names[0] & names[1] == set()
    assert first.locked_ports == (host.Port(50687, "tcp"),)  # the renderer reserves no host port


def test_without_split_renderer_nothing_changes(tmp_path) -> None:
    launch = _launch(tmp_path, "--session", "s1", "--sdk-port", "50681", "--headless")
    assert launch.renderer is None and launch.run_volume is None
    fields = launch.plan_fields()
    assert fields["renderer"] is None and fields["docker"]["renderer"] is None
    assert not any("/tmp/rby1-sim" in value for value in _option_values(launch.run_args(), "--mount"))
    assert "--physics-thread" not in launch.run_args()


def test_keep_running_needs_the_renderer(tmp_path) -> None:
    from rby1_sim.common.errors import UsageError

    with pytest.raises(UsageError, match="needs --split-renderer"):
        _launch(tmp_path, "--keep-running-without-viewer", "--headless")


def test_ready_document_names_the_renderer(tmp_path) -> None:
    import datetime

    launch = _launch(tmp_path, "--session", "s1", "--sdk-port", "50687", "--headless", "--split-renderer",
                     "--keep-running-without-viewer")
    document = launch.ready_document(pid=1, image={}, epoch=1, core_version="0.12.0",
                                     started_at=datetime.datetime(2026, 12, 21, tzinfo=datetime.timezone.utc))
    assert document["renderer"] == {"container": "rby1-sim-s1-renderer", "network": "container:rby1-sim-s1",
                                    "mode": "offscreen", "render_hz": 30.0, "keep_running_without_viewer": True}


# --- CPU set (docker/run.sh CPUSET, P3.13) ---------------------------------------------------------------------------


def test_cpuset_pins_every_container_of_the_session(tmp_path: Path) -> None:
    launch = _launch(tmp_path, "--sdk-port", "50681", "--headless", "--split-renderer", "--cpuset-cpus", "0-7,16")
    for args in (launch.run_args(), launch.renderer_run_args()):
        assert args[args.index("--cpuset-cpus") + 1] == "0-7,16"
    assert "--cpuset-cpus" not in _launch(tmp_path, "--sdk-port", "50681", "--headless").run_args()


@pytest.mark.parametrize("text", ["all", "0-", "1,,2", "0 1", "-1", ""])
def test_an_invalid_cpuset_is_a_usage_error(tmp_path: Path, text: str, capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as stop:
        _launch(tmp_path, f"--cpuset-cpus={text}")
    assert stop.value.code == 2 and "is not a list of CPUs" in capsys.readouterr().err
