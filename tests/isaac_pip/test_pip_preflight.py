# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Pip path checks before anything starts (P5.07): host, Python, the isaacsim install, and consent (DEC-45)."""
from __future__ import annotations

import datetime
import importlib.metadata
from pathlib import Path

import pytest

from rby1_sim.cli import host
from rby1_sim.common.errors import ConfigError, ExitCode, MismatchError
from rby1_sim.isaac_pip import preflight

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib

NOW = datetime.datetime(2026, 12, 21, 9, 0, tzinfo=datetime.timezone.utc)


def test_linux_and_python_3_12_pass():
    preflight.check_host("linux", (3, 12))


@pytest.mark.parametrize("platform, version, reason", [
    ("darwin", (3, 12), "Linux only"),
    ("win32", (3, 12), "Linux only"),
    ("linux", (3, 11), "Python 3.12 only"),
    ("linux", (3, 13), "Python 3.12 only"),
])
def test_other_hosts_are_environment_errors(platform, version, reason):
    with pytest.raises(ConfigError, match=reason) as caught:
        preflight.check_host(platform, version)
    assert caught.value.exit_code is ExitCode.CONFIG


def test_isaacsim_missing_says_how_to_install():
    def missing(name):
        raise importlib.metadata.PackageNotFoundError(name)

    with pytest.raises(ConfigError, match=r"pypi\.nvidia\.com"):
        preflight.check_isaacsim(missing)


def test_another_isaacsim_version_is_a_mismatch():
    with pytest.raises(MismatchError, match="6.3.0.0 is installed"):
        preflight.check_isaacsim(lambda name: "6.3.0.0")
    assert preflight.check_isaacsim(lambda name: "6.2.0.0") == "6.2.0.0"


@pytest.mark.parametrize("absent", preflight.EXTSCACHE_DISTRIBUTIONS)
def test_an_install_without_the_extension_cache_says_how_to_install(absent):
    # What isaacsim[all] alone leaves: pip is content, Kit ends at startup.
    def without_cache(name):
        if name == absent:
            raise importlib.metadata.PackageNotFoundError(name)
        return preflight.ISAACSIM_VERSION

    with pytest.raises(ConfigError, match=rf"{absent} is not installed .*pypi\.nvidia\.com") as caught:
        preflight.check_isaacsim(without_cache)
    assert caught.value.exit_code is ExitCode.CONFIG


def test_an_extension_cache_of_another_version_is_a_mismatch():
    with pytest.raises(MismatchError, match="isaacsim-extscache-kit 6.1.0.0 is installed"):
        preflight.check_isaacsim(lambda name: "6.1.0.0" if name == "isaacsim-extscache-kit" else "6.2.0.0")


def test_the_isaac_extra_installs_the_checked_version_with_the_extension_cache():
    # Without extscache Kit ends at startup: its registry has no isaacsim.anim.robot.schema (docs/isaac-pip.md).
    pyproject = tomllib.loads((Path(__file__).parents[2] / "pyproject.toml").read_text(encoding="utf-8"))
    requirement = pyproject["project"]["optional-dependencies"]["isaac"][0]
    assert requirement.startswith(f"isaacsim[all,extscache]=={preflight.ISAACSIM_VERSION};")


def test_without_consent_the_run_stops_and_says_where_the_license_is(tmp_path):
    warnings: list[str] = []
    with pytest.raises(ConfigError, match="no consent"):
        preflight.require_consent(False, tmp_path / "consent.toml", {"OMNI_KIT_ACCEPT_EULA": "YES"}, warnings.append)
    text = "\n".join(warnings)
    assert preflight.OMNIVERSE_EULA_URL in text and "--accept-nvidia-eula" in text
    assert "OMNI_KIT_ACCEPT_EULA in your environment is not taken as consent" in text


def test_accepting_stores_a_key_of_its_own_beside_the_images_consent(tmp_path):
    path = tmp_path / "consent.toml"
    host.store_eula_consent(path, NOW)
    preflight.require_consent(True, path, {}, lambda text: None, now=NOW)
    preflight.require_consent(True, path, {}, lambda text: None, now=NOW)  # again: no duplicate lines
    text = path.read_text()
    assert text.count(f"{preflight.OMNIVERSE_EULA_KEY} = true") == 1
    assert host.eula_accepted(path) and host.eula_accepted(path, key=preflight.OMNIVERSE_EULA_KEY)
    preflight.require_consent(False, path, {}, lambda text: None)  # stored: passes
    # The images' consent alone is not the pip path's.
    images_only = tmp_path / "images.toml"
    host.store_eula_consent(images_only, NOW)
    with pytest.raises(ConfigError):
        preflight.require_consent(False, images_only, {}, lambda text: None)


def test_the_images_consent_writer_keeps_the_pip_consent(tmp_path):
    path = tmp_path / "consent.toml"
    preflight.store_consent(path, NOW)
    host.store_eula_consent(path, NOW)
    assert host.eula_accepted(path, key=preflight.OMNIVERSE_EULA_KEY)


def test_plant_environment_sets_the_kit_switch_and_drops_the_legacy_overrides():
    env = preflight.plant_environment({"PATH": "/bin", "RBY1_REALTIME": "0", "RBY1_TIMING_LOG": "1",
                                       "RBY1_USD_PATH": "/assets"})
    assert env == {"PATH": "/bin", "RBY1_USD_PATH": "/assets", "OMNI_KIT_ACCEPT_EULA": "YES",
                   "OMNI_TELEMETRY_DISABLE_ANONYMOUS_DATA": "1"}


@pytest.mark.parametrize("given", [None, "0", "1"])
def test_usage_data_is_off_without_the_opt_in_whatever_the_environment_says(given):
    environ = {"PRIVACY_CONSENT": "Y"} | ({} if given is None else {host.TELEMETRY_OFF_VARIABLE: given})
    assert preflight.plant_environment(environ)[host.TELEMETRY_OFF_VARIABLE] == "1"
    # With it the plant is told so (it takes an unset variable for no opt-in); an opt-out of the caller's stays.
    assert preflight.plant_environment(environ, privacy_consent=True)[host.TELEMETRY_OFF_VARIABLE] == (given or "0")


def test_what_the_pip_path_says_about_usage_data():
    assert preflight.usage_data_notices({}, False) == preflight.usage_data_notices({}, True) == ()
    [notice] = preflight.usage_data_notices({"PRIVACY_CONSENT": "Y"}, False)
    assert "PRIVACY_CONSENT in your environment is not taken as consent" in notice and "collection is off" in notice
    [notice] = preflight.usage_data_notices({host.TELEMETRY_OFF_VARIABLE: "1"}, True)
    assert "can keep usage data off" in notice
