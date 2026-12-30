# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Checks of a pip session before it starts anything: the platform, the Python, the Isaac Sim install, the consent.

Facts these checks rest on (checked 2026-12-21, docs/isaac-pip.md#sources):

- ``isaacsim`` 6.2.0.0 on PyPI declares ``Requires-Python ==3.12.*`` and ships ``cp312`` wheels tagged
  ``manylinux_2_35_x86_64``, ``manylinux_2_35_aarch64`` and ``win_amd64`` only.
- Kit asks for its license on first use: ``isaacsim/kit/kit_app.py`` reads ``OMNI_KIT_ACCEPT_EULA`` and otherwise
  prompts on stdin, which a supervised plant does not have. The package's ``LICENSE.txt`` is the NVIDIA Omniverse
  License Agreement.
"""
from __future__ import annotations

import datetime
import importlib.metadata
import os
import re
import sys
from collections.abc import Callable, Mapping
from pathlib import Path

from rby1_sim.cli import host
from rby1_sim.common.errors import ConfigError, MismatchError
from rby1_sim.config import legacy_env

__all__ = [
    "ISAACSIM_VERSION",
    "OMNIVERSE_EULA_KEY",
    "SUPPORTED_PYTHON",
    "check_host",
    "check_isaacsim",
    "plant_environment",
    "require_consent",
    "usage_data_notices",
]

ISAACSIM_VERSION = "6.2.0.0"
# isaacsim's extra "extscache" installs these. pip accepts an install without them (isaacsim[all]), but Kit then ends
# during startup, after Core is up, and names the cause only in the plant log.
EXTSCACHE_DISTRIBUTIONS = ("isaacsim-extscache-kit", "isaacsim-extscache-kit-sdk", "isaacsim-extscache-physics")
SUPPORTED_PYTHON = (3, 12)
INSTALL_HINT = ('pip install -e ".[isaac]" --extra-index-url https://pypi.nvidia.com   '
                "# in a Python 3.12 venv, from a checkout")
# Kit's own switch (isaacsim/kit/kit_app.py check_eula): set for the plant only after the stored consent.
KIT_EULA_VARIABLE = "OMNI_KIT_ACCEPT_EULA"
# A key of its own in consent.toml: the engine images' consent (DEC-45) is to another license text.
OMNIVERSE_EULA_KEY = "nvidia_omniverse_eula_accepted"
OMNIVERSE_EULA_NAME = "NVIDIA Omniverse License Agreement"
OMNIVERSE_EULA_URL = "https://docs.omniverse.nvidia.com/dev-guide/latest/common/NVIDIA_Omniverse_License_Agreement.html"
_CONSENT_TITLE = "# NVIDIA Omniverse License Agreement consent for the rby1-sim pip path (P5.07), --accept-nvidia-eula."
_CONSENT_WITHDRAW = f"# Remove the two {OMNIVERSE_EULA_KEY} lines to withdraw it."


def check_host(platform: str = sys.platform, version: tuple[int, ...] = tuple(sys.version_info[:2])) -> None:
    """Linux and the Python the Isaac Sim wheels are built for (exit 3: the environment, not a setting)."""
    if platform != "linux":
        raise ConfigError(f"the pip path runs on Linux only (this is {platform}); use the engine images "
                          "(rby1-sim run) elsewhere")
    if tuple(version[:2]) != SUPPORTED_PYTHON:
        wanted = ".".join(map(str, SUPPORTED_PYTHON))
        raise ConfigError(f"isaacsim {ISAACSIM_VERSION} is built for Python {wanted} only, this is "
                          f"{'.'.join(map(str, version[:2]))}: create the venv with python{wanted}")


def check_isaacsim(read_version: Callable[[str], str] = importlib.metadata.version) -> str:
    """The installed isaacsim version; exit 3 when it or its extension cache is missing, 4 for another version of
    either than the path was checked with."""
    for distribution in ("isaacsim", *EXTSCACHE_DISTRIBUTIONS):
        try:
            installed = read_version(distribution)
        except importlib.metadata.PackageNotFoundError:
            raise ConfigError(f"{distribution} is not installed in this Python ({sys.executable}): "
                              f"{INSTALL_HINT}") from None
        if installed != ISAACSIM_VERSION:
            raise MismatchError(f"{distribution} {installed} is installed; the pip path is checked with "
                                f"{ISAACSIM_VERSION} only (the engine images' Isaac Sim): {INSTALL_HINT}")
    return ISAACSIM_VERSION


def require_consent(accept: bool, consent_file: Path, environ: Mapping[str, str], warn: Callable[[str], None],
                    now: datetime.datetime | None = None) -> None:
    """DEC-45 for the pip path: Kit starts only after the one-time consent, stored with ``--accept-nvidia-eula``.

    ``OMNI_KIT_ACCEPT_EULA`` in the shell is not consent here, as ``ACCEPT_EULA`` is not for the images.
    """
    if accept:
        store_consent(consent_file, now)
        warn(f"stored your acceptance of the {OMNIVERSE_EULA_NAME} in {consent_file}")
        return
    if host.eula_accepted(consent_file, key=OMNIVERSE_EULA_KEY):
        return
    warn(f"Isaac Sim from pip starts only after you accept the {OMNIVERSE_EULA_NAME} (the isaacsim package's "
         "LICENSE.txt):")
    warn(f"  {OMNIVERSE_EULA_URL}")
    warn(f"  and the {host.EULA_NAME}: {host.EULA_URL}")
    warn(f"If you accept them, run once with --accept-nvidia-eula (stored in {consent_file}).")
    if environ.get(KIT_EULA_VARIABLE):
        warn(f"{KIT_EULA_VARIABLE} in your environment is not taken as consent here (DEC-45).")
    raise ConfigError("no consent to the NVIDIA Omniverse License Agreement")


def store_consent(path: Path, now: datetime.datetime | None = None) -> None:
    """Record the pip-path consent in ``consent.toml``, keeping every other line (the images' consent too)."""
    now = now or datetime.datetime.now(datetime.timezone.utc)
    own = re.compile(rf"^\s*{OMNIVERSE_EULA_KEY}(_at)?\s*=|^{re.escape(_CONSENT_TITLE)}$|^{re.escape(_CONSENT_WITHDRAW)}$")
    kept = []
    if path.is_file():
        kept = [line for line in path.read_text(encoding="utf-8").splitlines() if not own.match(line)]
    lines = [*kept, _CONSENT_TITLE, _CONSENT_WITHDRAW, f"{OMNIVERSE_EULA_KEY} = true",
             f'{OMNIVERSE_EULA_KEY}_at = "{now.strftime("%Y-%m-%dT%H:%M:%SZ")}"']
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(f".{path.name}.tmp")
        temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
        os.replace(temporary, path)
    except OSError as error:
        raise ConfigError(f"cannot write the license consent to {path}: {error}") from None


def usage_data_notices(environ: Mapping[str, str], consent: bool) -> tuple[str, ...]:
    """What the user should know about NVIDIA usage data of this run beyond the ``--privacy-consent`` rule."""
    notices = list(host.usage_data_notices(environ, consent))
    if consent and environ.get(host.TELEMETRY_OFF_VARIABLE):
        notices.append(f"{host.TELEMETRY_OFF_VARIABLE} in your environment is passed on to Kit and can keep usage "
                       "data off although --privacy-consent was given")
    return tuple(notices)


def plant_environment(environ: Mapping[str, str], *, privacy_consent: bool = False) -> dict[str, str]:
    """The plant's environment once consent is stored: the caller's with Kit's license switch set, and without the
    legacy ``RBY1_*`` settings, which would override the session profile (precedence layer 3).

    Without ``privacy_consent`` usage data is turned off (DEC-88): the plant then also overrides the consents of a
    ``privacy.toml`` in the caller's home (:mod:`rby1_sim.common.usage_data`). With it an opt-out of the caller's own
    environment stays.
    """
    legacy = {variable.name for variable in legacy_env.LEGACY_ENV_VARS}
    child = {name: value for name, value in environ.items() if name not in legacy}
    child[KIT_EULA_VARIABLE] = "YES"
    if not privacy_consent:
        child[host.TELEMETRY_OFF_VARIABLE] = "1"
    elif not child.get(host.TELEMETRY_OFF_VARIABLE):
        child[host.TELEMETRY_OFF_VARIABLE] = "0"  # said to the plant, which takes an unset variable for no opt-in
    return child
