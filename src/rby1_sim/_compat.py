# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Flat module names of the layout before ``rby1_sim`` (``config``, ``rby1_task``, ...).

Each old file in ``src/`` is a shim that calls :func:`alias_flat_module`. The shim puts the
package module itself into ``sys.modules`` under the old name, so there is one module object
per implementation: a patch made through ``rby1_task.X = ...`` is what ``rby1_sim.isaac.task``
sees, and the reverse. A re-exporting module would copy the names and break such patches.
"""
from __future__ import annotations

import importlib
import sys
import warnings
from types import ModuleType

# DEC-16: a deprecation names the release that removes the item.
FLAT_MODULES_REMOVED_IN = "rby1-sim 2.0.0"
# The Python servo left the plant in P3.03 (DEC-64), so its flat names and constants have nothing to alias.
SERVO_REMOVED_REASON = ("the simulator's Python servo was removed in P3.03 (DEC-64): the joint servo runs in rby1 "
                        "core and reads the control JSON")


def alias_flat_module(flat_name: str, target: str, submodules: tuple[str, ...] = ()) -> ModuleType:
    """Make ``flat_name`` (and ``flat_name.<submodule>``) the package module ``target``; warn once."""
    module = importlib.import_module(target)
    sys.modules[flat_name] = module
    for submodule in submodules:
        sys.modules[f"{flat_name}.{submodule}"] = importlib.import_module(f"{target}.{submodule}")
    # stacklevel 3: past this helper and the shim, to the line that imported the old name
    warnings.warn(
        f"'{flat_name}' is deprecated and will be removed in {FLAT_MODULES_REMOVED_IN}; import '{target}' instead.",
        # Shown by Python's default filters wherever the import is; a DeprecationWarning shows only from __main__.
        FutureWarning,
        stacklevel=3,
    )
    return module


def refuse_removed_flat_module(flat_name: str, replacement: str) -> None:
    """Fail the import of a flat name whose module is gone, naming the replacement (DEC-16 window).

    ModuleNotFoundError, so callers that probe with ``except ImportError`` or ``except ModuleNotFoundError``
    behave as if the module did not exist, while a plain import explains why.
    """
    raise ModuleNotFoundError(
        f"'{flat_name}' is no longer available: {SERVO_REMOVED_REASON}. {replacement} This message goes away with "
        f"the other flat module names in {FLAT_MODULES_REMOVED_IN}.",
        name=flat_name,
    )
