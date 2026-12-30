# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Import-only stand-ins for Isaac Sim and the private UDP codec, for tests that run without them.

Any module under the stubbed top-level names imports, and every public attribute is a
fresh class, so module-level ``class X(Base)`` and ``from a.b import C`` succeed. Nothing
behaves like Isaac: use this only to check imports and module identity.
"""
from __future__ import annotations

import importlib.abc
import importlib.machinery
import sys
import types

STUBBED_TOP_LEVEL = frozenset({"isaacsim", "omni", "carb", "pxr", "udp_protocol"})


class _StubModule(types.ModuleType):
    def __getattr__(self, name: str):
        if name.startswith("__"):
            raise AttributeError(name)
        stub = type(name, (), {"__init__": lambda self, *args, **kwargs: None})
        setattr(self, name, stub)
        return stub


class _StubFinder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    """Finder and loader in one (both roles are trivial here): every stubbed name is an empty package."""

    def find_spec(self, fullname, path=None, target=None):
        if fullname.partition(".")[0] not in STUBBED_TOP_LEVEL:
            return None
        return importlib.machinery.ModuleSpec(fullname, self, is_package=True)

    def create_module(self, spec):
        return _StubModule(spec.name)

    def exec_module(self, module) -> None:
        pass


def install() -> None:
    """Stub Isaac Sim and ``udp_protocol`` in this process (first in ``sys.meta_path``)."""
    if not any(isinstance(finder, _StubFinder) for finder in sys.meta_path):
        sys.meta_path.insert(0, _StubFinder())
