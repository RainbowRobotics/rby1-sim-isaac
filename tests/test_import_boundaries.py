# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Import boundaries of the ``rby1_sim`` package (P1.11).

Only ``rby1_sim.isaac`` may use Isaac Sim (and ``rby1_sim.mujoco`` MuJoCo), so that the registry, the
release pins, the control JSON and the device servers load on a machine without a simulator, as the CLI,
the tests and the tools need. Two checks enforce it:

- a static scan of every import statement, also the lazy ones inside functions, against the area rules
  below, and of module-level environment reads (settings are read in one place);
- a fresh interpreter in which the simulator modules cannot be imported, importing every module that
  must not need them.

Since P3.03 the plant has no Python servo: the joint servo runs in rby1 core. A third check keeps it out of
the package and out of what the Isaac task and app import (the frozen v1 reference stays test-only, in
tools/golden).

Each check also runs on a small package with deliberate violations, so a checker that stops finding
anything fails too.
"""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import textwrap
from dataclasses import dataclass
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
TESTS = REPO / "tests"
PACKAGE = "rby1_sim"

# Third-party top-level modules -> the areas that may import them.
RESTRICTED_EXTERNAL: dict[str, frozenset[str]] = {
    "isaacsim": frozenset({"isaac"}),
    "omni": frozenset({"isaac"}),
    "carb": frozenset({"isaac"}),
    "pxr": frozenset({"isaac"}),
    # The MuJoCo plant's world reset powers its own Core off as the Isaac plant does (rby1_sim.mujoco.reset).
    "rby1_sdk": frozenset({"isaac", "mujoco"}),
    "mujoco": frozenset({"mujoco"}),
}
# The private UDP codec module of the images. Since P1.03 the link uses the public rt_protocol, so nothing may.
PRIVATE_CODEC = "udp_protocol"
PRIVATE_CODEC_USERS: frozenset[str] = frozenset()

# Area (first component below rby1_sim; "" for the package itself) -> other areas it may import.
_BASE = frozenset({"common"})
ALLOWED_DEPENDENCIES: dict[str, frozenset[str]] = {
    "": frozenset(),
    "_compat": frozenset(),
    # Byte-identical copies of Core's plant protocol files (P3.01): standard library only, a leaf.
    "vendor": frozenset(),
    # The torque link encodes its control datagrams with the vendored reference codec, the spec's own.
    "common": frozenset({"vendor"}),
    # The profile resolver selects the robot through the registry (pure data, no simulator).
    "config": _BASE | {"models"},
    "models": _BASE,
    "release": _BASE,
    "devices": _BASE,
    # "" for the package version (rby1_sim.__version__) that --version and the dry-run report; image for the
    # P3.07 check ``run`` makes before it starts a session (P3.09), both host side; devices for the user gripper
    # folder a session mounts (P3.12b).
    "cli": _BASE | {"", "config", "models", "release", "image", "devices"},
    # Engine image build and checks (P3.06/P3.07): host side, the docker command line only.
    "image": _BASE | {"models", "release"},
    # Core SDK logic with the client injected: rby1_sdk itself stays in the plants (isaac, mujoco).
    "core": _BASE,
    # core: the world reset's Core half (P3.10 for MuJoCo), the Isaac plant's own.
    "mujoco": _BASE | {"config", "models", "release", "devices", "core"},
    "isaac": _BASE | {"config", "models", "release", "devices", "core"},
    # Inside an engine image started with docker run (DEC-93): the supervisor and rby1-reset. isaac only for
    # session_power, which loads without Isaac Sim.
    "container": _BASE | {"config", "models", "isaac"},
    # The pip path (P5.07): a host launcher like cli, plus the Isaac plant's link and control loading for its
    # engine-less link probe (rby1_sim.isaac.app imports no simulator module when it loads).
    "isaac_pip": _BASE | {"cli", "config", "models", "isaac"},
}

# Modules that read the environment when they load; everything else reads it in functions, when asked.
MODULE_LEVEL_ENV_READERS = frozenset({"rby1_sim.common.constants"})

# Must import with the simulator modules unavailable: everything outside isaac, and the Isaac entry module,
# whose Isaac imports wait until SimulationApp has started.
ISAAC_FREE_EXCEPTIONS = frozenset({"rby1_sim.isaac.app"})


@dataclass(frozen=True)
class Violation:
    module: str
    line: int
    rule: str
    detail: str

    def __str__(self) -> str:
        return f"{self.module}:{self.line}: {self.rule}: {self.detail}"


def module_name(path: Path, src_root: Path) -> str:
    parts = path.relative_to(src_root).with_suffix("").parts
    return ".".join(parts[:-1] if parts[-1] == "__init__" else parts)


def area_of(module: str) -> str:
    parts = module.split(".")
    return parts[1] if len(parts) > 1 else ""


def package_modules(src_root: Path, package: str = PACKAGE) -> dict[str, Path]:
    return {module_name(path, src_root): path for path in sorted((src_root / package).rglob("*.py"))}


def _imported_names(node: ast.Import | ast.ImportFrom, module: str, is_package: bool) -> list[str]:
    """Absolute names an import statement loads (``from a import b`` may load the submodule ``a.b``)."""
    if isinstance(node, ast.Import):
        return [alias.name for alias in node.names]
    if node.level:
        anchor = module.split(".")
        anchor = anchor[: len(anchor) - node.level + (1 if is_package else 0)]
        base = ".".join([*anchor, node.module] if node.module else anchor)
    else:
        base = node.module or ""
    # ``from rby1_sim import release`` imports a submodule: name it, so its area is "release", not "".
    if base == PACKAGE:
        return [f"{base}.{alias.name}" for alias in node.names]
    return [base]


def _module_level_nodes(tree: ast.Module):
    """Nodes executed when the module loads: everything outside function bodies (class bodies run too)."""
    pending: list[ast.AST] = list(tree.body)
    while pending:
        node = pending.pop()
        yield node
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            # Decorators and defaults run at load time; the body does not.
            load_time = [*getattr(node, "decorator_list", []), *node.args.defaults, *node.args.kw_defaults]
            pending.extend(child for child in load_time if child is not None)
            continue
        pending.extend(child for child in ast.iter_child_nodes(node) if child is not None)


def _reads_environment(node: ast.AST) -> bool:
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "os":
        return node.attr in ("environ", "getenv", "environb")
    if isinstance(node, ast.ImportFrom) and node.module == "os":
        return any(alias.name in ("environ", "getenv", "environb") for alias in node.names)
    return False


def check_boundaries(src_root: Path, package: str = PACKAGE) -> list[Violation]:
    violations: list[Violation] = []
    for module, path in package_modules(src_root, package).items():
        tree = ast.parse(path.read_text(), filename=str(path))
        area = area_of(module)
        allowed_internal = ALLOWED_DEPENDENCIES.get(area)
        if allowed_internal is None:
            violations.append(Violation(module, 1, "unknown area", f"add '{area}' to ALLOWED_DEPENDENCIES"))
            continue
        for node in ast.walk(tree):
            if not isinstance(node, (ast.Import, ast.ImportFrom)):
                continue
            for name in _imported_names(node, module, path.name == "__init__.py"):
                top = name.partition(".")[0]
                if top in RESTRICTED_EXTERNAL and area not in RESTRICTED_EXTERNAL[top]:
                    violations.append(Violation(module, node.lineno, "simulator import", name))
                elif top == PRIVATE_CODEC and module not in PRIVATE_CODEC_USERS:
                    violations.append(Violation(module, node.lineno, "private codec import", name))
                elif top == package:
                    target_area = area_of(name)
                    if target_area != area and target_area not in allowed_internal:
                        violations.append(Violation(module, node.lineno, f"{area or package} -> {target_area}", name))
        if module not in MODULE_LEVEL_ENV_READERS:
            for node in _module_level_nodes(tree):
                if _reads_environment(node):
                    violations.append(Violation(module, getattr(node, "lineno", 1), "module-level env read",
                                                ast.unparse(node)))
    return sorted(violations, key=lambda violation: (violation.module, violation.line))


IMPORT_WITHOUT_SIMULATORS = """
import importlib, json, sys
sys.path[:0] = [sys.argv[1], sys.argv[2]]
# udp_protocol too: since P1.03 the package runs without the images' private codec.
for name in ("isaacsim", "omni", "carb", "pxr", "mujoco", "rby1_sdk", "udp_protocol"):
    sys.modules[name] = None  # import raises ImportError
failures = {}
for module in sys.argv[3:]:
    try:
        importlib.import_module(module)
    except Exception as error:
        failures[module] = f"{type(error).__name__}: {error}"
print(json.dumps(failures))
"""


def import_without_simulators(src_root: Path, modules: list[str]) -> dict[str, str]:
    result = subprocess.run([sys.executable, "-c", IMPORT_WITHOUT_SIMULATORS, str(src_root), str(TESTS), *modules],
                            capture_output=True, text=True, check=False)
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout.strip().splitlines()[-1])


def isaac_free_modules(src_root: Path, package: str = PACKAGE) -> list[str]:
    return [module for module in package_modules(src_root, package)
            if area_of(module) != "isaac" or module in ISAAC_FREE_EXCEPTIONS]


# --- the package -------------------------------------------------------------------------------------------------

def test_package_keeps_its_import_boundaries() -> None:
    violations = check_boundaries(SRC)
    assert not violations, "\n".join(map(str, violations))


def test_modules_outside_isaac_import_without_any_simulator() -> None:
    modules = isaac_free_modules(SRC)
    assert {"rby1_sim.models.registry", "rby1_sim.release", "rby1_sim.common.constants",
            "rby1_sim.devices.sim_dynamixel_bus", "rby1_sim.isaac.app"} <= set(modules)
    failures = import_without_simulators(SRC, modules)
    assert not failures, failures


def test_every_area_has_rules() -> None:
    areas = {area_of(module) for module in package_modules(SRC)}
    assert areas <= set(ALLOWED_DEPENDENCIES), areas - set(ALLOWED_DEPENDENCIES)


# --- no Python servo in the plant (P3.03) ------------------------------------------------------------------------

# Names of the removed servo: its package, the flat 4bb8828 modules and the frozen reference in tools/golden.
SERVO_MODULE_NAMES = ("servo_legacy", "rby1_controller", "motor_profiles", "reference_servo")
SERVO_SYMBOLS = ("PDController", "_MOTOR_PD_GAINS", "JOINT_MOTOR_MODEL_PROFILES", "get_profile_for_joint")

RUNTIME_SERVO_PROBE = """
import json, sys
sys.path[:0] = [sys.argv[1], sys.argv[2]]
import isaac_stubs
isaac_stubs.install()
import rby1_sim.isaac.app, rby1_sim.isaac.task, rby1_sim.isaac.robot
names, symbols = sys.argv[3].split(","), sys.argv[4].split(",")
found = sorted({name for name in sys.modules if any(part in name for part in names)}
               | {f"{name}.{symbol}" for name, module in list(sys.modules.items()) if name.startswith("rby1_sim")
                  for symbol in symbols if symbol in vars(module)})
print(json.dumps(found))
"""


def servo_in_runtime(src_root: Path) -> list[str]:
    result = subprocess.run([sys.executable, "-c", RUNTIME_SERVO_PROBE, str(src_root), str(TESTS),
                             ",".join(SERVO_MODULE_NAMES), ",".join(SERVO_SYMBOLS)],
                            capture_output=True, text=True, check=False, timeout=60)
    assert result.returncode == 0, result.stderr[-3000:]
    return json.loads(result.stdout.strip().splitlines()[-1])


def servo_in_package(src_root: Path, package: str = PACKAGE) -> list[str]:
    """Modules of the package named after the servo, importing it, or defining one of its symbols."""
    found = []
    for module, path in package_modules(src_root, package).items():
        if any(name in module for name in SERVO_MODULE_NAMES):
            found.append(module)
            continue
        tree = ast.parse(path.read_text(), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                imported = _imported_names(node, module, path.name == "__init__.py")
                imported += [alias.name for alias in node.names]
                if any(servo in name for name in imported for servo in SERVO_MODULE_NAMES):
                    found.append(f"{module}:{node.lineno} imports {ast.unparse(node)}")
            elif isinstance(node, (ast.ClassDef, ast.FunctionDef)) and node.name in SERVO_SYMBOLS:
                found.append(f"{module}:{node.lineno} defines {node.name}")
            elif isinstance(node, ast.Assign) and any(
                    isinstance(target, ast.Name) and target.id in SERVO_SYMBOLS for target in node.targets):
                found.append(f"{module}:{node.lineno} defines {ast.unparse(node.targets[0])}")
    return found


def test_the_package_has_no_python_servo() -> None:
    assert not (SRC / PACKAGE / "servo_legacy").exists()
    assert servo_in_package(SRC) == []


@pytest.mark.parametrize("flat", ["rby1_controller", "motor_profiles"])
def test_the_flat_servo_names_are_refusal_shims_only(flat: str) -> None:
    """The DEC-16 window keeps the old files, but only to explain the removal: no servo code, no other import."""
    tree = ast.parse((SRC / f"{flat}.py").read_text(encoding="utf-8"))
    imports = [ast.unparse(node) for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom))]
    assert imports == ["from rby1_sim._compat import refuse_removed_flat_module"]
    assert not [node for node in ast.walk(tree) if isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.Assign))]


def test_the_isaac_plant_imports_no_python_servo() -> None:
    assert servo_in_runtime(SRC) == []


def test_the_frozen_reference_servo_stays_outside_the_package() -> None:
    reference = REPO / "tools" / "golden" / "reference_servo.py"
    assert reference.is_file() and "class PDController" in reference.read_text(encoding="utf-8")


# --- the checkers find violations --------------------------------------------------------------------------------

BROKEN_PACKAGE = {
    "__init__.py": "",
    "common/__init__.py": "",
    "common/fine.py": "import os\n\ndef path():\n    return os.environ.get('X')\n",
    "common/engine.py": "import numpy\nfrom pxr import Usd\n",
    "common/upward.py": "from rby1_sim.models import registry\n",
    "models/__init__.py": "",
    "models/registry.py": "from rby1_sim import isaac\n\ndef later():\n    import isaacsim\n",
    "models/codec.py": "from udp_protocol import encode\n",
    "devices/__init__.py": "",
    "devices/server.py": "import os\nPORT = int(os.environ.get('PORT', '1'))\n",
    "devices/relative.py": "from ..isaac import task\nfrom . import server\n",
    "common/constants.py": "import os\nMODE = os.getenv('MODE')\n",
    "isaac/__init__.py": "",
    "isaac/task.py": "import isaacsim\nimport omni.kit\n",
    "release.py": "from os import environ\nimport rby1_sdk\n",
}


@pytest.fixture
def broken_src(tmp_path: Path) -> Path:
    for relative, text in BROKEN_PACKAGE.items():
        path = tmp_path / PACKAGE / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(textwrap.dedent(text))
    return tmp_path


def test_static_check_reports_each_kind_of_violation(broken_src: Path) -> None:
    found = {(v.module, v.rule, v.detail) for v in check_boundaries(broken_src)}
    assert found == {
        ("rby1_sim.common.engine", "simulator import", "pxr"),
        ("rby1_sim.common.upward", "common -> models", "rby1_sim.models"),
        ("rby1_sim.models.registry", "models -> isaac", "rby1_sim.isaac"),
        ("rby1_sim.models.registry", "simulator import", "isaacsim"),  # lazy imports count too
        ("rby1_sim.models.codec", "private codec import", "udp_protocol"),
        ("rby1_sim.devices.server", "module-level env read", "os.environ"),
        ("rby1_sim.devices.relative", "devices -> isaac", "rby1_sim.isaac"),
        ("rby1_sim.release", "module-level env read", "from os import environ"),
        ("rby1_sim.release", "simulator import", "rby1_sdk"),
    }


SERVO_PACKAGE = {
    "__init__.py": "",
    "servo_legacy/__init__.py": "",
    "isaac/__init__.py": "",
    "isaac/task.py": "from rby1_sim.servo_legacy import controller\n",
    "isaac/robot.py": "def get_profile_for_joint(name):\n    return {}\n",
    "isaac/app.py": "from reference_servo import PDController\n",
}


def test_servo_check_reports_the_package_imports_and_definitions(tmp_path: Path) -> None:
    for relative, text in SERVO_PACKAGE.items():
        path = tmp_path / PACKAGE / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    found = servo_in_package(tmp_path)
    assert "rby1_sim.servo_legacy" in found
    assert any(item.startswith("rby1_sim.isaac.task:1 imports") for item in found)
    assert "rby1_sim.isaac.robot:1 defines get_profile_for_joint" in found
    assert any(item.startswith("rby1_sim.isaac.app:1 imports") for item in found)


def test_runtime_servo_check_reports_a_loaded_servo(tmp_path: Path) -> None:
    for relative, text in {"__init__.py": "", "isaac/__init__.py": "",
                           "isaac/app.py": "import rby1_controller\n", "isaac/task.py": "",
                           "isaac/robot.py": "class PDController:\n    pass\n"}.items():
        path = tmp_path / PACKAGE / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    (tmp_path / "rby1_controller.py").write_text("")
    assert servo_in_runtime(tmp_path) == ["rby1_controller", "rby1_sim.isaac.robot.PDController"]


def test_runtime_check_reports_a_module_that_needs_a_simulator(broken_src: Path) -> None:
    failures = import_without_simulators(broken_src, ["rby1_sim.common.fine", "rby1_sim.common.engine"])
    assert list(failures) == ["rby1_sim.common.engine"]
    assert "import of pxr halted" in failures["rby1_sim.common.engine"]


def test_runtime_check_reports_a_module_that_needs_the_private_codec(broken_src: Path) -> None:
    failures = import_without_simulators(broken_src, ["rby1_sim.models.codec"])
    assert "import of udp_protocol halted" in failures["rby1_sim.models.codec"]
