# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Servo golden vectors and parameter dumps (P0.04/P0.05). Runs without Isaac Sim."""
from __future__ import annotations

import functools
import hashlib
import json
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import check_reference
import golden_provenance
import numpy as np
import pytest
from golden_format import read_vector

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[2]
TOOLS = REPO_ROOT / "tools" / "golden"
PARAMS = HERE / "params"
VECTORS = check_reference.vector_paths(HERE)
MANIFEST = HERE.parent / "MANIFEST.json"
GIT_BUDGET_BYTES = 20 * 1024 * 1024
DEC19_KEYS = {"schema", "schema_version", "robot", "model_version", "scenario", "variant", "servo_model",
              "friction_model", "dt", "ticks", "columns", "byte_order", "dtype", "layout", "payload_sha256",
              "generator"}
DEC19_GENERATOR_KEYS = {"commit", "source_blob_shas", "numpy_version", "cpu_flags"}

# Command delay / ff delay per group and variant, written down independently from the
# 4bb8828 delay tables (src/config.py of that commit); the dump must reproduce them from the running code.
EXPECTED_DELAYS = {
    "fitted": {"wheel": (0, 0), "lower_torso": (0, 0), "upper_torso": (2, 2), "arm_shoulder": (2, 1),
               "arm_elbow": (5, 5), "arm_wrist": (7, 5), "arm_wrist2": (8, 3)},
    "measured": {"wheel": (0, 0), "lower_torso": (0, 7), "upper_torso": (2, 8), "arm_shoulder": (2, 8),
                 "arm_elbow": (5, 8), "arm_wrist": (7, 8), "arm_wrist2": (8, 8)},
    "equal": {"wheel": (0, 0), "lower_torso": (0, 0), "upper_torso": (2, 2), "arm_shoulder": (2, 2),
              "arm_elbow": (5, 5), "arm_wrist": (7, 7), "arm_wrist2": (8, 8)},
}
EXPECTED_GAINS = {
    "wheel": (262.79998779296875, 7.510000228881836),
    "lower_torso": (198373.0, 3557.0),
    "upper_torso": (27229.0, 250.0),
    "arm_shoulder": (20377.900390625, 200.0),
    "arm_elbow": (9079.9501953125, 50.0),
    "arm_wrist": (4043.889892578125, 11.199999809265137),
    "arm_wrist2": (6866.60009765625, 4.946000099182129),
}


def expected_torque_limit(robot: str, name: str) -> float:
    """USD maxForce of the 4bb8828 assets as float32 (wheels 100 N*m)."""
    if "wheel" in name:
        return 100.0
    base = name.removeprefix("right_").removeprefix("left_")
    table = {"torso_0": 841.0, "torso_1": 841.0, "torso_2": 841.0, "torso_3": 369.0, "torso_4": 369.0,
             "torso_5": 369.0, "arm_0": 136.52169799804688, "arm_1": 136.52169799804688,
             "arm_2": 136.52169799804688, "arm_3": 78.0, "arm_4": 70.0, "arm_5": 70.0,
             "arm_6": 70.0 if robot == "m_1.3" else 21.76300048828125, "head_0": 70.0, "head_1": 70.0}
    return table[base]


EXPECTED_DEPTH = {("a_1.2", "fitted"): 9, ("m_1.2", "measured"): 9, ("m_1.3", "fitted"): 8,
                ("m_1.3", "equal"): 8, ("m_1.3", "measured"): 9, ("a_1.2", "no_delay"): 1}


def load_params(robot: str, variant: str) -> dict:
    return json.loads((PARAMS / f"{robot}__{variant}.json").read_text(encoding="utf-8"))


def joints_by_name(params: dict) -> dict[str, dict]:
    return {joint["name"]: joint for joint in params["joints"]}


def without_generator(document: dict) -> dict:
    return {key: value for key, value in document.items() if key != "generator"}


def host_independent_header(header: dict) -> dict:
    """A vector header without what may change on another host or with the source layout: generator
    (source blobs), ext.host, ext.tool_blob_shas and, for torque friction (tau_out goes through numpy's
    SIMD tanh), the payload hash."""
    dropped = {"generator"} | ({"payload_sha256"} if header["friction_model"] == "torque" else set())
    document = {key: value for key, value in header.items() if key not in dropped}
    document["ext"] = {key: value for key, value in header["ext"].items() if key not in ("host", "tool_blob_shas")}
    return document


def assert_payloads_match(regenerated: Path, committed: Path) -> None:
    """Bit for bit, except tau_out of torque-friction vectors (DEC-19 gate 1e-12 N*m)."""
    header, stored = read_vector(committed.parent / committed.stem)
    _, fresh = read_vector(regenerated.parent / regenerated.stem)
    for name, values in stored.items():
        if header["friction_model"] == "torque" and name == "tau_out":
            assert np.max(np.abs(fresh[name] - values)) <= check_reference.FRICTION_TOLERANCE, committed
        else:
            assert fresh[name].tobytes() == values.tobytes(), (committed, name)


# --- P0.04 ---------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("robot", ["a_1.2", "m_1.2", "m_1.3"])
@pytest.mark.parametrize("variant", ["fitted", "measured", "equal", "no_delay"])
def test_params_reproduce_the_4bb8828_tables(robot: str, variant: str) -> None:
    params = load_params(robot, variant)
    joints = joints_by_name(params)
    for group, (kp, kd) in EXPECTED_GAINS.items():
        if group in params["groups"]:
            assert (params["groups"][group]["kp"], params["groups"][group]["kd"]) == (kp, kd)
    for name, joint in joints.items():
        expected = (0, 0) if variant == "no_delay" else EXPECTED_DELAYS[variant][joint["group"]]
        assert (joint["delay_ticks"], joint["ff_delay_ticks"]) == expected, name
    # head runs on arm_wrist (the "head" tables are dead); v1.3 arm_6 is overridden to arm_wrist
    assert joints["head_0"]["group"] == joints["head_1"]["group"] == "arm_wrist"
    assert joints["right_arm_6"]["group"] == ("arm_wrist" if robot == "m_1.3" else "arm_wrist2")
    assert joints["right_arm_6"]["torque_limit"] == (70.0 if robot == "m_1.3" else 21.76300048828125)
    for name, joint in joints.items():
        assert joint["torque_limit"] == expected_torque_limit(robot, name), name
    if (robot, variant) in EXPECTED_DEPTH:
        assert params["history_depth"] == EXPECTED_DEPTH[(robot, variant)]


def test_fitted_head_delays_are_seven_and_five() -> None:
    joints = joints_by_name(load_params("a_1.2", "fitted"))
    assert (joints["head_0"]["delay_ticks"], joints["head_0"]["ff_delay_ticks"]) == (7, 5)
    assert (joints["right_arm_4"]["kp"], joints["right_arm_4"]["kd"]) == (4043.889892578125, 11.199999809265137)


def test_params_gains_are_float32_exact() -> None:
    for path in PARAMS.glob("*.json"):
        for joint in json.loads(path.read_text())["joints"]:
            for key in ("kp", "kd", "torque_limit"):
                assert float(np.float32(joint[key])) == joint[key], (path.name, joint["name"], key)


@pytest.mark.parametrize("layout", ["frozen", "package"])
def test_params_dump_regenerates(layout: str, request: pytest.FixtureRequest, tmp_path: Path) -> None:
    """The 4bb8828 servo and the P1 package servo both reproduce every committed parameter file (apart from
    provenance); the frozen run also reproduces the provenance."""
    pytest.importorskip("pxr", reason="usd-core reads USD maxForce")
    src = request.getfixturevalue(f"{layout}_servo_src")
    subprocess.run([sys.executable, str(TOOLS / "dump_servo_params.py"), "--src", str(src), "--out", str(tmp_path)],
                   check=True, capture_output=True)
    for committed in sorted(PARAMS.glob("*.json")):
        regenerated = json.loads((tmp_path / committed.name).read_text())
        stored = json.loads(committed.read_text())
        assert without_generator(regenerated) == without_generator(stored), committed.name
        if layout == "frozen":
            assert regenerated["generator"]["source_blob_shas"] == golden_provenance.SOURCE_BLOB_SHAS
        else:
            recorded = {key.removeprefix("src/") for key in regenerated["generator"]["source_blob_shas"]}
            assert harness_loaded_modules(src) - set(golden_provenance.PACKAGE_NON_SERVO_MODULES) <= recorded


@functools.cache
def harness_loaded_modules(src_dir: Path) -> frozenset[str]:
    """Every file under src_dir the servo harness really imports (not a stub), relative to src_dir."""
    script = (
        "import sys; from pathlib import Path; import servo_harness\n"
        f"src = Path({str(src_dir)!r}).resolve(); servo_harness.load_servo_modules(src)\n"
        "for module in list(sys.modules.values()):\n"
        "    path = getattr(module, '__file__', None)\n"
        "    if path and src in Path(path).resolve().parents:\n"
        "        print(Path(path).resolve().relative_to(src).as_posix())\n"
    )
    result = subprocess.run([sys.executable, "-c", script], cwd=TOOLS, capture_output=True, text=True, check=True)
    return frozenset(result.stdout.split())


def test_package_provenance_covers_every_servo_module(package_servo_src: Path) -> None:
    """A change to any module the P1 package servo imports shows in a regression run's source_blob_shas."""
    src = package_servo_src
    assert golden_provenance.is_package_layout(src) and not golden_provenance.is_flat_layout(src)
    loaded = harness_loaded_modules(src)
    recorded = {key.removeprefix("src/") for key in golden_provenance.source_blob_shas(src)}
    non_servo = set(golden_provenance.PACKAGE_NON_SERVO_MODULES)
    assert loaded - non_servo == recorded, "classify each module in golden_provenance.py"
    assert non_servo <= loaded, "PACKAGE_NON_SERVO_MODULES lists a module the harness no longer loads"


def test_committed_goldens_come_from_the_frozen_sources() -> None:
    """DEC-29: the committed files were generated from the 4bb8828 servo sources, whatever the layout is now."""
    for path in [*PARAMS.glob("*.json"), *VECTORS]:
        assert json.loads(path.read_text())["generator"]["source_blob_shas"] == golden_provenance.SOURCE_BLOB_SHAS


def test_frozen_sources_are_the_flat_layout(frozen_servo_src: Path) -> None:
    assert golden_provenance.is_flat_layout(frozen_servo_src)
    assert golden_provenance.is_frozen_source(frozen_servo_src)


@pytest.mark.parametrize("tool", ["gen_servo_vectors.py", "dump_servo_params.py"])
def test_generators_refuse_this_checkout_without_a_servo(tool: str) -> None:
    """P3.03 removed the Python servo from src/: the default --src names the frozen sources instead of failing
    somewhere in an import."""
    assert not golden_provenance.has_servo_sources(REPO_ROOT / "src")
    result = subprocess.run([sys.executable, str(TOOLS / tool)], capture_output=True, text=True, check=False)
    assert result.returncode == 3, result.stderr
    assert "holds no Python servo" in result.stderr and "git archive 4bb8828 src" in result.stderr


@pytest.mark.parametrize("tool", ["gen_servo_vectors.py", "dump_servo_params.py"])
def test_generators_refuse_to_overwrite_goldens_from_other_sources(tool: str, package_servo_src: Path) -> None:
    """Sources other than 4bb8828 (a P1 package layout) may only run into another directory."""
    result = subprocess.run([sys.executable, str(TOOLS / tool), "--src", str(package_servo_src)],
                            capture_output=True, text=True, check=False)
    assert result.returncode == 3 and "frozen v1 sources" in result.stderr, result.stderr


# --- P0.05 ---------------------------------------------------------------------------------------------------

def test_vectors_exist_for_the_matrix() -> None:
    from servo_scenarios import all_vector_specs

    expected = {f"{spec.stem}.json" for spec in all_vector_specs()}
    present = {path.relative_to(HERE).as_posix() for path in VECTORS}
    assert present == expected


@pytest.mark.parametrize("path", VECTORS, ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_independent_reference_reproduces_vector(path: Path) -> None:
    report = check_reference.check_vector(path)
    assert report.ok, report.detail


@pytest.mark.parametrize("path", VECTORS, ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_vector_header_follows_dec19(path: Path) -> None:
    header, data = read_vector(path.parent / path.stem)
    # DEC-19 keys only, plus the one `ext` namespace: a strict reader needs a single extra entry
    assert set(header) == DEC19_KEYS | {"ext"}
    assert set(header["generator"]) == DEC19_GENERATOR_KEYS
    assert (header["byte_order"], header["dtype"], header["layout"]) == ("little", "float64", "column-major")
    assert header["servo_model"] == "v1" and header["friction_model"] in ("none", "torque")
    if not header["ext"].get("sampling"):  # S15 stores sampled rows from tick 999 on
        assert data["reset"][0, 0] == 1.0
    assert np.all(np.isfinite(np.concatenate([values.ravel() for values in data.values()])))


@pytest.mark.parametrize("path", VECTORS, ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_only_v1_reset_scenarios_reset_away_from_zero(path: Path) -> None:
    """Where body q is 0 at every Reset the 4bb8828 and v1 Reset rules agree (the generator checks both)."""
    header, data = read_vector(path.parent / path.stem)
    ext = header["ext"]
    if ext.get("sampling"):
        pytest.skip("S15 stores sampled rows only (tick 0 body q is 0 by formula)")
    body_q_at_reset = data["q"][data["reset"][:, 0] == 1.0][:, ext["mobility_dof"]:]
    assert np.any(body_q_at_reset != 0.0) == (header["scenario"] in ("S12b", "S12c"))


@pytest.mark.parametrize("path", [p for p in VECTORS if p.stem.startswith("S12c__")],
                         ids=lambda p: f"{p.parent.name}/{p.stem}")
def test_s12c_holds_the_reset_pose_without_a_command(path: Path) -> None:
    """After a Reset with no command, target_pos is the observed q (not 0) on body joints too."""
    header, data = read_vector(path.parent / path.stem)
    m = header["ext"]["mobility_dof"]
    for start in np.flatnonzero(data["reset"][:, 0] == 1.0):
        assert data["cmd_present"][start, 0] == 0.0
        assert data["target_pos"][start, m:].tobytes() == data["q"][start, m:].tobytes()
        assert np.any(data["q"][start, m:] != 0.0)


def test_manifest_lists_every_file_and_fits_the_budget() -> None:
    manifest = json.loads(MANIFEST.read_text())
    root = MANIFEST.parent
    listed = {entry["path"]: entry for entry in manifest["files"]}
    on_disk = {path.relative_to(root).as_posix() for path in HERE.rglob("*")
               if path.is_file() and path.suffix in (".json", ".f64")}
    assert set(listed) == on_disk
    for relative, entry in listed.items():
        content = (root / relative).read_bytes()
        assert (len(content), hashlib.sha256(content).hexdigest()) == (entry["size"], entry["sha256"]), relative
    assert manifest["total_bytes"] <= GIT_BUDGET_BYTES


def test_vectors_regenerate(frozen_servo_src: Path, tmp_path: Path) -> None:
    """The real 4bb8828 code reproduces every payload on any host (friction tau_out to 1e-12 N*m,
    the rest bit for bit); headers agree apart from the host-specific parts."""
    out = tmp_path / "servo"
    shutil.copytree(PARAMS, out / "params")
    subprocess.run([sys.executable, str(TOOLS / "gen_servo_vectors.py"), "--src", str(frozen_servo_src),
                    "--out", str(out)], check=True, capture_output=True)
    assert (tmp_path / "MANIFEST.json").is_file()
    for path in VECTORS:
        regenerated = out / path.relative_to(HERE)
        assert_payloads_match(regenerated, path)
        fresh, stored = json.loads(regenerated.read_text()), json.loads(path.read_text())
        assert host_independent_header(fresh) == host_independent_header(stored), path


def test_reference_servo_is_the_4bb8828_controller(frozen_servo_src: Path) -> None:
    """tools/golden/reference_servo.py is rby1_controller.py of 4bb8828 with a new header and the control period
    inlined (its config import is gone): every class and function is the same code."""
    import ast

    def definitions(path: Path) -> dict[str, str]:
        tree = ast.parse(path.read_text(encoding="utf-8"))
        return {node.name: ast.dump(node) for node in tree.body
                if isinstance(node, (ast.ClassDef, ast.FunctionDef))}

    reference = definitions(TOOLS / "reference_servo.py")
    assert reference and reference == definitions(frozen_servo_src / "rby1_controller.py")
    import reference_servo

    frozen_config = (frozen_servo_src / "config.py").read_text(encoding="utf-8")
    assert "PD_CONTROL_DT: Final[float] = PHYSICS_DT" in frozen_config
    assert "PHYSICS_HZ: Final[float] = 500.0" in frozen_config
    assert reference_servo.PD_CONTROL_DT == 1.0 / 500.0


def test_ring_depth_does_not_change_the_real_controller() -> None:
    """Python's PDController at its own depth vs a deeper ring (3 vs 10 for delays <= 2, 9 vs 16 for <= 8)."""
    script = textwrap.dedent(f"""
        import sys
        import numpy as np
        sys.path.insert(0, {str(TOOLS)!r})
        from reference_servo import PDController

        def run(max_delay, depth):
            rng = np.random.default_rng(7)
            n = 24
            delays = rng.integers(0, max_delay + 1, n)
            ff_delays = rng.integers(0, max_delay + 1, n)
            delays[0] = ff_delays[1] = max_delay
            pd = PDController(rng.uniform(1, 1e4, n).astype(np.float32), rng.uniform(0, 100, n).astype(np.float32),
                              n, delays, ff_delays)
            if depth is not None:
                pd._history = np.zeros((depth, n)); pd._fbg_history = np.ones((depth, n))
                pd._ff_history = np.zeros((depth, n)); pd._history_idx = 0
            pd.reset_delay()
            out = []
            for _ in range(200):
                pd.update_target(rng.uniform(-1, 1, n), rng.uniform(0, 1, n) < 0.2)
                pd.feedback_gain = np.clip(rng.integers(0, 12, n) / 10.0, 0.0, 1.0)
                pd.feedforward_term = rng.uniform(-5, 5, n)
                out.append(pd.compute_torque(rng.uniform(-1, 1, n), rng.uniform(-1, 1, n)).copy())
            return np.array(out).tobytes()

        assert run(2, None) == run(2, 10), "depth 3 vs 10"
        assert run(8, None) == run(8, 16), "depth 9 vs 16"
        print("ok")
    """)
    result = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
    assert result.returncode == 0 and result.stdout.strip() == "ok", result.stderr
