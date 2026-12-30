# Isaac Sim Core API: the deprecated extensions (P5.10)

An evaluation memo: it changes no code. It records which deprecated Isaac Sim APIs the plant uses, what replaces
them, and when moving makes sense. Checked on 2026-12-20 against the Isaac Sim 6.2.0 base of the engine image
(`release.toml` `[isaac] version`; the image reports `6.2.0-rc.14+release.52805`).

## Summary

- The plant depends on three extensions that Isaac Sim 6.0 deprecated: `isaacsim.core.api` 5.3.2,
  `isaacsim.core.prims` 0.11.7 and `isaacsim.core.utils` 4.1.9. In the 6.2.0 base all three sit in
  `/isaac-sim/extsDeprecated/`, and each `config/extension.toml` has a `[deprecation]` warning: "Extension
  deprecated since Isaac Sim 6.0.0 in favor of the Core Experimental extension(s): `isaacsim.core.experimental.*`".
  6.2.0 still loads them, and the plant runs on them today.
- NVIDIA gives no removal version. Its [Core API to Core Experimental API][guide] guide says only that 6.0
  deprecates the three extensions. It lists `World`, `Scene`, `SceneRegistry`, `BaseTask` and `DataLogger` as an
  application framework that has no single replacement.
- Isaac Lab 3.0 no longer imports any of the three: it uses `isaacsim.core.simulation_manager` and
  `isaacsim.core.experimental`. The ecosystem has moved on, so a later Isaac Sim release can drop the extensions.
- **Recommendation:** stay on the deprecated API for the 6.2.x base. Migrate as one task, tied to the next Isaac
  base bump (6.3 or 7.0), behind the same GPU gates as any plant change. Before that, two cheap steps lower the
  risk; they are proposals, not part of this memo:
  1. Replace the private `_articulation_view` uses of the reset (below: four calls in the plant and one in a
     tool) with public calls.
  2. Make the image check fail when the base no longer ships the three extensions.

## Where the plant uses them

| Where | Deprecated symbol | What the plant does with it | Successor in 6.2.0 |
|---|---|---|---|
| `src/rby1_sim/isaac/app.py:231` (import), `:299` (`World(...)`) | `isaacsim.core.api.World` | Creates the world: `physics_dt`, `rendering_dt`, stage units, `sim_params`, device. Then `add_task`, `reset`, `initialize_physics`, `scene.get_object`, `play`, `pause`, `is_playing`, `step(render=False)`, `render`, `current_time` | `SimulationManager` (`setup_simulation(dt, device)`, `step`, `register_callback`, `is_simulating`, `is_paused`) and `RenderingManager`; stage creation in `isaacsim.core.experimental.utils.stage` |
| `src/rby1_sim/isaac/task.py:14-15` | `isaacsim.core.api.tasks.BaseTask`, `isaacsim.core.api.scenes.scene.Scene` | `RBY1Task` lifecycle: `set_up_scene`, `scene.add_default_ground_plane`, `scene.add`, `pre_step`, `post_reset`, `is_done` | None: the plant owns its loop. The ground plane becomes `GroundPlane` (`isaacsim.core.experimental.objects`) |
| `src/rby1_sim/isaac/task.py:16` | `isaacsim.core.utils.stage.add_reference_to_stage` | Adds the robot and gripper USD | `isaacsim.core.experimental.utils.stage.add_reference_to_stage` |
| `src/rby1_sim/isaac/robot.py:15` | `isaacsim.core.prims.SingleArticulation` (`RBY1Robot` subclasses it) | Joint state reads and writes, efforts, the world pose of the start state | `isaacsim.core.experimental.prims.Articulation` |
| `src/rby1_sim/isaac/robot.py:15` | `SingleRigidPrim` | `torso_5`, `link_left_arm_6`, `link_right_arm_6` | `isaacsim.core.experimental.prims.RigidPrim` |
| `src/rby1_sim/isaac/robot.py:14-15` | `GeometryPrim`, `PhysicsMaterial` | Collision geometry and its friction materials (wheels, model A extras) | `GeomPrim.apply_physics_materials`, `isaacsim.core.experimental.materials` (`rigid_body`) |
| `src/rby1_sim/isaac/robot.py` (`_joint_tensors`) | `_articulation_view._physics_view`, a **private** attribute of a private attribute: the `omni.physics.tensors` view (not deprecated) behind the articulation | The 2 ms loop's reads (position, velocity, measured effort) and writes (efforts, gripper targets), without the wrapper's index resolution and copies, which took 0.2 ms of a step. When the attribute is missing the inherited calls answer, with the same values | The same tensor view from `SimulationManager.get_physics_sim_view().create_articulation_view(...)` |
| `src/rby1_sim/isaac/task.py:627, 653, 663-665, 694` | `self.robot._articulation_view`, a **private** attribute | Four calls, all at a reset: `get_dof_index` (627), `switch_control_mode` (663, 665), `set_max_efforts` and `get_max_efforts` (694); at 653 the gripper server resolves its joints on the same view | `Articulation.get_dof_indices`, `switch_dof_control_mode` or `set_dof_drive_types`, `set_dof_max_efforts` and `get_dof_max_efforts` |
| `tools/torque_plant/measure_effort_clamp.py:222` | `task.robot._articulation_view`, the same private attribute | The effort clamp measurement reads and sets the engine's max efforts on the view | As in the row above |
| `tools/golden/record_entry.py:394`, `tests/golden/harness/test_physx_profile.py:115`, `tests/profile_capture.py:157` | `isaacsim.core.api.World` | The golden recorder subclasses `World` to apply its PhysX profile before the scene exists | Settings on the `PhysxScene` of `isaacsim.core.simulation_manager` |

Not deprecated, and unaffected: `isaacsim.SimulationApp`, `carb`, `omni.appwindow`, `omni.ui` and `pxr`.

The private view is the most fragile item. It can change in any release, and NVIDIA's deprecation notes do not
cover it. In 6.2.0 the deprecated API has public equivalents for the four calls:

- `get_dof_index`: `SingleArticulation.get_dof_index`
- `switch_control_mode`: `ArticulationController.switch_control_mode`
- `set_max_efforts` and `get_max_efforts`: `ArticulationController.set_max_efforts` and `get_max_efforts`

The gripper server's view lookup (`task.py:653`) and the tool (`measure_effort_clamp.py:222`) then take the
articulation or its controller instead of the view. So step 1 above can be done without the migration.

## What changes on the way

- **Arrays.** The experimental prims return Warp arrays (`wp.array`), not numpy, and every value is batched
  (`(N, dof)`). The 2 ms loop reads and writes the state every step through preallocated numpy buffers
  (`task.py`). Each read then needs a conversion, and its cost in the lockstep loop must be measured; it is not
  known yet.
- **Step order.** `World.step` calls `BaseTask.pre_step` before the physics step. The plant depends on that order:
  `prepare_torque_step` checks the command before the step, and `pre_step` applies it (`task.py:320-383`).
  `SimulationManager` callbacks must give the same order, and the golden replay has to prove it.
- **Physics settings.** `sim_params` (`solver_type`, `use_gpu_pipeline`, `enable_scene_query_support`,
  `use_fabric`) and the golden recorder's PhysX profile have to be applied through the experimental physics
  scene. The exact attribute names were not checked.
- **Euler angles.** The experimental transform helpers take angles in roll, pitch, yaw (XYZ) order ([guide]). The
  plant sets only a position (`task.py:710`), so this does not affect it today.

## Cost and gates

These estimates come from reading the code. No migration was tried.

| Part | Scope | Estimate |
|---|---|---|
| Loop and world (`app.py`) | Replace `World` with `SimulationManager` plus the plant's own reset, play and step order | 1.5 d |
| Task and robot (`task.py`, `robot.py`) | Drop `BaseTask` and `Scene`; `Articulation`, `RigidPrim`, `GeomPrim` and materials; Warp arrays at the loop boundary | 2 d |
| Golden recorder and PhysX profile | `record_entry.py` and its harness test | 0.5 d |
| Gates | GPU: L2 golden replay for a_1.2, m_1.2 and m_1.3, the P3.10 torque acceptance, loop timing against the current base | 1 d plus GPU time |

The total is about 5 days, so the migration should be its own plan task, not a side change of a base bump.

## Sources

- The 6.2.0 base in the engine image: `extsDeprecated/` listing, each extension's `config/extension.toml`, the
  `isaacsim.core.api` `docs/Overview.md` (`deprecated 6.0.0`), and the method lists of the experimental
  `Articulation`, `RigidPrim` and `GeomPrim` and of the deprecated `SingleArticulation` and
  `ArticulationController`.
- NVIDIA: [Core API to Core Experimental API][guide] (6.2.0) and
  [Isaac Sim 6.0 Migration Strategy](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/migration_guides/isaac_sim_6_0/migration_strategy.html),
  which says to "replace `World`-centric code with explicit stage, simulation, and rendering managers".
- Isaac Lab 3.0 sources (`v3.0.0-EA`, 2026-10): no import of the three extensions outside a test string.
- Not checked: whether 6.3.0, which has documentation online, still ships the deprecated extensions; the runtime
  deprecation warning text (that needs an Isaac run).

[guide]: https://docs.isaacsim.omniverse.nvidia.com/6.2.0/migration_guides/isaac_sim_6_0/core_api_to_core_experimental.html
