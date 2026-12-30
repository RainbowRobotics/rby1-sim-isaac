# Release MuJoCo and device tests: where each one went (P4.10)

Plan task P4.10 ports the tests of the release (the reference release whose code reuse S0.06 cleared) that cover
the MuJoCo simulator and its devices: 33 `test_mujoco_*` functions and 30 device test functions. This design is
different, so a test is ported by what it checks, not line by line:

- the MuJoCo plant only applies Core's joint torque (P4.03); the release plant ran its own servo, so its step,
  clip and friction tests became pass-through tests;
- the session gripper bridge of `rby1-sim run` (P3.09, P3.12) and gripper folders and plugins (P3.12b) replace
  the release's device registry;
- the MuJoCo viewer and RB gripper (P4.04), the MuJoCo session (P4.05 + P3.09), the SIL plant (P4.07) and the
  MuJoCo reset (P3.10 for MuJoCo) have landed, and the rows that waited for them are ported; what is still
  `not ported` stays so by decision (DEC-83, below).

Status of each row:

| Status | Meaning |
| --- | --- |
| ported | A test in this directory (or, for a session, in `tests/cli`) checks the same behaviour on this design. |
| ported (sim) | Ported as a simulation-run check in `tools/acceptance` against a session, not as a CI test. Counted with ported, but P4.10's acceptance (green in CPU CI) does not cover it until the check runs in CI. |
| partly | Ported, minus the parts the row names (no counterpart, or already covered elsewhere). |
| covered | An existing test elsewhere already checks it; nothing is added. |
| superseded | The design changed this behaviour on purpose; the row says what replaced it. |
| awaiting | Ported as a probe that must fail today (`xfail(strict=True)`); the named task makes it pass. |
| not ported | Kept as `xfail(run=False)` with the reason: here, the decision not to add the behaviour. |

The marks are in [release_port.py](release_port.py). Every expected failure starts its reason with a plan task or a
decision, so `pytest -ra` lists what is missing. When a task lands, replace the body with the port, drop the mark,
and move the row here. A strict probe that starts to pass fails the run until that is done.

**The 15 `not ported` rows are not ported by decision** (DEC-83, 2026-12-22): the scene and object API (3), the
generic joint device (11) and the viewer stiffness setting (1) are not implemented in this design. Their marks stay in
the suite, because the decision also says to keep them as expected failures: `pytest -ra` then shows what a user of the
release does not find here.

## Summary

| Release file | Functions | ported / partly | covered | superseded | awaiting | not ported |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `test_mujoco_simulation.py` | 9 | 8 | 0 | 0 | 0 | 1 |
| `test_mujoco_scene.py` | 5 | 4 | 0 | 0 | 0 | 1 |
| `test_mujoco_cli.py` | 4 | 2 | 1 | 0 | 0 | 1 |
| `test_mujoco_scheduler.py` | 3 | 3 | 0 | 0 | 0 | 0 |
| `test_mujoco_core_owner.py` | 5 | 5 | 0 | 0 | 0 | 0 |
| `test_mujoco_gripper.py` | 4 | 2 | 0 | 1 | 0 | 1 |
| `test_mujoco_gripper_sdk.py` | 2 | 2 | 0 | 0 | 0 | 0 |
| `test_mujoco_sdk.py` | 1 | 1 | 0 | 0 | 0 | 0 |
| `test_device_endpoints.py` | 7 | 7 | 0 | 0 | 0 | 0 |
| `test_device_slots.py` | 5 | 5 | 0 | 0 | 0 | 0 |
| `test_generic_joint_device.py` | 18 | 4 | 2 | 1 | 0 | 11 |
| **Total** | **63** | **43** | **3** | **2** | **0** | **15** |

Of the 43, one row (`test_mujoco_sdk.py`) is `ported (sim)`: a simulation-run check that is not in CPU CI yet.

A row counts once, by its main status. Several ported rows also carry a MuJoCo case (a parameter or a twin test):
the release ran them on both engines. They were `awaiting` P4.05 + P3.09 and run since that merge.

## MuJoCo tests

| Release test | Status | Here | Notes |
| --- | --- | --- | --- |
| `test_mujoco_simulation.py::test_reset_and_joint_reads_use_sdk_order_without_free_base_coordinates` | ported | `test_mujoco_torque_plant.py::test_reset_and_joint_reads_use_core_order_without_free_base_coordinates` | Core joint order. |
| `test_mujoco_simulation.py::test_sdk_order_torques_reach_the_named_actuators_in_nm` | ported | `test_mujoco_torque_plant.py::test_core_order_torques_reach_the_named_joints_in_nm` | On the joint's dof (`qfrc_applied`). |
| `test_mujoco_simulation.py::test_actual_actuator_output_obeys_current_isaac_effort_limits` | ported | `test_mujoco_torque_plant.py::test_torque_beyond_the_mjcf_ctrlrange_reaches_the_joint_unclipped` | Rewritten: Core's driver clips, the plant does not. |
| `test_mujoco_simulation.py::test_step_advances_2ms_using_the_common_controller_and_reset_clears_it` | ported | `test_mujoco_torque_plant.py::test_step_advances_one_core_tick_and_reset_clears_it` | Pass-through: no controller in the plant. |
| `test_mujoco_simulation.py::test_explicit_friction_is_applied_once_and_outside_the_drive_limit` | ported | `test_mujoco_torque_plant.py::test_friction_model_torque_leaves_the_friction_to_core`, `test_friction_model_engine_puts_the_control_json_friction_in_the_engine` | Rewritten for the control JSON friction models. |
| `test_mujoco_simulation.py::test_body_motor_transmission_has_joint_state_without_separate_activation` | ported | `test_mujoco_torque_plant.py::test_motor_transmission_reads_the_joint_state` | |
| `test_mujoco_simulation.py::test_paused_udp_loop_polls_shared_sequence_and_resumes` | ported | `test_mujoco_runner.py::test_no_physics_step_without_a_command` | The torque link holds physics without a command. |
| `test_mujoco_simulation.py::test_reset_future_cancellation_during_stop_is_not_a_simulator_failure` | ported | `test_mujoco_reset.py::test_a_stop_during_the_core_reset_is_no_failure_and_sends_core_nothing_more` | A stop while the Core reset runs ends the run normally and abandons the reset: Core gets no further call. |
| `test_mujoco_simulation.py::test_custom_viewer_stiffness_is_preserved_or_overridden_before_viewer_launch` | not ported | `test_ported_mujoco_rest.py` | By decision (DEC-83): the P4.04 viewer is `mujoco.viewer.launch_passive` with its own perturbation defaults, and the plant has no stiffness setting. |
| `test_mujoco_scene.py::test_default_scene_is_mobile_model_a_without_gripper` | ported | `test_mujoco_torque_plant.py::test_model_a_without_sdk_hands_is_mobile_and_binds_every_core_joint` | On the SDK MJCF that Core installs. |
| `test_mujoco_scene.py::test_scene_uses_identified_joint_physics_and_official_link_inertia` | ported | `test_mujoco_torque_plant.py::test_control_json_physics_reaches_the_core_joints_and_not_the_free_base` | Values come from the control JSON. |
| `test_mujoco_scene.py::test_official_model_m_scene_and_gripper_are_independent_of_sdk_mapping` | ported | `test_mujoco_torque_plant.py::test_model_m_binds_in_core_order_whatever_the_mjcf_order`, `test_ported_mujoco_rest.py::test_official_model_m_scene_and_gripper_are_independent_of_sdk_mapping` | Binding part, and the gripper part on M v1.2: the finger slides have no armature or damping, the gripper adds its two drives and leaves the Core joints' physics alone. Different on purpose: the SDK hands (`EE_BODY_L`) stay without the gripper too; the gripper only drives them. |
| `test_mujoco_scene.py::test_python_box_configuration_adds_a_real_movable_object` | not ported | `test_ported_mujoco_rest.py` | By decision (DEC-83): no scene or object API. |
| `test_mujoco_scene.py::test_left_rb_fingers_match_the_right_hand_in_the_palm_frame` | ported | `test_ported_mujoco_rest.py` | P4.04 ("left and right finger frame fix"): on the RB gripper model the plant drives (`mjcf.load_model(..., gripper=True)`), A v1.2 and M v1.2. The SDK MJCF itself keeps the swapped left fingers (`test_mujoco_gripper.py::test_the_sdk_left_hand_swaps_its_finger_frames`). |
| `test_mujoco_cli.py::test_standalone_process_runs_the_requested_physics_steps` | ported | `test_mujoco_runner_cli.py::test_the_process_runs_the_requested_physics_steps_with_core` | With a Core: the torque plant has no standalone mode (DEC-22). |
| `test_mujoco_cli.py::test_optional_gripper_scene_keeps_the_body_sdk_interface` | partly | `test_ported_mujoco_rest.py::test_optional_gripper_scene_keeps_the_body_sdk_interface` | `--gripper --no-gripper-bridge` with the mock Core: the report says the gripper ran and its joint positions are Core's 24. The release's box scene has no counterpart (no scene API). |
| `test_mujoco_cli.py::test_python_box_scene_runs_through_the_simulator_cli` | not ported | `test_ported_mujoco_rest.py` | By decision (DEC-83): no scene or object API. |
| `test_mujoco_cli.py::test_default_process_opens_viewer_and_advances_physics` | covered | `test_mujoco_viewer.py` (`test_the_window_opens_on_the_live_model_with_the_start_camera`, `test_closing_the_window_ends_the_run_and_the_steps_before_are_unchanged`) | Different on purpose: the process opens a window only with `--viewer` (a session without `--headless`). |
| `test_mujoco_scheduler.py::test_fifo_only_changes_the_control_thread_after_workers_exist` | ported | `test_loop_runtime.py::test_fifo_changes_only_the_calling_thread` | |
| `test_mujoco_scheduler.py::test_fifo_cli_runs_and_reports_its_effective_policy` | ported | `test_ported_mujoco_rest.py::test_fifo_cli_runs_and_reports_its_effective_policy` | With the mock Core; skips without an rtprio limit of 10. Its twin `test_fifo_cli_refused_by_the_kernel_exits_3_and_steps_nothing` runs where FIFO is not allowed (CI). |
| `test_mujoco_scheduler.py::test_fifo_permission_failure_is_not_silently_reported_as_success` | ported | `test_loop_runtime.py::test_a_refused_fifo_is_an_error_not_a_silent_success` | |
| `test_mujoco_core_owner.py::test_stop_during_simulator_startup_is_not_a_failure` | ported | `tests/cli/test_mujoco_session.py::test_stop_during_simulator_startup_is_not_a_failure` | On the session runner, the owner of Core and the plant in a MuJoCo session. Ctrl-C while the plant waits for Core, before ready: 130 and full cleanup, no plant failure. |
| `test_mujoco_core_owner.py::test_running_simulator_stops_cleanly` | ported | `tests/cli/test_mujoco_session.py::test_running_simulator_stops_cleanly` | On the session runner, the owner of Core and the plant in a MuJoCo session. `rby1-sim stop` of a ready session: 143. The plant's own SIGTERM exit is `test_mujoco_runner.py::test_sigterm_ends_the_run_normally`. |
| `test_mujoco_core_owner.py::test_simulator_killed_by_someone_else_is_still_a_failure` | ported | `tests/cli/test_mujoco_session.py::test_simulator_killed_by_someone_else_is_still_a_failure` | On the session runner, the owner of Core and the plant in a MuJoCo session. A plant killed from outside: the session ends with its 137. |
| `test_mujoco_core_owner.py::test_sigterm_exit_counts_only_when_this_owner_sent_it` | ported | `tests/cli/test_mujoco_session.py::test_sigterm_exit_counts_only_when_this_owner_sent_it` | On the session runner, the owner of Core and the plant in a MuJoCo session. A TERM the session did not send: reported as the plant's exit 143, not as a stop. |
| `test_mujoco_core_owner.py::test_simulator_that_ignores_sigterm_is_forced` | partly | `tests/cli/test_mujoco_session.py::test_simulator_that_ignores_sigterm_is_forced` | On the session runner, the owner of Core and the plant in a MuJoCo session: a plant that docker reports killed (137) after the session's stop still ends the session as that stop (143), and `docker stop --time` comes before `rm --force`. Not ported: the forced kill itself, which is Docker's (`stop --time` sends KILL after the grace period) and not exercised offline. |
| `test_mujoco_gripper.py::test_optional_grippers_open_symmetrically_without_changing_body_sdk_joints` | ported | `test_ported_mujoco_rest.py::test_optional_grippers_open_symmetrically_without_changing_body_sdk_joints` | A v1.2 and M v1.2, on the RB gripper model. |
| `test_mujoco_gripper.py::test_left_and_right_openings_move_independently_and_disable_releases_force` | partly | `test_ported_mujoco_rest.py::test_left_and_right_openings_move_independently_and_disable_releases_force` | Independence half. "Disable releases force" has no counterpart: the MuJoCo drive always holds its target. |
| `test_mujoco_gripper.py::test_gripper_initial_reset_is_open_with_real_drive_force_disabled` | superseded | `test_mujoco_gripper.py::test_the_drive_opens_and_closes_both_fingers_of_each_hand` | The drive starts holding the MJCF pose (closed) until a client homes it; a world reset holds the start pose again (`GripperDrive.hold`). |
| `test_mujoco_gripper.py::test_right_fingers_contact_the_supported_box_for_three_seconds_then_open` | not ported | `test_ported_mujoco_rest.py` | By decision (DEC-83): an object to grasp (no scene API). |
| `test_mujoco_gripper_sdk.py::test_host_client_opens_closes_and_disables_each_gripper_in_gui` | partly | `test_mujoco_gripper.py::test_the_bridge_closes_and_opens_the_gripper_for_a_client`, `::test_the_command_line_drives_the_gripper_with_a_core` | A client closes and opens each gripper through the bridge. Not ported: the window, and torque disable (no counterpart). |
| `test_mujoco_gripper_sdk.py::test_gui_contact_hold_release_reset_and_body_sdk` | partly | `tools/acceptance/mujoco_reset.py` (sim), `test_mujoco_gripper.py` | Body SDK motion and reset in one session (simulation run); the gripper bridge as above. Not ported: the window and the box contact (no scene API). |
| `test_mujoco_sdk.py::test_sdk_position_resets_resumes_and_moves_again` | ported (sim) | `tools/acceptance/mujoco_reset.py` | Against a MuJoCo session: rby1-sdk position move, `rby1-sim reset --no-power-on` (body at the start pose, Core Idle and powered off), the move again; `--fault` adds the test-only FAULT, its hold and a reset out of it. The plant side runs in CI: `test_mujoco_reset.py`. Not in CI yet: it needs a MuJoCo session image, which release.toml does not pin. It does not check the joint torque after the reset: `tools/acceptance/reset_torque.py` does, on a servo trace (P3.10, DEC-74; [result](../../docs/acceptance/p3.10.md)). |

## Device tests

| Release test | Status | Here | Notes |
| --- | --- | --- | --- |
| `test_device_endpoints.py::test_rb_is_the_host_exposed_reference_device_in_both_engines` | ported | `test_ported_device_endpoints.py` | Isaac. The MuJoCo case runs too (P4.05 + P3.09). |
| `test_device_endpoints.py::test_unknown_device_or_engine_is_named` | partly | `test_ported_device_endpoints.py` | Unknown engine. Unknown gripper: covered by `tests/devices/test_gripper_catalog.py::test_a_missing_gripper_names_every_place_searched`. The `DeviceSpec` checks have no counterpart (no registry). |
| `test_device_endpoints.py::test_publish_flags_open_host_channels_and_the_return_gateway` | ported | `test_ported_device_endpoints.py` | Port 0 is refused: DEC-18 gives fixed host ports, not ephemeral ones. Per-session pairs: `tests/cli/test_isolation.py`. |
| `test_device_endpoints.py::test_container_only_devices_publish_nothing_and_say_so` | ported | `test_ported_device_endpoints.py` | The counterpart is a gripper loaded without its bridge (`--no-sim-gripper`). |
| `test_device_endpoints.py::test_ready_devices_record_has_the_same_shape_in_both_engines` | ported | `test_ported_device_endpoints.py` | The `gripper` entry of `ready.json` 1.1. The MuJoCo case runs too (P4.05 + P3.09). |
| `test_device_endpoints.py::test_isaac_state_destination_and_docker_port_parsing` | partly | `test_ported_device_endpoints.py` | The state destination. No `docker port` parsing: the ports are fixed (DEC-18). |
| `test_device_endpoints.py::test_mujoco_launcher_publishes_gripper_through_the_shared_helper` | ported | `test_ported_device_endpoints.py` | The MuJoCo session publishes the gripper like the Isaac one (P4.05 + P3.09). |
| `test_device_slots.py::test_execution_names_the_selected_gripper` | ported | `test_ported_device_slots.py` | In the session plan. The MuJoCo case runs too (P4.05 + P3.09). |
| `test_device_slots.py::test_isaac_profile_payload_carries_the_name_to_the_containers` | ported | `test_ported_device_slots.py` | The profile file the session hands the plant. |
| `test_device_slots.py::test_asset_paths_follow_the_gripper_folder_convention` | ported | `test_ported_device_slots.py` | `gripper_catalog`; a path in the name is a usage error. |
| `test_device_slots.py::test_gripper_dof_role_comes_from_the_mount_roots` | partly | `test_ported_device_slots.py` | The mount roots. No path-to-side helper: a gripper's joints are the ones its server names (P3.12b). |
| `test_device_slots.py::test_physics_and_viewport_no_longer_fix_the_rb_name` | partly | `test_ported_device_slots.py` | On the Isaac task. The MuJoCo package drives the RB gripper alone on purpose (P4.04; another name exits 4), so only the release's per-side name building is checked there. |
| `test_generic_joint_device.py::test_test_gripper_declares_four_joints_with_their_drive_values` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83): the generic joint device. |
| `test_generic_joint_device.py::test_invalid_joint_entries_are_rejected_with_the_field` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_initial_target_is_zero_clamped_into_the_range` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_rb_gripper_json_is_not_a_generic_device` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_isaac_server_follows_the_gripper_folder` | covered | `tests/devices/test_rb_gripper_bridge.py::test_create_gripper_server_builtin_plugin_and_unknown_names` | A gripper without a server of its own gets one that applies no commands (the release gave none). |
| `test_generic_joint_device.py::test_product_refuses_a_folder_without_joints` | superseded | `tests/cli/test_isolation.py::test_an_old_layout_user_gripper_is_mounted_for_the_plant` | P3.12b loads an asset-only gripper on purpose; it is attached and takes no commands. |
| `test_generic_joint_device.py::test_declaration_is_host_exposed_with_one_channel_and_no_return_port` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_a_device_with_one_engine_assets_fails_on_the_other_naming_the_files` | partly | `test_ported_generic_joint_device.py` | Isaac half ported. The MuJoCo half is superseded: the MuJoCo session refuses every user gripper with exit 4 before it looks at files (`test_the_mujoco_session_refuses_a_user_gripper`). |
| `test_generic_joint_device.py::test_generic_package_references_no_rb_client_joint_or_port` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_command_and_state_layout_is_little_endian_with_a_12_byte_header` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_malformed_commands_are_rejected` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_targets_are_held_clamped_and_state_returns_to_the_sender` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_bad_packets_are_counted_and_do_not_change_targets` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83). |
| `test_generic_joint_device.py::test_client_checks_the_ready_record` | covered | `tests/devices/test_rb_gripper_bridge.py` (`test_a_session_that_is_not_ready_or_has_no_gripper_is_a_config_error`, `test_a_ready_file_of_another_major_version_is_a_mismatch`) | `GripperEndpoint.from_ready` reads the gripper entry. |
| `test_generic_joint_device.py::test_gripper_device_selects_the_name_and_implies_gripper` | partly | `test_ported_generic_joint_device.py::test_gripper_name_selects_the_gripper_but_does_not_enable_it` | The name reaches the plant. Different on purpose: `--gripper-name` alone does not load a gripper (`gripper.name` and `gripper.enabled` are separate profile keys). The MuJoCo case is superseded: the MuJoCo plant drives the RB gripper alone (P4.04), so another name exits 4 (`test_the_mujoco_session_refuses_a_user_gripper`). |
| `test_generic_joint_device.py::test_rb_selection_keeps_the_previous_command` | ported | `test_ported_generic_joint_device.py` | |
| `test_generic_joint_device.py::test_invalid_device_selection_fails_before_launch` | partly | `test_ported_generic_joint_device.py` | Unknown gripper: exit 3 (DEC-08 configuration error; the release used 2). A name with `--no-gripper` is accepted on purpose (the name is kept, nothing is loaded). |
| `test_generic_joint_device.py::test_mujoco_attaches_the_test_gripper_at_its_mount_and_drives_it` | not ported | `test_ported_generic_joint_device.py` | By decision (DEC-83): the P4.04 plant drives the RB gripper alone, and the test gripper is the generic joint device. |
