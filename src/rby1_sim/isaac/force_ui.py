# SPDX-FileCopyrightText: Copyright (c) 2020-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""GUI panel that applies an external force/torque to selected RBY1 bodies (needs a running Kit app)."""
from __future__ import annotations

import numpy as np


class ExternalForceUI:
    """omni.ui panel to apply external force/torque to selected rigid bodies."""

    def __init__(self):
        import omni.ui as ui

        self.ui = ui
        self.window = ui.Window("External Force/Torque Controller", width=420, height=470)

        self.body_names = ["link_torso_5", "link_left_arm_6", "link_right_arm_6"]
        self.selected_body = "link_torso_5"

        self.forces = {
            "link_torso_5": np.zeros(3, dtype=float),
            "link_left_arm_6": np.zeros(3, dtype=float),
            "link_right_arm_6": np.zeros(3, dtype=float),
        }
        self.torques = {
            "link_torso_5": np.zeros(3, dtype=float),
            "link_left_arm_6": np.zeros(3, dtype=float),
            "link_right_arm_6": np.zeros(3, dtype=float),
        }

        self.apply_once_requested = False
        self.apply_trigger = False
        self.continuous_enabled = False

        self.force_fields = []
        self.torque_fields = []
        self.continuous_status_label = None
        self._build_ui()

    def _build_ui(self):
        ui = self.ui
        with self.window.frame:
            with ui.VStack(spacing=8):
                ui.Spacer(height=5)
                with ui.HStack(height=0):
                    ui.Label("Target Body:", width=100, style={"font_weight": "bold"})
                    combo = ui.ComboBox(0, *self.body_names)
                    combo.model.get_item_value_model().add_value_changed_fn(self._on_body_index_changed)

                ui.Spacer(height=5)
                ui.Label("=== Apply Forces (Newton) ===",
                         style={"color": 0xFF8080FF, "font_weight": "bold"})

                for i, axis in enumerate(["X", "Y", "Z"]):
                    with ui.HStack(height=0):
                        ui.Label(f"Force {axis}:", width=80)
                        field = ui.FloatField()
                        field.model.add_value_changed_fn(
                            lambda m, idx=i: self._on_force_changed(idx, m.as_float)
                        )
                        self.force_fields.append(field)

                ui.Spacer(height=5)
                ui.Label("=== Apply Torques (N-m) ===",
                         style={"color": 0xFF80FF80, "font_weight": "bold"})

                for i, axis in enumerate(["X", "Y", "Z"]):
                    with ui.HStack(height=0):
                        ui.Label(f"Torque {axis}:", width=80)
                        field = ui.FloatField()
                        field.model.add_value_changed_fn(
                            lambda m, idx=i: self._on_torque_changed(idx, m.as_float)
                        )
                        self.torque_fields.append(field)

                ui.Spacer(height=10)

                with ui.VStack(spacing=6):
                    ui.Button("APPLY ONCE", clicked_fn=self._trigger_apply_once,
                              style={"background_color": 0xFF4444FF, "color": 0xFFFFFFFF,
                                     "font_weight": "bold"})
                    with ui.HStack(height=0, spacing=10):
                        ui.Button("Start Continuous", clicked_fn=self._start_continuous)
                        ui.Button("Stop Continuous", clicked_fn=self._stop_continuous)
                    self.continuous_status_label = ui.Label("Continuous: OFF",
                                                            style={"font_weight": "bold"})
                    with ui.HStack(height=0, spacing=10):
                        ui.Button("Zero Selected Body", clicked_fn=self._reset_selected)
                        ui.Button("Zero All Bodies", clicked_fn=self._reset_all)

    def _trigger_apply_once(self):
        self.apply_once_requested = True
        self.apply_trigger = True

    def consume_apply_once(self):
        should_apply = self.apply_once_requested or self.apply_trigger
        self.apply_once_requested = False
        self.apply_trigger = False
        return should_apply

    def _start_continuous(self):
        self.continuous_enabled = True
        self._update_continuous_status()

    def _stop_continuous(self):
        self.continuous_enabled = False
        self._update_continuous_status()

    def _update_continuous_status(self):
        if self.continuous_status_label is not None:
            state = "ON" if self.continuous_enabled else "OFF"
            try:
                self.continuous_status_label.text = f"Continuous: {state}"
            except Exception:
                pass

    def _on_body_index_changed(self, model):
        idx = model.as_int
        self.selected_body = self.body_names[idx]
        self._sync_selected_fields()

    def _sync_selected_fields(self):
        for i in range(3):
            self.force_fields[i].model.set_value(float(self.forces[self.selected_body][i]))
            self.torque_fields[i].model.set_value(float(self.torques[self.selected_body][i]))

    def _on_force_changed(self, axis_idx, value):
        self.forces[self.selected_body][axis_idx] = value

    def _on_torque_changed(self, axis_idx, value):
        self.torques[self.selected_body][axis_idx] = value

    def _reset_selected(self):
        self.forces[self.selected_body].fill(0.0)
        self.torques[self.selected_body].fill(0.0)
        self.apply_once_requested = False
        self.apply_trigger = False
        self._sync_selected_fields()

    def _reset_all(self):
        for body in self.forces:
            self.forces[body].fill(0.0)
            self.torques[body].fill(0.0)
        self._sync_selected_fields()
        self.apply_once_requested = False
        self.apply_trigger = False
        self.continuous_enabled = False
        self._update_continuous_status()
