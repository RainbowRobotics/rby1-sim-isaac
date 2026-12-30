# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""``python -m rby1_sim.isaac``: the plant, as the Isaac Sim engine image starts it (docker/isaac/entrypoint.sh).

The same entry as ``src/simulation.py`` of a checkout: :func:`rby1_sim.isaac.app.main` with the DEC-08 exit codes.
``python -m rby1_sim.isaac renderer ...`` runs the renderer of a session instead (P5.03, rby1_sim.isaac.renderer);
the image's entry point passes its arguments on, so the renderer container needs no entry point of its own.
"""
import sys

RENDERER_COMMAND = "renderer"

if __name__ == "__main__":
    from rby1_sim.common.errors import exit_on_sim_error

    if sys.argv[1:2] == [RENDERER_COMMAND]:
        from rby1_sim.isaac.renderer import main as renderer_main

        sys.exit(renderer_main(sys.argv[2:]))
    # The settings are read and checked when the modules load, so the import is inside the exit-code mapping too.
    with exit_on_sim_error("[Simulation]"):
        from rby1_sim.isaac.app import main
    main()
