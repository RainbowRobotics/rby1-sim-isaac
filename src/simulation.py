# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Entry point of the Isaac Sim image (``/opt/rby1-sim-isaac/app/simulation.py``).

Run as a script, it starts :func:`rby1_sim.isaac.app.main`. Imported as ``simulation``, it is the
deprecated name of :mod:`rby1_sim.isaac.app`.
"""
if __name__ == "__main__":
    from rby1_sim.common.errors import exit_on_sim_error

    # The settings are read and checked when the modules load, so the import is inside the exit-code mapping too.
    with exit_on_sim_error("[Simulation]"):
        from rby1_sim.isaac.app import main
    main()
else:
    from rby1_sim._compat import alias_flat_module

    alias_flat_module(__name__, "rby1_sim.isaac.app")
