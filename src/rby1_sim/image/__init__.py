# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Engine images: the labels ``docker/isaac.Dockerfile`` writes (P3.06), the local build, and the checks that an
image holds the Core and the pins ``release.toml`` names (P3.07).

    python -m rby1_sim.image build --model m_v1.3 --core-image rby1-sim:0.13.0-m_v1.3   # local overlay build
    python -m rby1_sim.image verify --model m_v1.3                                       # pinned image vs pins

Host side only: the standard library and the ``docker`` command line, no simulator and no docker-py.
"""
