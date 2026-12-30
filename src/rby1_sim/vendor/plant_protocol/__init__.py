# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Plant protocol v1 as Core ships it in ``<exe_dir>/sim/protocol/`` (DEC-10): spec, vectors, reference codec.

The other files of this directory are a snapshot pinned by ``SNAPSHOT.toml`` and checked by
``tools/ci/plant_protocol_snapshot.py``; this file is the only one of this repository. Import the codec as
``from rby1_sim.vendor.plant_protocol import plant_protocol``.
"""
from importlib import resources

#: The directory of the snapshot files, for tests and tools that read the spec or the vectors.
SNAPSHOT_FILES = resources.files(__name__)
