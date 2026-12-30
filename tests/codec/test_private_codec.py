# SPDX-FileCopyrightText: Copyright (c) 2026 Rainbow Robotics
# SPDX-License-Identifier: Apache-2.0
"""Same bytes and fields as the codec of the 0.12.0 and older images, for well-formed packets.

Set RBY1_PRIVATE_CODEC to that codec (the image's udp_protocol*.so, or its .py source).
"""
from __future__ import annotations

import os
from pathlib import Path

import pytest

_PRIVATE = os.environ.get("RBY1_PRIVATE_CODEC")


@pytest.mark.skipif(not _PRIVATE, reason="RBY1_PRIVATE_CODEC is not set")
def test_well_formed_packets_match_the_previous_codec():
    from compare_private_so import compare, load_private_codec

    mismatches = compare(load_private_codec(Path(_PRIVATE)), cases=10_000, seed=12)
    assert mismatches == []
