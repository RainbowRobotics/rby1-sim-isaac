# Real-time protocol codec checks

`src/rby1_sim/common/rt_protocol.py` encodes and parses the RB-Y1 real-time UDP
protocol. The rby1-sdk header `include/rby1-sdk/net/real_time_control_protocol.h`
is the source of truth. These tools check the codec against it.

| Check | Command | Needs |
|---|---|---|
| Unit tests, golden vectors, timing | `python -m pytest tests/codec` | `pytest`, `hypothesis`, `numpy` |
| Bit-exact against the C++ SDK, both ways | `tools/codec/cpp_crosscheck/run.sh <rby1-sdk checkout>` | `g++`, the two SDK protocol files |
| Same bytes as the codec in 0.12.0 and older images | see below | the image |
| Rewrite `tests/codec/vectors.json` from the SDK | see `write_vectors.py` | the driver that `run.sh` builds |

Without `RBY1_RT_HARNESS` (set by `run.sh`) or `RBY1_PRIVATE_CODEC`, the matching
tests are skipped.

Comparison with the codec compiled into an image, with no network and no simulator:

```bash
docker run --rm --network none -v "$PWD:/work:ro" --entrypoint /isaac-sim/python.sh \
  rainbowroboticsofficial/rby1-sim-isaac:0.12.0-m_v1.3-isaac6.2.0 \
  /work/tools/codec/compare_private_so.py \
  --private-module /opt/rby1-sim-isaac/internal/udp_protocol.cpython-312-x86_64-linux-gnu.so
```

Only well-formed packets are compared. For malformed packets, `rt_protocol`
returns `None` where the old codec could raise. This difference is intended.
