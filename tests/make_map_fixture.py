"""Write a map message and the expected decode, for tests/check_quest_map.js (the page's decoder).

    python3 tests/make_map_fixture.py OUT_DIR
"""

import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools" / "neck_hub"))
from neck_server import map_blocks as mb  # noqa: E402

out = Path(sys.argv[1])
rng = np.random.default_rng(7)
records, expected = [mb.pack_clear()], [{"kind": mb.CLEAR}]
for index in [(0, 0, 0), (-1, 3, 0), (7, -8, 1), (8, 0, 0)]:
    c = (np.array(index) + 0.5) * 0.4
    v = (c + rng.uniform(-0.25, 0.25, (12, 3))).astype(np.float32)
    t = rng.integers(0, 12, (20, 3))
    rec = mb.pack_block(index, 0.4, v, t)
    _, _, vq, tq = mb.unpack_block(rec)
    records.append(rec)
    expected.append({"kind": mb.BLOCK, "index": list(index), "triangles": len(t),
                     "positions": vq[tq.reshape(-1)].reshape(-1).tolist()})
records.append(mb.pack_delete((-1, 3, 0)))
expected.append({"kind": mb.DELETE, "index": [-1, 3, 0]})
records.append(mb.pack_pose(42.25, (-7.8, 0.04, 1.25), (0.0, 0.0, 0.7071068, 0.7071068)))
expected.append({"kind": mb.POSE, "t": 42.25, "p": [-7.8, 0.04, 1.25], "q": [0.0, 0.0, 0.7071068, 0.7071068]})
msgs = mb.messages(records, 1 << 20)
assert len(msgs) == 1
(out / "map_fixture.bin").write_bytes(msgs[0])
(out / "map_fixture.json").write_text(json.dumps(expected))
print(f"fixture: {len(records)} records, {len(msgs[0])} bytes")
