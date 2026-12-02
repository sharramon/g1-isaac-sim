import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "neck_hub"))
from neck_server import map_blocks  # noqa: E402


class BlockTracker:
    # Latest mesh of every block, and what was last sent, so only real changes go out.
    def __init__(self, change_threshold_m, keep_beyond_m=None):
        self.threshold = change_threshold_m
        # nvblox frees blocks far from the robot to save GPU memory; their meshes are kept here instead
        self.keep_beyond = keep_beyond_m
        self.robot = None      # robot position (map frame), or None until known
        self.latest = {}       # index -> (block_size, vertices, triangles); empty triangles = gone
        self.sent = {}         # index -> fingerprint of the vertices as last sent
        self.dirty = set()     # blocks updated since the last take_changes
        self.clear_pending = False

    def update(self, index, block_size, vertices, triangles):
        if len(triangles) == 0 and self._far(index, block_size):
            return             # nvblox cleared it, it wasn't removed: keep the last mesh
        self.latest[tuple(index)] = (float(block_size), np.asarray(vertices, np.float32).reshape(-1, 3),
                                     np.asarray(triangles, np.int64).reshape(-1, 3))
        self.dirty.add(tuple(index))

    def clear(self):
        self.latest.clear()
        self.sent.clear()
        self.dirty.clear()
        self.clear_pending = True

    def resync(self):
        # Send everything again from scratch
        self.sent.clear()
        self.dirty = set(self.latest)
        self.clear_pending = True

    def _far(self, index, block_size):
        if self.keep_beyond is None or self.robot is None:
            return False
        centre = (np.asarray(index, np.float64) + 0.5) * block_size
        return float(np.linalg.norm(centre - self.robot)) > self.keep_beyond

    def _fingerprint(self, vertices):
        q = np.rint(vertices / self.threshold).astype(np.int64) if self.threshold > 0 else vertices
        return q[np.lexsort(q.T[::-1])] if len(q) else q

    def _moved(self, index, fingerprint):
        old = self.sent.get(index)
        if old is None or old.shape != fingerprint.shape:
            return True
        # one rounding step of slack: a vertex sitting on a boundary may round either way
        return bool(len(fingerprint)) and int(np.abs(old - fingerprint).max()) > 1

    def take_changes(self):
        # Records to send now: CLEAR first if pending, then new/changed blocks and deletions.
        out = [map_blocks.pack_clear()] if self.clear_pending else []
        self.clear_pending = False
        for index in self.dirty:
            size, v, t = self.latest[index]
            if len(t) == 0:
                del self.latest[index]
                if index in self.sent:
                    out.append(map_blocks.pack_delete(index))
                    del self.sent[index]
            else:
                fp = self._fingerprint(v)
                if self._moved(index, fp):
                    out.append(map_blocks.pack_block(index, size, v, t))
                    self.sent[index] = fp
        self.dirty.clear()
        return out

    def triangles(self):
        return sum(len(e[2]) for e in self.latest.values())
