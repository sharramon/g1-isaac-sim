"""Map messages: mesh blocks and the robot's pose, robot -> PC -> Quest (protocol/protocol.md, "Map").

A message is one version byte, then records. Little-endian throughout.

  BLOCK  1  i32 bx, by, bz · f32 block_size · u16 n_vertices · u16 n_triangles
            · i16 xyz[n_vertices] (offset from the block centre, block_size / 16384 per step)
            · u16 corners[n_triangles][3]
  DELETE 2  i32 bx, by, bz
  CLEAR  3  (nothing): forget every block
  POSE   4  f64 t (sim seconds) · f32 x, y, z · f32 qx, qy, qz, qw   (map frame -> robot frame)

Positions are in the map frame (ROS: x forward, y left, z up). The packer (tools/mesh_packer)
writes BLOCK / DELETE / CLEAR, the robot agent writes POSE, the hub keeps the latest of each block
for a Quest that joins late, and the Quest page decodes the same bytes (web/map_blocks.js).
"""

import struct

VERSION = 1
BLOCK, DELETE, CLEAR, POSE = 1, 2, 3, 4
STEPS_PER_BLOCK = 16384          # i16 range covers ±2 blocks around the centre
MAX_COUNT = 65535

_BLOCK_HEAD = struct.Struct("<B3ifHH")
_DELETE = struct.Struct("<B3i")
_POSE = struct.Struct("<Bd3f4f")


def pack_block(index, block_size, vertices, triangles):
    # vertices: (N, 3) float, map frame; triangles: (M, 3) int indices into vertices.
    import numpy as np
    v = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    t = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if len(v) > MAX_COUNT or len(t) > MAX_COUNT:
        raise ValueError(f"block {tuple(index)} too large: {len(v)} vertices, {len(t)} triangles")
    if len(t) and (t.min() < 0 or t.max() >= len(v)):
        raise ValueError(f"block {tuple(index)} has triangle indices outside its vertices")
    centre = (np.asarray(index, dtype=np.float64) + 0.5) * block_size
    q = np.rint((v - centre) * (STEPS_PER_BLOCK / block_size))
    q = np.clip(q, -32768, 32767).astype("<i2")
    head = _BLOCK_HEAD.pack(BLOCK, *(int(i) for i in index), float(block_size), len(v), len(t))
    return head + q.tobytes() + t.astype("<u2").tobytes()


def pack_delete(index):
    return _DELETE.pack(DELETE, *(int(i) for i in index))


def pack_clear():
    return bytes([CLEAR])


def pack_pose(t, xyz, quat_xyzw):
    return _POSE.pack(POSE, float(t), *(float(a) for a in xyz), *(float(a) for a in quat_xyzw))


def messages(records, max_bytes):
    # Group records into messages of at most max_bytes (a record larger than that goes alone).
    out, cur = [], bytearray([VERSION])
    for r in records:
        if len(cur) > 1 and len(cur) + len(r) > max_bytes:
            out.append(bytes(cur))
            cur = bytearray([VERSION])
        cur += r
    if len(cur) > 1:
        out.append(bytes(cur))
    return out


def records(message):
    # Split a message into (kind, key, record_bytes); key is the block index for BLOCK / DELETE.
    if not message or message[0] != VERSION:
        raise ValueError("not a version-1 map message")
    i, n = 1, len(message)
    while i < n:
        kind = message[i]
        if kind == BLOCK:
            _, bx, by, bz, _size, nv, nt = _BLOCK_HEAD.unpack_from(message, i)
            size = _BLOCK_HEAD.size + 6 * nv + 6 * nt
            key = (bx, by, bz)
        elif kind == DELETE:
            _, bx, by, bz = _DELETE.unpack_from(message, i)
            size, key = _DELETE.size, (bx, by, bz)
        elif kind == CLEAR:
            size, key = 1, None
        elif kind == POSE:
            size, key = _POSE.size, None
        else:
            raise ValueError(f"unknown map record kind {kind}")
        if i + size > n:
            raise ValueError("map message ends inside a record")
        yield kind, key, message[i:i + size]
        i += size


def unpack_block(record):
    # Record bytes -> (index, block_size, vertices (N, 3) float32, triangles (M, 3) uint16).
    import numpy as np
    _, bx, by, bz, size, nv, nt = _BLOCK_HEAD.unpack_from(record, 0)
    o = _BLOCK_HEAD.size
    q = np.frombuffer(record, "<i2", 3 * nv, o).reshape(-1, 3)
    t = np.frombuffer(record, "<u2", 3 * nt, o + 6 * nv).reshape(-1, 3)
    centre = (np.array([bx, by, bz], dtype=np.float64) + 0.5) * size
    v = (q * (size / STEPS_PER_BLOCK) + centre).astype(np.float32)
    return (bx, by, bz), size, v, t


def unpack_pose(record):
    _, t, x, y, z, qx, qy, qz, qw = _POSE.unpack_from(record, 0)
    return t, (x, y, z), (qx, qy, qz, qw)


class MapCache:
    # The latest record of every block, as the hub keeps it for a Quest that joins late.
    def __init__(self):
        self.blocks = {}

    def apply(self, message):
        # Returns the records to pass on (a CLEAR first if the map was cleared).
        passed = []
        for kind, key, rec in records(message):
            if kind == BLOCK:
                self.blocks[key] = rec
            elif kind == DELETE:
                self.blocks.pop(key, None)
            elif kind == CLEAR:
                self.blocks.clear()
            else:
                continue
            passed.append((kind, key, rec))
        return passed

    def snapshot(self):
        return [pack_clear()] + list(self.blocks.values())

    def triangles(self):
        return sum(struct.unpack_from("<H", rec, _BLOCK_HEAD.size - 2)[0] for rec in self.blocks.values())
