"""Map message format, hub cache and packer change tracking (numpy only).

    python3 tests/check_map_blocks.py
"""

import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools" / "neck_hub"))
sys.path.insert(0, str(REPO / "tools" / "mesh_packer"))
from neck_server import map_blocks as mb  # noqa: E402
from tracker import BlockTracker  # noqa: E402

SIZE = 0.4


def cube_block(index, jitter=0.0):
    c = (np.array(index) + 0.5) * SIZE
    v = c + np.array([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]]) + jitter
    t = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]])
    return v.astype(np.float32), t


class FormatCheck(unittest.TestCase):
    def test_block_round_trip_is_sub_millimetre(self):
        v, t = cube_block((-3, 7, 0))
        index, size, v2, t2 = mb.unpack_block(mb.pack_block((-3, 7, 0), SIZE, v, t))
        self.assertEqual(index, (-3, 7, 0))
        self.assertAlmostEqual(size, SIZE, places=6)
        np.testing.assert_array_equal(t2, t)
        self.assertLess(float(np.abs(v2 - v).max()), 1e-4)

    def test_vertices_just_outside_the_block_survive(self):
        v, t = cube_block((0, 0, 0))
        v[0] = [-0.05, -0.05, 0.45]
        _, _, v2, _ = mb.unpack_block(mb.pack_block((0, 0, 0), SIZE, v, t))
        self.assertLess(float(np.abs(v2 - v).max()), 1e-4)

    def test_bad_triangle_index_is_rejected(self):
        v, t = cube_block((0, 0, 0))
        with self.assertRaises(ValueError):
            mb.pack_block((0, 0, 0), SIZE, v, t + 10)

    def test_messages_split_under_the_limit_and_keep_every_record(self):
        recs = [mb.pack_block((i, 0, 0), SIZE, *cube_block((i, 0, 0))) for i in range(200)]
        msgs = mb.messages(recs, 2000)
        self.assertTrue(all(len(m) <= 2000 for m in msgs))
        back = [r for m in msgs for _, _, r in mb.records(m)]
        self.assertEqual(back, recs)

    def test_pose_and_clear_and_delete_parse(self):
        msg = mb.messages([mb.pack_clear(), mb.pack_delete((1, 2, 3)), mb.pack_pose(12.5, (1, 2, 3), (0, 0, 0, 1))], 1000)[0]
        kinds = [(k, key) for k, key, _ in mb.records(msg)]
        self.assertEqual(kinds, [(mb.CLEAR, None), (mb.DELETE, (1, 2, 3)), (mb.POSE, None)])
        t, xyz, q = mb.unpack_pose(list(mb.records(msg))[2][2])
        self.assertEqual((t, xyz, q), (12.5, (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)))

    def test_wrong_version_is_rejected(self):
        with self.assertRaises(ValueError):
            list(mb.records(b"\x02\x03"))


class CacheCheck(unittest.TestCase):
    def test_cache_keeps_latest_and_forgets_on_delete_and_clear(self):
        cache = mb.MapCache()
        a, b = mb.pack_block((0, 0, 0), SIZE, *cube_block((0, 0, 0))), mb.pack_block((1, 0, 0), SIZE, *cube_block((1, 0, 0)))
        cache.apply(mb.messages([a, b], 10000)[0])
        self.assertEqual(cache.triangles(), 8)
        cache.apply(mb.messages([mb.pack_delete((0, 0, 0))], 100)[0])
        self.assertEqual(list(cache.blocks), [(1, 0, 0)])
        snap = cache.snapshot()
        self.assertEqual(snap[0], mb.pack_clear())
        cache.apply(mb.messages([mb.pack_clear()], 100)[0])
        self.assertEqual(cache.blocks, {})

    def test_pose_records_are_not_cached(self):
        cache = mb.MapCache()
        passed = cache.apply(mb.messages([mb.pack_pose(1, (0, 0, 0), (0, 0, 0, 1))], 100)[0])
        self.assertEqual((passed, cache.blocks), ([], {}))


class TrackerCheck(unittest.TestCase):
    def kinds(self, recs):
        return [k for r in recs for k, _, _ in mb.records(bytes([mb.VERSION]) + r)]

    def test_new_block_goes_out_once(self):
        tr = BlockTracker(0.01)
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        self.assertEqual(self.kinds(tr.take_changes()), [mb.BLOCK])
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        self.assertEqual(tr.take_changes(), [])

    def test_tiny_change_is_skipped_real_change_is_sent(self):
        tr = BlockTracker(0.01)
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        tr.take_changes()
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0), jitter=0.003))
        self.assertEqual(tr.take_changes(), [])
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0), jitter=0.03))
        self.assertEqual(self.kinds(tr.take_changes()), [mb.BLOCK])

    def test_same_vertices_in_a_new_order_are_not_a_change(self):
        tr = BlockTracker(0.01)
        v, t = cube_block((0, 0, 0))
        tr.update((0, 0, 0), SIZE, v, t)
        tr.take_changes()
        order = np.array([2, 0, 3, 1])
        inverse = np.argsort(order)
        tr.update((0, 0, 0), SIZE, v[order] + 0.002, inverse[t])
        self.assertEqual(tr.take_changes(), [])

    def test_emptied_block_is_deleted(self):
        tr = BlockTracker(0.01)
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        tr.take_changes()
        tr.update((0, 0, 0), SIZE, np.zeros((0, 3)), np.zeros((0, 3)))
        self.assertEqual(self.kinds(tr.take_changes()), [mb.DELETE])
        self.assertEqual(tr.take_changes(), [])

    def test_resync_sends_clear_then_everything(self):
        tr = BlockTracker(0.01)
        for i in range(3):
            tr.update((i, 0, 0), SIZE, *cube_block((i, 0, 0)))
        tr.take_changes()
        tr.resync()
        self.assertEqual(self.kinds(tr.take_changes()), [mb.CLEAR, mb.BLOCK, mb.BLOCK, mb.BLOCK])

    def test_clear_from_nvblox_forgets_the_map(self):
        tr = BlockTracker(0.01)
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        tr.take_changes()
        tr.clear()
        self.assertEqual(self.kinds(tr.take_changes()), [mb.CLEAR])
        self.assertEqual(tr.triangles(), 0)

    def test_cleared_far_block_keeps_its_mesh(self):
        tr = BlockTracker(0.01, keep_beyond_m=9.0)
        tr.robot = np.zeros(3)
        far, near = (30, 0, 0), (1, 0, 0)
        for i in (far, near):
            tr.update(i, SIZE, *cube_block(i))
        tr.take_changes()
        empty = (np.zeros((0, 3)), np.zeros((0, 3)))
        tr.update(far, SIZE, *empty)
        tr.update(near, SIZE, *empty)
        self.assertEqual(self.kinds(tr.take_changes()), [mb.DELETE])
        self.assertIn(far, tr.latest)
        tr.resync()
        self.assertEqual(self.kinds(tr.take_changes()), [mb.CLEAR, mb.BLOCK])

    def test_far_block_seen_again_is_replaced(self):
        tr = BlockTracker(0.01, keep_beyond_m=9.0)
        tr.robot = np.zeros(3)
        far = (30, 0, 0)
        tr.update(far, SIZE, *cube_block(far))
        tr.take_changes()
        tr.update(far, SIZE, np.zeros((0, 3)), np.zeros((0, 3)))
        tr.robot = np.array([12.0, 0, 0])
        tr.update(far, SIZE, *cube_block(far, jitter=0.03))
        self.assertEqual(self.kinds(tr.take_changes()), [mb.BLOCK])

    def test_unknown_robot_position_still_deletes(self):
        tr = BlockTracker(0.01, keep_beyond_m=9.0)
        tr.update((30, 0, 0), SIZE, *cube_block((30, 0, 0)))
        tr.take_changes()
        tr.update((30, 0, 0), SIZE, np.zeros((0, 3)), np.zeros((0, 3)))
        self.assertEqual(self.kinds(tr.take_changes()), [mb.DELETE])

    def test_only_updated_blocks_are_checked(self):
        tr = BlockTracker(0.01)
        for i in range(3):
            tr.update((i, 0, 0), SIZE, *cube_block((i, 0, 0)))
        tr.take_changes()
        tr.update((0, 0, 0), SIZE, *cube_block((0, 0, 0)))
        calls, real = [], tr._fingerprint
        tr._fingerprint = lambda v: calls.append(1) or real(v)
        tr.take_changes()
        self.assertEqual(len(calls), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
