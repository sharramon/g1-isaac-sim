// The Quest page's map decoder, block store and placement, in Node (no WebGL).
//   node tests/check_quest_map.js FIXTURE_DIR      (fixture from tests/make_map_fixture.py)
//   node tests/check_quest_map.js --stream FILE BLOCKS TRIANGLES
//        (messages saved by tools/neck_hub/tools/fake_quest.py --save; checks the page ends
//         with the same map the fake Quest did)
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const web = path.join(__dirname, "..", "tools", "neck_hub", "web");
const { MAP, decodeMap, MapStore } = require(path.join(web, "map_blocks.js"));
const { MapMath } = require(path.join(web, "map_math.js"));

if (process.argv[2] === "--stream") {
  const buf = fs.readFileSync(process.argv[3]);
  const store = new MapStore();
  let i = 0, msgs = 0;
  const t0 = Date.now();
  while (i < buf.length) {
    const n = buf.readUInt32LE(i);
    const recs = decodeMap(buf.buffer.slice(buf.byteOffset + i + 4, buf.byteOffset + i + 4 + n));
    store.apply(recs.filter((r) => r.kind !== MAP.POSE));
    i += 4 + n;
    msgs++;
  }
  const ms = Date.now() - t0;
  console.log(`stream: ${msgs} messages -> ${store.blockCount} blocks, ${store.triangles} triangles, ` +
              `${store.chunks.size} chunks; decoded in ${ms} ms`);
  assert.strictEqual(store.blockCount, Number(process.argv[4]));
  assert.strictEqual(store.triangles, Number(process.argv[5]));
  console.log("ok  the page's store matches the fake Quest");
  process.exit(0);
}

const dir = process.argv[2];
const close = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, `${what}: ${a} vs ${b}`);
let passed = 0;
function test(name, fn) { fn(); passed++; console.log(`ok  ${name}`); }

test("decoder matches the Python packer", () => {
  const buf = fs.readFileSync(path.join(dir, "map_fixture.bin"));
  const recs = decodeMap(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));
  const want = JSON.parse(fs.readFileSync(path.join(dir, "map_fixture.json")));
  assert.strictEqual(recs.length, want.length);
  recs.forEach((r, i) => {
    const w = want[i];
    assert.strictEqual(r.kind, w.kind);
    if (w.index) assert.deepStrictEqual(r.index, w.index);
    if (w.kind === MAP.BLOCK) {
      assert.strictEqual(r.triangles, w.triangles);
      assert.strictEqual(r.positions.length, w.positions.length);
      r.positions.forEach((v, k) => close(v, w.positions[k], 1e-5, `block ${w.index} value ${k}`));
    }
    if (w.kind === MAP.POSE) {
      close(r.t, w.t, 1e-9, "pose t");
      w.p.forEach((v, k) => close(r.p[k], v, 1e-6, "pose p"));
      w.q.forEach((v, k) => close(r.q[k], v, 1e-6, "pose q"));
    }
  });
});

test("store groups blocks into chunks and follows delete and clear", () => {
  const buf = fs.readFileSync(path.join(dir, "map_fixture.bin"));
  const recs = decodeMap(buf.buffer.slice(buf.byteOffset, buf.byteOffset + buf.byteLength));
  const store = new MapStore();
  store.apply(recs.filter((r) => r.kind !== MAP.POSE));
  // blocks (0,0,0), (7,-8,1), (8,0,0) remain; (-1,3,0) was deleted. Chunks of 8 blocks:
  assert.strictEqual(store.blockCount, 3);
  assert.strictEqual(store.triangles, 60);
  assert.deepStrictEqual([...store.chunks.keys()].sort(), ["0,-1,0", "0,0,0", "1,0,0"]);
  assert.strictEqual(MapStore.joined(store.chunks.get("0,0,0")).length, 20 * 9);
  store.apply([{ kind: MAP.CLEAR }]);
  assert.strictEqual(store.chunks.size, 0);
  assert.strictEqual(store.triangles, 0);
});

test("a malformed message is refused", () => {
  assert.throws(() => decodeMap(new Uint8Array([2]).buffer));
  assert.throws(() => decodeMap(new Uint8Array([1, 1, 0, 0]).buffer));
});

const at = (yawDeg, p) => {
  const h = (yawDeg * Math.PI) / 360;
  return { p, q: [0, 0, Math.sin(h), Math.cos(h)] };
};
const near = (a, b, what) => a.forEach((v, k) => close(v, b[k], 1e-5, what));   // float32 matrix

test("placement: robot at the origin, user at the origin, both facing forward", () => {
  const m = MapMath.placement(at(0, [0, 0, 1.3]), { x: 0, z: 0, h: 0 }, 0, 0);
  near(MapMath.apply(m, [1, 0, 0]), [0, 0, -1], "1 m ahead -> -z");
  near(MapMath.apply(m, [0, 1, 0]), [-1, 0, 0], "1 m left -> -x");
  near(MapMath.apply(m, [0, 0, 2]), [0, 2, 0], "2 m up -> +y");
});

test("placement: robot elsewhere and turned; what's ahead of the robot is ahead of you", () => {
  const robot = at(90, [-7.8, 2.0, 1.25]);       // facing map +y
  const m = MapMath.placement(robot, { x: 0.5, z: -0.2, h: 0 }, 0, 0);
  near(MapMath.apply(m, [-7.8, 3.0, 0]), [0.5, 0, -1.2], "1 m ahead of the robot");
  near(MapMath.apply(m, [-8.8, 2.0, 0]), [-0.5, 0, -0.2], "1 m to the robot's left");
});

test("placement: your heading at recenter becomes the robot's forward", () => {
  const m = MapMath.placement(at(0, [0, 0, 1]), { x: 0, z: 0, h: Math.PI / 2 }, 0, 0);
  near(MapMath.apply(m, [1, 0, 0]), [-1, 0, 0], "turned left 90°: ahead is -x");
});

test("placement: floor and height offset", () => {
  const m = MapMath.placement(at(0, [0, 0, 1.3]), { x: 0, z: 0, h: 0 }, 0.1, -1.6);
  near(MapMath.apply(m, [0, 0, 0.1]), [0, -1.6, 0], "map floor at the given height");
});

test("heading of XR orientations", () => {
  close(MapMath.headingOf({ x: 0, y: 0, z: 0, w: 1 }), 0, 1e-12, "identity");
  const s = Math.sin(Math.PI / 4), c = Math.cos(Math.PI / 4);   // 90° left about +y
  close(MapMath.headingOf({ x: 0, y: s, z: 0, w: c }), Math.PI / 2, 1e-9, "turned left");
  // looking down 30° doesn't change the heading
  const p = Math.sin(-Math.PI / 12), pc = Math.cos(-Math.PI / 12);
  close(MapMath.headingOf({ x: p, y: 0, z: 0, w: pc }), 0, 1e-9, "pitched");
});

test("yaw of an upside-down frame (the G1 lidar) is still its heading", () => {
  // 180° roll about x, then 30° yaw about z: q = q_yaw * q_roll
  const h = Math.PI / 12;
  const q = [Math.cos(h), Math.sin(h), 0, 0];        // [x,y,z,w] of yaw(30°)·roll(180°)
  close(MapMath.yawOfQuat(q), Math.PI / 6, 1e-9, "yaw");
});

console.log(`\n${passed} passed`);
