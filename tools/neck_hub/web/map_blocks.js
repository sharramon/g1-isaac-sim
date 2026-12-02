/* Map messages from the PC, and the block store the mesh renderer draws from.
   Byte layout: tools/neck_hub/neck_server/map_blocks.py (the one definition).

   Blocks (0.4 m) are grouped into chunks (CHUNK_BLOCKS per side, 3.2 m) so the Quest
   draws a few dozen buffers instead of hundreds. Triangles are stored "de-indexed":
   three corners each, so the shader can find triangle edges from gl_VertexID. */

const MAP = { VERSION: 1, BLOCK: 1, DELETE: 2, CLEAR: 3, POSE: 4, STEPS: 16384, CHUNK_BLOCKS: 8 };

function decodeMap(buf) {
  const dv = new DataView(buf);
  const n = dv.byteLength;
  if (n < 1 || dv.getUint8(0) !== MAP.VERSION) throw new Error("not a version-1 map message");
  const out = [];
  let i = 1;
  while (i < n) {
    const kind = dv.getUint8(i);
    if (kind === MAP.BLOCK) {
      const bx = dv.getInt32(i + 1, true), by = dv.getInt32(i + 5, true), bz = dv.getInt32(i + 9, true);
      const size = dv.getFloat32(i + 13, true);
      const nv = dv.getUint16(i + 17, true), nt = dv.getUint16(i + 19, true);
      let o = i + 21;
      if (o + 6 * nv + 6 * nt > n) throw new Error("map message ends inside a block");
      const step = size / MAP.STEPS;
      const c = [(bx + 0.5) * size, (by + 0.5) * size, (bz + 0.5) * size];
      const verts = new Float32Array(nv * 3);
      for (let k = 0; k < nv * 3; k++) verts[k] = dv.getInt16(o + 2 * k, true) * step + c[k % 3];
      o += 6 * nv;
      const positions = new Float32Array(nt * 9);
      for (let k = 0; k < nt * 3; k++) {
        const v = dv.getUint16(o + 2 * k, true);
        if (v >= nv) throw new Error("triangle corner outside the block's vertices");
        positions[3 * k] = verts[3 * v];
        positions[3 * k + 1] = verts[3 * v + 1];
        positions[3 * k + 2] = verts[3 * v + 2];
      }
      out.push({ kind, index: [bx, by, bz], size, positions, triangles: nt });
      i = o + 6 * nt;
    } else if (kind === MAP.DELETE) {
      out.push({ kind, index: [dv.getInt32(i + 1, true), dv.getInt32(i + 5, true), dv.getInt32(i + 9, true)] });
      i += 13;
    } else if (kind === MAP.CLEAR) {
      out.push({ kind });
      i += 1;
    } else if (kind === MAP.POSE) {
      out.push({
        kind, t: dv.getFloat64(i + 1, true),
        p: [dv.getFloat32(i + 9, true), dv.getFloat32(i + 13, true), dv.getFloat32(i + 17, true)],
        q: [dv.getFloat32(i + 21, true), dv.getFloat32(i + 25, true), dv.getFloat32(i + 29, true), dv.getFloat32(i + 33, true)],
      });
      i += 37;
    } else {
      throw new Error(`unknown map record kind ${kind}`);
    }
  }
  return out;
}

class MapStore {
  constructor() {
    this.chunks = new Map();     // "cx,cy,cz" -> { blocks: Map(key -> positions), center, size, dirty, triangles }
    this.blockCount = 0;
    this.triangles = 0;
    this.removed = [];           // chunks gone since the renderer last looked (their GPU buffers to free)
  }

  _chunkOf(index, size) {
    const k = MAP.CHUNK_BLOCKS;
    const ci = index.map((b) => Math.floor(b / k));
    const key = ci.join(",");
    let ch = this.chunks.get(key);
    if (!ch) {
      const span = k * size;
      ch = { key, blocks: new Map(), center: ci.map((c) => (c + 0.5) * span), dirty: true, triangles: 0 };
      this.chunks.set(key, ch);
    }
    return ch;
  }

  apply(records) {
    for (const r of records) {
      if (r.kind === MAP.CLEAR) {
        for (const ch of this.chunks.values()) this.removed.push(ch);
        this.chunks.clear();
        this.blockCount = this.triangles = 0;
      } else if (r.kind === MAP.BLOCK || r.kind === MAP.DELETE) {
        const key = r.index.join(",");
        const ch = r.kind === MAP.BLOCK ? this._chunkOf(r.index, r.size) : this._find(r.index);
        if (!ch) continue;
        const old = ch.blocks.get(key);
        if (old) { this.blockCount--; this.triangles -= old.length / 9; ch.triangles -= old.length / 9; }
        if (r.kind === MAP.BLOCK) {
          ch.blocks.set(key, r.positions);
          this.blockCount++; this.triangles += r.triangles; ch.triangles += r.triangles;
        } else {
          ch.blocks.delete(key);
        }
        ch.dirty = true;
        if (ch.blocks.size === 0) { this.chunks.delete(ch.key); this.removed.push(ch); }
      }
    }
  }

  _find(index) {
    const k = MAP.CHUNK_BLOCKS;
    return this.chunks.get(index.map((b) => Math.floor(b / k)).join(","));
  }

  static joined(ch) {
    const out = new Float32Array(ch.triangles * 9);
    let o = 0;
    for (const p of ch.blocks.values()) { out.set(p, o); o += p.length; }
    return out;
  }
}

if (typeof module !== "undefined") module.exports = { MAP, decodeMap, MapStore };
