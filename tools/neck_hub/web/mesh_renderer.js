/* Mesh renderer: the robot's map, life-size, see-through.

   Two passes per eye, so only the nearest surface shows (no stacked walls flickering):
     1. depth only: every chunk writes depth, no colour;
     2. colour: the same triangles again, depth test "equal or nearer", blended.
   Each pixel gets a faint fill (shaded by surface direction, so floors and walls read
   apart) plus brighter triangle edges, found from gl_VertexID (corner 0/1/2 of its
   triangle) without extra vertex data. Edges fade out sooner than the fill (at 5 cm
   they turn into a dense grid further away), the fill can fade out with distance (off by default), and
   the nearest chunks are drawn first until the triangle budget is spent.
   Output is premultiplied alpha, so the passthrough room shows through. */

const MESH_STYLES = {
  fill: { fill: [0.35, 0.80, 1.00, 0.28], edge: [0.85, 0.97, 1.00, 0.45], label: "fill + edges" },
  edges: { fill: [0, 0, 0, 0], edge: [0.85, 0.97, 1.00, 0.70], label: "edges only" },
  off: null,
};
const MESH_STYLE_ORDER = ["fill", "edges", "off"];

class MeshRenderer {
  constructor(gl, store, opts = {}) {
    this.gl = gl;
    this.store = store;
    this.maxTriangles = opts.maxTriangles || 300000;
    this.fade = opts.fade || [1e4, 2e4];        // metres from the eye: start, gone (default: never)
    this.edgeFade = opts.edgeFade || [2.5, 5];  // edges only near you
    this.edgePx = opts.edgePx || 1.2;
    this.rebuildsPerFrame = opts.rebuildsPerFrame || 4;
    this.gpu = new Map();                       // chunk key -> { vao, buf, count }
    this.drawn = 0;                             // triangles drawn last frame (one eye)
    this.prog = this._program(`#version 300 es
      layout(location = 0) in vec3 aPos;        // map frame
      uniform mat4 uProj, uView, uModel;        // uModel: map -> reference space
      out vec3 vBary;
      out vec3 vRef;
      void main() {
        int c = gl_VertexID % 3;
        vBary = vec3(c == 0, c == 1, c == 2);
        vec4 r = uModel * vec4(aPos, 1.0);
        vRef = r.xyz;
        gl_Position = uProj * uView * r;
      }`, `#version 300 es
      precision highp float;
      in vec3 vBary;
      in vec3 vRef;
      uniform vec3 uEye;
      uniform vec4 uFill, uEdge;
      uniform float uEdgePx;
      uniform vec2 uFade, uEdgeFade;
      out vec4 color;
      void main() {
        vec3 n = normalize(cross(dFdx(vRef), dFdy(vRef)));
        float shade = 0.55 + 0.45 * abs(n.y);   // floors brighter than walls
        vec3 w = fwidth(vBary) * uEdgePx;
        vec3 a = smoothstep(vec3(0.0), w, vBary);
        float d = distance(vRef, uEye);
        float edge = (1.0 - min(min(a.x, a.y), a.z)) * (1.0 - smoothstep(uEdgeFade.x, uEdgeFade.y, d));
        vec4 c = mix(vec4(uFill.rgb * shade, uFill.a), uEdge, edge);
        c.a *= 1.0 - smoothstep(uFade.x, uFade.y, d);
        if (c.a < 0.004) discard;
        color = vec4(c.rgb * c.a, c.a);
      }`);
    this.u = {};
    for (const n of ["uProj", "uView", "uModel", "uEye", "uFill", "uEdge", "uEdgePx", "uFade", "uEdgeFade"]) {
      this.u[n] = gl.getUniformLocation(this.prog, n);
    }
  }

  _program(vsSrc, fsSrc) {
    const gl = this.gl;
    const p = gl.createProgram();
    for (const [type, src] of [[gl.VERTEX_SHADER, vsSrc], [gl.FRAGMENT_SHADER, fsSrc]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, src);
      gl.compileShader(s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
      gl.attachShader(p, s);
    }
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    return p;
  }

  // Bring GPU buffers in line with the store; a few chunks per frame so a big update can't stall.
  _sync() {
    const gl = this.gl;
    for (const ch of this.store.removed) {
      const g = this.gpu.get(ch.key);
      if (g && !this.store.chunks.has(ch.key)) {
        gl.deleteBuffer(g.buf);
        gl.deleteVertexArray(g.vao);
        this.gpu.delete(ch.key);
      }
    }
    this.store.removed = [];
    let budget = this.rebuildsPerFrame;
    for (const ch of this.store.chunks.values()) {
      if (!ch.dirty || budget <= 0) continue;
      let g = this.gpu.get(ch.key);
      if (!g) {
        g = { vao: gl.createVertexArray(), buf: gl.createBuffer(), count: 0 };
        gl.bindVertexArray(g.vao);
        gl.bindBuffer(gl.ARRAY_BUFFER, g.buf);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 0, 0);
        this.gpu.set(ch.key, g);
      }
      gl.bindBuffer(gl.ARRAY_BUFFER, g.buf);
      gl.bufferData(gl.ARRAY_BUFFER, MapStore.joined(ch), gl.STATIC_DRAW);
      g.count = ch.triangles * 3;
      ch.dirty = false;
      budget--;
    }
    gl.bindVertexArray(null);
  }

  // Nearest chunks first (to the head, in the reference space) until the triangle budget is spent.
  _pick(model, head) {
    const list = [];
    for (const ch of this.store.chunks.values()) {
      const g = this.gpu.get(ch.key);
      if (!g || !g.count) continue;
      const c = MapMath.apply(model, ch.center);
      const d = Math.hypot(c[0] - head[0], c[1] - head[1], c[2] - head[2]);
      list.push([d, g]);
    }
    list.sort((a, b) => a[0] - b[0]);
    const out = [];
    let tris = 0;
    for (const [, g] of list) {
      if (tris + g.count / 3 > this.maxTriangles) break;
      out.push(g);
      tris += g.count / 3;
    }
    this.drawn = tris;
    return out;
  }

  /* Draw into the XR layer for every view. model: map -> reference space (MapMath.placement);
     head: [x, y, z] of the viewer in the reference space. */
  draw(layer, views, model, head, styleName, opacity = null) {
    const style = MESH_STYLES[styleName];
    const gl = this.gl;
    this._sync();
    if (!style) { this.drawn = 0; return; }
    const chunks = this._pick(model, head);
    if (!chunks.length) return;
    gl.useProgram(this.prog);
    gl.uniformMatrix4fv(this.u.uModel, false, model);
    // opacity overrides the fill's alpha; styles without a fill stay without one
    const fill = opacity !== null && style.fill[3] > 0 ? [...style.fill.slice(0, 3), opacity] : style.fill;
    gl.uniform4fv(this.u.uFill, fill);
    gl.uniform4fv(this.u.uEdge, style.edge);
    gl.uniform1f(this.u.uEdgePx, this.edgePx);
    gl.uniform2f(this.u.uFade, this.fade[0], this.fade[1]);
    gl.uniform2f(this.u.uEdgeFade, this.edgeFade[0], this.edgeFade[1]);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.DEPTH_TEST);
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    for (const view of views) {
      const vp = layer.getViewport(view);
      gl.viewport(vp.x, vp.y, vp.width, vp.height);
      gl.uniformMatrix4fv(this.u.uProj, false, view.projectionMatrix);
      gl.uniformMatrix4fv(this.u.uView, false, view.transform.inverse.matrix);
      const e = view.transform.position;
      gl.uniform3f(this.u.uEye, e.x, e.y, e.z);
      // pass 1: depth only
      gl.disable(gl.BLEND);
      gl.colorMask(false, false, false, false);
      gl.depthMask(true);
      gl.depthFunc(gl.LESS);
      for (const g of chunks) { gl.bindVertexArray(g.vao); gl.drawArrays(gl.TRIANGLES, 0, g.count); }
      // pass 2: colour, nearest surface only, blended over video and passthrough
      gl.colorMask(true, true, true, true);
      gl.depthMask(false);
      gl.depthFunc(gl.LEQUAL);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
      for (const g of chunks) { gl.bindVertexArray(g.vao); gl.drawArrays(gl.TRIANGLES, 0, g.count); }
    }
    gl.bindVertexArray(null);
    gl.depthMask(true);
    gl.depthFunc(gl.LESS);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
  }
}

if (typeof module !== "undefined") module.exports = { MeshRenderer, MESH_STYLES, MESH_STYLE_ORDER };
