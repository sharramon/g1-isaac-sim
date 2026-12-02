/* Stereo renderer: one side-by-side video frame, left half to the left eye
   and right half to the right eye.

   What makes it comfortable (each one was a cause of motion sickness):

   * True size. Each eye's picture covers exactly the camera's field of
     view, so turning your head moves the picture as far as the world moves.
     The numbers come from the robot's factory calibration (the PC sends them
     as the `video` message), not a guess.
   * Lens correction and eye alignment ("rectify"). The camera's two lenses
     distort a little, their optical centers are not at the image centers,
     and the two cameras are rotated very slightly against each other: raw,
     the eyes disagree by ~0.8 degrees vertically, which the brain fuses only
     with strain. The shader undoes all of that per pixel, so a point straight
     ahead sits in the same row in both eyes. (The maths is checked on the PC
     against OpenCV: tools/neck_hub/neck_server/stereo.py.)
   * Placement. The picture is drawn where the camera actually points (the
     neck's reported angle, matched in time to the video), not glued to your
     face. While the neck catches up with a head turn, or sits at its limit,
     the world in the picture stays still instead of swinging with your head.
   * AR: everything not covered by the picture is left transparent, so the
     headset's passthrough (the real room) shows around it. `crop` < 1 shows
     only the middle of the picture; `scale` < 1 shrinks it (corner mode, no
     longer true size). Both 1 = the whole picture at true size.
   * Per-person comfort: eye spacing (convergence), vertical nudge, zoom,
     plus swap / 2D for diagnosis. See neck_server/view.py.

   Coordinates: a "ray" (x, y) is the direction (x, y, 1) in camera
   convention (x right, y down, z forward). 3x3 matrices here are column-major
   (as WebGL wants); the PC sends M row-major. */

// Per-eye field of view by eye width, for when the PC has not described the
// video (yet). From this ZED Mini's calibration; see stereo.py FALLBACK_FOV.
const FALLBACK_FOV = { 1280: 79.4, 960: 79.4, 672: 82.1, 1920: 63.8, 2208: 71.2 };

const VIEW_DEFAULTS = {
  placement: "camera", rectify: true, sync_ms: 60, spacing_deg: 0,
  vertical_deg: 0, zoom: 1, swap: false, mono: false,
};

const M3 = {
  ident: () => [1, 0, 0, 0, 1, 0, 0, 0, 1],
  mul(a, b) {
    const o = new Array(9);
    for (let c = 0; c < 3; c++) {
      for (let r = 0; r < 3; r++) {
        o[c * 3 + r] = a[r] * b[c * 3] + a[3 + r] * b[c * 3 + 1] + a[6 + r] * b[c * 3 + 2];
      }
    }
    return o;
  },
  // positive = look up (turns -Z toward +Y)
  rotX(t) { const c = Math.cos(t), s = Math.sin(t); return [1, 0, 0, 0, c, s, 0, -s, c]; },
  // positive = look left (turns -Z toward -X)
  rotY(t) { const c = Math.cos(t), s = Math.sin(t); return [c, 0, -s, 0, 1, 0, s, 0, c]; },
  fromMat4: (m) => [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]],
  fromRowMajor: (m) => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]],
};

/* No calibration: each eye a centered pinhole of the given field of view. */
function plainGeometry(W, H, hfovDeg) {
  const w = Math.floor(W / 2), h = H;
  const tx = Math.tan((hfovDeg * Math.PI) / 360);
  const f = (w / 2) / tx, ty = (h / 2) / f;
  const eye = (x0) => ({ x0, M: [1, 0, 0, 0, 1, 0, 0, 0, 1], K: [f, f, w / 2 - 0.5, h / 2 - 0.5], D: [0, 0, 0, 0] });
  return { ext: [-tx, tx, -ty, ty], left: eye(0), right: eye(w), eye: [w, h], size: [W, H] };
}

class StereoRenderer {
  constructor(gl, video) {
    this.gl = gl;
    this.video = video;
    this.geo = null;                       // the PC's `video` message
    this.view = { ...VIEW_DEFAULTS };      // the PC's `view` message

    // ---- the picture: a window of rectified rays, drawn per eye
    this.prog = this._program(`#version 300 es
      in vec2 aPos;                   // 0..1 across the window
      uniform mat4 uProj;
      uniform mat3 uRot;              // window -> this eye's view space
      uniform vec4 uExt;              // x left, x right, y top, y bottom (ray units, y down)
      uniform float uZoom;
      out vec2 vRay;
      void main() {
        vec2 r = vec2(mix(uExt.x, uExt.y, aPos.x), mix(uExt.w, uExt.z, aPos.y));
        vRay = r;
        vec3 p = uRot * vec3(r.x * uZoom, -r.y * uZoom, -1.0);
        gl_Position = uProj * vec4(p, 1.0);
      }`, `#version 300 es
      precision highp float;
      in vec2 vRay;
      uniform sampler2D uTex;
      uniform mat3 uM;                // rectified ray -> raw camera ray
      uniform vec4 uK;                // fx, fy, cx, cy (pixels of one eye)
      uniform vec4 uD;                // k1, k2, k3, k4
      uniform vec3 uImg;              // x0 of this eye in the frame, eye width, eye height
      uniform vec2 uSize;             // whole frame W, H
      out vec4 color;
      void main() {
        vec3 r = uM * vec3(vRay, 1.0);
        if (r.z <= 1e-4) discard;
        vec2 n = r.xy / r.z;
        float r2 = dot(n, n);
        float k = (1.0 + r2 * (uD.x + r2 * (uD.y + r2 * uD.z))) / (1.0 + uD.w * r2);
        vec2 px = n * k * uK.xy + uK.zw;
        if (px.x < -0.5 || px.y < -0.5 || px.x > uImg.y - 0.5 || px.y > uImg.z - 0.5) discard;
        px = clamp(px, vec2(0.0), uImg.yz - 1.0);   // never sample the other eye's half
        color = texture(uTex, vec2((uImg.x + px.x + 0.5) / uSize.x, 1.0 - (px.y + 0.5) / uSize.y));
      }`);
    this.u = this._uniforms(this.prog, ["uProj", "uRot", "uExt", "uZoom", "uTex", "uM", "uK", "uD", "uImg", "uSize"]);

    // ---- the status strip (HUD): a plain textured rectangle, head-locked
    this.hudProg = this._program(`#version 300 es
      in vec2 aPos;
      uniform mat4 uProj;
      uniform vec2 uCenter, uHalf;
      out vec2 vUv;
      void main() {
        vUv = aPos;
        gl_Position = uProj * vec4(uCenter + (aPos * 2.0 - 1.0) * uHalf, -1.0, 1.0);
      }`, `#version 300 es
      precision mediump float;
      in vec2 vUv;
      uniform sampler2D uTex;
      out vec4 color;
      void main() { color = texture(uTex, vUv); }`);
    this.hu = this._uniforms(this.hudProg, ["uProj", "uCenter", "uHalf", "uTex"]);

    this.vao = gl.createVertexArray();
    gl.bindVertexArray(this.vao);
    gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer());
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([0, 0, 1, 0, 0, 1, 1, 1]), gl.STATIC_DRAW);
    for (const p of [this.prog, this.hudProg]) {
      const loc = gl.getAttribLocation(p, "aPos");
      gl.enableVertexAttribArray(loc);
      gl.vertexAttribPointer(loc, 2, gl.FLOAT, false, 0, 0);
    }
    gl.bindVertexArray(null);

    this.videoTex = this._texture();
    this.hudTex = this._texture();
    this.hudCanvas = document.createElement("canvas");
    this.hudCanvas.width = 1024;
    this.hudCanvas.height = 150;
    this.hudText = null;
    this.hasVideo = false;
    this.crop = 1;                         // share of the picture shown per axis
    this.scale = 1;                        // picture size: 1 = true size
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
    // both programs read the quad from attribute 0
    gl.bindAttribLocation(p, 0, "aPos");
    gl.linkProgram(p);
    if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p));
    return p;
  }

  _uniforms(prog, names) {
    const u = {};
    for (const n of names) u[n] = this.gl.getUniformLocation(prog, n);
    return u;
  }

  _texture() {
    const gl = this.gl;
    const t = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, t);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    return t;
  }

  setGeometry(g) { this.geo = g; }

  setView(v) {
    for (const k of Object.keys(VIEW_DEFAULTS)) if (k in v) this.view[k] = v[k];
  }

  /* The window + per-eye lens model for the frame on screen now. */
  _current() {
    const W = this.video.videoWidth, H = this.video.videoHeight;
    const g = this.geo;
    if (g && g.size[0] === W && g.size[1] === H) {
      const set = this.view.rectify && g.rect ? g.rect : g.plain;
      return { ...set, eye: g.eye, size: g.size };
    }
    // the video changed size before the PC described it (or never did)
    return plainGeometry(W, H, FALLBACK_FOV[Math.floor(W / 2)] || 79.4);
  }

  /* text = null hides the strip. level: "ok" | "warn" | "fail". */
  /* text: the status line (null = none); sub: a smaller grey line under it (stats). */
  setHud(text, level, sub = null) {
    const key = text === null && sub === null ? null : `${level}|${text}|${sub}`;
    if (key === this.hudText) return;
    this.hudText = key;
    if (key === null) return;
    const c = this.hudCanvas, g = c.getContext("2d");
    g.clearRect(0, 0, c.width, c.height);
    g.fillStyle = "rgba(10, 14, 20, 0.82)";
    g.fillRect(0, 0, c.width, c.height);
    g.textAlign = "center";
    g.textBaseline = "middle";
    if (text !== null) {
      g.fillStyle = { ok: "#3ddc84", warn: "#f5b942", fail: "#ff5d5d" }[level] || "#e8edf4";
      g.font = "bold 46px system-ui, sans-serif";
      g.fillText(text, c.width / 2, 52);
    }
    if (sub !== null) {
      g.fillStyle = "#c3ccd6";
      g.font = "34px system-ui, sans-serif";
      g.fillText(sub, c.width / 2, 116);
    }
    const gl = this.gl;
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);
    gl.bindTexture(gl.TEXTURE_2D, this.hudTex);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, c);
  }

  /* Draw one XR frame. base = 3x3 rotation (column-major) of the picture's
     straight-ahead in the reference space: the camera's direction, or the
     head's own (head-locked). between() draws anything that belongs over the
     picture but under the status strip (the map). */
  draw(layer, views, base, between) {
    const gl = this.gl, v = this.video;
    if (v.readyState >= 2 && v.videoWidth > 0) {
      gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);
      gl.bindTexture(gl.TEXTURE_2D, this.videoTex);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, v);
      this.hasVideo = true;
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.CULL_FACE);
    gl.clearColor(0, 0, 0, 0);             // transparent: passthrough shows through
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.bindVertexArray(this.vao);
    gl.activeTexture(gl.TEXTURE0);

    const vw = this.view;
    const rad = Math.PI / 180;
    if (this.hasVideo) {
      const cur = this._current();
      gl.disable(gl.BLEND);
      gl.useProgram(this.prog);
      gl.uniform1i(this.u.uTex, 0);
      gl.bindTexture(gl.TEXTURE_2D, this.videoTex);
      // crop: keep the middle of the window, same size per degree
      const [x0, x1, y0, y1] = cur.ext, c = this.crop;
      const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
      gl.uniform4f(this.u.uExt, mx + (x0 - mx) * c, mx + (x1 - mx) * c, my + (y0 - my) * c, my + (y1 - my) * c);
      gl.uniform1f(this.u.uZoom, vw.zoom * this.scale);
      gl.uniform2f(this.u.uSize, cur.size[0], cur.size[1]);
      for (const view of views) {
        const eye = view.eye === "right" ? "right" : "left";
        let src = vw.mono ? "left" : eye;
        if (vw.swap && !vw.mono) src = src === "left" ? "right" : "left";
        const e = cur[src];
        // eye spacing: + moves the pictures apart; vertical: + moves the right one up
        const sgn = eye === "left" ? 1 : -1;
        const tweak = M3.mul(M3.rotY(sgn * vw.spacing_deg * rad / 2),
                             M3.rotX(-sgn * vw.vertical_deg * rad / 2));
        const rot = M3.mul(M3.mul(M3.fromMat4(view.transform.inverse.matrix), base), tweak);
        const vp = layer.getViewport(view);
        gl.viewport(vp.x, vp.y, vp.width, vp.height);
        gl.uniformMatrix4fv(this.u.uProj, false, view.projectionMatrix);
        gl.uniformMatrix3fv(this.u.uRot, false, rot);
        gl.uniformMatrix3fv(this.u.uM, false, M3.fromRowMajor(e.M));
        gl.uniform4f(this.u.uK, ...e.K);
        gl.uniform4f(this.u.uD, ...e.D);
        gl.uniform3f(this.u.uImg, e.x0, cur.eye[0], cur.eye[1]);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
    }
    if (between) {
      between();
      gl.bindVertexArray(this.vao);
      gl.activeTexture(gl.TEXTURE0);
    }
    if (this.hudText !== null) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.useProgram(this.hudProg);
      gl.uniform1i(this.hu.uTex, 0);
      gl.bindTexture(gl.TEXTURE_2D, this.hudTex);
      gl.uniform2f(this.hu.uCenter, 0, -0.30);
      gl.uniform2f(this.hu.uHalf, 0.34, 0.05);
      for (const view of views) {
        const vp = layer.getViewport(view);
        gl.viewport(vp.x, vp.y, vp.width, vp.height);
        gl.uniformMatrix4fv(this.hu.uProj, false, view.projectionMatrix);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
    }
    gl.bindVertexArray(null);
  }
}
