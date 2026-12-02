# Where this copy came from

`tools/neck_hub` is a copy of the neck hub (`neck_server`) and the Quest page from
`G1_teleoperation_desktop`, branch `neck`, commit `9a9fd83` (2026-11-12, "improved servo latency").
Copied 2026-11-28. All further changes are made here, in this experimental repo; the desktop repo
is not touched. Bringing changes back is a separate, later merge.

## File mapping

| Upstream (`origin/neck`) | Here |
|---|---|
| `neck/pc/neck_server/` | `neck_server/` |
| `neck/pc/config.yaml`, `requirements.txt` | same names |
| `neck/pc/tests/`, `neck/pc/tools/fake_robot.py` | `tests/`, `tools/fake_robot.py` |
| `neck/quest/web/` | `web/` |
| `docs/neck/constants.json`, `protocol.md`, `HANDOFF.md` | `protocol/` |
| `neck/README.md` | `README.md` |
| `neck/pc/run.sh` (own venv) | not copied: `compose_neck_hub.yaml` at the repo root |
| `neck/pc/certs/` (generated) | not copied: `~/.local/share/g1-neck-hub/certs` (`NECK_STATE_DIR`) |

## Differences at copy time

The copy was taken from a working scratch copy, not straight from `origin/neck`. Everything that
differed from `origin/neck` at copy time is below, in full.

1. **AR passthrough** (`web/index.html`, `main.js`, `stereo_renderer.js`, `style.css`): the page
   enters `immersive-ar` instead of `immersive-vr`, clears to transparent so the room shows around the
   picture, and B / Y cycles the video between corner, center and full.
2. **Network interface** (`config.yaml`): `enp6s0` (this PC) instead of `enp12s0`.
3. **Paths for the new layout** (made while copying): `config.py` resolves `constants` and
   `quest_web` relative to `tools/neck_hub`, and writable files (certificate, `view.json`) go to
   `NECK_STATE_DIR` when set; `config.yaml`, docstrings and test headers name the new paths.

Later changes (the map channel, the mesh renderer) are in this repo's git history.

## Diff: origin/neck → scratch copy (items 1 and 2)

```diff
--- origin/neck:neck/pc/config.yaml
+++ copy:neck/pc/config.yaml
@@ -4,7 +4,7 @@
 
 # The PC's link to the lab router. Its address goes into the Quest URL and
 # the certificate.
-interface: enp12s0
+interface: enp6s0
 
 # Shared protocol constants and the Quest page, relative to the repo root.
 constants: docs/neck/constants.json
--- origin/neck:neck/quest/web/index.html
+++ copy:neck/quest/web/index.html
@@ -16,12 +16,14 @@
     <li id="chk-armed"><span class="dot"></span><span class="what">Neck</span><span class="detail">not armed</span></li>
   </ul>
 
-  <button id="btn-vr" disabled>Enter VR</button>
+  <button id="btn-ar" disabled>Enter AR</button>
   <p class="hint" id="hint">Checking this headset…</p>
 
   <video id="video" autoplay playsinline muted></video>
-  <p class="hint">In VR: press <strong>A</strong> or <strong>X</strong> while looking straight
-     ahead to recenter. The neck only follows your head after it is armed on the PC.</p>
+  <p class="hint">In AR you see the room, with the robot's view as a small window at the top
+     right. Press <strong>A</strong> or <strong>X</strong> while looking straight ahead to
+     recenter; <strong>B</strong> or <strong>Y</strong> cycles the view: corner → center → full.
+     The neck only follows your head after it is armed on the PC.</p>
   <p class="hint">If the 3D looks off: <strong>hold the grip</strong> and push the
      <strong>thumbstick</strong> left/right to change the eye spacing, up/down to line the
      eyes up vertically. Your setting is saved on the PC.</p>
--- origin/neck:neck/quest/web/main.js
+++ copy:neck/quest/web/main.js
@@ -1,17 +1,21 @@
 /* G1 Neck — Quest page. Served by neck_server on the PC (https, port 8443).
 
-   idle -> connecting -> ready -> in VR
+   idle -> connecting -> ready -> in AR (passthrough: the room stays visible
+   around the robot's picture)
    * signaling over wss /signal: hello (role quest), then the PC offers
    * the PC sends one side-by-side stereo video track and creates the
      `pose` and `ctrl` data channels
-   * in VR: one 32-byte head-pose packet per XR frame on `pose`, a heartbeat
-     at 10 Hz on `ctrl`. Heartbeats stop the moment VR ends or the headset
+   * in AR: one 32-byte head-pose packet per XR frame on `pose`, a heartbeat
+     at 10 Hz on `ctrl`. Heartbeats stop the moment AR ends or the headset
      is taken off, and the PC disarms the neck.
    * the PC also sends, on `ctrl`: `video` (the stereo geometry of the
      current video mode), `view` (comfort settings) and `cam` (where the
      camera points, 20 Hz), which the renderer uses to draw the picture.
    * hold a controller's grip and push its thumbstick: left/right = eye
      spacing, up/down = vertical alignment. Saved on the PC.
+   * B or Y: cycle the video between corner (small, top right of your view,
+     follows your head), center (true size, middle 2/3, where the camera
+     points) and full (true size, the whole picture).
 
    This page never arms anything: arming is decided on the PC. */
 
@@ -26,8 +30,19 @@
   seq: 0, hbTimer: null, btnDown: false, armedChanged: 0,
   geo: null, view: null, camRx: 0, lastT: 0,
   toast: null, toastUntil: 0, adjustSentAt: 0, adjustPending: null,
+  sizeDown: false, mode: "corner",
 };
 
+// Video modes in AR, cycled with B / Y.
+const MODES = {
+  corner: { crop: 1, scale: 0.22, label: "Video: corner" },
+  center: { crop: 2 / 3, scale: 1, label: "Video: center" },
+  full: { crop: 1, scale: 1, label: "Video: full" },
+};
+const MODE_ORDER = ["corner", "center", "full"];
+// Corner mode: picture centre this far right and up of where you look.
+const CORNER_RIGHT_DEG = 28, CORNER_UP_DEG = 18;
+
 // ------------------------------------------------- where the camera points
 // [quest clock ms, yaw, pitch], yaw already includes the recenter offset
 const CAM = [];
@@ -133,7 +148,7 @@
     try { e.receiver.jitterBufferTarget = 0; } catch { /* older browsers */ }
     try { e.receiver.playoutDelayHint = 0; } catch { /* older browsers */ }
     video.srcObject = e.streams[0] || new MediaStream([e.track]);
-    video.play().catch(() => { /* starts on the Enter VR tap */ });
+    video.play().catch(() => { /* starts on the Enter AR tap */ });
   };
   pc.ondatachannel = (e) => {
     const ch = e.channel;
@@ -192,7 +207,7 @@
   check("chk-video", "ok", `${video.videoWidth}×${video.videoHeight}`);
 });
 
-// -------------------------------------------------------------------- VR
+// -------------------------------------------------------------------- AR
 
 function sendPose(q) {
   if (!S.pose || S.pose.readyState !== "open") return;
@@ -209,6 +224,24 @@
   S.pose.send(buf);
 }
 
+/* B (right controller) or Y (left): gamepad button 5 on Quest controllers */
+function sizePressed(session) {
+  let down = false;
+  for (const src of session.inputSources) {
+    const b = src.gamepad && src.gamepad.buttons;
+    if (b && b[5] && b[5].pressed) down = true;
+  }
+  const edge = down && !S.sizeDown;
+  S.sizeDown = down;
+  return edge;
+}
+
+function setMode(name) {
+  const md = MODES[name];
+  S.renderer.crop = md.crop;
+  S.renderer.scale = md.scale;
+}
+
 function recenterPressed(session) {
   // A (right controller) or X (left): gamepad button 4 on Quest controllers
   let down = false;
@@ -271,9 +304,18 @@
   if (!pose) return;
   sendPose(pose.transform.orientation);
   if (recenterPressed(session)) ctrlSend({ t: "recenter" });
+  if (sizePressed(session)) {
+    S.mode = MODE_ORDER[(MODE_ORDER.indexOf(S.mode) + 1) % MODE_ORDER.length];
+    setMode(S.mode);
+    toast(MODES[S.mode].label);
+  }
   adjustView(session, dt);
   S.renderer.setHud(...hud());
-  const base = cameraRotation() || M3.fromMat4(pose.transform.matrix);
+  const head = M3.fromMat4(pose.transform.matrix);
+  const rad = Math.PI / 180;
+  const base = S.mode === "corner"
+    ? M3.mul(head, M3.mul(M3.rotY(-CORNER_RIGHT_DEG * rad), M3.rotX(CORNER_UP_DEG * rad)))
+    : cameraRotation() || head;
   S.renderer.draw(session.renderState.baseLayer, pose.views, base);
 }
 
@@ -283,20 +325,21 @@
   }
 }
 
-async function enterVR() {
+async function enterAR() {
   if (S.session) return;
   video.play().catch(() => {});
   try {
-    const session = await navigator.xr.requestSession("immersive-vr");
+    const session = await navigator.xr.requestSession("immersive-ar");
     const canvas = $("xr-canvas");
     if (!S.gl) {
-      S.gl = canvas.getContext("webgl2", { xrCompatible: true, alpha: false, antialias: false });
+      S.gl = canvas.getContext("webgl2", { xrCompatible: true, alpha: true, antialias: false });
       S.renderer = new StereoRenderer(S.gl, video);
+      setMode(S.mode);
     }
     if (S.geo) S.renderer.setGeometry(S.geo);
     if (S.view) S.renderer.setView(S.view);
     await S.gl.makeXRCompatible();
-    session.updateRenderState({ baseLayer: new XRWebGLLayer(session, S.gl) });
+    session.updateRenderState({ baseLayer: new XRWebGLLayer(session, S.gl, { alpha: true }) });
     S.refSpace = await session.requestReferenceSpace("local");
     S.session = session;
     S.lastT = 0;
@@ -311,12 +354,12 @@
     session.addEventListener("end", () => {
       clearInterval(S.hbTimer);
       S.session = null;
-      $("btn-vr").textContent = "Enter VR";
+      $("btn-ar").textContent = "Enter AR";
     });
-    $("btn-vr").textContent = "In VR…";
+    $("btn-ar").textContent = "In AR…";
     session.requestAnimationFrame(onXRFrame);
   } catch (e) {
-    $("hint").textContent = `Could not start VR: ${e.message || e}`;
+    $("hint").textContent = `Could not start AR: ${e.message || e}`;
   }
 }
 
@@ -325,14 +368,14 @@
 async function start() {
   S.constants = await (await fetch("constants.json")).json();
   connect();
-  const btn = $("btn-vr");
-  btn.onclick = enterVR;
-  const ok = navigator.xr && await navigator.xr.isSessionSupported("immersive-vr").catch(() => false);
+  const btn = $("btn-ar");
+  btn.onclick = enterAR;
+  const ok = navigator.xr && await navigator.xr.isSessionSupported("immersive-ar").catch(() => false);
   if (ok) {
     btn.disabled = false;
-    $("hint").textContent = "Put the headset on, tap Enter VR, look straight ahead and press A or X.";
+    $("hint").textContent = "Put the headset on, tap Enter AR, look straight ahead and press A or X.";
   } else {
-    $("hint").textContent = "This browser has no VR. The link and video checks above still work " +
+    $("hint").textContent = "This browser has no AR (passthrough). The link and video checks above still work " +
                             "here; open this page in the Quest Browser to drive the neck.";
   }
 }
--- origin/neck:neck/quest/web/stereo_renderer.js
+++ copy:neck/quest/web/stereo_renderer.js
@@ -18,6 +18,10 @@
      neck's reported angle, matched in time to the video), not glued to your
      face. While the neck catches up with a head turn, or sits at its limit,
      the world in the picture stays still instead of swinging with your head.
+   * AR: everything not covered by the picture is left transparent, so the
+     headset's passthrough (the real room) shows around it. `crop` < 1 shows
+     only the middle of the picture; `scale` < 1 shrinks it (corner mode, no
+     longer true size). Both 1 = the whole picture at true size.
    * Per-person comfort: eye spacing (convergence), vertical nudge, zoom,
      plus swap / 2D for diagnosis. See neck_server/view.py.
 
@@ -140,6 +144,8 @@
     this.hudCanvas.height = 96;
     this.hudText = null;
     this.hasVideo = false;
+    this.crop = 1;                         // share of the picture shown per axis
+    this.scale = 1;                        // picture size: 1 = true size
   }
 
   _program(vsSrc, fsSrc) {
@@ -229,7 +235,7 @@
     gl.bindFramebuffer(gl.FRAMEBUFFER, layer.framebuffer);
     gl.disable(gl.DEPTH_TEST);
     gl.disable(gl.CULL_FACE);
-    gl.clearColor(0.03, 0.04, 0.06, 1);
+    gl.clearColor(0, 0, 0, 0);             // transparent: passthrough shows through
     gl.clear(gl.COLOR_BUFFER_BIT);
     gl.bindVertexArray(this.vao);
     gl.activeTexture(gl.TEXTURE0);
@@ -242,8 +248,11 @@
       gl.useProgram(this.prog);
       gl.uniform1i(this.u.uTex, 0);
       gl.bindTexture(gl.TEXTURE_2D, this.videoTex);
-      gl.uniform4f(this.u.uExt, ...cur.ext);
-      gl.uniform1f(this.u.uZoom, vw.zoom);
+      // crop: keep the middle of the window, same size per degree
+      const [x0, x1, y0, y1] = cur.ext, c = this.crop;
+      const mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
+      gl.uniform4f(this.u.uExt, mx + (x0 - mx) * c, mx + (x1 - mx) * c, my + (y0 - my) * c, my + (y1 - my) * c);
+      gl.uniform1f(this.u.uZoom, vw.zoom * this.scale);
       gl.uniform2f(this.u.uSize, cur.size[0], cur.size[1]);
       for (const view of views) {
         const eye = view.eye === "right" ? "right" : "left";
--- origin/neck:neck/quest/web/style.css
+++ copy:neck/quest/web/style.css
@@ -19,9 +19,9 @@
 .what { font-weight: 600; }
 .detail { margin-left: auto; color: var(--muted); font-size: 16px; text-align: right; }
 
-#btn-vr { font-size: 30px; font-weight: 700; padding: 26px; border: none; border-radius: 18px;
+#btn-ar { font-size: 30px; font-weight: 700; padding: 26px; border: none; border-radius: 18px;
           background: var(--accent); color: #06121f; cursor: pointer; }
-#btn-vr:disabled { background: #2a3240; color: var(--muted); cursor: default; }
+#btn-ar:disabled { background: #2a3240; color: var(--muted); cursor: default; }
 
 .hint { margin: 0; color: var(--muted); font-size: 15px; line-height: 1.5; }
 .hint strong { color: var(--text); }
```
