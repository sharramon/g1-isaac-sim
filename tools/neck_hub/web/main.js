/* G1 Neck — Quest page. Served by neck_server on the PC (https, port 8443).

   idle -> connecting -> ready -> in AR (passthrough: the room stays visible
   around the robot's picture)
   * signaling over wss /signal: hello (role quest), then the PC offers
   * the PC sends one side-by-side stereo video track and creates the
     `pose` and `ctrl` data channels
   * in AR: one 32-byte head-pose packet per XR frame on `pose`, a heartbeat
     at 10 Hz on `ctrl`. Heartbeats stop the moment AR ends or the headset
     is taken off, and the PC disarms the neck.
   * the PC also sends, on `ctrl`: `video` (the stereo geometry of the
     current video mode), `view` (comfort settings) and `cam` (where the
     camera points, 20 Hz), which the renderer uses to draw the picture.
   * hold a controller's grip and push its thumbstick: left/right = eye
     spacing, up/down = vertical alignment. Saved on the PC.
   * B or Y: cycle the video between corner (small, top right of your view,
     follows your head), center (middle 2/3, where the camera points) and
     full (the whole picture).
   * right thumbstick up/down (no grip): make the video bigger / smaller, on top
     of the mode's own size. Kept until the page reloads.
   * left thumbstick up/down (no grip): map fill opacity, 5% to 100%.
     Start value from ?alpha= (0-1, default 0.28). Kept until the page reloads.
   * the map: the PC also creates `map` (mesh blocks, reliable) and
     `map_pose` (the robot's pose, lossy) when the robot sends a map. The map
     is drawn life-size around you: the robot stands where you stood at the
     last A / X press, facing where you faced, on your real floor. Click a
     thumbstick to cycle it: fill + edges, edges only, off.
   * ?map=snapshot loads map_snapshot.bin from the PC instead (no robot
     needed); ?maxtris= and ?fade= tune the cost (defaults 300000, no fade).

   This page never arms anything: arming is decided on the PC. */

const $ = (id) => document.getElementById(id);
const video = $("video");
const clockMs = () => performance.timeOrigin + performance.now();

const S = {
  constants: null, ws: null, pc: null, pose: null, ctrl: null,
  linked: false, armed: false, rttSeen: 0,
  session: null, refSpace: null, renderer: null, gl: null,
  seq: 0, hbTimer: null, btnDown: false, armedChanged: 0,
  geo: null, view: null, camRx: 0, lastT: 0,
  toast: null, toastUntil: 0, adjustSentAt: 0, adjustPending: null,
  sizeDown: false, mode: "corner",
  map: new MapStore(), mesh: null, robotPose: null, anchor: null, anchorWanted: true,
  mapStyle: "fill", stickDown: false, yOffset: 0, fps: 0, mapRx: 0,
  zoom: 1, mapOpacity: 0.28,
};

const PARAMS = new URLSearchParams(location.search);
const ALPHA_PARAM = Number(PARAMS.get("alpha"));
if (ALPHA_PARAM > 0 && ALPHA_PARAM <= 1) S.mapOpacity = ALPHA_PARAM;
// Height of the map's floor in the map frame (the sim's floor is at z = 0).
const MAP_FLOOR_Z = 0;
// With a "local" reference space (no floor), assume the eyes are this high.
const EYE_HEIGHT_FALLBACK = 1.6;

// Video modes in AR, cycled with B / Y.
const MODES = {
  corner: { crop: 1, scale: 0.22, label: "Video: corner" },
  center: { crop: 2 / 3, scale: 1, label: "Video: center" },
  full: { crop: 1, scale: 1, label: "Video: full" },
};
const MODE_ORDER = ["corner", "center", "full"];
// Corner mode: picture centre this far right and up of where you look.
const CORNER_RIGHT_DEG = 10, CORNER_UP_DEG = 6;

// ------------------------------------------------- where the camera points
// [quest clock ms, yaw, pitch], yaw already includes the recenter offset
const CAM = [];
const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

function onCam(m) {
  if (typeof m.yaw !== "number" || typeof m.pitch !== "number") return;
  const t = typeof m.ts === "number" ? m.ts : clockMs();
  if (CAM.length && t <= CAM[CAM.length - 1][0]) return;
  CAM.push([t, m.yaw, m.pitch]);
  if (CAM.length > 80) CAM.shift();
  S.camRx = performance.now();
}

/* The camera's direction at time t (Quest clock): interpolated between
   reports, extrapolated at most 50 ms past the newest. */
function camAt(t) {
  const n = CAM.length;
  if (n === 0) return null;
  if (n === 1 || t <= CAM[0][0]) return [CAM[0][1], CAM[0][2]];
  let i = n - 1;
  let a, b, f;
  if (t >= CAM[i][0]) {
    a = CAM[i - 1]; b = CAM[i];
    f = 1 + Math.min(t - b[0], 50) / Math.max(b[0] - a[0], 1);
  } else {
    while (i > 0 && CAM[i - 1][0] > t) i--;
    a = CAM[i - 1]; b = CAM[i];
    f = (t - a[0]) / Math.max(b[0] - a[0], 1);
  }
  return [a[1] + wrapAngle(b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f];
}

/* The picture's straight-ahead: where the camera pointed when the frame on
   screen was taken. null = draw it head-locked instead. */
function cameraRotation() {
  const v = S.renderer.view;
  if (v.placement !== "camera" || performance.now() - S.camRx > 500) return null;
  const c = camAt(clockMs() - v.sync_ms);
  return c && M3.mul(M3.rotY(c[0]), M3.rotX(c[1]));
}

function toast(text, ms = 1500) {
  S.toast = text;
  S.toastUntil = performance.now() + ms;
}

function check(id, level, detail) {
  const li = $(id);
  li.className = level;
  li.querySelector(".detail").textContent = detail;
}

// ------------------------------------------------------------- signaling

function send(msg) {
  if (S.ws && S.ws.readyState === WebSocket.OPEN) S.ws.send(JSON.stringify(msg));
}

function teardown() {
  for (const ch of [S.pose, S.ctrl, S.mapCh, S.mapPoseCh]) { try { ch && ch.close(); } catch { /* already closed */ } }
  try { S.pc && S.pc.close(); } catch { /* already closed */ }
  S.pc = S.pose = S.ctrl = S.mapCh = S.mapPoseCh = null;
  S.linked = false;
  setArmed(false);
  video.srcObject = null;
  check("chk-video", "", "waiting");
}

function connect() {
  check("chk-link", "warn", "connecting…");
  const ws = new WebSocket(`wss://${location.host}${S.constants.signal_path}`);
  S.ws = ws;
  ws.onopen = () => send({ type: "hello", role: "quest", proto: S.constants.protocol_version });
  ws.onmessage = async (ev) => {
    const m = JSON.parse(ev.data);
    try {
      if (m.type === "offer") await onOffer(m.sdp);
      else if (m.type === "ice" && S.pc && m.candidate && m.candidate.candidate) {
        await S.pc.addIceCandidate(m.candidate);
      } else if (m.type === "error") check("chk-link", "fail", m.msg);
      else if (m.type === "bye") ws.close();
    } catch (e) {
      // the PC's SDP already lists its candidates; a repeated one is harmless
      if (m.type !== "ice") check("chk-link", "fail", String(e.message || e));
    }
  };
  ws.onclose = () => {
    if (S.ws !== ws) return;
    teardown();
    check("chk-link", "warn", "PC not answering — retrying…");
    setTimeout(connect, 2000);
  };
}

async function onOffer(sdp) {
  teardown();
  const pc = new RTCPeerConnection({ iceServers: [] });
  S.pc = pc;
  pc.onicecandidate = (e) => { if (e.candidate) send({ type: "ice", candidate: e.candidate.toJSON() }); };
  pc.ontrack = (e) => {
    // lowest delay the browser will give: this is a live view, not a movie
    try { e.receiver.jitterBufferTarget = 0; } catch { /* older browsers */ }
    try { e.receiver.playoutDelayHint = 0; } catch { /* older browsers */ }
    video.srcObject = e.streams[0] || new MediaStream([e.track]);
    video.play().catch(() => { /* starts on the Enter AR tap */ });
  };
  pc.ondatachannel = (e) => {
    const ch = e.channel;
    if (ch.label === S.constants.channels.pose) {
      ch.binaryType = "arraybuffer";
      S.pose = ch;
    } else if (ch.label === S.constants.channels.ctrl) {
      S.ctrl = ch;
      ch.onmessage = (ev) => onCtrl(JSON.parse(ev.data));
    } else if (ch.label === S.constants.channels.map || ch.label === S.constants.channels.map_pose) {
      ch.binaryType = "arraybuffer";
      if (ch.label === S.constants.channels.map) S.mapCh = ch; else S.mapPoseCh = ch;
      ch.onmessage = (ev) => onMap(ev.data);
    }
  };
  pc.onconnectionstatechange = () => {
    const st = pc.connectionState;
    S.linked = st === "connected";
    if (st === "connected") check("chk-link", "ok", "connected");
    else if (st === "failed" || st === "disconnected") {
      check("chk-link", "fail", "link lost");
      if (S.ws) S.ws.close();       // start over from signaling
    }
  };
  await pc.setRemoteDescription({ type: "offer", sdp });
  await pc.setLocalDescription(await pc.createAnswer());
  send({ type: "answer", sdp: pc.localDescription.sdp });
}

function ctrlSend(obj) {
  if (S.ctrl && S.ctrl.readyState === "open") S.ctrl.send(JSON.stringify(obj));
}

function onCtrl(m) {
  if (m.t === "ping") {
    ctrlSend({ t: "pong", id: m.id, ts: m.ts, quest_ts: clockMs() });
    S.rttSeen = performance.now();
  } else if (m.t === "armed") {
    setArmed(!!m.v);
  } else if (m.t === "cam") {
    onCam(m);
  } else if (m.t === "video") {
    const changed = S.geo && S.geo.label !== m.label;
    S.geo = m;
    if (S.renderer) S.renderer.setGeometry(m);
    if (changed && m.label) toast(`Video: ${m.label}`, 3000);
  } else if (m.t === "view") {
    S.view = m;
    if (S.renderer) S.renderer.setView(m);
  }
}

function setArmed(v) {
  if (v !== S.armed) S.armedChanged = performance.now();
  S.armed = v;
  check("chk-armed", v ? "ok" : "", v ? "ARMED — following your head" : "not armed");
}

video.addEventListener("playing", () => {
  check("chk-video", "ok", `${video.videoWidth}×${video.videoHeight}`);
});

// ------------------------------------------------------------------- map

function onMap(buf) {
  let recs;
  try { recs = decodeMap(buf); } catch (e) { console.warn("bad map message", e); return; }
  S.mapRx += buf.byteLength;
  const blocks = [];
  for (const r of recs) {
    if (r.kind === MAP.POSE) S.robotPose = r;
    else blocks.push(r);
  }
  if (blocks.length) S.map.apply(blocks);
}

async function loadSnapshot() {
  const r = await fetch("map_snapshot.bin");
  if (!r.ok) throw new Error(`map_snapshot.bin: HTTP ${r.status}`);
  onMap(await r.arrayBuffer());
  return `${S.map.blockCount} blocks, ${S.map.triangles} triangles`;
}

/* Where the robot stands in your room: your head's position and heading now. */
function setAnchor(pose) {
  const t = pose.transform;
  S.anchor = { x: t.position.x, z: t.position.z, h: MapMath.headingOf(t.orientation) };
}

/* Thumbstick click (gamepad button 3 on Quest controllers). */
function stickPressed(session) {
  let down = false;
  for (const src of session.inputSources) {
    const b = src.gamepad && src.gamepad.buttons;
    if (b && b[3] && b[3].pressed) down = true;
  }
  const edge = down && !S.stickDown;
  S.stickDown = down;
  return edge;
}

function mapSummary() {
  const st = MESH_STYLES[S.mapStyle];
  const k = (n) => `${Math.round(n / 1000)}k`;
  if (!st) return "Map: off";
  return `Map: ${st.label} · ${k(S.mesh ? S.mesh.drawn : 0)}/${k(S.map.triangles)} tris · ${Math.round(S.fps)} fps`;
}

function drawMap(layer, views, pose) {
  if (!S.mesh || !S.robotPose || !S.anchor) return;
  const model = MapMath.placement(S.robotPose, S.anchor, MAP_FLOOR_Z, S.yOffset);
  const p = pose.transform.position;
  S.mesh.draw(layer, views, model, [p.x, p.y, p.z], S.mapStyle, S.mapOpacity);
}

// -------------------------------------------------------------------- AR

function sendPose(q) {
  if (!S.pose || S.pose.readyState !== "open") return;
  const buf = new ArrayBuffer(S.constants.pose_quest_to_pc.size);
  const dv = new DataView(buf);
  S.seq = (S.seq + 1) >>> 0;
  dv.setUint32(0, S.seq, true);
  dv.setUint32(4, 0, true);                 // recenter goes on `ctrl` (reliable) instead
  dv.setFloat64(8, clockMs(), true);
  dv.setFloat32(16, q.x, true);
  dv.setFloat32(20, q.y, true);
  dv.setFloat32(24, q.z, true);
  dv.setFloat32(28, q.w, true);
  S.pose.send(buf);
}

/* B (right controller) or Y (left): gamepad button 5 on Quest controllers */
function sizePressed(session) {
  let down = false;
  for (const src of session.inputSources) {
    const b = src.gamepad && src.gamepad.buttons;
    if (b && b[5] && b[5].pressed) down = true;
  }
  const edge = down && !S.sizeDown;
  S.sizeDown = down;
  return edge;
}

function setMode(name) {
  const md = MODES[name];
  S.renderer.crop = md.crop;
  S.renderer.scale = md.scale * S.zoom;
}

function recenterPressed(session) {
  // A (right controller) or X (left): gamepad button 4 on Quest controllers
  let down = false;
  for (const src of session.inputSources) {
    const b = src.gamepad && src.gamepad.buttons;
    if (b && b[4] && b[4].pressed) down = true;
  }
  const edge = down && !S.btnDown;
  S.btnDown = down;
  return edge;
}

/* Grip + thumbstick: left/right = eye spacing, up/down = vertical alignment.
   Applied here at once, sent to the PC (which saves it) at most ~7 times a
   second. */
function adjustView(session, dt) {
  let dx = 0, dy = 0;
  for (const src of session.inputSources) {
    const gp = src.gamepad;
    if (!gp || !gp.buttons[1] || !gp.buttons[1].pressed) continue;
    const x = gp.axes[2] || 0, y = gp.axes[3] || 0;
    if (Math.abs(x) > 0.25) dx += x;
    if (Math.abs(y) > 0.25) dy -= y;           // stick pushed up = negative y
  }
  const now = performance.now();
  if (dx || dy) {
    const v = S.renderer.view;
    const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
    const set = {};
    if (dx) set.spacing_deg = Math.round(clamp(v.spacing_deg + dx * 0.5 * dt, -3, 3) * 1000) / 1000;
    if (dy) set.vertical_deg = Math.round(clamp(v.vertical_deg + dy * 0.25 * dt, -1.5, 1.5) * 1000) / 1000;
    S.renderer.setView(set);
    S.adjustPending = { ...(S.adjustPending || {}), ...set };
    const f = (x) => `${x >= 0 ? "+" : ""}${x.toFixed(2)}°`;
    toast(`Eye spacing ${f(S.renderer.view.spacing_deg)} · vertical ${f(S.renderer.view.vertical_deg)}`);
  }
  if (S.adjustPending && now - S.adjustSentAt > 150) {
    ctrlSend({ t: "view", set: S.adjustPending });
    S.adjustPending = null;
    S.adjustSentAt = now;
  }
}

/* Right thumbstick up/down without grip: video size, 1/8x to 2x of the mode's size. */
function zoomStick(session, dt) {
  let dy = 0;
  for (const src of session.inputSources) {
    const gp = src.gamepad;
    if (src.handedness !== "right" || !gp || (gp.buttons[1] && gp.buttons[1].pressed)) continue;
    const y = gp.axes[3] || 0;
    if (Math.abs(y) > 0.25) dy -= y;           // stick pushed up = negative y
  }
  if (!dy) return;
  S.zoom = Math.max(0.125, Math.min(2, S.zoom * Math.exp(dy * 0.8 * dt)));
  setMode(S.mode);
  toast(`Video size ×${(MODES[S.mode].scale * S.zoom).toFixed(2)}`);
}

/* Left thumbstick up/down without grip: map fill opacity, 0.05 to 1. */
function opacityStick(session, dt) {
  let dy = 0;
  for (const src of session.inputSources) {
    const gp = src.gamepad;
    if (src.handedness !== "left" || !gp || (gp.buttons[1] && gp.buttons[1].pressed)) continue;
    const y = gp.axes[3] || 0;
    if (Math.abs(y) > 0.25) dy -= y;           // stick pushed up = negative y
  }
  if (!dy) return;
  S.mapOpacity = Math.max(0.05, Math.min(1, S.mapOpacity + dy * 0.5 * dt));
  toast(`Map opacity ${Math.round(S.mapOpacity * 100)}%`);
}

/* Map triangles actually sent to the GPU this frame (per eye, per pass), refreshed twice a second. */
function statLine() {
  const now = performance.now();
  if (now - (S.statAt || 0) > 500) {
    const k = (n) => `${Math.round(n / 1000)}k`;
    const st = MESH_STYLES[S.mapStyle];
    S.stat = st ? `Map: ${k(S.mesh ? S.mesh.drawn : 0)} drawn of ${k(S.map.triangles)} tris · ${Math.round(S.fps)} fps`
                : `Map off · ${Math.round(S.fps)} fps`;
    S.statAt = now;
  }
  return S.stat;
}

function hud() {
  const now = performance.now();
  if (!S.linked) return ["PC link lost", "fail"];
  if (S.toast && now < S.toastUntil) return [S.toast, "ok"];
  if (!S.renderer.hasVideo) return ["Waiting for robot video", "warn"];
  if (!S.armed) return ["Not armed — A / X to recenter, then Arm on the PC", "warn"];
  if (now - S.armedChanged < 2500) return ["ARMED", "ok"];
  return [null, "ok"];
}

function onXRFrame(t, frame) {
  const session = frame.session;
  session.requestAnimationFrame(onXRFrame);
  const dt = S.lastT ? Math.min((t - S.lastT) / 1000, 0.1) : 0;
  S.lastT = t;
  const pose = frame.getViewerPose(S.refSpace);
  if (!pose) return;
  if (dt > 0) S.fps = S.fps ? S.fps * 0.95 + 0.05 / dt : 1 / dt;
  sendPose(pose.transform.orientation);
  if (recenterPressed(session)) {
    ctrlSend({ t: "recenter" });
    S.anchorWanted = true;
  }
  if (S.anchorWanted) {
    setAnchor(pose);
    S.anchorWanted = false;
  }
  if (stickPressed(session)) {
    S.mapStyle = MESH_STYLE_ORDER[(MESH_STYLE_ORDER.indexOf(S.mapStyle) + 1) % MESH_STYLE_ORDER.length];
    toast(mapSummary(), 2500);
  }
  if (sizePressed(session)) {
    S.mode = MODE_ORDER[(MODE_ORDER.indexOf(S.mode) + 1) % MODE_ORDER.length];
    setMode(S.mode);
    toast(`${MODES[S.mode].label} · size ×${(MODES[S.mode].scale * S.zoom).toFixed(2)}`);
  }
  adjustView(session, dt);
  zoomStick(session, dt);
  opacityStick(session, dt);
  S.renderer.setHud(...hud(), statLine());
  const head = M3.fromMat4(pose.transform.matrix);
  const rad = Math.PI / 180;
  const base = S.mode === "corner"
    ? M3.mul(head, M3.mul(M3.rotY(-CORNER_RIGHT_DEG * rad), M3.rotX(CORNER_UP_DEG * rad)))
    : cameraRotation() || head;
  const layer = session.renderState.baseLayer;
  S.renderer.draw(layer, pose.views, base, () => drawMap(layer, pose.views, pose));
}

function heartbeat() {
  if (S.session && S.session.visibilityState === "visible") {
    ctrlSend({ t: "hb", ts: clockMs() });
  }
}

async function enterAR() {
  if (S.session) return;
  video.play().catch(() => {});
  try {
    const session = await navigator.xr.requestSession("immersive-ar", { optionalFeatures: ["local-floor"] });
    const canvas = $("xr-canvas");
    if (!S.gl) {
      S.gl = canvas.getContext("webgl2", { xrCompatible: true, alpha: true, antialias: false });
      S.renderer = new StereoRenderer(S.gl, video);
      setMode(S.mode);
      const fade = (PARAMS.get("fade") || "").split(",").map(Number).filter((x) => x > 0);
      S.mesh = new MeshRenderer(S.gl, S.map, {
        maxTriangles: Number(PARAMS.get("maxtris")) || undefined,
        fade: fade.length === 2 ? fade : undefined,
      });
    }
    if (S.geo) S.renderer.setGeometry(S.geo);
    if (S.view) S.renderer.setView(S.view);
    await S.gl.makeXRCompatible();
    session.updateRenderState({ baseLayer: new XRWebGLLayer(session, S.gl, { alpha: true }) });
    // local-floor puts y = 0 on your real floor, where the map's floor goes
    try {
      S.refSpace = await session.requestReferenceSpace("local-floor");
      S.yOffset = 0;
    } catch {
      S.refSpace = await session.requestReferenceSpace("local");
      S.yOffset = -EYE_HEIGHT_FALLBACK;
    }
    S.anchorWanted = true;
    S.session = session;
    S.lastT = 0;
    // 90 Hz when the headset offers it: smoother head motion than the 72 Hz default
    try {
      const rates = session.supportedFrameRates ? Array.from(session.supportedFrameRates) : [];
      if (rates.includes(90) && session.updateTargetFrameRate) {
        session.updateTargetFrameRate(90).catch(() => {});
      }
    } catch { /* not supported: keep the default */ }
    S.hbTimer = setInterval(heartbeat, 1000 / S.constants.rates_hz.heartbeat);
    session.addEventListener("end", () => {
      clearInterval(S.hbTimer);
      S.session = null;
      $("btn-ar").textContent = "Enter AR";
    });
    $("btn-ar").textContent = "In AR…";
    session.requestAnimationFrame(onXRFrame);
  } catch (e) {
    $("hint").textContent = `Could not start AR: ${e.message || e}`;
  }
}

// ------------------------------------------------------------------ start

async function start() {
  S.constants = await (await fetch("constants.json")).json();
  if (PARAMS.get("map") === "snapshot") {
    loadSnapshot().then((what) => toast(`Map snapshot: ${what}`, 4000))
      .catch((e) => toast(`No map snapshot: ${e.message || e}`, 6000));
  }
  connect();
  const btn = $("btn-ar");
  btn.onclick = enterAR;
  const ok = navigator.xr && await navigator.xr.isSessionSupported("immersive-ar").catch(() => false);
  if (ok) {
    btn.disabled = false;
    $("hint").textContent = "Put the headset on, tap Enter AR, look straight ahead and press A or X.";
  } else {
    $("hint").textContent = "This browser has no AR (passthrough). The link and video checks above still work " +
                            "here; open this page in the Quest Browser to drive the neck.";
  }
}

start().catch((e) => check("chk-link", "fail", String(e.message || e)));
