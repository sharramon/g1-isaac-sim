# Teleop Neck: handoff for building the PC side

> **Update 2026-11-10:** the PC side is now built. It lives in `neck/` (not
> `Teleop_Neck/` as the paths below say), and this file with `protocol.md` and
> `constants.json` lives in `docs/neck/`. What was built, what was decided
> differently and what is still untested: [`neck/README.md`](../../neck/README.md).
> The rest of this file is the original handoff, unchanged.

This file is the full context for building the **PC side** of Teleop Neck on the desktop
PC. It was written from a design session on the operator's Mac. The **robot side is
built and tested on the Jetson.** The PC server, the Quest page and the bring-up UI
integration are **not built yet**. Read this whole file, then `Teleop_Neck/shared/protocol.md`,
before writing code.

Visual version of the architecture (slightly out of date; this file wins where they differ):
https://claude.ai/artifact/A8mcufGi1yxhwbyJESD1Cm

---

## 1. Goal

A Meta Quest 3 drives the **TWIST2 neck** on the Unitree G1: two Dynamixel servos
(yaw, pitch) on a U2D2, with a **ZED Mini** stereo camera on top.

- Head pose goes **Quest → PC → robot**, and the neck follows the operator's head.
- Stereo video goes **robot → PC → Quest** (and to the desktop UI).
- The **PC is the hub**: it serves the Quest's WebXR page, relays everything, and is the
  only place that decides whether the neck may move.
- Every link is **WebRTC**. Signaling is a WebSocket on the PC.
- Everything is on one local network for now.
- Entering VR must be extremely simple: the operator opens one bookmarked URL on the
  Quest and taps Enter VR.

---

## 2. Architecture

```
                                 DESKTOP PC (this repo)
                  ┌──────────────────────────────────────────────────────────┐
  META QUEST 3    │  neck_server  (new, Teleop_Neck/pc/neck_server/)         │    G1 JETSON (robot repo)
 ┌─────────────┐  │  ┌───────────────────────────────────────────────────┐   │  ┌────────────────────────┐
 │ WebXR page  │  │  │ HTTPS + wss  0.0.0.0:8443                          │   │  │ neck_agent  (BUILT)    │
 │ (quest/web, │◀─┼──┤  - serves quest/web/ and shared/constants.json     │   │  │ ~/G1_teleoperation_    │
 │  served by  │  │  │  - wss /signal  (Quest, robot)                     │◀──┼──┤   robot/neck/          │
 │  the PC)    │  │  ├───────────────────────────────────────────────────┤   │  │                        │
 │             │  │  │ Peer manager (aiortc)                              │   │  │ ZED Mini /dev/video0   │
 │ pose.js ────┼──┼─▶│ Pose gate ───────────── 24 B yaw/pitch ───────────┼───┼─▶│  → NVENC H.264 → RTP   │
 │  32 B quat  │  │  │   (arm, recenter, clamp, rate-limit, stale-drop)   │   │  │  → webrtcbin           │
 │             │  │  │                                                    │   │  │                        │
 │ stereo_     │◀─┼──┤ Media relay ◀──────────── H.264 SBS 2560×720 ─────┼───┼──┤ Neck driver 100 Hz     │
 │ renderer.js │  │  │   (robot track → Quest + desktop viewers)          │   │  │  → U2D2 /dev/ttyUSB0   │
 │             │  │  │                                                    │   │  │  → Dynamixel ID0 yaw,  │
 │ hud.js ◀────┼──┼─▶│ Session & telemetry ◀──── ctrl JSON ─────────────▶┼───┼─▶│    ID1 pitch           │
 └─────────────┘  │  ├───────────────────────────────────────────────────┤   │  │ Watchdog               │
                  │  │ Control API  127.0.0.1:8444 (localhost only)       │   │  └────────────────────────┘
                  │  │  GET /status, POST /arm /disarm /recenter /center   │   │             ▲
                  │  │  ws /viewer-signal                                  │   │             │ SSH: start / stop /
                  │  └──────────────▲────────────────────────▲───────────┘   │             │ update neck_agent
                  │                 │ HTTP                   │ WebRTC video   │             │
                  │  ┌──────────────┴────────────┐  ┌───────┴────────────┐   │             │
                  │  │ ui/server.py (existing)   │  │ UI neck panel       │   │             │
                  │  │  starts/stops neck_server │  │ (browser, existing  │   │             │
                  │  │  SSH-starts neck_agent ───┼──┼─────────────────────┼───┼─────────────┘
                  │  │  polls /status, buttons   │  │  UI + new neck.js)  │   │
                  │  └───────────────────────────┘  └─────────────────────┘   │
                  └──────────────────────────────────────────────────────────┘
```

Three programs, two things moving between them:

| Program | Runs on | Job | Status |
|---|---|---|---|
| `neck_agent` | Jetson | Reads the camera, encodes video, drives the motors, local safety watchdog | **Built, tested** |
| `neck_server` | PC | Hub: web server, signaling, relays video, safety gate for pose, control API | **To build** |
| Quest page | Quest Browser (served by PC) | Shows stereo video, sends head pose | **To build** |
| Bring-up UI | PC (existing `ui/`) | Control panel: start/stop, Arm/Recenter, status, desktop video | **To integrate** |

### One head turn
1. Quest page reads the viewer pose every XR frame (72–120 Hz) and sends a 32-byte
   quaternion packet on the `pose` data channel.
2. `neck_server`'s pose gate converts it to yaw/pitch, applies recenter, clamps to the
   robot's limits, rate-limits, drops stale samples, and forwards a 24-byte packet to the
   robot **only while armed**.
3. `neck_agent` moves the servos, speed-limited, at 100 Hz.

### One video frame
1. ZED Mini gives one 2560×720 frame with **both eyes side by side** (left half = left eye).
2. `neck_agent` encodes it with the Jetson's hardware H.264 encoder and sends it over WebRTC.
3. `neck_server` relays it to the Quest and to any desktop viewer.
4. The Quest shows the left half to the left eye and the right half to the right eye.

### Session order
1. Operator clicks Start in the bring-up UI → UI launches `neck_server` locally and
   SSH-starts `neck_agent` on the Jetson.
2. Robot connects to the PC; video appears on the desktop.
3. Operator opens the bookmark on the Quest, taps Enter VR.
4. Operator recenters and clicks Arm → the neck follows the head.

---

## 3. Facts about the hardware and network

**PC**
- Repo checkout: `~/G1_teleoperation` (user `deepak`; see paths in `ui/config.yaml`).
- Router link: `enp12s0`. Direct robot cable: `eno1` (usually unplugged).
- The bring-up UI uses system `/usr/bin/python3` (FastAPI, uvicorn, PyYAML installed).
  Conda does not work with the robot stack. Pick system python or a venv for
  `neck_server`, but don't depend on conda.
- `ui/config.yaml` supports `{pc_ip}` (PC's live router address) and `{robot_ip}`
  substitution in commands.

**Jetson (G1)**
- Address the UI uses: `<robot-ip>` (Jetson `wlan0`, static). User `unitree`, key-based
  SSH from the PC, `unitree` is in the `docker` group. Internal robot subnet is
  `192.168.123.x` (Jetson is also `192.168.123.164` there; a Go2 also claims that address).
- JetPack 5.1.1 (L4T **r35.3.1**), Ubuntu 20.04, Python 3.8, GStreamer **1.16**.
- Robot repo: `~/G1_teleoperation_robot`, neck code in `~/G1_teleoperation_robot/neck`.

**Hardware on the neck**
- ZED Mini: USB 3 required (on a USB 2 port only its sensor part `2b03:f681` appears and
  there is no video). Currently `/dev/video0` on the Jetson; `/dev/video1` is metadata.
  Format YUYV, 2560×720 @ 60 fps, side by side, 63 mm baseline.
- U2D2: `/dev/ttyUSB0`. Dynamixel X-series, Protocol 2.0, **57600 baud**.
  **Yaw = ID 0, pitch = ID 1.** The operator has their own tick limits in the robot config.

**Quest 3**: on the same Wi‑Fi (`192.168.50.x`). Quest Browser.

---

## 4. Repos and where every file lives

### Desktop repo (this one) — build here

```
G1_teleoperation_desktop/            (checked out on the PC as ~/G1_teleoperation)
├── Teleop_Neck/
│   ├── HANDOFF.md                   this file
│   ├── shared/                      SOURCE OF TRUTH for the protocol (exists)
│   │   ├── protocol.md
│   │   └── constants.json
│   ├── quest/web/                   TO BUILD — runs on the Quest, served by neck_server
│   │   ├── index.html               landing page, link status, Enter VR button
│   │   ├── main.js                  app state machine: idle → connecting → ready → in VR
│   │   ├── signaling.js             wss client
│   │   ├── rtc.js                   RTCPeerConnection, data channels
│   │   ├── pose.js                  XR frame loop → 32-byte pose packets
│   │   ├── stereo_renderer.js       side-by-side video → per-eye rendering (WebGL2)
│   │   ├── shaders.js               SBS split, optional rectification
│   │   ├── hud.js                   heartbeat, recenter, in-headset status
│   │   ├── style.css
│   │   └── calib/                   ZED factory calibration (optional, for rectification)
│   ├── pc/neck_server/              TO BUILD — runs on the PC (python -m neck_server)
│   │   ├── __main__.py              config, starts both listeners
│   │   ├── app.py                   HTTPS app on :8443, static files
│   │   ├── signaling.py             wss /signal, peer registry
│   │   ├── peers.py                 aiortc peer per leg
│   │   ├── media_relay.py           robot track → Quest + viewers
│   │   ├── pose_gate.py             math, limits, arming
│   │   ├── session.py               session state, disarm rules
│   │   ├── telemetry.py             latency, fps, RTT
│   │   ├── control_api.py           127.0.0.1:8444 for the UI
│   │   ├── config.yaml
│   │   ├── requirements.txt
│   │   └── certs/                   gitignored; make_cert.sh creates a self-signed cert
│   └── for_robot_repo/neck/         reference copy of the robot code (see below)
└── ui/                              existing bring-up UI — TO INTEGRATE
    ├── server.py                    + start/stop neck, status poll, button routes
    ├── config.yaml                  + neck commands
    └── static/neck.js, neck.css     + neck panel with live video
```

The file names above are the plan, not a contract; adjust if something fits better,
but keep the module boundaries (one place for the pose gate, one for signaling, etc.).

### Robot repo — already built

`~/G1_teleoperation_robot/neck/` on the Jetson is the source of truth. A reference copy
is at `Teleop_Neck/for_robot_repo/neck/` in this repo (it was staged here and rsynced
over). **Read `for_robot_repo/neck/neck_agent/*.py` to see exactly what the robot does.**
Do not change the robot code from the PC side without telling the operator; changes must
go into the robot repo too.

```
neck/
├── neck_agent/  __main__.py, signaling_client.py, webrtc_peer.py, pipeline.py,
│                neck_driver.py, watchdog.py, protocol.py, config.yaml
├── shared/      copy of Teleop_Neck/shared/
├── Dockerfile, entrypoint.sh, requirements.txt, .dockerignore
├── udev/        99-u2d2.rules, 99-zed.rules
└── scripts/     install_host.sh, build.sh, run.sh, scan_servos.py, find_limits.py
```

---

## 5. Exactly what the robot does (the contract neck_server must meet)

Everything here is implemented and is how `neck_agent` behaves today.

**Connecting**
- Dials `--signal wss://<pc-ip>:8443/signal`. TLS checks are off; instead it pins the PC
  cert's SHA-256 if `pc.cert_sha256` is set in its config. With it empty, it accepts any
  cert and logs the fingerprint (so the operator can paste it in later).
- Sends `hello` immediately:
  `{"type":"hello","role":"robot","proto":1,"commit":"…","limits":{"yaw":[lo,hi],"pitch":[lo,hi]},"video":{"width":2560,"height":720,"fps":60,"layout":"sbs"}}`
  (`limits` in radians from center).
- Waits **up to 5 s** for `{"type":"welcome","proto":1}`. On `{"type":"error","msg":…}`
  or a protocol mismatch it disconnects and retries (backoff 1 → 10 s, forever).
- Websocket keepalive pings every 5 s.

**WebRTC (robot is the OFFERER on its leg)**
- GStreamer `webrtcbin`, bundle-policy max-bundle, no STUN/TURN (host candidates only).
- After `welcome`, it builds the pipeline and sends `{"type":"offer","sdp":…}`.
  The PC must reply `{"type":"answer","sdp":…}`.
- ICE trickles both ways as `{"type":"ice","candidate":{"candidate":"candidate:…","sdpMLineIndex":N}}`
  (browser format, with the `candidate:` prefix).
- One **send-only** H.264 video track: RTP payload 96, clock 90000, packetization-mode 1,
  encoder profile **baseline**, ~10 Mbps CBR, IDR every 60 frames (1 s), SPS/PPS repeated.
- The robot **creates both data channels** itself: `pose` (ordered=false,
  maxRetransmits=0) and `ctrl` (ordered, reliable). The PC receives them via the
  `datachannel` event and writes to the same channels.
- If ICE goes `failed`/`closed`, the pipeline errors, or the PC sends `{"type":"bye"}`,
  the robot tears the session down and reconnects from scratch.

**Pose in (PC → robot, `pose` channel)**
- 24 bytes, `struct "<IIdff"`: `seq u32, flags u32 (bit0 = armed), t_quest_ms f64, yaw f32, pitch f32`.
- Radians, **yaw positive = look left, pitch positive = look up**, measured from the
  neck's center. Robot clamps to its own tick limits too, and rate-limits
  (300 °/s tracking, 30 °/s centering).
- Wrong-size or non-finite packets are dropped and counted (`pose_bad`).

**Control (`ctrl` channel, JSON with a `t` field)**
- Robot handles: `ping` → replies `{"t":"pong","id":…,"ts":…,"robot_ts":…}`;
  `armed` (`v` bool); `center` (disarm and go to center slowly); `hb` ignored.
- Robot sends `neck_state` at 20 Hz:
  `{"t":"neck_state","ts":…,"mode":"track|hold|center","yaw":…,"pitch":…,"goal":{"yaw":…,"pitch":…},"temp_c":{…},"hw_error":{…},"comm_errors":N,"pose_rx":N,"pose_bad":N}`.

**Robot-side safety (independent of the PC)**
- Not armed, or no pose for **250 ms** → hold position.
- Link to PC down for **2 s** → return to center slowly.
- `center` command or shutdown (SIGTERM / `docker stop`) → center slowly; torque stays on.
- At startup it holds wherever the neck already is (no jump), then centers after 2 s
  if no PC is connected.

**Starting and stopping it (what the UI will run)**
```bash
ssh -o BatchMode=yes unitree@<robot-ip> '~/G1_teleoperation_robot/neck/scripts/run.sh wss://<pc-ip>:8443/signal'
ssh -o BatchMode=yes unitree@<robot-ip> 'docker stop neck_agent'          # clean stop, centers the neck
ssh -o BatchMode=yes unitree@<robot-ip> '~/G1_teleoperation_robot/neck/scripts/build.sh --pull'  # update
```
`run.sh` runs the container attached (logs stream back over SSH), `--network host`,
`--runtime nvidia`, passes the camera and U2D2 from the robot config, and mounts the
Jetson's NVIDIA GStreamer plugins at `/opt/nvgst`. `run.sh --check` verifies plugins.
Killing the SSH session is **not** a reliable stop; use `docker stop neck_agent`.
`--no-motors` streams video without touching the servos.

**Tested on the Jetson**: camera over USB 3, hardware encoding (gst-launch reaches
PLAYING), U2D2 and both servos respond, Docker image builds, `run.sh --check` all ok.
**Not tested yet** (needs neck_server): the WebRTC session itself, pose control,
direction signs, latency.

---

## 6. What to build: neck_server (PC)

Python, asyncio. Suggested stack: **FastAPI + uvicorn** (matches `ui/`) and **aiortc** for
WebRTC (needs PyAV for H.264 decode/encode). Two listeners in one process.

### 6.1 Listener A: `0.0.0.0:8443`, HTTPS (TLS)
- Serves `Teleop_Neck/quest/web/` at `/` and `Teleop_Neck/shared/constants.json`.
- `wss /signal` for roles `quest` and `robot`.
- Must be HTTPS: WebXR only works in a secure context, and an HTTPS page can only open
  `wss://`. Self-signed cert for now:
  - `certs/make_cert.sh`: `openssl req -x509 -newkey rsa:2048 -nodes -days 3650 -keyout key.pem -out cert.pem -subj "/CN=neck" -addext "subjectAltName=IP:<pc-ip>"`.
  - Print its SHA-256 fingerprint (`openssl x509 -in cert.pem -noout -fingerprint -sha256`)
    so the operator can pin it in the robot's `pc.cert_sha256`.
  - The Quest shows a warning once; the operator accepts it. Later a real cert on a domain
    pointed at the PC's LAN IP removes the warning without code changes.

### 6.2 Listener B: `127.0.0.1:8444`, plain HTTP, localhost only
- `GET /status`: robot linked, Quest linked, viewer count, armed, last neck_state, pose
  rates, latency/RTT/fps, robot commit and protocol, robot limits, last error.
- `POST /arm`, `/disarm`, `/recenter`, `/center`, `/stop`.
- `ws /viewer-signal`: receive-only video for the UI's browser page. Plain `ws://` on
  localhost works for receive-only WebRTC.
- For milestone 1 also: `POST /manual {"yaw":rad,"pitch":rad}` so a test page can drive the
  neck with sliders (manual pose source; still goes through the gate and arming).

### 6.3 Signaling hub (`signaling.py`)
- On connect: read `hello`. Check `proto == constants.protocol_version`, else send
  `{"type":"error","msg":"PC speaks protocol X, peer speaks Y"}` and close (the UI should
  show which side is out of date).
- Reply `{"type":"welcome","proto":1}`.
- Registry: **one robot, one Quest** (a new Quest replaces the old one and it's logged),
  any number of viewers.
- **Robot leg:** wait for the robot's `offer`, answer it. **Quest and viewer legs:** the PC
  creates the offer (send video; for the Quest also create `pose` + `ctrl` channels).
- Relay ICE both ways, same `candidate:` format.

### 6.4 Peers and media relay (`peers.py`, `media_relay.py`)
- One `RTCPeerConnection` per leg. LAN only; no ICE servers.
- Robot track → `MediaRelay` → Quest track + each viewer track.
- **Known tradeoff:** aiortc decodes and re-encodes the relayed video (software, on the
  PC CPU) at 2560×720@60. Start this way and measure. If too slow, replace only the media
  relay with a packet-forwarding relay (Go + Pion, or GStreamer) that forwards RTP without
  transcoding and forwards keyframe requests (PLI) to the robot.
- **Likely snag:** H.264 profile/level negotiation between webrtcbin's offer and aiortc. If
  the answer has no video codec, inspect the robot's SDP `profile-level-id` and adjust.
  Also make sure the Quest leg offers a codec Quest Browser decodes (H.264 baseline/constrained
  baseline, or VP8 if aiortc has to re-encode anyway).
- On robot leg failure: drop that peer, wait for the robot to reconnect (it always does).

### 6.5 Pose gate (`pose_gate.py`) — the only path to the motors
- Input: Quest 32-byte packets `<IIdffff>` (`seq, flags, t_quest_ms, qx, qy, qz, qw`), or the
  manual source in milestone 1.
- **Quaternion → yaw/pitch.** WebXR is right-handed, +X right, +Y up, −Z forward. Rotate
  forward `(0,0,-1)` by the quaternion to get `f`, then
  `yaw = atan2(-f.x, -f.z)` (positive = look left), `pitch = asin(clamp(f.y, -1, 1))`
  (positive = look up). Roll is dropped (2-DoF neck).
- **Recenter**: yaw-only — store the current yaw as the offset; keep pitch absolute (gravity
  referenced). Triggered by Quest flag bit 0, Quest `ctrl` `recenter`, or `POST /recenter`.
- Clamp to the limits from the robot's `hello`. Rate-limit (e.g. ≤ 360 °/s).
- Drop samples older than `pose_stale` (100 ms) using a clock offset from ping/pong.
- Output 24-byte `<IIdff>` packets to the robot with `flags bit0 = armed`, at the incoming
  rate (no queueing; latest wins).
- **Arming**: starts disarmed. Arm requires robot linked, Quest linked + in XR (or manual
  source in milestone 1), and a recent recenter. On arm, ramp from the robot's current angle
  (from `neck_state`) to the head pose so nothing snaps. Tell peers with `ctrl` `armed`.

### 6.6 Session rules (`session.py`)
Disarm when any of these happen:
- No Quest heartbeat (`hb`) for 300 ms (headset off, browser backgrounded, Wi‑Fi drop).
- Quest XR session ends or Quest disconnects.
- Operator STOP or UI e-stop (`POST /disarm`).
- Robot link lost, or robot reports a hardware error.
Robot's own watchdog covers the case where the PC itself hangs.

### 6.7 Telemetry (`telemetry.py`)
- `ping`/`pong` on both legs every second: RTT and clock offset.
- Glass-to-glass and pose latency using `t_quest_ms` echoed through.
- Video fps in and out. Log to the UI's session log.

---

## 7. What to build: Quest page (later milestone)

- `index.html`: big status (link, video), one Enter VR button. Opened from a bookmark:
  `https://<pc-ip>:8443`.
- Connects `wss /signal` on load (`hello` role `quest`), accepts the PC's offer, receives
  the video track and the `pose` + `ctrl` channels.
- `requestSession('immersive-vr')`, `local` reference space. Each XR frame: read
  `viewerPose.transform.orientation`, send 32-byte packet on `pose`.
- Heartbeat `hb` on `ctrl` at 10 Hz. Recenter from a controller button. Stop heartbeats
  when the XR session ends or the page is hidden.
- Stereo: hidden `<video>` → WebGL texture each frame; left half of the frame to the left
  eye, right half to the right eye. Alternative to try first: WebXR Layers media layer with
  stereo left-right layout (sharper, simpler, but no rectification).
- HUD: link state, armed, latency.

---

## 8. What to build: bring-up UI integration (later milestone)

Follow the existing patterns in `ui/config.yaml` and `ui/server.py` (commands with
`{pc_ip}`/`{robot_ip}`, component launch/monitor, modes with enter/exit, e-stop).

- `ui/config.yaml` commands (shape; adjust to the real layout):
  - `neck_server`: `cd ~/G1_teleoperation/Teleop_Neck/pc && /usr/bin/python3 -m neck_server`
  - `neck_agent`: `ssh -o BatchMode=yes unitree@{robot_ip} '~/G1_teleoperation_robot/neck/scripts/run.sh wss://{pc_ip}:8443/signal'`
  - `neck_agent_stop`: `ssh -o BatchMode=yes unitree@{robot_ip} 'docker stop neck_agent'`
  - `neck_update`: `ssh -o BatchMode=yes unitree@{robot_ip} '~/G1_teleoperation_robot/neck/scripts/build.sh --pull'`
- Monitor: `pgrep` for neck_server; `docker ps --filter name=neck_agent` over SSH; plus
  `GET http://127.0.0.1:8444/status` for real link state.
- Buttons → localhost control API: Arm, Disarm, Recenter, Center, and e-stop/mode exit
  calls `POST /disarm` before stopping processes.
- Neck panel (`ui/static/neck.js`): receive-only WebRTC from `ws://127.0.0.1:8444/viewer-signal`
  into a `<video>`, status chips, Quest URL to type in the headset, latency.

---

## 9. Ports

| Port | Bound on | Host | Carries | Used by |
|---|---|---|---|---|
| 8443/tcp | 0.0.0.0 | PC | HTTPS page, `wss /signal` | Quest, robot |
| 8444/tcp | 127.0.0.1 | PC | Control API, viewer signaling | Bring-up UI only |
| UDP, ephemeral | all | PC, Quest, Jetson | WebRTC media/data | All peers; open in the PC firewall |
| 22/tcp | Jetson | robot | SSH launch | `ui/server.py` |

---

## 10. Milestones (suggested order)

1. **Robot-only neck_server.** HTTPS + signaling + robot leg + media relay to a desktop
   viewer page + control API with `/manual`, `/arm`, `/disarm`, `/center`, `/status`.
   A simple PC test page: live video, yaw/pitch sliders, Arm/Disarm/Center.
   **Done when:** video plays on the PC; sliders move the neck; directions are right
   (fix with `direction: -1` in the robot config if not); disarm holds; killing
   neck_server makes the robot hold then center; latency is measured.
2. **Quest page.** WebXR session, pose sending, stereo video, HUD, recenter, heartbeat.
   **Done when:** turning your head turns the neck, with the stereo view in the headset.
3. **UI integration.** Commands, monitor, buttons, neck panel, e-stop hook.
4. **Tuning.** Latency (consider a packet-forwarding relay), servo baud 57600 → 1 Mbps,
   rectification, real certificate.

---

## 11. Gotchas already learned

- ZED Mini on a USB 2 port shows only `2b03:f681` and no video. It needs a SuperSpeed port
  (`dmesg` should say `new SuperSpeed USB device`). Solved: it's on a USB 3 port now.
- Servo IDs are yaw 0, pitch 1 (the old ROS node used 2 and 1). `scan_servos.py` finds them.
- `nvidia-l4t-gstreamer` can't be installed in the Docker image; `run.sh` mounts the host's
  plugins instead. `(Argus) Error … nvargus-daemon` lines at container start are harmless.
- The robot is the offerer on its leg (webrtcbin 1.16 is most reliable that way). The
  architecture page still says "the PC creates every offer"; that's out of date for the
  robot leg only.
- Use `<robot-ip>` for the Jetson from the PC, not `192.168.123.164`.
- `docker stop neck_agent` is the clean stop; closing SSH isn't.
- The operator's Mac keeps this repo on iCloud Desktop; files there may be offloaded. Not a
  concern on the PC.

## 12. Open decisions

1. Media relay: transcode in aiortc (start) vs forward packets (Pion/GStreamer) if latency is too high.
2. Quest rendering: WebXR media layer first vs WebGL with a rectification shader.
3. Certificate: self-signed now vs real cert later.
4. Servo baud: raise to 1 Mbps in Dynamixel Wizard for snappier response (then update the robot config).
5. Protocol sharing: robot repo keeps a copy of `shared/` with a version check (current) vs a submodule.
