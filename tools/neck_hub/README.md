> **In this repo:** copied from `G1_teleoperation_desktop` branch `neck` (see [UPSTREAM.md](UPSTREAM.md)). Run with `docker compose -f compose_neck_hub.yaml up -d` from the repo root; paths below that say `neck/pc` or `docs/neck` are the upstream layout.

# Teleop Neck — PC side

A Quest 3 drives the two-servo camera neck on the G1 and sees through its
stereo camera. This folder is the **PC side**: the hub server and the page the
Quest loads. The robot side (`neck_agent`: camera + servos) lives in the robot
repo and is described, as a contract, by the docs in
[`docs/neck/`](../docs/neck/):

- [`HANDOFF.md`](../docs/neck/HANDOFF.md) — design, hardware facts, what the robot does
- [`protocol.md`](../docs/neck/protocol.md) + [`constants.json`](../docs/neck/constants.json) — the wire protocol (shared with the robot)

```
Quest page  <--WebRTC-->  neck_server (this PC)  <--WebRTC-->  neck_agent (robot)
 head pose  ---------->   pose gate: arm, limits, rate   ---->  servos
 stereo view <---------   video relay (no re-encoding)   <----  camera
```

## Use it

Everything is driven from the bring-up UI: **Windows → Neck**.

1. **Start** — one of:
   - *Start neck*: camera and servos.
   - *Start video only*: camera only; the servos are never touched.
   - *Simulated robot*: no hardware at all — a fake neck and a test picture,
     for trying the window and the Quest page.
2. **Control** — choose what the neck follows (*Quest headset* or *Manual*),
   then **Arm**. In Manual you aim the servos yourself: sliders, drag on the
   Neck position pad, or arrow keys (shift = bigger steps). Space bar or the
   red button disarms.
3. **Quest** — open the address shown (`https://<pc-ip>:8443`) in the Quest
   Browser, accept the certificate warning once, tap *Enter VR*.
4. **Video quality** (under the camera picture) — switch the robot's
   resolution / frame rate live. The picture pauses ~2 s and the neck is
   disarmed (arm again after); the neck holds still meanwhile.
5. **Headset view** — how the Quest draws the picture, applied at once:
   *Follows the camera* vs *Locked to your head*, lens correction, eye
   spacing, vertical alignment, zoom, motion sync, swap / 2D. In the headset:
   hold the grip and push the thumbstick (left/right = eye spacing, up/down =
   vertical). Saved in `pc/view.json`. The window's *What these do* explains
   each one.

Nothing moves until it is armed, and it disarms by itself when the Quest's
heartbeat stops, either link drops, or the robot reports a servo error.
Emergency damp on the main screen also disarms the neck.

## Layout

| Path | What |
|---|---|
| `pc/neck_server/` | the hub (`python -m neck_server`) |
| `pc/neck_server/pose_gate.py` | **the only path to the motors**: quaternion → yaw/pitch, recenter, limits, rate limit, arming |
| `pc/neck_server/session.py` | who is connected, when arming is allowed, when to disarm |
| `pc/neck_server/media_relay.py` | robot video → Quest + desktop viewers |
| `pc/neck_server/stereo.py` | lens correction + eye alignment from the camera's factory calibration (checked against OpenCV) |
| `pc/neck_server/view.py` | headset view settings (`pc/view.json`, gitignored) |
| `pc/neck_server/peers.py`, `signaling.py` | WebRTC legs and the hello/offer/answer/ice exchange |
| `pc/neck_server/control_api.py` | localhost API the UI uses |
| `pc/config.yaml` | gate rates, relay mode, network interface |
| `pc/run.sh` | starts the server; creates `pc/.venv` on first run |
| `pc/tools/fake_robot.py` | the simulated robot |
| `pc/tests/` | pose-gate and stereo tests: `cd pc && .venv/bin/python -m unittest discover tests` |
| `quest/web/` | the Quest page (plain HTML/JS, no build step) |
| `../ui/static/neck.*` | the Neck window of the bring-up UI |

Ports (from `constants.json`): **8443** HTTPS + `wss /signal` for the Quest
and the robot; **8444** on 127.0.0.1 only for the UI (control API and the
desktop video). WebRTC media uses ephemeral UDP ports.

## Decisions made while building

- **Video is forwarded, not re-encoded.** aiortc can send pre-encoded H.264
  but has no public way to receive it, so `media_relay.py` taps the receiver's
  private decoder queue. `requirements.txt` therefore pins `aiortc==1.15.0`.
  Set `relay: transcode` in `pc/config.yaml` to fall back to decode/re-encode
  (capped by aiortc at 3 Mbps / 30 fps).
- **aiohttp, not FastAPI.** aiortc is built around it and it runs both
  listeners in one event loop.
- **Recenter is sent on `ctrl`** (reliable) by the Quest page, not as the
  pose-packet flag; the server honors both.
- **One addition to the protocol on the Quest leg only:** the Quest's `pong`
  carries `quest_ts` (its clock), the same way the robot's carries
  `robot_ts`. The server needs it to tell how old a pose sample is. The robot
  never sees it, so `protocol_version` is unchanged.
- **Arming needs a recent recenter** (30 s) on the Quest source; the window's
  button does *Recenter + Arm* in one click. After Arm the command moves at
  45°/s from the neck's current angle to the head pose, then tracks at up to
  360°/s.
- **The picture follows the camera, not the head** (2026-11-12, replaces
  head-locked). The PC forwards the neck's reported angle (`cam`, 20 Hz,
  timestamped on the Quest's clock) and the Quest draws each frame where
  the camera pointed when it was taken (*Motion sync*, default 60 ms). While
  the neck lags a head turn, or sits at a limit, the world in the picture
  stays still instead of swinging with the head. On a video-only run the
  camera doesn't move, so it is placed straight ahead of the recenter
  direction. *Locked to your head* is kept as an option.
- **Lens correction and eye alignment** (2026-11-12). The ZED's UVC video is
  raw: lens distortion, off-center optical axes, and the two cameras rotated
  slightly. This camera's (SN15153884) eyes were 0.81° apart vertically,
  and the old renderer assumed an 85°×54° view where the true one is
  80.4°×49.6°, so the picture was ~10 % too big and moved faster than the
  head. The robot now sends its factory calibration, `stereo.py` computes the
  rectification (Bouguet, as OpenCV's `stereoRectify`; matches OpenCV to
  1e-14, and the shader's pixel lookup matches `initUndistortRectifyMap` to
  2e-5 px), and the Quest's shader corrects every pixel.
- **Video modes live on the robot** (`video_modes` in its `config.yaml`); the
  PC only asks for one (`ctrl` `video`). The robot rebuilds its session with
  the new mode, and falls back to the last working mode if the camera or
  encoder refuses (tested with a deliberately impossible mode). These
  protocol additions are optional fields, ignored by older peers, so
  `protocol_version` stays 1 ([`protocol.md`](../docs/neck/protocol.md)).
- The Quest page asks for 90 Hz (WebXR default is 72) when offered.
- The certificate is self-signed, created once in `pc/certs/` and kept, so
  the robot can pin its SHA-256 (shown in the window's Details).

## Status (2026-11-10)

Tested: pose-gate unit tests; a full session against the simulated robot
through the UI (video in the Neck window and in the Quest page in desktop
Chrome, slider control, arm ramp, limits, recenter, heartbeat-loss disarm,
start/stop).

**The real robot's video link works** (video-only run, 2026-11-10): 2560×720
at 60 fps, about 10 Mbps, both data channels open, 4–6 ms round trip,
neck_server at about 7 % of one CPU core while relaying. Getting there took:

- the ZED Mini reseated — its USB 3 link had dropped (then only `2b03:f681`
  shows and there is no `/dev/video*`); if video disappears, check that first;
- a patch in the robot repo, `neck_agent/webrtc_peer.py` (since committed
  as 43f5ac9): GStreamer 1.16 has no writable transceiver `direction`, so
  the track is now offered as sendrecv;
- on the PC, `peers.py` reads the robot's `a=setup:actpass` as `active` so
  this PC is the DTLS server. As a DTLS client aiortc only offers ECDSA
  ciphers and the robot's certificate is RSA, so the handshake failed.

## Status (2026-11-12)

The operator drove the real neck from the Quest and found three problems;
all three are addressed:

1. **Pitch and yaw were both inverted** (the neck moved opposite to the
   head). Fixed in the robot's `config.yaml`: `direction: -1` on both axes
   (pitch first; yaw reported and flipped the same day). The pitch limits
   flip with it: now ~93° down / ~7° up from center (2700 ticks), confirmed
   in the robot's hello; yaw stays symmetric (~88° each way). If center
   isn't level, re-measure with `scripts/find_limits.py`.
2. **Resolution**: the Video quality buttons (modes above).
3. **Motion sickness**: true-size picture, lens correction and eye
   alignment, the picture following the camera, and per-person comfort
   settings (see Decisions).

Tested 2026-11-12: unit tests (pose gate + stereo); the whole PC flow
against the simulated robot (mode switches, view settings, the Quest page
receiving geometry/view/cam, the real renderer drawing frames in Chrome,
the Neck window); the **real robot agent** in video-only test-pattern mode
(`--no-motors --test-pattern`, servos never opened): calibration found in
the container, every mode switching in ~0.56 s at full frame rate
(including 100 fps and the 3840×1080 encode), the fallback on a mode the
encoder refuses, and the neck-angle timestamps crossing robot → PC → Quest
clocks (12 ms old on arrival).

Not yet tested, because they need hardware or an operator:

- **The ZED's own modes other than 720p·60.** The test pattern exercised the
  encoder and scaling, not the camera. The camera's video side was down
  (only `2b03:f681` on USB, no `/dev/video0`) and needs reseating. If a
  mode is refused, the robot falls back and the Neck window says so.
- **In the headset**: the corrected picture, *Follows the camera* with the
  neck moving, grip + thumbstick adjustment, 90 Hz.
- **The direction fixes on the moving neck**: Manual (sliders) pitch +10°
  should tilt the camera up, yaw +10° should turn it left.
- Latency on the real neck (milestone 1's "done when").

**Responsiveness pass (2026-11-12, later).** Measured at rest, armed on the
sliders: the yaw servo sat 5.5° short of its goal and pitch 1.8° short,
with the goal itself correct, so the lag was the servos' own position
controller, not the network (robot RTT 4 ms, Wi-Fi −34 dBm). The servos
are XC330-M288 (5 V, ~618°/s unloaded). Changes: robot gains P 400 → 1000
(yaw then still 4.8° short, which points at a load on the yaw) → P 1500 /
D 600; speed caps 300°/s (robot) and 360°/s (PC) → 600°/s both; the agent
logs servo model, gains, PWM/current/velocity limits and supply, and
reports each servo's effort, current and supply (Neck window → Details:
Servo effort, Off goal); the pose gate's after-Arm ramp closes only the
Arm-time gap at 45°/s and passes head/slider movement through at full
speed (it used to cap everything at 45°/s until caught up); slider packets
50 → 100 Hz; the Neck window sends slider targets without the 50 ms wait
and refreshes every 100 ms while armed. Not yet checked on the moving
neck: P 1500 / D 600 (buzzing or overshoot → P 1200 or D 300). Still
open: servo baud 1 Mbps (driver 200 Hz, position reports at 50 Hz, and
fine enough position data to measure the lag), Wi-Fi power save on the
Jetson (on; harmless while video flows).

Not built: the robot-agent update button (`build.sh --pull`), a real
certificate. The robot repo changes (Jetson clone) are not committed yet.
