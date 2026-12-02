# Teleop Neck protocol (version 1)

The rules the Quest, the PC (`neck_server`) and the robot (`neck_agent`) all follow.
Numbers live in `constants.json`. **Bump `protocol_version` there whenever anything
in this file changes**, and update both repos.

## Who talks to whom

```
Quest  <--WebRTC-->  PC  <--WebRTC-->  Robot
          (wss signaling to the PC on both legs)
```

Everyone connects to `wss://<pc-ip>:8443/signal` and sends a `hello` first.

| Leg | Who sends the offer | Media | Data channels |
|---|---|---|---|
| Robot ↔ PC | **Robot** | Robot sends one H.264 video track | Robot creates `pose` and `ctrl` |
| Quest ↔ PC | PC | PC sends one H.264 video track | PC creates `pose` and `ctrl` |
| Viewer ↔ PC | PC | PC sends one H.264 video track | none |

The robot offers on its leg because GStreamer's `webrtcbin` on the Jetson is most
reliable as a send-only offerer.

## Signaling messages (JSON over wss)

| Message | Direction | Fields |
|---|---|---|
| `hello` | peer → PC | `role` (`quest` / `robot` / `viewer`), `proto`. The robot also sends `commit`, `limits` and `video` (below). |
| `welcome` | PC → peer | `proto` |
| `error` | PC → peer | `msg`; the PC closes the socket after it |
| `offer` / `answer` | either way | `sdp` (string) |
| `ice` | either way | `candidate`: `{ "candidate": "candidate:…", "sdpMLineIndex": 0 }` |
| `bye` | either way | none; tear down and start over |

Robot `hello` example:

```json
{ "type": "hello", "role": "robot", "proto": 1, "commit": "a1b2c3d",
  "limits": { "yaw": [-1.77, 2.01], "pitch": [0.0, 1.15] },
  "video": { "width": 2560, "height": 720, "fps": 60, "layout": "sbs" } }
```

`limits` are in radians, measured from the neck's center. The PC's pose gate clamps
to these, so the limits only live in the robot's `config.yaml`.

**Optional hello fields (added 2026-11-12).** A peer that doesn't know them ignores
them, so `protocol_version` stays 1:

| Field | Meaning |
|---|---|
| `motors` | `false` on a video-only run (`--no-motors`): the camera doesn't move |
| `video.mode`, `video.label` | the current entry of the robot's `video_modes` |
| `video.modes` | `[{"name", "label"}]`: what the PC may ask for with `ctrl` `video` |
| `video.fov` | per-eye `[h, v]` degrees, used only without `calib` |
| `video.calib` | ZED factory calibration for this mode, scaled to `width`×`height`: `{"serial", "left": {fx, fy, cx, cy, k: [k1..k4]}, "right": {…}, "stereo": {baseline, ty, tz, rx, cv, rz}}` |
| `video.error` | why the last requested mode was refused (the robot went back to the previous one) |
| `video.test_pattern` | `true` with `--test-pattern` (no camera) |

## Data channels

| Label | Settings | Payload |
|---|---|---|
| `pose` | unordered, `maxRetransmits: 0` | binary, little-endian (below) |
| `ctrl` | reliable, ordered | JSON strings with a `t` field |

### Pose, Quest → PC (32 bytes, `<IIdffff`)

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | `seq`, counts up per packet |
| 4 | u32 | `flags`: bit 0 = recenter requested |
| 8 | f64 | `t_quest_ms`, Quest clock |
| 16 | f32 ×4 | `qx, qy, qz, qw`, head orientation in the XR `local` space |

### Pose, PC → robot (24 bytes, `<IIdff`)

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | `seq`, copied from the Quest |
| 4 | u32 | `flags`: bit 0 = armed |
| 8 | f64 | `t_quest_ms`, copied from the Quest (for latency) |
| 16 | f32 | `yaw`, radians, **positive = look left** |
| 20 | f32 | `pitch`, radians, **positive = look up** |

The robot moves only while `armed` is set and packets keep arriving.

### Control messages (`ctrl`)

| `t` | Direction | Fields | Meaning |
|---|---|---|---|
| `hb` | Quest → PC | `ts` | Heartbeat, 10 Hz |
| `ping` / `pong` | PC → peer / back | `id`, `ts`; robot adds `robot_ts` | Round-trip time and clock offset |
| `recenter` | Quest or UI → PC | none | Current head pose becomes straight ahead |
| `armed` | PC → Quest and robot | `v` (bool) | Gate state changed |
| `center` | PC → robot | none | Disarm and move the neck to center slowly |
| `neck_state` | robot → PC | see below | 20 Hz |
| `video` | PC → robot | `mode` | Switch to that `video_modes` entry. The robot rebuilds the session at once (new `hello`), holding the neck still meanwhile. The PC disarms first. |
| `video_error` | robot → PC | `msg` | The `video` request was refused (unknown mode) |
| `video` | PC → Quest | stereo geometry | How to draw the current mode: size, field of view, per-eye lens model and rectification (`neck/pc/neck_server/stereo.py`) |
| `view` | PC → Quest | settings | Comfort settings (`neck/pc/neck_server/view.py`) |
| `view` | Quest → PC | `set` | Settings changed with the controllers (eye spacing, vertical) |
| `cam` | PC → Quest | `ts`, `yaw`, `pitch` | Where the camera points (neck angle + recenter offset), `ts` on the Quest's clock or null; 20 Hz |

The `video` (to the Quest), `view` and `cam` messages are on the Quest leg only and
the robot never sees them; the robot ignores `ctrl` types it doesn't know, so the
`video` request is harmless to an older robot.

`neck_state` example:

```json
{ "t": "neck_state", "ts": 1730812345678.1, "mode": "track",
  "yaw": 0.21, "pitch": 0.05, "goal": { "yaw": 0.22, "pitch": 0.05 },
  "temp_c": { "yaw": 38, "pitch": 41 }, "hw_error": { "yaw": 0, "pitch": 0 },
  "comm_errors": 0, "pose_rx": 10234, "pose_bad": 0 }
```

Optional `neck_state` fields (added 2026-11-12, ignored by peers that don't
know them): `effort_pct` (each servo's motor power, % of full, signed),
`current_ma`, `supply_v`. A large effort while the neck is still means a
servo is pushing against a load to hold its goal.

`mode` is `track` (following the head), `hold` (not armed, or pose stopped for 250 ms)
or `center` (PC gone for 2 s, a `center` command, or shutting down).

## Map (optional, added 2026-11-28 in g1-isaac-sim)

A robot that builds a map adds two data channels on its leg; the PC always offers them to
the Quest. A robot without them (the real `neck_agent` today) works as before, so
`protocol_version` stays 1.

| Label | Leg | Settings | Payload |
|---|---|---|---|
| `map` | robot → PC → Quest | reliable, ordered | map messages: mesh blocks |
| `map_pose` | robot → PC → Quest | unordered, `maxRetransmits: 0` | map messages: the robot's pose, ~30 Hz |

A **map message** is one version byte (`1`), then records, little-endian, each starting
with a kind byte. Messages stay under `map.max_message_bytes` (60000) in `constants.json`.

| Kind | Record | Size |
|---|---|---|
| 1 `BLOCK` | `i32 bx, by, bz` · `f32 block_size` · `u16 n_vertices` · `u16 n_triangles` · `i16 xyz` per vertex (offset from the block centre, `block_size / 16384` per step) · `u16` ×3 corners per triangle | 21 + 6·nv + 6·nt |
| 2 `DELETE` | `i32 bx, by, bz` | 13 |
| 3 `CLEAR` | nothing: forget every block | 1 |
| 4 `POSE` | `f64 t` (sim seconds) · `f32 x, y, z` · `f32 qx, qy, qz, qw`: map frame → robot frame | 37 |

Positions are in the map frame (ROS: x forward, y left, z up). The definition in code:
`neck_server/map_blocks.py` (Python) and `web/map_blocks.js` (the page); tests check that
they agree.

Behaviour:

- Each time the robot's `map` channel opens, the robot asks its map source for a full
  resync (`CLEAR`, then every block).
- The PC keeps the newest copy of every block. When the Quest's `map` channel opens it
  sends `CLEAR` and the whole map first, then changes. It sends only while the channel's
  buffer is under `map.quest_buffer_bytes`, coalescing a block's updates, so a slow link
  gets the newest map instead of a backlog.
- `map_pose` is relayed as it comes; only the newest matters.
- The Quest draws the map life-size: the robot frame stands where the operator stood at
  the last recenter, facing where they faced, with the map's floor on the real floor
  (`local-floor`).
