# boids_node

A minimal Reynolds boids controller for a single drone. It runs as a ROS 2 (Jazzy) Python node
on the wingman's companion computer. It tracks the neighbors that its cameras report and, at a
fixed rate, computes cohesion, separation, alignment and height matching. It turns those into a
body-frame velocity command, and turns so that the closest neighbor stays in the middle of the
camera that sees it.

Everything is in the drone's own body frame, FLU (x forward, y left, z up), with the drone at
the origin.

## Interface

| | Topic | Type | Content |
|---|---|---|---|
| Sub | `markers` | `visualization_msgs/MarkerArray` | One marker per detected neighbor. Only `id`, `action` and `pose.position` are used. Position is in the body frame. Markers with id 0 are ignored. |
| Sub | `fc_vel` | `geometry_msgs/TwistStamped` | Our velocity (`linear`, m/s) and body rate (`angular`, rad/s), FLU. Optional, but needed for good damping and rotation compensation. |
| Sub | `fc_rdy` | `std_msgs/Bool` | True while the flight controller follows commands (Guided). |
| Pub | `~/cmd_vel` → `/boids/cmd_vel` | `geometry_msgs/TwistStamped` | `linear`: velocity command, FLU. `angular.z`: a relative heading change in rad (positive = turn left), re-sent with every message; 0 holds the heading. It is **not a rate**. |

The bridge (`mav_ros2/`) forwards `cmd_vel` to ArduPilot as `SET_POSITION_TARGET_LOCAL_NED` in
`MAV_FRAME_BODY_FRD`, using relative yaw. **ArduPilot must be patched to treat yaw in BODY_FRD as
relative.** Stock firmware reads it as an absolute heading, and the drone turns toward north.
See [CLAUDE.md](CLAUDE.md).

## Running

```bash
source /opt/ros/jazzy/setup.bash
python3 boids_node.py --ros-args -r markers:=/your/markers -p w_alignment:=3.0 -p max_speed:=1.5
```

Parameters are read **once at startup**. Changing them with `ros2 param set` has no effect, so
restart the node instead.

## How the command is built

Each `markers` message updates the tracks of the neighbors it contains. Several cameras can
publish to the same topic, each with only its own detections; the marker `id` must be unique per
neighbor drone and the same in every camera. Then, every `1/control_rate` seconds, using all live
tracks:

1. **Filter.** Each neighbor's position is tracked with an alpha-beta filter, which also estimates
   that neighbor's own ground velocity `u`. The prediction accounts for our velocity and rotation
   from `fc_vel`. Each step predicts every track to the current time. A neighbor that is not
   detected keeps acting on its predicted position (it *coasts*), so it is carried across a blind
   wedge between cameras. It is dropped after `track_timeout` if it was seen only once, or after
   `coast_time` once it has a velocity estimate. When it is seen again after coasting, its
   position is reset to the measurement.
2. **Acceleration.** The rules give an acceleration:
   ```
   acc = w_cohesion · centroid_xy                                 (pull toward neighbors)
       + w_height   · centroid_z                                  (match height)
       + w_separation · Σ −p̂·(1/d − 1/separation_distance)        (push apart; horizontal only, d < separation_distance)
       + w_alignment  · (mean u − v_self)                         (match velocity; also the damping)
   v_self = damp_measured · fc_vel + (1 − damp_measured) · current command
   ```
3. **Velocity command.** `cmd += clamp(acc, max_accel)·dt`, then clamp to `max_speed`. The stored
   command is rotated if the body turns, so it stays fixed in the world.
4. **Heading.** The closest neighbor (horizontal distance) is turned toward the middle of the
   camera that sees it, as far as possible from the blind wedges between cameras: `angular.z =
   clip(yaw_gain·e, ±max_yaw_rate)·dt`, where `e` is its bearing off the nearest camera axis
   (never more than ±45°). The target changes only when another neighbor is `yaw_switch_margin`
   closer. Other neighbors are not considered.

## Parameters

### Following behaviour

| Parameter | Default | Unit | What it does |
|---|---|---|---|
| `neighbor_radius` | 5.0 | m | Ignore detections farther than this. |
| `w_cohesion` | 0.25 | 1/s² | Horizontal pull toward the neighbors' centroid, per metre of offset. |
| `w_height` | 0.75 | 1/s² | Vertical pull: matches the neighbor's height so it stays inside the narrow (±20°) vertical view. Higher values chase the apparent height change caused by our own pitch. |
| `separation_distance` | 2.4 | m | Range where separation acts. It fades to zero at this distance. |
| `w_separation` | 6.0 | m²/s² | Strength of the horizontal push away. It grows as 1/d at close range. |
| `w_alignment` | 3.0 | 1/s | How fast our velocity converges to the neighbors' velocity. It is also the braking that makes the pull and push settle, and it slows us when a neighbor approaches. |
| `damp_measured` | 0.5 | 0–1 | Share of *measured* velocity (`fc_vel`) vs our own *command* in `v_self`. Measured velocity corrects drift (wind), but it reaches us through the drone's ~0.3 s response. With too much of it, the braking overshoots and the drone oscillates at ~0.4 Hz. The command has no delay, but it ignores drift. |

**Following distance.** Cohesion and separation balance at one distance d*, where
`w_cohesion·d = w_separation·(1/d − 1/separation_distance)`. With the defaults, d* ≈ 2.0 m.

| Change | New d* |
|---|---|
| `separation_distance` 2.2 / `w_separation` 8.0 | ≈ 1.94 m |
| `separation_distance` 2.6 / `w_separation` 5.0 | ≈ 2.05 m |
| `w_cohesion` 0.5 (defaults otherwise) | ≈ 1.77 m |

**Smoothness.** The spring stiffness around d* is `k = w_cohesion + w_separation/d*²` (1.75 /s²
with the defaults). The damping ratio is `w_alignment / (2·√k)`, which is about 1.1 with the
defaults: no overshoot. Below about 0.7 the drone will swing around d*.

**Stability limit.** `damp_measured × w_alignment` is the gain of the loop that passes through
the drone's response delay. With the ~0.3 s delay measured on 2026-11-25:

| `damp_measured × w_alignment` | Phase margin |
|---|---|
| 3.0 | 4–14° (oscillated) |
| 1.5 | 40–51° (default) |
| 1.0 | 55–64° |

Keep the product at about 1.5 or less unless the drone's response gets faster.

### Heading

| Parameter | Default | Unit | What it does |
|---|---|---|---|
| `yaw_gain` | 1.5 | 1/s | Turn rate per radian of bearing error. 0 holds the heading. |
| `max_yaw_rate` | 0.5 | rad/s | Turn rate limit; keep it below `ATC_RATE_WPY_MAX` (30°/s). |
| `camera_spacing` | 90 | deg | Angle between camera axes; the first camera looks forward. |
| `yaw_switch_margin` | 0.3 | m | Keep centering the same neighbor until another one is this much closer. |

### Speed limits

| Parameter | Default | Unit | What it does |
|---|---|---|---|
| `max_speed` | 1.5 | m/s | Limit on the velocity command. If the leader flies faster than this, we fall behind and lose it at range (1.0 until 2026-12-15, when both wingmen lost the leader this way). |
| `max_accel` | 2.0 | m/s² | Limit on how fast the command changes. |

### Filter

| Parameter | Default | Unit | What it does |
|---|---|---|---|
| `filter_alpha` | 0.6 | 0–1 | How much of each new measurement goes into the position estimate. Lower is smoother but lags more. |
| `filter_beta` | 0.2 | 0–1 | How much each new measurement corrects the neighbor-velocity estimate. Lower is smoother but slower to notice when the neighbor changes speed. Since 2026-11-25 this lag affects only the leader's velocity estimate, not our own damping, so lowering it is safe for stability. |

Both are tuned for ~21 Hz WhyCon detections with about 1 cm depth noise. 1.0 / 1.0 means no
filtering.

### Safety

| Parameter | Default | Unit | What it does |
|---|---|---|---|
| `timeout` | 1.0 | s | If no neighbor is detected for this long and no track is still coasting, one zero command (hover) is sent and the node stays silent until the next detection. Empty `markers` messages don't count as detections. It is also the maximum age of `fc_vel` that is still used. |
| `track_timeout` | 0.3 | s | A neighbor seen only once (no velocity estimate yet) and not detected again for this long is dropped. Until then it acts through its filter prediction. |
| `coast_time` | 1.5 | s | A neighbor with a velocity estimate that is not detected for this long is dropped. Until then it coasts on its prediction, which carries it across a blind wedge between cameras. On 2026-12-09 the leader took 1.8 s to cross from the right camera to the front one, and without coasting the watchdog stopped us halfway. Longer coasting also keeps a misread id (seen twice) acting for longer. |
| `control_rate` | 30.0 | Hz | Rate of the control step and of `cmd_vel`, independent of how many cameras publish. |
| `require_fc_ready` | true | bool | Hold the command at zero while `fc_rdy` is false. When Guided starts, the command continues from the measured velocity instead of a stale one (anti-windup). Set it to false only for bench tests without the bridge. |

## Known limitations

- **Blind wedges.** The four cameras (front, left, back, right, ±40° each) leave about 10° unseen
  at ±45° and ±135°. The heading keeps the closest neighbor out of them, but not the others: a
  neighbor in a wedge stays unseen until it or we move. A neighbor coasts on its prediction for up to `coast_time`; once nothing is left to
  coast on, we stop and wait.
- **Pitch moves the neighbor in the image.** Nose-down pitch moves it up in the image, and strong
  pitch (> 6°) can push it out of the vertical view.

## Analysis and simulation

[analysis/](analysis/) contains:
- a one-command flight report: `analyze_flight.py`;
- a replay of recorded inputs through any node version: `replay.py`;
- a closed-loop sim with the measured drone response and gusts: `sim_closed_loop.py`, for trying
  parameter changes before flying;
- a 2D flock sim (leader + several wingmen, four cameras, heading): `sim_flock.py`.

Usage is in [CLAUDE.md](CLAUDE.md).
