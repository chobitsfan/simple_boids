# boids_test

`boids_node.py` is a single-file ROS 2 (Jazzy, Python) Reynolds boids controller. It runs on
the **wingman**, a quadcopter that follows the **leader**, which a human flies manually. The
cameras are on the wingmen; the wingman sees the leader and commands its own body-frame
velocity and heading.
The work is iterative: the user flies, sends the logs, we analyze, fix, simulate, commit,
and the user flies again.

## Setup

- **Camera on the wingman:** WhyCon marker detection at ~21 Hz, about 0.04 s delay and ~1 cm depth noise.
  The field of view is about ±30° horizontal and ±20° vertical, and detection works out to ~3 m.
  Detections arrive as `markers` (MarkerArray, the leader's position in the wingman's body frame, FLU).
- **Three cameras per drone (from 2026-12):** forward, left and right. All three publish to the
  same `markers` topic, each message holding only that camera's detections, already transformed
  into the body frame. Marker ids are unique per drone and the same in every camera. More than
  two drones, in any formation, are planned.
- **Leader markers.** Until 11-25 the leader had one marker, on its back: detected 97–100% of
  the time when the leader's heading is within ±60° of the line of sight from the wingman, and 0% from the side (60–120°).
  This caused the 26.7 s loss on 11-25 14:02. **From 12-04 the leader has three markers with the same id
  (2): tail, left and right side.** On 12-04 the wingman saw the leader side-on (heading vs line of sight −120..−90°)
  for about 18 s with 100% detection; the other side (+60..+120°) was not sampled. The leader's front
  has no marker. Two of the leader's markers are in the same message 13% of the time, about 0.12 m apart; the
  node uses the first and ignores the second.
- **WhyCon misreads ids now and then:** 7 of 3678 detections on 12-04 (ids 0 and 1), always in a
  message that also held the leader's real id. Five were its second marker read as id 1; two had the wrong
  range (0.6 m short of the leader). Each became a phantom neighbor for `track_timeout`, and separation
  from it kicked the command by up to 0.5 m/s. The node ignores id 0 (user's
  decision, 2026-12-04); otherwise misreads are not handled in `boids_node.py`: don't add other
  id filtering or track confirmation there.
- **Bridge:** `mav_ros2/my_mav_ros2.cpp`. It runs on the wingman's companion computer, is untracked here,
  and is the user's code. It converts `/boids/cmd_vel` into `SET_POSITION_TARGET_LOCAL_NED` with
  `MAV_FRAME_BODY_FRD` and type_mask `0x9C7` (velocity + yaw, yaw rate ignored), sending
  velocity `(x, -y, -z)` and yaw `-angular.z`. It publishes:
  - `fc_vel` (TwistStamped, FLU body velocity and body rates, from ATTITUDE_QUATERNION and
    LOCAL_POSITION_NED, 20 Hz, about 0.06 s latency).
  - `fc_rdy` (Bool, true in Guided, custom_mode 4).
- **ArduPilot:** a 4.7.0 fork in `../ardupilot`, with two user patches.
  - BODY_FRD velocity is rotated with `ahrs.body_to_earth()`.
  - `GCS_MAVLink_Copter.cpp` (~line 1091) also sets `yaw_relative` for `MAV_FRAME_BODY_FRD`.
    **Without this patch the yaw field is read as an absolute heading and the wingman turns toward north.**
- **Relevant FC parameters:** `boids_wingman.param` is a snapshot. Read the PARM messages in each
  log: they change. `PSC_JERK_NE` was 10 on 11-25 and **5 on 12-04**, when the wingman log also had
  `MAV_SYSID` 5 (was 1) and new compass, IMU and RC calibrations.
  - `GUID_OPTIONS` 4 and `GUID_TIMEOUT` 3.
  - `WP_YAW_BEHAVIOR` 0 (hold yaw).
  - `ATC_RATE_WPY_MAX` 30 in the 11-25 and 12-04 logs, which caps Guided yaw at 30°/s, just
    above `max_yaw_rate` 0.5 rad/s (28.6°/s); `ATC_ACC_Y_MAX` 306; `PILOT_Y_RATE_TC` 0.
  - `WP_ACC` 2.5.
- **The companion clock is wrong.** Bag folder names don't match the flight date. Align the bag
  to the FC log by cross-correlating |cmd_vel| with GUIP (`analysis/flight.py` does this). The
  leader log is aligned to the wingman log through GPS time.

## Conventions

- Everything in the node uses the wingman's body frame, FLU (x forward, y left, z up).
- `cmd_vel.twist.linear` is the velocity command.
- `cmd_vel.twist.angular.z` is **not a rate.** It is a relative heading change in radians
  (positive = turn left), re-sent with every message, and 0 holds the heading. ArduPilot adds it
  onto its own heading target, and each message *replaces* the unconsumed remainder.
- MAVLink and ArduPilot use FRD/NED, so the bridge negates y, z and yaw.
- Call the drones **wingman** and **leader**, never A and B (user's request, 2026-12-04).

## Node design, and why

- **Velocity command:** `vel += clamp(acc, max_accel)·dt`, then clamp to `max_speed`. The stored
  command is rotated by `−w×vel·dt` so that it stays fixed in the world while the wingman rotates.
- **Rules,** applied to the filtered neighbor positions `p_i`:
  - **Cohesion:** horizontal `w_cohesion`.
  - **Height matching:** a separate vertical gain, `w_height` 0.75. Higher values chase the
    apparent height change caused by the wingman's own pitch.
  - **Separation:** horizontal only, `w_sep·(1/d − 1/sep_dist)`. It fades to zero at `sep_dist`.
    The earlier step version had no equilibrium with cohesion, so the wingman bounced across `sep_dist`
    (commit `3843777`). With sep 2.4 and weight 6.0, the wingman settles at about 2.0 m.
  - **Alignment:** `w_ali·(u − v_self)`. Its `−v_self` part is the damping that lets the spring
    terms settle.
- **Filter:** an alpha-beta filter (0.6 / 0.2) on position and on the neighbor's *ground* velocity
  `u`, in body axes. The prediction uses `u − v_meas` (from `fc_vel`) and rotates by `−w×`. This
  keeps the filter's ~0.24 s velocity lag out of the wingman's own damping loop, and a bias in `fc_vel`
  cancels out (`3843777`).
- **`damp_measured` 0.5:** `v_self = 0.5·fc_vel + 0.5·command` (`4dae6cf`).
  - Our command→velocity response is about 0.3 s, so damping only the measured velocity at
    gain 3 left 4–14° of phase margin and oscillated at 0.4 Hz.
  - Damping only the command lets gusts push the wingman to about 0.7 m from the leader in the sim.
- **Yaw:** the step is `clip(yaw_gain·bearing, ±max_yaw_rate) · min(dt, 0.1)`.
  - Scaling by dt makes `yaw_gain` a rate gain in 1/s. A fixed step per message turns at about
    21·k per second and oscillated in the sim.
  - The dt cap stops a single late step after a gap from bypassing `max_yaw_rate`.
  - A relative step was chosen over a yaw-rate command because if the link dies, the wingman stops turning
    instead of spinning until `GUID_TIMEOUT`.
- **Anti-windup:** while `fc_rdy` is false, the command is zero. On entering Guided, it restarts
  from the measured velocity (`require_fc_ready`).
- **Tracks and timing:** a `markers` message updates only the tracks it contains; a track is
  dropped after `track_timeout` (0.3 s) without a detection. The command is computed on a
  `control_rate` (30 Hz) timer from all live tracks, each predicted to the current time.
  Computing once per message, from that message alone, broke with three cameras: each message
  wiped the other cameras' tracks, so alignment (the damping) never got a velocity estimate,
  and every rule acted at about a third of its weight. In the sim with `--cams 3 --empty`, the
  old node let the leader come within 0.75 m and lost it in the weave.
- **Watchdog:** after `timeout` (1 s) with no detection (empty messages don't count), one zero
  command is sent and the tracks are cleared, so the wingman stops and waits.

### Ideas already rejected

- Reducing height matching when the leader is close: that causes bottom exits exactly then.
- A fixed yaw step per message.
- Lowering `w_ali` alone: it only halves the oscillation and weakens braking.
- Damping only the commanded velocity: gusts push the wingman too close.

## Measured wingman response (refit every flight; it changes)

| Flight | x | y | z |
|---|---|---|---|
| 11-19 (`PSC_JERK_NE` 5) | 0.82 + 0.12 s | 1.00 + 0.18 s | – |
| 11-19 16:03 (jerk 10) | 0.37 + 0.06 s | 0.32 + 0.12 s | 0.17 + 0.24 s |
| 11-25 09:58 | 0.46 + 0.08 s | 0.12 + 0.30 s | 0.30 + 0.28 s |
| 11-25 14:02 | 0.10 + 0.30 s | 0.08 + 0.36 s | 0.28 + 0.30 s |
| 12-04 15:04 (jerk 5) | 0.68 + 0.16 s | 0.46 + 0.18 s | 0.20 + 0.18 s |

Each cell is a first-order time constant plus a delay. ATT.Yaw tracks ATT.DesYaw within about
1–1.6° RMS.

## Flight history

| Flight (FC log time) | Data in repo root | Result → change |
|---|---|---|
| 11-19 10:05 | `rosbag2_2026_11_19-10_05_12`, `2026-11-19 10-18-52.bin` | The bridge typo sent VD as N; response fitted → anti-windup and retune (`ac7ab72`) |
| 11-19 16:03 | `rosbag2_2026_11_19-16_03_59`, `2026-11-19_16-33-38.bin` | 20% out of view, mostly vertical exits → height matching (`b950d93`) |
| 11-20 14:45 | `rosbag2_2026_11_20-14_45_08`, `2026-11-20_15-01-25.bin` | 12% out of view, side exits → yaw tracking (`bb1656a`) |
| 11-23 14:36 | `rosbag2_2026_11_23-14_36_02`, `2026-11-23_15-09-03.bin` | 3% out of view, azimuth RMS 4°: yaw works |
| 11-23 14:40 | `rosbag2_2026_11_23-14_40_32`, `2026-11-23_15-15-45.bin` | 16% out of view: the leader at 1.1 m/s exceeded `max_speed`, detection dropped out, the watchdog stopped the wingman |
| 11-25 09:58 | `rosbag2_2026_11_23-15_45_39`, `2026-11-25_09-58-12_{wingman,leader}.bin` | 0.4 Hz oscillation with the leader hovering → filter and smooth separation (`3843777`) |
| 11-25 14:02 | `rosbag2_2026_11_25-12_50_15`, `2026-11-25_14-02-02_{wingman,leader}.bin` | Horizontal fixed; vertical 0.4 Hz remained; 26.7 s loss from leader yaw → `damp_measured` (`4dae6cf`) |
| 12-04 15:04 | `rosbag2_2026_12_04-14_41_49`, `2026-12-4-15-04-04_{wingman,leader}.bin` | Flew `5e2d638` with one camera; leader carried three markers. 0% out of view (no gap > 0.1 s in 115 s), azimuth RMS 2.7°. Vertical 0.4 Hz gone: vz 0.25–0.6 Hz share 71% → 16%, pitch RMS 4.8° → 2.4°. The leader was slower than on 11-25 (p90 0.72 vs 1.09 m/s). Closest 1.41 m when the leader braked, with `PSC_JERK_NE` 5. Misread ids kicked the command by up to 0.5 m/s → the node ignores id 0 (**not yet flown**) |

## Analysing a flight

```bash
source /opt/ros/jazzy/setup.bash      # pymavlink is in user site-packages: don't use python -I
R=/home/chobits/src/simple_boids; A=$R/analysis; W=/tmp/boids_work; mkdir -p $W && cd $W
python3 $A/bag2npy.py $R/rosbag2_<...> f1      # -> f1_*.npy
python3 $A/binload.py $R/<wingman>.bin w.npz
python3 $A/binload.py $R/<leader>.bin l.npz
python3 $A/analyze_flight.py f1 w.npz l.npz      # leader log optional
python3 $A/sim_closed_loop.py --tau 0.68,0.46,0.20 --delay 0.16,0.18,0.18 damp_meas=0.7
```

`analyze_flight.py` prints:
- clock alignment;
- how closely a replay through the repo node matches the flown commands, which tells you
  whether that code was flown;
- out-of-view time and gaps;
- oscillation spectra;
- the response fit and damping-loop phase margins (want more than ~35°);
- the cause of each gap;
- marker visibility against leader heading;
- yaw tracking.

`sim_closed_loop.py` runs the real node against the fitted response and adds gusts
(`--cams 3 [--empty]` models three cameras publishing in turn). Without gusts,
a marginal loop looks stable. Use `--node old.py` to compare against another version
(`git show <rev>:boids_node.py > old.py`). `replay.py` replays a flight's inputs through any node
version. `sim_yaw.py` simulates the 2D heading loop.

## Open items (most useful first)

1. **`PSC_JERK_NE` is 5 in the 12-04 log** (10 on 11-25). The x response slowed to 0.68 s, and
   the wingman braked about 1.3 s behind its command when the leader stopped, which gave the 1.41 m closest approach.
   Phase margins are still above 35° (x 37°, y 42°, z 54° at damping gain 1.5).
2. **Leader marker visibility:** the side markers work. Only one side has been seen side-on in
   flight, and the leader's front still has no marker.
3. **Coast through short gaps** (about 1.5–2 s) on the filter's prediction instead of stopping at
   `timeout`. Stopping while the leader moves away turns short dropouts into long losses.
4. **`max_speed` 1.0 is below the leader's p90 of 1.1 m/s** (11-25; 0.72 on 12-04, max 1.95).
   Try about 1.5 in the sim first.
5. **Pitch-induced vertical exits** (every one up to 11-25 had pitch > 6°; none on 12-04, where
   pitch stayed within ±4°): tilt the camera, add a gimbal, or compensate for pitch.
6. **Yaw with three cameras and N drones:** turning toward the centroid only fits one leader ahead.
   - Aligning heading with the command velocity alone fails. In a 2D sim (2026-12-04) the wingman
     turned at the same moment as the leader, while the leader was still about 2.5 s ahead on the
     path. The leader swung 50–65° to
     the outside of the turn, out of the forward view and into the 30–60° blind spot, and was
     lost in every 90° turn.
   - What worked in that sim: velocity alignment as the preference (speed-gated 0.3–0.7 m/s,
     angle gate ±135°), clamped so that every tracked neighbor stays within ±15° of its camera's
     axis (0°, ±90°). No losses with one camera or three. The cost: the leader sits up to 15–20°
     off-centre instead of within 7°.
   - Still needed: an N-drone sim with neighbors in different cameras, including the case where
     no heading keeps all of them near an axis.
7. **Bridge:** add `armed && !landed` to `fc_rdy` (left out on purpose for handheld tests), and fix
   the shared `buf` that is reused for sends inside parsing.

## Working agreements

- Commit only when the user asks. After committing, give a short flight-test checklist.
- Before changing the control law, check it with `sim_closed_loop.py` (with gusts) and with loop
  margins from the latest fitted response.
- Flight data (`*.bin`, `rosbag2_*`) stays local and is git-ignored.
