# boids_test

`boids_node.py` is a single-file ROS 2 (Jazzy, Python) Reynolds boids controller. It runs on
every **wingman**. The flock is one **leader**, which a human flies manually and which runs no
node, and several wingmen. There is no formation: each wingman flocks with every drone it sees
(leader and other wingmen alike) and commands its own body-frame velocity and heading
(it turns to keep its closest neighbor in the middle of a camera).
The work is iterative: the user flies, sends the logs, we analyze, fix, simulate, commit,
and the user flies again.

## Setup

- **Flock (from 2026-12-07):** one human-flown leader and several wingmen, all carrying the same
  cameras and markers. The node does not know which neighbor is the leader and treats all alike.
- **Cameras: four per drone (from 2026-12-07),** at 0°, 90°, 180° and 270° (front, left, back,
  right), each about 80° horizontal × 50° vertical (±40° / ±25°). Horizontal coverage is 320°:
  four blind wedges about 10° wide at ±45° and ±135°, plus everything more than 25° above or
  below the horizon (a drone directly above or below is never seen). Neighboring views do not
  overlap, so one drone is normally in one camera at a time.
  - All cameras publish to the same `markers` topic, each message holding only that camera's
    detections, already transformed into the body frame (FLU).
  - WhyCon detection was ~21 Hz per camera, about 0.04 s delay and ~1 cm depth noise, out to
    ~3 m, with the old ±30° × ±20° lenses. **Range and noise with the 80° lenses are not yet
    measured**; with the same sensor, a wider lens shortens the range.
  - **What actually flew:** the four-80°-camera setup has not flown yet. On 12-09, 12-15 and
    12-16 the wingmen still had the old ±30° × ±20° lenses, one or two per drone. On 12-16
    wingman 1 had front and right cameras, and wingman 3 front and left (user, 2026-12-16).
    - Wingman 3's left camera worked: left detections at 78–116° on 12-15 and 58–115° on 12-16.
    - **Wingman 1's right camera produced no detections, on 12-15 or 12-16.** On 12-16, wingman 3
      was 1.5–2.8 m off its right (−70° to −105°) for 30 s (32–64 s), within 0.4 m in height,
      showing its left side square-on. Wingman 3 saw wingman 1 at the same time. Wingman 1
      detected nothing. Not yet known: whether that camera was installed on 12-15, and whether
      its detections reached the `markers` topic (bags hold only messages with detections, so
      a silent camera can't be told from an empty view). The user fixed it on 2026-12-16,
      after that flight. On 12-17 it worked: 318 detections of wingman 3 at −59° to −99°.
    - Test each camera on the ground before every flight: hold a marker in its view and check
      `ros2 topic echo markers`. Ask which cameras are installed on each wingman before every
      flight.
  - History: one forward camera until 12-04; a forward/left/right
    three-camera layout was planned for 2026-12 and never flown.
- **Markers: four per drone (from 2026-12-07):** tail, left, right and front, all with the drone's
  id. Ids differ between drones. A drone is a neighbor with the id of its markers.
  - History: until 11-25 the leader had one marker, on its back: detected 97–100% of the time
    when its heading was within ±60° of the line of sight, 0% from the side (the 26.7 s loss on
    11-25 14:02). On 12-04 it had tail and side markers (id 2) and was seen side-on for about
    18 s with 100% detection. Two of its markers were in the same message 13% of the time,
    about 0.12 m apart; the node uses the first and ignores the second.
  - 12-15: every drone carried tail and side markers, no front marker (leader id 2, wingman 1
    id 1, wingman 3 id 3). The detection rate by the target's heading against the line of sight
    (0° = tail) was measured while GPS, bias-corrected against the camera, put the target in view
    at 1.0–2.8 m. Wingman 3 saw wingman 1 91–93% of the time at 30–90°, 57% at 90–120° and
    45% at 120–150°. Wingman 1 saw the leader 96–98% within ±60°. So side markers work out
    to about 90°; from ahead of the side, detection falls off.
  - 12-16 (same markers): both of wingman 3's watchdog stops (3.3 s and about 1 s) came with the
    leader 2.0–2.4 m away, centred in wingman 3's left camera, and 95–101° off its tail, i.e.
    side-on and slightly nose-first. A front marker would have covered both stops.
  - Tail and side markers of one drone read the same range: on 12-16, two markers of the
    leader were in one message 13% of the time, 0.16 m apart, with ranges 0.05–0.08 m apart
    (median). The range error against bias-corrected GPS does not depend on which face is
    visible, so the markers are not different sizes (checked 2026-12-16).
- **WhyCon misreads ids now and then:** 7 of 3678 detections on 12-04 (ids 0 and 1), always in a
  message that also held the leader's real id. Five were its second marker read as id 1; two had the wrong
  range (0.6 m short of the leader). Each became a phantom neighbor for `track_timeout`, and separation
  from it kicked the command by up to 0.5 m/s. The node ignores id 0 (user's
  decision, 2026-12-04), so no drone may carry id 0. With several drones a misread can also
  hit another drone's real id. On 12-15 (leader id 2, wingmen ids 1 and 3), all 89 "id 3"
  detections on wingman 1 (2.7%, mostly beyond 3 m) were the leader read as 3. Each was 0.08 m
  from the leader's real marker, and wingman 1 never actually saw wingman 3. Wingman 3 also
  read its own id 3 (12 times) and id 0 (11 times). So ids 2 and 3 get confused, and id 3 on a
  drone is risky.
  On 12-16 (same ids) misreads were rarer.
  - Wingman 1: 8 of 3843 detections (0.2%): its own id 1 six times, id 0 once, id 3 once.
    The two other "id 3" detections were wingman 3 itself, the first time wingman 1 saw it.
  - Wingman 3: 28 of 4147 (0.7%). 14 were ids 1 and 2 swapped (each read at the other drone's
    position), 11 its own id 3 and 3 id 0.
  - One swap was enough to matter, because the track it hit already had a velocity estimate
    (see open item 2).
  Otherwise misreads are not handled in `boids_node.py`: don't add other
  id filtering or track confirmation there.
- **Range outliers:** single readings, or short runs, 0.4–1.3 m off at the same bearing. On
  12-16:
  - Wingman 1 had 44 jumps of more than 0.4 m within 0.1 s on the leader, most of them single
    frames that jumped and came back. They clustered at 141.7–143.4 s, where a second "id 2"
    (twice "id 1") 0.5 m short of the leader, on the same bearing, appeared next to the real
    one.
  - Wingman 3 had 10 on the leader and 4 on wingman 1. At 156.5–157.8 s it read the leader at
    1.5 m against a true 2.0 m.
  The 12-15 and 12-04 logs had the same kind (see open item 2).
- **Bridge:** `mav_ros2/my_mav_ros2.cpp`. It runs on each wingman's companion computer, is untracked here,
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
    above the old `max_yaw_rate` 0.5 rad/s (28.6°/s); `ATC_ACC_Y_MAX` 306; `PILOT_Y_RATE_TC` 0.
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
- **Yaw: center the closest neighbor in its camera** (user's idea, 2026-12-07; it replaced a
  short-lived fixed heading, `a0bd72e`, and the older "turn toward the neighbors ahead", `c7e57af`).
  - Error `e` = the closest neighbor's horizontal bearing off the nearest camera axis
    (`camera_spacing` 90°), so |e| ≤ 45° and no turn is ever larger. Centered, it is 40° from a wedge.
  - The step is `clip(yaw_gain·e, ±max_yaw_rate) · min(dt, 0.1)`, `yaw_gain` 1.5, `max_yaw_rate` 0.5.
    Scaling by dt makes `yaw_gain` a rate gain in 1/s (a fixed step per message oscillated in the
    sim); the dt cap stops one late step after a gap from bypassing `max_yaw_rate`.
  - The target changes only when another neighbor is `yaw_switch_margin` (0.3 m) closer: three
    drones about 2 m apart are nearly equidistant, and each switch is a 20–30° turn.
  - Each wingman's yaw loop is independent: bearings in the world don't depend on headings, and
    two wingmen centering each other want the same heading mod 90°, so they don't fight.
  - A relative step was chosen over a yaw-rate command because if the link dies, the wingman stops
    turning instead of spinning until `GUID_TIMEOUT`.
  - With one forward camera it reduces to the old law: identical results in `sim_yaw.py`.
- **Anti-windup:** while `fc_rdy` is false, the command is zero. On entering Guided, it restarts
  from the measured velocity (`require_fc_ready`).
- **Tracks and timing:** a `markers` message updates only the tracks it contains. An undetected
  track coasts on its prediction: it is dropped after `track_timeout` (0.3 s) if it has no
  velocity estimate (seen once), after `coast_time` (1.5 s) if it has one; on re-detection after
  coasting its position snaps to the measurement. The command is computed on a
  `control_rate` (30 Hz) timer from all live tracks, each predicted to the current time.
  Computing once per message, from that message alone, broke with three cameras: each message
  wiped the other cameras' tracks, so alignment (the damping) never got a velocity estimate,
  and every rule acted at about a third of its weight. In the sim with `--cams 3 --empty`, the
  old node let the leader come within 0.75 m and lost it in the weave.
- **Watchdog:** once `timeout` (1 s) has passed with no detection (empty messages don't count)
  *and* no track is left coasting, one zero command is sent, so the wingman stops and waits.
- **Coasting, and why** (2026-12-09, first flown 12-15): the yaw holds a neighbor in its current
  camera, so a handoff happens only when the neighbor outruns the yaw cap, and then it creeps
  through the wedge. Without coasting the track dropped after 0.3 s and the watchdog stopped
  the wingman (1.8 s unseen in flight; 6.4 s in the sim when the leader stopped in the wedge).
  - Handoff sim (front and right cameras at ±30°, leader sweeping right to front around the
    wingman): at 60°/s, 6.4 s unseen and 5.3 s stopped → 1.2 s unseen, no stop. 30, 45 and
    90°/s unchanged; at 75°/s 0.6 → 1.0 s unseen and closest 1.06 → 0.83 m.
  - `sim_closed_loop.py` (12-09 response, one and three cameras): identical to before.
  - `sim_flock.py`: pair-unseen time 24 → 18% (dash), 8.2 → 7.0% (tour). Closest approach
    1.44 → 1.11 m in the dash, but only because without coasting both wingmen had lost the
    leader in that run; with it they followed its hard stop. At every closest approach all
    tracks were fresh detections, none coasting.
  - Replay of the 12-09 flights: watchdog silence 7.0 → 3.7 s (11:20) and 1.4 → 0.2 s (11:24)
    on the leader id alone.
  - Rejected: fading the coasted velocity (time constant 0.5 or 1.0 s) did not help the dash and
    broke the 75°/s handoff (5.7 s unseen); coasting 1.0 s instead of 1.5 s was no better.
  - **Cost:** a misread id seen twice within 0.3 s gets a velocity estimate and coasts too. About
    a third of the 12-09 misreads came in such pairs; in replay, the time misreads moved the
    command by more than 0.2 m/s grew from 8.7 to 24.2 s (11:20) and 10.4 to 22.9 s (11:24).
    On 12-16 a single wrong reading did the same to a track that already had a velocity
    estimate (open item 2).

### Ideas already rejected

- Reducing height matching when the leader is close: that causes bottom exits exactly then.
- A fixed yaw step per message.
- Lowering `w_ali` alone: it only halves the oscillation and weakens braking.
- Damping only the commanded velocity: gusts push the wingman too close.
- Heading from a 1/d²-weighted average over all neighbors of their offset from camera center
  (circular mean of 4·bearing): worse than the closest neighbor alone in `sim_flock.py`
  (closest approach 0.86 vs 1.21 m with three wingmen, 0.59 vs 1.08 m at 2.3 m range).

## Measured wingman response (refit every flight; it changes)

Rows before 12-15 are one wingman. With several wingmen, fit and record each one
separately (by `MAV_SYSID`): frames and tunes differ.

| Flight | x | y | z |
|---|---|---|---|
| 11-19 (`PSC_JERK_NE` 5) | 0.82 + 0.12 s | 1.00 + 0.18 s | – |
| 11-19 16:03 (jerk 10) | 0.37 + 0.06 s | 0.32 + 0.12 s | 0.17 + 0.24 s |
| 11-25 09:58 | 0.46 + 0.08 s | 0.12 + 0.30 s | 0.30 + 0.28 s |
| 11-25 14:02 | 0.10 + 0.30 s | 0.08 + 0.36 s | 0.28 + 0.30 s |
| 12-04 15:04 (jerk 5) | 0.68 + 0.16 s | 0.46 + 0.18 s | 0.20 + 0.18 s |
| 12-09 11:20 (jerk 10, `MAV_SYSID` 5) | 0.34 + 0.12 s | 0.16 + 0.18 s | 0.18 + 0.14 s |
| 12-09 11:24 (jerk 10, `MAV_SYSID` 5) | 0.48 + 0.12 s | 0.10 + 0.26 s | 0.22 + 0.16 s |
| 12-15 wingman 1 (jerk 10, `MAV_SYSID` 1) | 0.20 + 0.26 s | 0.16 + 0.24 s | 0.26 + 0.10 s |
| 12-15 wingman 3 (jerk 10, `MAV_SYSID` 3) | 0.14 + 0.26 s | 0.18 + 0.24 s | 0.16 + 0.18 s |
| 12-16 wingman 1 (jerk 10, `MAV_SYSID` 1) | 0.26 + 0.20 s | 0.14 + 0.24 s | 0.26 + 0.14 s |
| 12-16 wingman 3 (jerk 10, `MAV_SYSID` 3) | 0.18 + 0.20 s | 0.16 + 0.22 s | 0.22 + 0.12 s |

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
| 12-04 15:04 | `rosbag2_2026_12_04-14_41_49`, `2026-12-4-15-04-04_{wingman,leader}.bin` | Flew `5e2d638` with one camera; leader carried three markers. 0% out of view (no gap > 0.1 s in 115 s), azimuth RMS 2.7°. Vertical 0.4 Hz gone: vz 0.25–0.6 Hz share 71% → 16%, pitch RMS 4.8° → 2.4°. The leader was slower than on 11-25 (p90 0.72 vs 1.09 m/s). Closest 1.41 m when the leader braked, with `PSC_JERK_NE` 5. Misread ids kicked the command by up to 0.5 m/s → the node ignores id 0 (`c7e57af`) |
| 12-09 11:20 | `rosbag2_2026_12_09-10_41_55`, `2026-12-9-11-19-12_leader.bin`, `2026-12-9-11-20-50_wingman.bin` | Flew `869dc0c`. **Camera-handoff test:** the leader was flown fast from the wingman's right to its front on purpose. Two cameras published, front and right (about 36 Hz in all); each detected the leader only within about ±30° of its axis and ±20° vertically, so the wedge between them is −30..−60°. 15% out of view, 15 gaps up to 2.9 s. Closest 0.62 m and 18.6 s under 1.5 m: three times the leader flew at the wingman at 1.5–2.2 m/s while the escape command was pinned at `max_speed` 1.0. At about 1 m the bearing then moved faster than `max_yaw_rate` (yaw at 28.6°/s), the leader left the front view at −29° into the wedge, and after `timeout` the watchdog stopped the wingman blind for 2.5 s with the leader 0.9–1.4 m away (69, 133, 153 s). Misreads 1.5% (ids 3, 1, 0). Leader p90 1.63, max 5.3 m/s. |
| 12-09 11:24 | `rosbag2_2026_12_09-10_47_50`, `2026-12-9-11-24-10_{wingman,leader}.bin` | Flew `869dc0c` (closest neighbor centered). Only one camera published (about 20 Hz, every detection at −90° ± 10°: the leader was held centered in the right view). 14% out of view, 20 gaps of 0.3–1.7 s: 10 vertical exits at body elevation ±20° (the vertical view is about ±20°, not ±25°; wingman roll, RMS 5°, tilts a side camera and added 4–8° in several), 7 range losses at 2.5–3.9 m while the leader flew off (leader p90 1.55, max 3.25 m/s; command at `max_speed` 20% of the time). Closest 0.97 m: the leader flew at the wingman at 1.9 m/s while its escape command was pinned at `max_speed`. Misreads 3% of detections (ids 3, 1, 0; 0.2% on 12-04); in replay they change the command by up to 1.0 m/s, more than 0.2 m/s for 10 s in all. Response faster (`PSC_JERK_NE` 10 again); margins x 45°, y 54°, z 54°. |
| 12-15 12:05 | wingman 1 (id 1): `rosbag2_2026_12_15-11_12_00_w1`, `2026-12-15-12-05-42_w1.bin`; wingman 3 (id 3): `rosbag2_2026_12_15-11_05_23_w3`, `2026-12-15-12-05-46_w3.bin`; leader (id 2): `2026-12-15-12-05-44_leader.bin` | **First flight with two wingmen;** flew `ae3edef` (coasting). Both entered Guided together, 167 s. No ROS cross-talk: each bag held only its own commands (matched its own GUIP, RMS 0.0008), and neither saw the other's markers. Cameras ±30° (see Setup). Wingman 1 followed the leader and never saw wingman 3. Wingman 3 mostly followed wingman 1 at about 2.0 m (leader in 14% of detections). **Both ended blind and hovering:** the leader flew off at 1.0–1.2 m/s, wingman 1's command was pinned at `max_speed`, and it lost the leader at 3.5 m (detection range ~3.5–4 m) at 126 s. The watchdog stopped it for 35 s, while the leader passed 1.1–1.8 m off its right side, outside its front camera, its only working one (GPS bias-corrected against the camera, ±0.15 m). Wingman 3 lost wingman 1 at 1.5 m straight ahead at 121 s, while seeing it 101° off its tail (ahead of its side marker). It coasted 1.5 s, then stopped for the last 44 s (62 s stopped in all). Unseen: wingman 1 31%, wingman 3 41%. Detection falls beyond 90° off the tail (57% at 90–120°; see Setup). Closest: wingman 3–wingman 1 0.80 m (seen by wingman 3 only), wingman 1–leader 0.96 m seen, about 1.1 m unseen during the blind hover. Leader p50 0.70, p90 1.18, max 1.64 m/s. Misreads (see Setup) moved wingman 1's command by more than 0.2 m/s for 12.6 s (max 0.98) and wingman 3's for 2.5 s. Margins at gain 1.5: wingman 1 x 47°, y 52°, z 57°; wingman 3 x 51°, y 50°, z 57°. → `max_speed` 1.5 |
| 12-16 12:01 | wingman 1 (id 1): `rosbag2_2026_12_16-11_10_48_w1`, `2026-12-16-12-01-54_w1.bin`; wingman 3 (id 3): `rosbag2_2026_12_16-11_05_15_w3`, `2026-12-16-12-01-54_w3.bin`; leader (id 2): `2026-12-16-12-01-54_leader.bin` | Flew `118d83e` (`max_speed` 1.5; replay median 0.001 m/s). Same parameters, ids and markers as 12-15. Cameras: wingman 1 front and right, but the right one never detected (see Setup); wingman 3 front and left. Both wingmen entered Guided together, 167 s, and the three drones landed together. No cross-talk (each bag's commands matched its own GUIP, RMS 0.0004 and 0.0007). **The flock stayed together the whole flight.** Wingman 1 followed the leader and saw it 97% of the time, always within 60° of its tail. It had no watchdog stop. Wingman 3 followed both drones (leader 2408, wingman 1 1725 detections) and saw only the leader after 134 s. It saw no one for 9% of the flight, and had two watchdog stops (3.3 s at 141 s, about 1 s at 161 s), both with the leader side-on in its left camera (see Setup). Commands above 1.0 m/s for 25 s (wingman 1) and 40 s (wingman 3), at the 1.5 cap for 2 and 5 s. Leader p50 0.69, p90 1.06, max 1.41 m/s (GPS), a bit slower than 12-15, so not all of the gain is `max_speed`. Closest, all seen: wingman 3–leader 1.16 m, wingman 1–leader 1.22 m, wingman 3–wingman 1 1.47 m. No 0.4 Hz oscillation. Margins at gain 1.5: wingman 1 x 49°, y 53°, z 54°; wingman 3 x 54°, y 53°, z 58°. **Bad single readings are now the main disturbance** (replay with the GPS-identified bad detections removed): misreads plus range outliers moved wingman 3's command by more than 0.5 m/s for 11 s in all (max 2.2 m/s), and wingman 1's for 1.7 s (max 1.0) (see open item 2). |
| 12-17 09:51 | wingman 1 (id 1): `rosbag2_2026_12_17-09_24_53_w1`, `2026-12-17-09-51-18_w1.bin`; wingman 3 (id 3): `rosbag2_2026_12_17-09_23_43_w3`, `2026-12-17-09-51-08_w3.bin`; leader (id 2): `2026-12-17-09-59-58_leader.bin` (holds several flights; this is the first, the one that ends at the common LAND) | Flew `118d83e`. Cameras as on 12-16, with wingman 1's right camera now working. **Only 22 s in Guided: the user landed all three because the wingmen flew away** (open item 1). Wingman 1 lost the leader at 5.3 s, and wingman 3 at 10.8 s. After that the two saw only each other. They climbed away (+4.2 and +5.0 m, leader within 0.6 m of its start height) and drifted east at 1.0–1.6 m/s. At 17 s they crossed over the leader: wingman 1 0.2–0.3 m from it horizontally but 2.3 m above, wingman 3 about 1 m off and 2.7 m above. The pair stayed 1.7–2.6 m apart. Leader slow (p50 0.35, p90 0.63 m/s). Wingman 3 read wingman 1 as id 2 about six times after 12 s. Too short for a response fit. |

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
version. `sim_yaw.py` simulates the 2D heading loop with one forward camera.
`sim_flock.py` is a 2D flock: a scripted leader and `--wingmen N` wingmen, each running the
real node with the 12-04 response (x 0.68, y 0.46 s, 0.17 s delay), four ±40° cameras with
wedges, `--range`, gusts and the yaw chain. It prints the closest approach between any two
drones, the time a wingman sees no one, the time neighbors spend unseen and in wedges, and
watchdog stops (`python3 $A/sim_flock.py yaw_gain=0` compares with a fixed heading). It has no
height, no misreads, and the leader never yaws.

## Open items (most useful first)

Items 3–8 and 12 come from the 2026-12-07 setup (several wingmen, four 80° cameras, four markers); none
of it has been flown. `sim_flock.py` covers part of item 4.

1. **Wingmen with no leader in view drift together (2026-12-17).** Cohesion, separation and
   height matching act only on positions relative to neighbors, and alignment only on velocity
   relative to them, so a group of wingmen that sees no leader keeps its common velocity, and
   noise makes it wander. The watchdog doesn't fire, because they still see each other.
   - On 12-17 wingman 1 lost the leader at 5.3 s (3.6 m range) and wingman 3 at 10.8 s (−28°,
     off its front camera's right edge, where it has no camera). The pair then climbed at up to
     0.8 m/s (+4.2 and +5.0 m in all) and moved east at 1.0–1.6 m/s while staying 1.7–2.6 m
     apart. The user landed all three at 21.9 s.
   - No camera height bias: the two wingmen's height readings of each other summed to −0.01 m
     in world axes. In body axes, roll (up to 16°) swung a side camera's reading by ±0.5 m,
     and that noise drove the vertical wander.
   - Proposed (not decided): a `leader_id` parameter. If the leader hasn't been seen for about
     2 s, ramp the command down to hover, keeping separation. That departs from "treat all
     neighbors alike". Alternatives: drag on the wingman's own velocity (about 0.4 m extra lag
     at 0.1 drag and 1 m/s, needs a cohesion retune), or vertical drag only (stops the climb,
     not the horizontal drift).
2. **Bad single readings, carried by coasting (2026-12-16).** A misread or a range outlier
   on a track that already has a velocity estimate kicks `u` by `beta/h·r`: about 1.6 m/s for
   a 2 m jump after 0.25 s, or 2 m/s for a 0.5 m single frame at 0.05 s. Coasting then flies
   that phantom for up to 1.5 s.
   - On 12-16, with the GPS-identified bad detections removed in replay, wingman 3's command
     moved by more than 0.5 m/s for 11 s in all (max 2.2 m/s).
   - Example, 24.8 s: one reading of wingman 1 as the leader, 2 m from the leader track. The
     command went to −1.0 x, +1.1 y m/s against −0.1, +0.1 clean, for 2 s.
   - Example, 156.5–157.8 s: three short leader ranges, 1.5 m against 2.0 m. Separation swung
     the command 1.8 m/s sideways, then the return to 2.6 m swung it back.
   - Also the cause of wingman 3 running blind at 10–12 s on 12-15 (a phantom leader from a
     0.74 m range jump).
   - Candidates: bound the velocity change one reading can make, or gate readings far from the
     prediction. The second is close to the "no misread handling" rule (Setup), so it is the
     user's decision. Measure in replay against 12-15 and 12-16, then `sim_closed_loop.py`.
3. **ROS isolation between wingmen.** Every wingman uses the same topic names (`markers`,
   `fc_vel`, `fc_rdy`, `/boids/cmd_vel`). If the companions share a network and `ROS_DOMAIN_ID`,
   each node also receives the other wingmen's markers and velocities, and each bridge the other
   nodes' commands. Give each drone its own domain id, or set
   `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and check with `ros2 topic info -v` before the
   first flight with two wingmen.
   On 12-15 and 12-16 (two wingmen) there was no cross-talk in the bags. Keep checking.
4. **An N-drone sim.** `sim_flock.py` (2D) exists. Still missing: height and the ±25° vertical
   view, misreads, per-wingman responses, and a leader that yaws.
5. **Detection range with the 80° lenses.** Separation fades out at `sep_dist` 2.4 m and one
   neighbor settles at about 2.0 m. If the range falls much below 3 m, neighbors at that spacing
   flicker in and out. Measure it on the ground before flying; it may force `sep_dist` down.
6. **Separation between wingmen.** Separation is horizontal and summed over neighbors, so the
   spacing shrinks or grows with the number of neighbors, and a drone more than 25° above or
   below is unseen (it gets no separation and no height matching). Check spacing and stacking in
   the N-drone sim. Misreads can now hit another drone's real id and pull its track toward the
   wrong drone for one update; quantify that in the sim before deciding anything (see Setup).
7. **Short gaps.** A neighbor 2 m away crossing a 10° wedge at 0.5 m/s is unseen for about
   0.7 s, longer than `track_timeout` 0.3 s, so its track restarts without a velocity estimate.
   The heading keeps only the closest neighbor out of the wedges; others still sit in one 4–9%
   of the time in `sim_flock.py`. In one tour run the leader, beyond the 3 m range for 8 s,
   came back through a wedge and was first seen at 1.3 m (closest 1.15 m).
   **Coasting (`coast_time` 1.5 s) flew on 12-15 and 12-16.** On 12-15, neither long loss
   could be bridged by it: the neighbor was out of range or out of view for 35–44 s. Its cost
   showed on 12-16: phantoms from bad single readings (item 2).
   - **Camera handoff (12-09 11:20 test, then a 2D sim with front and right cameras at ±30°):**
     the yaw holds the leader in its current camera, so a slow sweep (up to 45°/s around the
     wingman) never changes camera and a fast one (90°/s) crosses the 30° wedge in 0.5 s. At
     about 60°/s (2.1 m/s at 2 m), close to the yaw cap, the leader drifts slowly through the
     wedge: the track drops after 0.3 s, the watchdog stops the wingman, and a leader that stops
     in the wedge is never seen again (6.4 s unseen in the sim; 1.8 s in flight at 100 s).
     Faster yaw (60°/s) alone did not help; coasting cut it to 1.2 s with no stop.
8. **Two markers of one drone in one message.** With four markers per drone, two in one view
   (e.g. tail and side, about 0.12 m apart) will be more common than the 13% of 12-04. The node
   uses the first, so the measured position jumps between them. Averaging same-id markers in a
   message is the simple fix; check the effect on the velocity estimate in replay first.
   On 12-16 (tail and side markers): 13% of the leader's messages on both wingmen, 0.16 m
   apart, ranges within 0.05–0.08 m (median), so the jump is small next to item 2.
9. **`PSC_JERK_NE` is 5 in the 12-04 log** (10 on 11-25). The x response slowed to 0.68 s, and
   the wingman braked about 1.3 s behind its command when the leader stopped, which gave the 1.41 m closest approach.
   Phase margins are still above 35° (x 37°, y 42°, z 54° at damping gain 1.5).
10. **`max_speed` raised from 1.0 to 1.5 (2026-12-15, flown 12-16).** On 12-16 the flock stayed
   together for the whole flight. Commands went above 1.0 m/s for 25 s and 40 s, and closest
   approaches were 1.16 m or more. The leader was a bit slower (p90 1.06, max 1.41 m/s), so
   that is not a clean comparison. 1.0 was below the leader's p90 of 1.1 m/s (11-25; 0.72 on 12-04, max 1.95;
   1.18 on 12-15, max 1.64). On 12-09 and 12-15, every flight
   where the leader flew off ended with the command pinned at `max_speed` and a range loss.
   On 12-15 that ended both wingmen's flights in a blind hover.
   **Simulated 1.5 (2026-12-15):**
   - `sim_closed_loop.py`, gusts, 1 and 3 cameras, 12-15 and 12-04 responses: unchanged (the
     cap isn't reached there).
   - Leader departing for 8 s, 3.5 m range, 12-15 response: kept at 1.2 and 1.4 m/s (2.0 and
     2.6 m) instead of lost.
   - Leader charging the wingman at 1.6 m/s: closest 0.32 → 1.20 m. At 2.0 m/s it hits either way.
   - `sim_flock.py`, 3.5 m range, 16 seeds, with a 'fast' leader added in a scratch copy, not in the repo
     (legs at 1.0–1.4 m/s with hard stops): better in every case. Example: 2 wingmen, 12-15 response, closest 0.14 → 0.44 m,
     seeds under 1 m 11 → 4, watchdog stops 1 → 0. Even at 1.5, many seeds come under 1 m: the
     flock does not safely follow a 1.3 m/s leader that stops hard.
   - Leader at 1.0 m/s or less, 16 seeds: mixed and within seed noise. Two wingmen, 12-04
     response, dash: closest 1.12 → 0.71 m in one seed, where a different path left the leader in
     a wingman's wedge for 3 s. Three wingmen, 12-15 response, tour: seeds under 1 m 2 → 5. Two
     wingmen, 12-15 response, tour: 0.77 → 1.15 m.
11. **Pitch-induced vertical exits** (every one up to 11-25 had pitch > 6°; none on 12-04, where
    pitch stayed within ±4°). The ±25° vertical view leaves more room than ±20° did.
12. **Yaw: closest neighbor centered (2026-12-07, not flown).** `sim_flock.py`, 4 seeds × 3
   scenarios × (2 wingmen, 3 wingmen, 2 wingmen at 2.3 m range), against a fixed heading: time
   a wingman sees no neighbor 0–4% vs 0–14%, watchdog stops 2 vs 54, closest approach better in
   7 of 9 cases (e.g. 1.30 vs 0.55 m, 1.58 vs 0.81 m) but worse with two wingmen on the tour
   (1.15 vs 1.43 m, the wedge case in item 7) and the dash (1.44 vs 1.55 m). Each wingman
   turns about 200–280° per 50 s, mostly small corrections from gusts. Untried: a heading that
   clears every neighbor's wedge with a margin, closest to the current heading. Aligning heading
   with the command velocity failed in a 2D sim (2026-12-04): the leader swung 50–65° to the
   outside of a turn into a blind spot.
13. **Bridge:** add `armed && !landed` to `fc_rdy` (left out on purpose for handheld tests), and fix
    the shared `buf` that is reused for sends inside parsing.

## Working agreements

- Commit only when the user asks. After committing, give a short flight-test checklist.
- Before changing the control law, check it with `sim_closed_loop.py` (with gusts) and with loop
  margins from the latest fitted response.
- Flight data (`*.bin`, `rosbag2_*`) stays local and is git-ignored.
