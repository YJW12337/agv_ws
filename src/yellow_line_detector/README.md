# yellow_line_detector

Detect a yellow guide line in the Orbbec RGB stream and publish its lateral
offset / angle. Tested on **Orbbec Astra Mini Pro** (PID `0x065b`) with
`orbbec_camera` from `src/OrbbecSDK_ROS2`.

## Run

```bash
source /opt/ros/humble/setup.bash
source ~/cleaner/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1

# camera: RGB only is enough for this node (frees USB2 bandwidth)
ros2 launch orbbec_camera astra.launch.py \
  enable_depth:=false enable_point_cloud:=false color_fps:=30 color_format:=UYVY

ros2 launch yellow_line_detector yellow_line_detector.launch.py

# watch it
ros2 run rqt_image_view rqt_image_view /yellow_line_detector/debug_image
```

## Topics

| Topic | Type | Content |
|---|---|---|
| `/yellow_line_detector/detected` | `std_msgs/Bool` | line found this frame |
| `/yellow_line_detector/metrics` | `std_msgs/Float32MultiArray` | `[detected, offset_norm, angle_deg, x_at_ref_px, area_px, centroid_x, centroid_y]` |
| `/yellow_line_detector/debug_image` | `sensor_msgs/Image` bgr8 | ROI line + mask overlay + fitted line |
| `/yellow_line_detector/mask` | `sensor_msgs/Image` mono8 | raw threshold mask (`publish_mask:=true`) |
| `/yellow_line_detector/save_sample` | `std_srvs/Trigger` | dump raw + overlay PNG to `debug_dir` |

`offset_norm` is where the fitted line crosses the bottom row of the image,
normalised to `[-1, 1]` (`0` = straight ahead, `+` = line is to the right).
`angle_deg` is the line's lean away from image-vertical, `+` = the line leans
right as it approaches the robot. Both are image-space; convert to metres/rad
with the camera intrinsics (`/camera/color/camera_info`) if you need a
controller.

## Tuning (important)

HSV thresholds drift with auto-exposure / auto-white-balance. Workflow:

1. Point the camera at the line, run the node and RViz/rqt debug image.
2. If it misses or over-fires, tune live:
   ```bash
   ros2 param set /yellow_line_detector h_min 18
   ros2 param set /yellow_line_detector h_max 38
   ros2 param set /yellow_line_detector s_min 90
   ros2 param set /yellow_line_detector v_min 60
   ros2 param set /yellow_line_detector roi_top_ratio 0.55
   ros2 param set /yellow_line_detector min_area 500
   ```
3. Once thresholds are good, freeze the lighting response so they stay good:
   ```bash
   ros2 launch orbbec_camera astra.launch.py \
     enable_depth:=false enable_point_cloud:=false \
     enable_color_auto_exposure:=false color_exposure:=<value> \
     enable_color_auto_white_balance:=false color_white_balance:=<Kelvin>
   ```
   Then re-check the thresholds under the locked settings.

All detector fields are runtime-settable parameters: `h_min, h_max, s_min,
s_max, v_min, v_max, roi_top_ratio, min_area, process_scale, blur_ksize,
morph_ksize`.

Set `process_scale:=0.5` and `process_rate_hz:=15` if the Jetson is busy with
localization/Nav2; `roi_top_ratio` already crops to the ground region.

## Reactive avoidance (control layer)

Steer away from the line by biasing the angular velocity. This sits between
the velocity source and the chassis, and does **not** touch localization:

```
/cmd_vel (Nav2 velocity_smoother, behavior_server, keyboard, path_follower)
        │
        ▼
yellow_line_avoid_node  ──►  /cmd_vel_avoid  ──►  turn_on_robot (chassis)
        ▲
/yellow_line_detector/metrics
```

Run it and point the chassis at the new topic:

```bash
ros2 launch yellow_line_detector yellow_line_avoid.launch.py

# nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py:
ros2 launch fastlio_nav2_localization nav2_teaser_raw_rslidar_wheel_odom_bringup_launch.py \
  robot_cmd_vel_topic:=/cmd_vel_avoid

# or, on the chassis node directly:
ros2 run turn_on_robot turn_on_robot --ros-args -p cmd_vel_topic:=/cmd_vel_avoid
```

Law (REP-103, +angular.z = turn left):

| line position | offset_norm | added angular.z | robot turns |
|---|---|---|---|
| left  | negative | negative | right (away) |
| right | positive | positive | left (away) |
| centre / no line / stale | ~0 | 0 | straight |

Defaults: `k_offset=0.60`, bias clamped to ±0.25 rad/s, deadband 0.05,
`bias_tau=0.20 s`, line data older than 0.35 s is ignored. The chassis needs
continuous commands, so the node republishes at 20 Hz and sends zero Twist if
`/cmd_vel` goes silent for 0.3 s.

Safety defaults:

- `allow_in_place_avoidance=false` — when `|vx| < 0.02` no bias is added. The
  chassis has a pure-rotation branch (`rotate_breakaway_duty`) that would jump
  to a fixed duty; a line appearing while the robot is stopped should not start
  a spin unless you explicitly enable it.
- `linear_slowdown_gain=0.0` — only angular is changed. Set e.g. `0.3` to also
  reduce speed proportionally to `|offset|` while steering away.

**Verify the sign on the real robot** before driving fast: put the line on the
left, `ros2 topic echo /yellow_line_detector/metrics` must show a negative
offset; then with the avoid node running the output `angular.z` must be
negative. If the camera is mounted mirrored/rotated, start with
`invert_steer:=true`.

### Integrate into waypoint_docking_launch.py

`fastlio_nav2_localization/launch/waypoint_docking_launch.py` has a switch
(default off). Nothing changes unless you enable it:

```bash
ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
  route_file:=... points_file:=... \
  enable_yellow_line_avoid:=true \
  yellow_line_k_offset:=0.6 \
  yellow_line_max_bias_angular:=0.25
```

When `enable_yellow_line_avoid:=true`:

```
path_follower ──/cmd_vel_raw──► yellow_line_avoid ──/cmd_vel──► chassis
                                  ▲
                    yellow_line_detector ──/yellow_line_detector/metrics
```

The chassis launch does not change (it still subscribes `/cmd_vel`). The
detector and avoid nodes are started by the docking launch; the camera driver
must already be running. If the camera is down, the detector publishes nothing,
the avoid node adds no bias and route following continues unchanged (fail-open).

The avoid node runs with `stale_policy:=silent`, so when `path_follower` is
idle nothing is published on `/cmd_vel` and keyboard teleop keeps working.
`stop_hold_sec` in path_follower (1.5 s of zeros) still covers the stop case.

Other switches: `yellow_line_color_topic`, `yellow_line_offset_deadband`,
`yellow_line_invert_steer`, `yellow_line_process_rate_hz` (default 15),
`yellow_line_publish_debug` (default false), `yellow_line_log_enabled`
(default true), `yellow_line_straight_only` (default true),
`yellow_line_active_segments` (default `1,2,3,4,5,6`),
`yellow_line_min_straight_len_m` (default 50.0),
`yellow_line_angle_hold_ratio` (default 1.0),
`yellow_line_angle_hold_ratio_overrides` (default empty),
`yellow_line_segment_topic` (default `/yellow_line_segment_gate/segment`).

`angle_hold_ratio` controls how much of the avoidance heading compensation is
kept after the push stops: 0 = fully relax, 0.5 = keep half, 1 = keep all.
By default **every straight leg keeps the full compensation (1.0)**; the
overrides string is optional and can still set a per-leg value if needed.
The segment number is latched from the gate topic when each avoidance episode
starts, so a later gate closure does not change the choice mid-relaxation.

### Straight-leg gating

`yellow_line_straight_only:=true` (default) inserts
`route_segment_gate_node`, which reads the same `route_file` and only lets the
avoid node act while the robot is on a selected long straight leg:

```
path_follower's route ──► route_segment_gate_node ──/yellow_line_segment_gate/active──► yellow_line_avoid
                                  ▲ TF map->base_link
```

- Long legs are detected geometrically as runs between turns that are longer
  than `yellow_line_min_straight_len_m`. On
  `mapping_sessions/2026-11-04_09-56-46_leveled/joined.yaml` this yields
  exactly 7 legs: 93.0, 92.1, 92.9, 94.0, 91.1, 83.2 and 67.6 m.
  The last one is the return leg along x≈5.
- `yellow_line_active_segments=1,2,3,4,5,6` enables avoidance on the six
  cleaning rows and not on the return leg. The 4–31 m lane-change connectors
  and all turns are not legs, so avoidance is off there too.
- `yellow_line_max_lateral_error_m` (default **2.5 m**) is the gate's
  off-route threshold. It was 1.5 m and caused a self-lock: avoidance pushed the
  car ~1.5–1.6 m off the route, the gate declared it off-route and closed, so
  the visible left line could no longer be avoided.
- Progress is projected onto the polyline with a forward-only window, so the
  return leg passing near the route start cannot jump back to leg 1.
- Fail-safe: missing TF, off-route, or the gate node dying makes `active`
  false, and the avoid node stops biasing after `enable_timeout_sec` (0.5 s).

`yellow_line_straight_only:=false` skips the route segmentation: avoidance is
active whenever `path_follower` reports tracking.

See [THRESHOLDS.md](THRESHOLDS.md) for the full inventory of every threshold
and limit in the detection → gate → avoidance → follower → chassis chain, and
for the “saw it but did not correct” troubleshooting order.

### Did avoidance actually act?

The avoid node writes `地图文件夹/导航log/yellow_line_avoid_<时间>.csv` at 10 Hz:

```
wall_ts,elapsed,active,gate,line_detected,line_age,offset_norm,bias_wz,in_vx,in_wz,out_vx,out_wz
18:53:55.547,2.084,1,1,1,0.029,-0.400,-0.240,+0.200,+0.000,+0.200,-0.240
```

- `gate=0` -> the route gate is closed (turning, lane change, leg 7, missing
  TF, or the gate node is not running). No bias regardless of detection.
- `line_detected=0` the whole time -> the camera saw no line (check the camera
  and `yellow_line_color_topic`).
- `line_detected=1` but `active=0` -> offset inside the deadband, or the robot
  was slower than `min_moving_vx`.
- `active=1` -> bias was applied; compare `in_wz` and `out_wz`.

It also publishes `/yellow_line_avoid/status`
`[active, detected, offset, bias, out_wz]` and logs `黄线排斥生效/结束` to the
screen. Disable the CSV with `yellow_line_log_enabled:=false`.

Because `path_follower`'s `nav_follow_*.log` records the command *before* the
avoid node, comparing its `wz` column with the raw gyro only tells you the
plant tracking error, not whether avoidance acted — use the avoid CSV.

## Yellow-line lateral freeze (B)

The verifier keeps its internal localization estimate true, but freezes only
the **published lateral component** of `map->odom` while avoidance is active,
then keeps subtracting the measured `lat_offset` afterwards. Every downstream
consumer (path_follower, gate, in-place arrival, docking correction, RViz) uses
this corrected TF pose.

```
gate  → /yellow_line_segment_gate/normal   [nx, ny, segment]  (left normal)
avoid → /yellow_line_avoid/active

verifier:
  raw_map_t_base = latest_map_t_odom_ * odom_t_base   # internal, never shifted
  on active rising edge: freeze raw position + normal
  lat    = (raw_pos − frozen_pos) · n                  # measured lateral motion
  offset = −lat · n                                    # applied to published map->odom
  after active: keep offset (do not read it back)
  offset persists across straight legs
  on an accepted full localization correction (docking correction / manual
  initial pose): offset is discarded, and the corrected pose is used
```

- Localization/verifier internals, jump gates and scan matching are unaffected;
  they use the raw estimate.
- The fixed `yellow_offset_*` TF shift is disabled (`yellow_offset_enable: false`).
- path_follower no longer applies lateral compensation in this mode
  (`avoid_comp_lateral_enable=false`); only the heading compensation `comp_h`
  remains. Its internal measured-Δcte offset (`avoid_measured_offset_*`) is a
  fallback and disabled by default.
- Because the published pose is corrected, the gate/turn-arrival/docking logic
  all see the frozen lateral position without any per-node changes.

## Collecting data for offline tuning

Record PNG frames with the **same exposure / white balance you will deploy
with**, then tune thresholds offline.

```bash
source /opt/ros/humble/setup.bash
source ~/cleaner/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1

ros2 launch orbbec_camera astra.launch.py \
  enable_depth:=false enable_point_cloud:=false color_fps:=30 color_format:=UYVY

# positives: camera / robot moves along the line
python3 ~/cleaner/src/yellow_line_detector/tools/record_frames.py \
  --output /data/yellow/positive --rate 5 --duration 60

# negatives: same lighting, no line in view, plus hard negatives
python3 ~/cleaner/src/yellow_line_detector/tools/record_frames.py \
  --output /data/yellow/negative --rate 5 --duration 60
```

### Watching while recording

Easiest — third terminal, no extra dependencies:

```bash
ros2 run rqt_image_view rqt_image_view /camera/color/image_raw
```

Or let the recorder open its own preview window (also draws the current
detector overlay, so you can see whether the line is actually being detected):

```bash
python3 ~/cleaner/src/yellow_line_detector/tools/record_frames.py \
  --output /data/yellow/positive --rate 5 --duration 60 --preview-detection
# --preview = raw frames only, no detector overlay
# press q in the window to stop early; frames are still saved as usual
```

If the preview says `this OpenCV has no GUI support`, your `python3` is a
virtualenv whose OpenCV is headless — run the recorder with `/usr/bin/python3`
instead, or just use `rqt_image_view`.

Variation to capture (both folders, ideally ≥100 frames each):

- distance: far → near, line entering/leaving the bottom ROI
- angle: driving straight at it, approaching at ±30–45°
- lighting: lights on/off, shadows, exposure changes
- partial occlusion, motion blur, reflections on polished floor
- hard negatives: other yellow objects, orange/lime tape, warm light

Then evaluate and auto-tune:

```bash
cd ~/cleaner/src/yellow_line_detector

# accuracy with current params: per-image CSV + overlays to eyeball
python3 tools/batch_eval.py --input /data/yellow/positive --save-overlays
python3 tools/batch_eval.py --input /data/yellow/negative --save-overlays

# grid-search thresholds, writes best_params.yaml + ros2 param set lines
python3 tools/tune_hsv.py --positive /data/yellow/positive --negative /data/yellow/negative
```

`tune_hsv.py` reports `recall` (positives detected), `fpr` (negatives falsely
detected), and a margin that breaks ties in favour of thresholds with more
headroom. Apply the winner live with the printed `ros2 param set` commands.

## Tests

```bash
cd ~/cleaner/src/yellow_line_detector
python3 -m pytest test/test_line_detector.py -q
```

