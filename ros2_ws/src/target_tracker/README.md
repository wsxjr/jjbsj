# target_tracker

The `tracker_node` implements all four rune modes:

```text
fixed / random_fixed / small / big
```

State machine:

```text
CALIBRATING -> CENTERING -> READY -> AIMING -> FIRE -> RETURN -> READY
                                                         ↓
                                                      FINISHED
```

During calibration the gimbal remains stationary while all detected rotating
target centres are collected. A robust circle fit estimates the true rune
centre, and the new `CENTERING` state moves the gimbal onto that centre before
entering `READY`. When a new
`pending` target appears, the node predicts the target position using the
small-rune angular speed and fires once after the gimbal is aligned.

When four targets are already `active` and only one `pending` target remains,
the node skips the target-switch wait and starts aiming at the last target
immediately. The final-target condition is confirmed over several frames to
avoid reacting to a single noisy classification.

After the first shot, `continuous_after_first_shot` is enabled by default. The
tracker no longer waits for a target-switch jump: as soon as a valid `pending`
target is visible after returning to centre, it immediately enters prediction
and aiming again. Set it to `false` to restore one-shot-per-switch behaviour.

The simulation now starts at `fixed` and progresses through `random_fixed`,
`small`, and `big`. After all five final-stage targets are active, the tracker
publishes `mode=0` and enters the permanent `FINISHED` state.

```text
/target_detections  -> select a target
/camera/camera_info -> image centre and focal lengths
/gimbal_to_vision   -> current gimbal yaw/pitch
/vision_to_gimbal   -> mode=1 aim command
```

The node never fires. It ignores targets marked `clipped` and stops controlling
when detections, camera intrinsics, or gimbal feedback become stale.

## Build

```bash
cd /home/wsxjr/Documents/Codex/2026-11-14/github-comltianze-devlrobomini-sim/robomini_sim/ros2_ws

source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon build --symlink-install --packages-select target_tracker
source install/setup.bash
```

## Run

Start the complete four-mode sequence (`fixed -> random_fixed -> small -> big`)
with one command. The default does not skip directly to `small`:

```bash
ros2 launch target_tracker auto_aim.launch.py
```

Useful launch arguments:

```text
gui:=true|false
side:=blue|red
show_camera:=true|false
enable_tracker:=true|false
start_small_rune:=false|true
home_yaw_deg:=0.0
home_pitch_deg:=10.0
shot_lead_time_sec:=0.15
aim_pitch_offset_deg:=6.0
continuous_after_first_shot:=true|false
partition:=<unique name>
```

For example, run without Gazebo GUI but keep the camera window:

```bash
ros2 launch target_tracker auto_aim.launch.py gui:=false
```

Keep the rune stationary while testing target selection:

```bash
ros2 launch target_tracker auto_aim.launch.py
```

Skip directly to small mode for a short test:

```bash
ros2 launch target_tracker auto_aim.launch.py start_small_rune:=true
```

`fixed` and `random_fixed` use zero rotation speed. The small rune uses angular
speed `pi/3 rad/s`. The big rune uses:

```text
speed(t) = a * sin(omega * (t - t0)) + (2.090 - a)
```

The mode and instantaneous state come from `/rune/state`; `a`, `omega`, and
`t0` come from `/rune/<side>/mode`. Both rune types share the same calibrated
centre, state machine, prediction, and firing logic. The target orbit centre,

In `fixed` and `random_fixed` modes, a valid pending target is aimed at
immediately. These modes do not require waiting for a target-switch flash.
radius, and phase are sampled during calibration. The manual home angles are
only the initial sampling pose and fallback, not the final aiming centre.
`shot_lead_time_sec` is
currently `0.15` and should be tuned after testing.

Example with a calibrated rune-centre pose:

```bash
ros2 launch target_tracker auto_aim.launch.py \
  home_yaw_deg:=0.0 \
  home_pitch_deg:=10.0 \
  shot_lead_time_sec:=0.15 \
  aim_pitch_offset_deg:=6.0
```

The tracker state is published on `/tracker_state` and shown in the top-left
corner of the camera window.

Run only the tracker against an already running simulation:

```bash
ros2 run target_tracker tracker_node --ros-args -p use_sim_time:=true
```

The defaults match the camera and joint axes of the current simulation:

```text
yaw_error_sign   = -1.0
pitch_error_sign =  1.0
```

Change each axis independently if the mechanism is remounted:

```bash
ros2 run target_tracker tracker_node --ros-args \
  -p use_sim_time:=true \
  -p yaw_error_sign:=1.0 \
  -p pitch_error_sign:=1.0
```
