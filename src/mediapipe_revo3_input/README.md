# MediaPipe Revo3 Input

ROS 2 package that converts one RGB-camera right hand into
`revo3_retarget_msgs/msg/CanonicalHandState`. It does not import Isaac Lab,
start a Revo3 driver, or write recordings.

## Runtime behavior

- MediaPipe Hand Landmarker runs in VIDEO mode with one expected right hand.
- Valid frames publish to `/revo3_retarget/canonical_hand_state` with
  `source=mediapipe`.
- The palm-local geometry is right-handed and measured in meters.
- Finger flexion, spread, thumb posture, and Thumb-IK points are configured in
  `config/mediapipe_right.yaml`.
- After `tracking_timeout_ms` without a valid right hand, one stale canonical
  frame is published. A later valid frame resets this state.
- The OpenCV overlay and `/revo3_retarget/mediapipe_status` report tracking,
  confidence, frame rates, and dropped frames.

## Build

From the Revo-Retargeting workspace root:

```bash
source /opt/ros/humble/setup.bash
python -m colcon build --symlink-install --packages-select \
  revo3_retarget_msgs mediapipe_revo3_input
source install/setup.bash
```

The runtime requires Python 3.10, MediaPipe, NumPy, OpenCV, and a MediaPipe
`hand_landmarker.task` model. Set `model_path` in
`config/mediapipe_right.yaml`, or set `RETARGET_ROOT` when using the companion
workspace activation script.

## Run

```bash
source install/setup.bash
ros2 launch mediapipe_revo3_input mediapipe_right.launch.py
```

Inspect the canonical stream and compact status stream with:

```bash
ros2 topic echo /revo3_retarget/canonical_hand_state
ros2 topic echo /revo3_retarget/mediapipe_status
```

Press `q` in the overlay window, or use `Ctrl-C`, to stop the node.

## Tests

The retained tests cover landmark geometry and the single-stale tracking
policy:

```bash
python -m pytest -q \
  src/mediapipe_revo3_input/test/test_hand_geometry.py \
  src/mediapipe_revo3_input/test/test_tracking_policy.py
```
