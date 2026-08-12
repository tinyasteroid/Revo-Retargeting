# MediaPipe Revo3 输入后端

这是 Revo3 MVP 中独立的“RGB 摄像头 → `CanonicalHandState`”后端，仅支持操作者**右手**。它不导入 Isaac、MANUS 或实体手驱动。

- `HandLandmarker` 以 VIDEO mode 运行，只接受一只被识别为右手的手。
- 输出 topic 为 `/revo3_retarget/canonical_hand_state`，固定 `source=mediapipe`。
- 手掌局部坐标系为右手系，单位为米。
- `thumb_ik_*` 使用本包可配置的仿射映射，绝不应用 MANUS 坐标变换。
- 相机与 feature 调参只在 `config/mediapipe_right.yaml`：EMA、gain、offset、deadband、手尺寸缩放、拇指 reach 缩放与 Thumb-IK 映射。

丢失检测后，前 250 ms 保持最近有效目标；超时后本包发布 invalid/stale，而 Revo core 将目标平滑回安全张开姿态。若整个相机后端异常退出、来不及发送 stale，core 的 250 ms 看门狗也会执行同一次安全张开。

## 启动

终端 A 启动官方 Revo pipeline，但显式关闭 MANUS publisher，并以最后加载的 `mediapipe_canonical.yaml` 切换输入源。这会保留官方 control、four-finger、spread、thumb、output calibration 和 MIT gain YAML；直接使用默认 `pipeline_launch.py` 仍然是 MANUS 输入，不能用于本后端。

下面的命令假定 BC-tactile-sim 位于
`/home/hcl4070-1/Desktop/minghao/BC-tactile-sim`。先确认两个文件存在；若任一个不存在，停止执行并先恢复独立 Revo checkout 或完成其首次 build，而不要在 zsh 中直接调用宿主 `ros2`。

```bash
cd /home/hcl4070-1/Desktop/minghao/BC-tactile-sim/external/Revo-Retargeting
bash
if [[ ! -f install/setup.bash || ! -f ../../scripts/revo3/activate_revo_retargeting.bash ]]; then
  echo "缺少 Revo checkout 或其 build；请检查 external/Revo-Retargeting。"
  exit 1
fi
source ../../scripts/revo3/activate_revo_retargeting.bash
colcon build --symlink-install --packages-select revo3_retarget_msgs manus_revo3_retarget mediapipe_revo3_input
source install/setup.bash
ros2 launch manus_revo3_retarget pipeline_launch.py \
  hand_mode:=right \
  launch_manus_publisher:=false \
  retarget_config:="$(ros2 pkg prefix manus_revo3_retarget)/share/manus_revo3_retarget/config/mediapipe_canonical.yaml"
```

在另一个终端中，终端 B 进入相同的 Bash 环境并启动相机后端：

```bash
cd /home/hcl4070-1/Desktop/minghao/BC-tactile-sim/external/Revo-Retargeting
bash
if [[ ! -f install/setup.bash || ! -f ../../scripts/revo3/activate_revo_retargeting.bash ]]; then
  echo "缺少 Revo checkout 或其 build；请检查 external/Revo-Retargeting。"
  exit 1
fi
source ../../scripts/revo3/activate_revo_retargeting.bash
source install/setup.bash
ros2 launch mediapipe_revo3_input mediapipe_right.launch.py
```

## 实际验收时应该看到什么

当前阶段的闭环止于 Revo core 的命名 21 维 target，**不会**启动实体 Revo3、Isaac、Tianji 手模型或 tactile。看到下列现象，才说明阶段三的相机→canonical→retarget 路径正常：

| 操作或状态 | 应观察到的结果 |
| --- | --- |
| 终端 B 正对普通 RGB 摄像头伸出右手 | OpenCV 窗口显示检测 FPS、right-handedness 置信度、丢失计数、feature 与 canonical 发布率；topic 上出现 `source=mediapipe` 的有效 canonical frame。 |
| 张开 ↔ 握拳 | 12 个 flexion 总体随闭合增大/随张开减小；Revo target topic 的 21 个具名 joint position 连续变化。实际 q 经过官方标定，不应把“全零”当作张开判据。 |
| 单独弯食指、中指、无名指或小指 | 对应手指的 3 个 flexion 明显变化，其他九个不应出现同幅变化；Revo core 将其映射到相应的 MCP/PIP/DIP target。 |
| 拇指屈伸、对指 | 拇指的 palm-local 位置与 Thumb-IK target 连续变化；core 的右拇指 Pinocchio IK 输出相应的 5 个拇指关节 target。 |
| 左手入镜、手离开视野或检测失败 | 不会伪造有效右手帧；250 ms 后 canonical 变为 invalid/stale，core 在约 1 秒内平滑回安全张开，且不继续重放旧的动态目标。 |
| 连续运行 5 分钟 | 无崩溃；overlay 中 FPS、handedness、丢帧、feature 和发布率持续可读。 |

在终端 A 所在环境可用以下命令抽查一次完整链路。第一条应显示有效 MediaPipe canonical frame；第二条应显示 21 个有名称的 Revo3 target。把手从视野移开后，重复第二条，应看到目标朝安全张开过渡，而不是保持最后一个握拳值。

```bash
ros2 topic echo --once /revo3_retarget/canonical_hand_state
ros2 topic echo --once /revo3_right/joint_forward_mit_controller/retarget_targets
```

阶段三通过不代表后续阶段也完成：尚未证明 UDP sidecar、Isaac Tianji Revo3 关节运动、物体接触或 TacMap/pressure tactile 响应。这些分别属于阶段 4--6。

## 离线契约 smoke

```bash
mkdir -p /tmp/revo3_mediapipe
ros2 run mediapipe_revo3_input generate_fixture.py \
  --output /tmp/revo3_mediapipe/phase3_canonical_7_gestures.jsonl
ros2 run mediapipe_revo3_input canonical_replay.py \
  --input /tmp/revo3_mediapipe/phase3_canonical_7_gestures.jsonl
```

fixture 包含 open、fist、食/中/无名/小指独立 curl 与 thumb flex 七个有效右手 frame。它验证 JSONL schema、feature 和 replay publish loop；它不替代真实相机验收。

## 状态与记录

OpenCV overlay 显示检测 FPS、handedness 置信度、丢失计数、features 与发布率。同一状态会以紧凑 JSON 发布到 `/revo3_retarget/mediapipe_status`；设置 `record_jsonl_path` 后，会保存 canonical frame 及仅供离线排障的原始 world landmarks。
