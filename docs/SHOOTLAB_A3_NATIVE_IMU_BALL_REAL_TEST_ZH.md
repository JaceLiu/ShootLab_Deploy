# ShootLab A3 Native 30k 真机接手与 IMU/球观测测试

## 目的

验证两件事：

1. G1 `lowstate.imu_state.quaternion` 的短期姿态质量。
2. 10 Hz 球测量在 `body_hold` 与 `rotation_hold` 两种模式下的真机差异。

本流程不是正式比赛参数。首次测试必须使用保护架或安全绳，并保持急停可用。

## 模型

默认部署模型已经切换为 A3 native 30k：

```text
policy/shootlab/model/a3_native_30000/
  policy-shootlab-v24-v34-a3-native-30000.onnx
  policy-shootlab-v24-v34-a3-native-30000_meta.json
  test_vectors.npz
  MODEL_MANIFEST.json
```

关键哈希：

```text
ONNX SHA256:
e5cf78a7f0aa8ffc53b650693a9247d495241fee7d1796d90f546138a790d330

源 checkpoint SHA256:
44e4df9d509f65f0edbf0a7e9afade180c9df4d61292851e0dd6dcf11a8f6916
```

ONNX 已验证：

- policy observation：430 维
- decoder self observation：93 维
- latent：16 维
- joint target：29 维
- PyTorch/ONNX 最大绝对误差：`2.074e-05`
- `prior_residual_bound=5.0`

## 部署前检查

1. 确认机器人处于调试模式且低层控制链路正常。
2. 确认 `rt/ball_state` 与 `rt/target_state` 稳定。
3. 先运行仓库既有单元测试：

```bash
/opt/conda/envs/rn_deploy/bin/python -m unittest -v tests/test_shootlab_deployment.py
```

4. 检查模型 manifest：

```bash
cat policy/shootlab/model/a3_native_30000/MODEL_MANIFEST.json
```

5. 真机前先在 MuJoCo 验证两种球观测模式：

```bash
/opt/conda/envs/rn_deploy/bin/python tools/verify_shootlab_mujoco.py \
  --ball-obs-mode body_hold

/opt/conda/envs/rn_deploy/bin/python tools/verify_shootlab_mujoco.py \
  --ball-obs-mode rotation_hold
```

6. 测试时建议先把目标设为固定目标，排除 AprilTag 丢失对球观测测试的影响：

```yaml
# policy/shootlab/config/shootlab_shoot.yaml
target_source: "fixed"
```

7. 日志建议设置：

```yaml
# deploy_real/config/real.yaml
logging:
  enabled: true
  log_dir: "logs"
  tag: "shootlab_a3_imu_ball"
  states: ["FIXEDPOSE", "SKILL_SHOOTLAB"]
```

## 球观测 A/B 设置

配置位于 `policy/shootlab/config/shootlab_shoot.yaml`：

```yaml
ball_obs_mode: "body_hold"       # A
# ball_obs_mode: "rotation_hold" # B
ball_obs_update_steps: 5
```

两种模式都是：

- 每 5 个 50 Hz 控制步采样一次，即 10 Hz
- 中间保持最近测量
- `ball_obs_update_steps` 不应在 A/B 中改变

区别：

- `body_hold`：直接保持 pelvis-frame 球位置。
- `rotation_hold`：采样时把球向量转到姿态稳定方向，之后用当前 IMU 四元数转回 pelvis frame。

每次 A/B 必须使用同一球位置、同一机器人站位、同一目标点和同一初始姿态。

## 测试 1：IMU 四元数静态质量

在不触发 ShootLab 的情况下进入 FixedPose，机器人静置 5–10 分钟。日志会记录：

- 固件 quaternion
- gyro
- accelerometer
- 固件 rpy
- IMU 温度
- 与当前四元数对应的 rollout 数据

分析：

```bash
/opt/conda/envs/rn_deploy/bin/python tools/analyze_shootlab_imu_ball_log.py \
  logs/<timestamp>_shootlab_a3_imu_ball.bin \
  --start-s 10 --end-s 300 \
  --output logs/imu_static_analysis.json
```

重点看：

- `quaternion_norm_max_error`
- `roll_pitch_yaw_std_deg`
- `roll_pitch_yaw_drift_deg_per_min`
- `gyro_minus_quaternion_step_p95_abs_deg`
- `temperature_c`

建议门槛：

- quaternion 范数误差 `< 1e-3`
- 静止姿态 p95 抖动 `< 0.5°`
- 10 分钟 yaw 漂移 `< 1°/min`
- gyro 与 quaternion 步进角残差 p95 `< 0.3°`

这些是工程告警线，不是 Unitree 官方数据手册参数。

## 测试 2：慢速姿态一致性

在机器人周围贴地面方向标记，缓慢进行：

- 原地 yaw 90°
- yaw 180°
- 轻微 roll/pitch 摆动
- 腰部/躯干转动

每段动作保持 2–3 秒后回到初始姿态。

分析时选取每个静止段，检查：

- 回到同一物理姿态后 roll/pitch 是否复现
- yaw 累计误差
- 动态阶段 gyro 与 quaternion 步进角是否一致

如果有动捕或 LiDAR-SLAM 位姿，应作为 roll/pitch/yaw 的外部真值。

## 测试 3：球观测 A/B

### A：body hold

设置：

```yaml
ball_obs_mode: "body_hold"
ball_obs_update_steps: 5
```

把静止球放在机器人正前方约 0.8–1.0 m，启动 ShootLab 并记录一次执行。

### B：rotation hold

保持完全相同的球、目标、站位和初始姿态，只改为：

```yaml
ball_obs_mode: "rotation_hold"
```

再次执行。

测试过程中建议包含：

1. 机器人静止时的球观测。
2. 腰部缓慢左右转动。
3. 骨盆轻微前后/左右移动。
4. 正常踢球动作。

日志会同时记录：

- `debug_ball_pos_b_raw`
- `debug_ball_pos_b_body_hold`
- `debug_ball_pos_b_policy`
- `debug_ball_sample_quat_wxyz`
- `ball_sample_age_s`
- `ball_obs_mode`

分析：

```bash
/opt/conda/envs/rn_deploy/bin/python tools/analyze_shootlab_imu_ball_log.py \
  logs/*_shootlab_a3_imu_ball.bin \
  --output logs/imu_ball_ab_analysis.json
```

重点比较：

- `ball_sample_age_s`
- `policy_vs_body_hold_mean_m`
- `policy_vs_body_hold_p95_m`
- `policy_vs_raw_mean_m`
- 实际触球、球方向和是否倒地

## 判定 rotation hold 是否有效

在机器人 yaw/腰部转动时：

- `body_hold` 的球方向应明显滞后。
- `rotation_hold` 的球方向应随当前姿态变化。
- 当机器人回到原姿态时，两种模式的球观测应重新接近。
- 相同静态球和起步条件下，rotation hold 的触球一致性应优于 body hold。

若 rotation hold 反而更差，优先检查：

1. quaternion 轴定义是否为 pelvis body-to-world。
2. IMU quaternion 是否对应 `rt/lowstate`，而非 `rt/secondary_imu`。
3. 球测量与 quaternion 的时间戳是否对齐。
4. G1 IMU 固定偏移是否经过 Explore App 校准。
5. 球位置噪声是否在 10 Hz 采样时刚好处在机器人快速转动阶段。

## 安全回退

- `F1` 立即进入阻尼保护。
- 球超过 `ball_stale_timeout_s` 自动回 FixedPose。
- 首次真机测试使用固定目标与静止球。
- 不在保护架外直接测试新模型的大幅踢球动作。
- 出现姿态发散或球观测跳变时，先切回 `body_hold` 或缩短策略时长。
