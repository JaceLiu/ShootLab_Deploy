# ShootLab V24/V34 部署

该目录部署 A3 native 30k 高层 checkpoint
`A3_NATIVE_gpu2_s42_5kto30k_20261125_112517_fromv24_v34/model_30000.pt`，
继续使用原 V24 decoder 和 prior。

## 模型契约

- `policy_obs[1,430]`：7 个观测项，每项 5 帧，按 oldest→newest 拼接。
- `self_obs_raw[1,93]`：`base_ang_vel | joint_pos_rel | joint_vel | last_decoded_action | projected_gravity`。
- `joint_targets[1,29]`：Isaac Lab BFS 顺序；运行时映射到 G1 的 MuJoCo/SDK 顺序。
- 推理是确定性的：actor 使用均值，prior 使用均值，latent 残差按 checkpoint 最终 bound 5.0 计算。

模型、metadata、测试向量和 manifest 位于
`model/a3_native_30000/`。旧 30k 模型保留在 `model/` 便于回滚。

球观测支持：

- `body_hold`：在 pelvis frame 保持 10 Hz 测量。
- `rotation_hold`：用 IMU 四元数做姿态稳定后再投影到当前 pelvis frame。

两种模式都通过 `ball_obs_update_steps: 5` 从 50 Hz 控制循环采样为 10 Hz。

## 重新导出

```bash
/opt/conda/envs/instinct/bin/python tools/export_shootlab_shoot_onnx.py \
  --checkpoint /workspace/instinct_workspace/ShootLab/logs/instinct_rl/g1_soccer_v24_v34_transfer_motionreg_a3_native_resume30k/A3_NATIVE_gpu2_s42_5kto30k_20261125_112517_fromv24_v34/model_30000.pt \
  --env-yaml /workspace/instinct_workspace/ShootLab/logs/instinct_rl/g1_soccer_v24_v34_transfer_motionreg_a3_native_resume30k/A3_NATIVE_gpu2_s42_5kto30k_20261125_112517_fromv24_v34/params/env.yaml \
  --output-dir policy/shootlab/model/a3_native_30000 \
  --artifact-stem policy-shootlab-v24-v34-a3-native-30000
```

导出会重新生成 ONNX、metadata、固定测试向量和 manifest，并执行 ONNX checker 与
PyTorch/ONNX 数值对比。

## 验证

```bash
/opt/conda/envs/rn_deploy/bin/python -m unittest -v tests/test_shootlab_deployment.py
/opt/conda/envs/rn_deploy/bin/python tools/verify_shootlab_mujoco.py
```

真机默认目标源为 AprilTag；在 `config/shootlab_shoot.yaml` 中改为 `fixed` 可只使用固定
pelvis 目标。策略最多执行 250 个 50 Hz step（5 秒），随后自动回 FixedPose。

真机 IMU/球观测 A/B 测试流程见
`docs/SHOOTLAB_A3_NATIVE_IMU_BALL_REAL_TEST_ZH.md`。
