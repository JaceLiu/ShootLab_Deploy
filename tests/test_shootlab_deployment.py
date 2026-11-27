"""Contract and runtime tests for the ShootLab V24/V34 deployment."""

from pathlib import Path
from contextlib import redirect_stdout
import hashlib
import io
import json
import sys
import tempfile
import unittest

import numpy as np
import onnxruntime as ort
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common.ctrlcomp import PolicyOutput, StateAndCmd
from common.logger import Logger
from common.utils import FSMCommand, FSMStateName
from policy.shootlab.ShootLabShoot import (
    ShootLabShoot,
    projected_gravity_b,
)
from policy.robonaldo.FreeKick import FreeKick


MODEL_DIR = ROOT / "policy/shootlab/model"
POLICY_CONFIG = yaml.safe_load(
    (ROOT / "policy/shootlab/config/shootlab_shoot.yaml").read_text()
)
ONNX_PATH = MODEL_DIR / POLICY_CONFIG["onnx_path"]
METADATA_PATH = MODEL_DIR / POLICY_CONFIG["metadata_path"]
MANIFEST_PATH = MODEL_DIR / POLICY_CONFIG["manifest_path"]
REQUIRE_MODEL = unittest.skipUnless(
    ONNX_PATH.is_file(),
    "exported ShootLab model unavailable",
)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def make_policy(runtime_mode: str = "sim") -> tuple[ShootLabShoot, StateAndCmd, PolicyOutput]:
    state = StateAndCmd(29)
    output = PolicyOutput(29)
    policy = ShootLabShoot(state, output, runtime_mode=runtime_mode)
    state.q[:] = policy.default_q
    state.dq[:] = 0.0
    state.root_ang_vel_b[:] = 0.0
    state.pelvis_pos_w[:] = [0.0, 0.0, 0.76]
    state.pelvis_quat_w[:] = [1.0, 0.0, 0.0, 0.0]
    state.ball_pos_w[:] = [0.7, 0.0, 0.115]
    state.ball_pos_b[:] = [0.7, 0.0, -0.645]
    state.ball_valid = True
    return policy, state, output


@REQUIRE_MODEL
class ArtifactTests(unittest.TestCase):
    def test_manifest_hashes_match_artifacts(self):
        manifest = json.loads(MANIFEST_PATH.read_text())
        for artifact_key, hash_key in (
            ("onnx", "onnx_sha256"),
            ("metadata", "metadata_sha256"),
            ("test_vectors", "test_vectors_sha256"),
        ):
            self.assertEqual(sha256(ONNX_PATH.parent / manifest[artifact_key]), manifest[hash_key])

    def test_onnx_matches_saved_pytorch_vectors(self):
        metadata = json.loads(METADATA_PATH.read_text())
        vectors = np.load(ONNX_PATH.parent / "test_vectors.npz")
        session = ort.InferenceSession(
            str(ONNX_PATH),
            providers=["CPUExecutionProvider"],
        )
        output_names = [
            "joint_targets",
            "raw_z",
            "prior_mu",
            "prior_std",
            "z_decoder",
            "decoded_action",
            "self_obs_normalized",
        ]
        outputs = session.run(
            output_names,
            {
                "policy_obs": vectors["policy_obs"],
                "self_obs_raw": vectors["self_obs_raw"],
            },
        )
        tolerance = float(metadata["test_tolerance"])
        for name, output in zip(output_names, outputs):
            self.assertLessEqual(float(np.max(np.abs(output - vectors[name]))), tolerance)


@REQUIRE_MODEL
class RuntimeTests(unittest.TestCase):
    def test_gravity_matches_isaac_convention(self):
        np.testing.assert_allclose(
            projected_gravity_b(np.array([1.0, 0.0, 0.0, 0.0])),
            [0.0, 0.0, -1.0],
            atol=1e-6,
        )

    def test_observation_layout_and_inference(self):
        policy, state, output = make_policy()
        expected_kps = np.array(
            [
                40.179, 99.098, 40.179, 99.098, 28.501, 28.501,
                40.179, 99.098, 40.179, 99.098, 28.501, 28.501,
                40.179, 28.501, 28.501,
                14.251, 14.251, 14.251, 14.251, 14.251, 16.778, 16.778,
                14.251, 14.251, 14.251, 14.251, 14.251, 16.778, 16.778,
            ],
            dtype=np.float32,
        )
        np.testing.assert_allclose(policy.kps, expected_kps, atol=1e-3)
        expected_default = np.array(
            [
                -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
                -0.312, 0.0, 0.0, 0.669, -0.363, 0.0,
                0.0, 0.0, 0.0,
                0.2, 0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
                0.2, -0.2, 0.0, 0.6, 0.0, 0.0, 0.0,
            ],
            dtype=np.float32,
        )
        np.testing.assert_allclose(policy.default_q, expected_default, atol=1e-6)
        policy.enter()
        for _ in range(policy.warmup_steps):
            policy.run()

        policy_obs, self_obs = policy._build_observations()
        self.assertEqual(policy_obs.shape, (430,))
        self.assertEqual(self_obs.shape, (93,))
        np.testing.assert_allclose(policy_obs[12:15], [0.0, 0.0, -1.0])
        np.testing.assert_allclose(self_obs[-3:], [0.0, 0.0, -1.0])

        policy.run()
        self.assertTrue(np.isfinite(output.actions).all())
        self.assertIn(policy._target_source_runtime, {"fixed_sim"})

    def test_policy_duration_returns_to_fixed_pose(self):
        policy, state, _ = make_policy()
        policy.warmup_steps = 0
        policy.max_policy_steps = 2
        policy.enter()
        policy.run()
        policy.run()
        policy.run()
        self.assertEqual(state.skill_cmd, FSMCommand.POS_RESET)
        self.assertEqual(policy._exit_reason, "policy_duration_elapsed")

    def test_ball_timeout_returns_to_fixed_pose(self):
        policy, state, _ = make_policy()
        policy.warmup_steps = 0
        policy.max_ball_invalid_steps = 2
        policy.enter()
        state.ball_valid = False
        policy.run()
        policy.run()
        policy.run()
        self.assertEqual(state.skill_cmd, FSMCommand.POS_RESET)
        self.assertEqual(policy._exit_reason, "ball_state_timeout")

    def test_rotation_hold_tracks_orientation_while_body_hold_does_not(self):
        policy, state, _ = make_policy(runtime_mode="real")
        policy.warmup_steps = 0
        policy.ball_obs_mode = "rotation_hold"
        policy.target_source = "fixed"
        state.ball_timestamp_us = 1
        policy.enter()
        policy._build_observations()
        initial_body = policy.policy_output.debug_ball_pos_b_body_hold.copy()
        initial_policy = policy.policy_output.debug_ball_pos_b_policy.copy()

        yaw = 0.4
        state.pelvis_quat_w[:] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        policy._build_observations()

        np.testing.assert_allclose(
            policy.policy_output.debug_ball_pos_b_body_hold,
            initial_body,
            atol=1e-6,
        )
        self.assertGreater(
            np.linalg.norm(policy.policy_output.debug_ball_pos_b_policy - initial_policy),
            0.1,
        )

    def test_body_hold_keeps_measurement_fixed_in_body_frame(self):
        policy, state, _ = make_policy(runtime_mode="real")
        policy.warmup_steps = 0
        policy.ball_obs_mode = "body_hold"
        policy.target_source = "fixed"
        state.ball_timestamp_us = 1
        policy.enter()
        policy._build_observations()
        initial = policy.policy_output.debug_ball_pos_b_policy.copy()

        yaw = 0.4
        state.pelvis_quat_w[:] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        policy._build_observations()
        np.testing.assert_allclose(
            policy.policy_output.debug_ball_pos_b_policy,
            initial,
            atol=1e-6,
        )

    def test_real_fixed_target_and_april_hold(self):
        policy, state, _ = make_policy(runtime_mode="real")
        policy.target_source = "fixed"
        policy.target_pos[:] = [2.0, 0.0, 1.0]
        policy.enter()
        fixed_b = policy._target_pos_b()
        np.testing.assert_allclose(fixed_b, [2.0, 0.0, 1.0], atol=1e-6)

        policy.target_source = "apriltag"
        state.target_valid = True
        state.target_pos_b[:] = [3.0, 0.5, 1.2]
        live_b = policy._target_pos_b()
        np.testing.assert_allclose(live_b, state.target_pos_b, atol=1e-6)
        state.target_valid = False
        held_b = policy._target_pos_b()
        np.testing.assert_allclose(held_b, live_b, atol=1e-6)
        self.assertEqual(policy._target_source_runtime, "imu_hold")

    def test_y_mode_identifiers_are_distinct(self):
        self.assertNotEqual(FSMStateName.SKILL_SHOOTLAB, FSMStateName.SKILL_FREEKICK)
        self.assertNotEqual(FSMCommand.CMD_SHOOTLAB, FSMCommand.CMD_FREEKICK)

    def test_logger_round_trips_imu_and_ball_diagnostics(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            logger = Logger(temp_dir, tag="layout")
            state = StateAndCmd(29)
            output = PolicyOutput(29)
            state.imu_accel[:] = [1.0, 2.0, 3.0]
            state.imu_rpy[:] = [4.0, 5.0, 6.0]
            state.imu_temperature_c = 42.0
            state.root_ang_vel_b[:] = [0.1, 0.2, 0.3]
            state.ball_source = 2
            output.debug_ball_pos_b_raw[:] = [0.1, 0.2, 0.3]
            output.debug_ball_pos_b_body_hold[:] = [0.1, 0.2, 0.4]
            output.debug_ball_pos_b_policy[:] = [0.2, 0.1, 0.3]
            output.debug_ball_sample_quat[:] = [1.0, 0.0, 0.0, 0.0]
            output.debug_ball_sample_age_s[:] = 0.08
            output.debug_ball_mode[:] = 1.0
            logger.log(0, 0.0, state, output)
            logger.close()

            log_path = next(Path(temp_dir).glob("*.bin"))
            data = Logger.load(str(log_path))
            self.assertEqual(data["_meta"]["record_dim"], Logger.RECORD_DIM)
            np.testing.assert_allclose(data["root_ang_vel_b"][0], [0.1, 0.2, 0.3])
            np.testing.assert_allclose(data["debug_ball_pos_b_policy"][0], [0.2, 0.1, 0.3])
            self.assertAlmostEqual(float(data["ball_sample_age_s"][0]), 0.08)
            self.assertEqual(float(data["ball_obs_mode"][0]), 1.0)

    def test_freekick_runtime_frame_is_selected_by_fsm_mode(self):
        with redirect_stdout(io.StringIO()):
            sim_policy = FreeKick(StateAndCmd(29), PolicyOutput(29), runtime_mode="sim")
            real_policy = FreeKick(StateAndCmd(29), PolicyOutput(29), runtime_mode="real")
        self.assertEqual(sim_policy.runtime_mode, "sim")
        self.assertEqual(real_policy.runtime_mode, "real")


if __name__ == "__main__":
    unittest.main()
