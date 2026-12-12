"""Checks the fine-tuning data path without a trained model. Each half runs where its packages are installed:

    python -m pytest packages/pi05-finetune                                  # simulator: conventions, wrist camera
    JAX_PLATFORMS=cpu $OPENPI_PYTHON -m pytest packages/pi05-finetune        # openpi: dataset, transforms, serving
"""

import os
import pathlib
import sys
import tempfile

# lerobot reads this once, at import; train.py does the same.
LEROBOT_HOME = pathlib.Path(tempfile.mkdtemp(prefix="test_pi05_"))
os.environ["HF_LEROBOT_HOME"] = str(LEROBOT_HOME)
sys.path.insert(0, str(pathlib.Path(__file__).parent))

import dataclasses  # noqa: E402
import json  # noqa: E402
from types import SimpleNamespace  # noqa: E402
from unittest import mock  # noqa: E402

import numpy as np  # noqa: E402
import pytest  # noqa: E402

import droid  # noqa: E402

PROMPTS = ("thread nut onto screw", "tighten nut with wrench")


def test_actions_survive_the_round_trip():
    rng = np.random.default_rng(0)
    targets = np.concatenate([rng.uniform(-2, 2, (50, 7)), np.repeat(rng.uniform(0, 0.04, (50, 1)), 2, axis=1)], axis=1)
    np.testing.assert_allclose(droid.action_to_sim(droid.action_to_droid(targets)), targets, atol=1e-6)
    assert droid.action_to_droid(np.r_[np.zeros(7), 0.04, 0.04])[7] == 0.0  # open
    assert droid.action_to_droid(np.zeros(9))[7] == 1.0  # closed


def test_a_step_is_labelled_with_its_last_target():
    obs, act = droid.downsample(np.zeros(12), np.zeros(11))
    assert obs.tolist() == [0, 4] and act.tolist() == [3, 7]
    path = droid.interpolate_targets(np.zeros(9), np.ones(9))
    assert path[:, 0].tolist() == [0.25, 0.5, 0.75, 1.0]


def test_rendered_wrist_camera_is_droids():
    """At DROID joint angles, the camera stands at DROID's flange (its DH table) times its hand-eye calibration."""
    newton = pytest.importorskip("newton")
    import warp as wp

    import render_episodes
    from force_bench.rig import Rig

    if not wp.is_cuda_available():
        pytest.skip("the tiled camera needs CUDA")

    def matrix(transform):
        transform = [float(v) for v in transform]
        out = np.eye(4)
        out[:3, :3] = np.array(wp.quat_to_matrix(wp.quat(*transform[3:]))).reshape(3, 3)
        out[:3, 3] = transform[:3]
        return out

    def flange(q):
        # Franka's modified-DH table (a, d, alpha), as DROID's `cartesian_position` is computed.
        table = [(0, 0.333, 0), (0, 0, -np.pi / 2), (0, 0.316, np.pi / 2), (0.0825, 0, np.pi / 2),
                 (-0.0825, 0.384, -np.pi / 2), (0, 0, np.pi / 2), (0.088, 0, np.pi / 2), (0, 0.107, 0)]
        out = np.eye(4)
        for (a, d, alpha), theta in zip(table, [*q, 0.0]):
            ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
            out = out @ np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa],
                                  [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1]])
        return out

    rig = Rig("wrist_check")
    rig.out_dir = LEROBOT_HOME / "wrist_check"
    rig.add_robot(wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()))
    rig.finalize(probes=[], cam_pos=(1.0, -1.0, 1.0), cam_target=(0.4, 0.0, 0.2), record=False)
    cameras = render_episodes.make_cameras(rig, SimpleNamespace(orbit=0.0, pull_back=1.0, lower=0.0))
    w, x, y, z = render_episodes.WRIST_QUAT_WXYZ
    calibration = matrix([*render_episodes.WRIST_POS, x, y, z, w])
    state = rig.model.state()
    reset = np.array([0, -np.pi / 5, 0, -4 * np.pi / 5, 0, 3 * np.pi / 5, 0.0])
    for q in reset + np.random.default_rng(0).uniform(-0.5, 0.5, (5, 7)):
        state.joint_q.assign(np.r_[droid.joints_to_sim(q), 0.04, 0.04].astype(np.float32))
        newton.eval_fk(rig.model, state.joint_q, rig.model.joint_qd, state)
        exterior, wrist = cameras.render_pair(state)
        assert exterior.shape == wrist.shape == (180, 320, 3)
        np.testing.assert_allclose(matrix(cameras.cam_tf.numpy()[1, 0]), flange(q) @ calibration, atol=1e-4)


@pytest.fixture(scope="module")
def dataset():
    """Two short made-up episodes of different tasks, through to_lerobot.py. The second is shorter."""
    pytest.importorskip("lerobot")
    pytest.importorskip("openpi")
    import to_lerobot

    rng = np.random.default_rng(0)
    frames = LEROBOT_HOME / "frames"
    frames.mkdir()
    for e, (n, prompt) in enumerate(zip((40, 25), PROMPTS)):
        q = np.array([0, 0, 0, -2.2, 0, 2.2, 0]) + np.cumsum(rng.normal(0, 0.01, (n + 1, 7)), axis=0)
        grip = rng.uniform(0, 1, (n + 1, 1))
        np.savez(frames / f"{e}.npz", joint_position=q[:-1].astype(np.float32), gripper_position=grip[:-1].astype(np.float32),
                 actions=np.concatenate([q[1:], grip[1:]], axis=1).astype(np.float32),
                 **{key: rng.integers(0, 255, (n, 224, 224, 3), dtype=np.uint8) for key in droid.IMAGE_KEYS})
        (frames / f"{e}.json").write_text(json.dumps({"prompt": prompt, "frames": n, "fps": 15, "arrays_sha256": str(e)}))
    out = LEROBOT_HOME / "lerobot" / "test"
    to_lerobot.convert([frames], out)
    return out


@pytest.fixture(scope="module", params=["pi05_contactbench", "pi05_droid_jointpos_lora"])
def loaded(dataset, request):
    import finetune_config
    from openpi.training import data_loader

    config = finetune_config.train_config(request.param, "lerobot/test")
    data_config = config.data.create(config.assets_dirs, config.model)
    raw = data_loader.create_torch_dataset(data_config, config.model.action_horizon, config.model)
    return config, raw, data_loader.transform_dataset(raw, data_config)


def test_training_samples(loaded):
    config, raw, transformed = loaded
    assert len(transformed) == 65
    sample = transformed[0]
    assert sample["actions"].shape == (15, config.model.action_dim)
    assert {k: bool(v) for k, v in sample["image_mask"].items()} == {
        "base_0_rgb": True, "left_wrist_0_rgb": True, "right_wrist_0_rgb": False}
    # A chunk stops at its own episode's end, and each frame has its own task's prompt.
    assert raw[39]["actions_is_pad"].tolist() == [False] + [True] * 14
    assert [raw[i]["task"] for i in (39, 40)] == list(PROMPTS)


def test_serving_inverts_training(loaded):
    """A policy built from the config, answering with a frame's training target, returns the demo's own actions."""
    import jax
    import jax.numpy as jnp
    from openpi.models import model as _model
    from openpi.policies import policy_config
    from openpi.shared import download

    import finetune_config

    config, raw, transformed = loaded
    small = dataclasses.replace(config.model, paligemma_variant="dummy", action_expert_variant="dummy")
    checkpoint = download.maybe_download(finetune_config.NORM_STATS).parent
    with (mock.patch.object(_model, "restore_params", lambda *a, **k: None),
          mock.patch.object(type(small), "load", lambda self, params, **k: self.create(jax.random.key(0)))):
        policy = policy_config.create_trained_policy(dataclasses.replace(config, model=small), checkpoint)
    for i in (0, 20, 64):
        item, sample, seen = raw[i], transformed[i], {}

        def answer(rng, observation, _sample=sample, _seen=seen, **kwargs):
            _seen["observation"] = observation
            return jnp.asarray(_sample["actions"])[None]

        image = lambda key: (item[key].permute(1, 2, 0).numpy() * 255).round().astype(np.uint8)  # noqa: E731
        request = {"observation/exterior_image_1_left": image("exterior_image_1_left"),
                   "observation/wrist_image_left": image("wrist_image_left"),
                   "observation/joint_position": item["joint_position"].numpy(),
                   "observation/gripper_position": item["gripper_position"].numpy().reshape(1), "prompt": item["task"]}
        with mock.patch.object(policy, "_sample_actions", answer):
            actions = policy.infer(request)["actions"]
        trained = _model.Observation.from_dict(jax.tree.map(lambda v: np.asarray(v)[None], sample))
        np.testing.assert_allclose(seen["observation"].state, trained.state, atol=1e-5)
        np.testing.assert_array_equal(seen["observation"].tokenized_prompt, trained.tokenized_prompt)
        np.testing.assert_allclose(actions, item["actions"].numpy(), atol=1e-4)


def test_episode_selection(dataset, tmp_path):
    import train

    assert train.select_episodes(dataset, None, 0) == ([0, 1], list(range(65)))
    draws = {tuple(train.select_episodes(dataset, 1, seed)[0]) for seed in range(20)}
    assert draws == {(0,), (1,)}
    _, frames = train.select_episodes(dataset, None, 0, balance=True)
    assert len(frames) == 80 and set(frames) == set(range(65)) and sum(f >= 40 for f in frames) == 40


def test_resume_refuses_other_episodes(loaded, dataset, tmp_path):
    from openpi.training import data_loader

    import train

    config, _, _ = loaded
    data_config = config.data.create(config.assets_dirs, config.model)
    with train.training_episodes(dataset, tmp_path, 1, 0):
        data_loader.create_torch_dataset(data_config, 15, config.model)
    with pytest.raises(SystemExit, match="resume"), train.training_episodes(dataset, tmp_path, None, 0):
        data_loader.create_torch_dataset(data_config, 15, config.model)


def test_only_lora_freezes_weights():
    pytest.importorskip("openpi")
    import flax.nnx as nnx
    import jax

    import finetune_config

    def count(name):
        config = finetune_config.train_config(name)
        params = nnx.state(nnx.eval_shape(config.model.create, jax.random.key(0)), nnx.Param)
        sizes = [sum(x.size for x in jax.tree.leaves(p)) for p in (params, params.filter(config.trainable_filter))]
        return sizes

    total, trainable = count(finetune_config.FULL)
    assert trainable == total > 3e9
    total, trainable = count(finetune_config.LORA)
    assert trainable < 0.2 * total
