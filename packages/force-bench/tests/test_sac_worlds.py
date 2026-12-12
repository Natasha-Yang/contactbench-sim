"""Batched SAC worlds on a one-body scene: isolation, per-world restarts and sensors."""
from types import SimpleNamespace

import numpy as np
import pytest

WORLDS = 3


@pytest.fixture(scope="module")
def task():
    import newton
    import warp as wp

    from force_bench.probes import read_sensor
    from force_bench.rig import Rig, batched_worlds
    from force_bench.sac_experts.task import PositionDrive, Task, state_vector, travel_goals

    newton.use_coord_layout_targets = True
    with batched_worlds(WORLDS):
        rig = Rig("sac_worlds_test")
    assert Rig("single").worlds == 1
    rig.substeps = 4
    builder = rig.builder
    slider = builder.add_link(xform=wp.transform(wp.vec3(0.0, 0.0, 0.05), wp.quat_identity()), label="slider")
    builder.add_shape_box(slider, hx=0.02, hy=0.02, hz=0.02, cfg=rig.cfg(), label="slider_shape")
    joint = builder.add_joint_prismatic(
        parent=-1, child=slider, axis=(1, 0, 0), parent_xform=wp.transform(wp.vec3(0.0, 0.0, 0.05), wp.quat_identity()),
        target_pos=0.0, target_ke=200.0, target_kd=10.0, limit_lower=-0.5, limit_upper=0.5)
    builder.add_articulation([joint])
    ball = builder.add_body(xform=wp.transform(wp.vec3(0.0, 0.3, 0.02), wp.quat_identity()), label="ball")
    builder.add_shape_sphere(ball, radius=0.02, cfg=rig.cfg(), label="ball_shape")
    rig.finalize(probes=["ball"], cam_pos=None, cam_target=None, record=False)

    task = Task(rig, state_vector, travel_goals(lambda state: float(state.joint_q.numpy()[0]), 0.0, 0.05), 0.5,
                (PositionDrive(0, 1.0, -0.4, 0.4),))
    task.ball_load = lambda world: np.linalg.norm(
        read_sensor(rig.probes["ball"].sensor, world.rig.s0, rig.contacts, "total_force")[0][0])
    return task


@pytest.fixture(scope="module")
def env(task):
    from force_bench.sac_experts.worlds import BatchedTask

    return BatchedTask(task)


def test_each_world_follows_its_own_actions_and_restarts_alone(env):
    start = env.reset()
    assert start.shape[0] == WORLDS
    np.testing.assert_array_equal(start, np.tile(start[:1], (WORLDS, 1)))
    actions = np.array([[0.0], [0.3], [1.0]])
    for _ in range(12):
        obs, rewards, terminated, truncated, infos = env.step(actions)
        if terminated[2]:
            break
    position = [task.rig.s0.joint_q.numpy()[0] for task in env.tasks]
    assert abs(position[0]) < 1e-3 and position[0] < position[1] < position[2]
    assert terminated.tolist() == [False, False, True] and infos[2]["success"]
    with pytest.raises(RuntimeError, match="reset"):
        env.step(actions)

    restarted = env.reset([2])
    np.testing.assert_array_equal(restarted[0], start[0])
    assert [task.frame for task in env.tasks][2] == 0
    assert env.tasks[1].rig.s0.joint_q.numpy()[0] == position[1]


def test_a_diverged_world_does_not_disturb_the_others(env):
    env.reset()
    for state in (env.batch.rig.s0, env.batch.rig.s1):
        q = state.joint_q.numpy()
        q.reshape(WORLDS, -1)[1] = np.nan
        state.joint_q.assign(q)
    _, rewards, terminated, _, infos = env.step(np.zeros((WORLDS, 1)))
    assert terminated.tolist() == [False, True, False]
    assert infos[1]["diverged"] and rewards[1] == -5.0
    env.reset([1])
    obs, _, terminated, _, _ = env.step(np.zeros((WORLDS, 1)))
    assert np.isfinite(obs).all() and not terminated.any()


def test_contact_sensors_read_one_world(env, task):
    env.reset()
    for _ in range(15):
        env.step(np.zeros((WORLDS, 1)))
    weight = 9.81 * env.batch.rig.model.body_mass.numpy()[1]
    for world in env.tasks:
        assert task.ball_load(world) == pytest.approx(weight, rel=0.1)
        contacts = world.rig.contacts
        assert contacts.rigid_contact_count.numpy()[0] == len(contacts.force) > 0
        assert contacts.rigid_contact_shape1.numpy().max() < task.rig.model.shape_count // WORLDS


def test_scenes_that_tune_only_the_first_world_are_rejected(env, task):
    from force_bench.sac_experts.worlds import BatchedTask

    env.reset()
    env.step(np.zeros((WORLDS, 1)))     # equal commands in every world
    original = task.rig.model.joint_target_ke.numpy()
    changed = original.copy()
    changed[0] *= 2.0
    task.rig.model.joint_target_ke.assign(changed)
    try:
        with pytest.raises(ValueError, match="joint_target_ke"):
            BatchedTask(task)
    finally:
        task.rig.model.joint_target_ke.assign(original)


def test_replay_buffer_wraps_batched_transitions():
    from force_bench.sac_experts.train_sac import ReplayBuffer

    replay = ReplayBuffer(5, 1, 1, np.random.default_rng(0))
    for first in (0, 3):
        ids = np.arange(first, first + 3, dtype=np.float32)
        replay.add(ids[:, None], ids[:, None], ids, ids[:, None], ids)
    assert replay.count == 6
    np.testing.assert_array_equal(replay.arrays[2], [5, 1, 2, 3, 4])


def test_training_counts_transitions_over_all_worlds(tmp_path, monkeypatch):
    pytest.importorskip("torch")
    from force_bench.sac_experts import sac, train_sac

    monkeypatch.setattr("force_bench.data.collection.action_metadata", lambda rig: {})
    monkeypatch.setattr("force_bench.data.collection.physics_metadata", lambda rig: {})
    updates, saves = [], []
    monkeypatch.setattr(sac.PrivilegedSAC, "update", lambda self, *batch: updates.append(len(batch[0])))
    monkeypatch.setattr(train_sac, "_save", lambda policy, output, args, step, *rest: saves.append(step))

    class Env:
        action_dim, rig = 2, None
        resets = []

        def reset(self, worlds=None):
            self.resets.append(worlds)
            return np.zeros((WORLDS if worlds is None else len(worlds), 4), dtype=np.float32)

        def step(self, actions):
            assert actions.shape == (WORLDS, 2)
            done = np.array([False, len(self.resets) == 1, False])
            return (np.ones((WORLDS, 4), dtype=np.float32), np.ones(WORLDS), done, np.zeros(WORLDS, dtype=bool),
                    [{"success": bool(d)} for d in done])

    args = SimpleNamespace(task="toy", seed=0, noise_level=0.0, lr=1e-3, replay_size=64, output=tmp_path,
                           steps=12, warmup_steps=6, batch_size=4, utd_ratio=0.5, save_every=6)
    env = Env()
    train_sac.train(env, args, "cpu")
    assert updates == [4] * 4      # 1.5 due after each of 6, 9 and 12 transitions
    assert saves == [6, 12]
    assert [None if worlds is None else list(worlds) for worlds in env.resets] == [None, [1]]
