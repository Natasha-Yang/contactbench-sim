import sys
from types import SimpleNamespace

import numpy as np
import pytest

from force_bench.data.episode import discover_episodes, load_episode
from force_bench.sac_experts.collect import collect_episode


class DemoEnv:
    max_frames = 2

    def __init__(self, success=True):
        self.success = success
        self.images = []
        self.rig = SimpleNamespace(
            name="demo_robot", fps=60, substeps=32, solver=SimpleNamespace(),
            effective_collide_every_substep=lambda: True,
            model=SimpleNamespace(joint_label=[f"fr3/joint{i}" for i in range(9)],
                                  body_label=["fr3/base", "object"]),
            s0=SimpleNamespace(joint_q=np.zeros(9), joint_qd=np.zeros(9), body_q=np.zeros((2, 7))),
            control=SimpleNamespace(joint_target_q=np.zeros(9), joint_target_qd=np.zeros(9),
                                    joint_f=np.zeros(9)),
            make_recorder=self.make_recorder,
        )

    def make_recorder(self, output, **options):
        output.mkdir()
        assert options["video_only"]
        return SimpleNamespace(
            capture=lambda state, t: self.images.append(t),
            save_video=lambda name: self.save_video(output, name),
            discard_episode=lambda: None,
        )

    def save_video(self, output, name):
        path = output / f"{name}.mp4"
        path.write_bytes(b"mock encoded video")
        return {"video": str(path)}

    def reset(self):
        self.frame = 0
        return np.zeros(3)

    def step(self, action, *, after_control):
        self.frame += 1
        # Convert from the policy action into a robot command before sampling it.
        self.rig.control.joint_target_q[:] = self.frame + action
        after_control()
        self.rig.control.joint_target_q[:] += 10.0
        self.rig.s0.joint_q[:] = 2.0 * self.frame
        ended = self.frame == self.max_frames
        return np.full(3, self.frame), 0.5, ended and self.success, ended and not self.success, {
            "success": ended and self.success,
        }


def test_collect_sac_records_robot_targets_and_observation_aligned_video(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(manual_seed=lambda seed: None))
    monkeypatch.setattr("force_bench.data.collection.provenance", lambda: {})
    env = DemoEnv()
    policy = SimpleNamespace(act=lambda obs, deterministic: np.full(9, 0.5))
    args = SimpleNamespace(output=tmp_path, task="demo_robot", stochastic=False,
                           no_video=False, keep_failures=False)
    path, status = collect_episode(env, policy, args, seed=3, policy_metadata={})
    episode = load_episode(path)
    assert status == "passed"
    assert episode.metadata["source"] == "privileged_sac"
    assert episode.metadata["outcome"]["success"] is True
    np.testing.assert_allclose(episode["actions"], np.tile([[1.5], [2.5]], (1, 9)))
    np.testing.assert_allclose(episode["observations"][:, 0], [0, 2, 4])
    np.testing.assert_array_equal(episode["terminated"], [False, True])
    np.testing.assert_array_equal(episode["truncated"], [False, False])
    np.testing.assert_allclose(episode["rewards"], [0.5, 0.5])
    np.testing.assert_allclose(episode["timestamps"], env.images)
    rgb = episode.metadata["rgb"]
    assert rgb["frames"] == len(episode["observations"])
    assert (path / rgb["path"]).is_file()
    assert discover_episodes(tmp_path, success_only=True) == [path]
    (path / rgb["path"]).write_bytes(b"modified video")
    with pytest.raises(ValueError, match="RGB checksum"):
        load_episode(path)


def test_unsuccessful_rollout_is_excluded_by_default(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(manual_seed=lambda seed: None))
    monkeypatch.setattr("force_bench.data.collection.provenance", lambda: {})
    args = SimpleNamespace(output=tmp_path, task="demo_robot", stochastic=False,
                           no_video=True, keep_failures=False)
    policy = SimpleNamespace(act=lambda obs, deterministic: np.zeros(9))
    path, _ = collect_episode(DemoEnv(success=False), policy, args, seed=0, policy_metadata={})
    assert path is None
    assert list(tmp_path.iterdir()) == []


def test_wandb_uploads_only_successful_scheduled_rollouts(monkeypatch):
    from force_bench.sac_experts.train_sac import _log_episode

    logs = []
    outcomes = iter((0, 1))
    monkeypatch.setitem(sys.modules, "wandb", SimpleNamespace(Video=lambda *args, **kwargs: "video"))
    monkeypatch.setattr("force_bench.sac_experts.video.record_rollout",
                        lambda *args: {"eval/success": next(outcomes)})
    run = SimpleNamespace(log=lambda row, step: logs.append((step, row)))
    env = SimpleNamespace(rig=SimpleNamespace(name="demo_robot"))
    args = SimpleNamespace(task="demo_robot", video_every=2)
    for episode in range(1, 5):
        _log_episode(run, env, None, args, step=episode * 4, episodes=episode,
                     successes=0, episode_return=0, episode_length=4, success=False)
    assert [step for step, row in logs if "eval/success" in row] == [8, 16]
    assert [step for step, row in logs if "eval/rollout" in row] == [16]
