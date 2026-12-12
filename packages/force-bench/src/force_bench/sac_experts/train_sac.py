"""Train a privileged SAC policy on a ContactBench task scene."""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import tempfile

import numpy as np

from force_bench.sac_experts.scene import TASKS, build_batched_task, build_task, set_reference


class ReplayBuffer:
    def __init__(self, capacity, obs_dim, action_dim, rng):
        self.arrays = (
            np.empty((capacity, obs_dim), dtype=np.float32),
            np.empty((capacity, action_dim), dtype=np.float32),
            np.empty(capacity, dtype=np.float32),
            np.empty((capacity, obs_dim), dtype=np.float32),
            np.empty(capacity, dtype=np.float32),
        )
        self.capacity = capacity
        self.rng = rng
        self.count = 0

    def add(self, *transitions):
        """Append one transition per world."""
        count = len(transitions[0])
        indices = np.arange(self.count, self.count + count) % self.capacity
        for array, values in zip(self.arrays, transitions):
            array[indices] = values
        self.count += count

    def sample(self, batch_size):
        indices = self.rng.integers(min(self.count, self.capacity), size=batch_size)
        return tuple(array[indices] for array in self.arrays)


def _save(policy, output, args, step, episodes, successes, scene, reference):
    import torch

    checkpoint = {
        "task": args.task,
        "steps": step,
        "episodes": episodes,
        "successes": successes,
        "seed": args.seed,
        "config": policy.config,
        "state_dict": policy.state_dict(),
        "scene": scene,
        **reference,
    }
    with tempfile.NamedTemporaryFile(dir=output, suffix=".pt", delete=False) as file:
        temporary = Path(file.name)
    try:
        torch.save(checkpoint, temporary)
        temporary.replace(output / "policy.pt")
    finally:
        temporary.unlink(missing_ok=True)


def _log_episode(run, env, policy, args, *, step, episodes, successes, episode_return, episode_length, success):
    metrics = {"train/episode": episodes, "train/episode_return": episode_return,
               "train/episode_length": episode_length, "train/success": int(success),
               "train/success_rate": successes / episodes}
    if not args.video_every or episodes % args.video_every:
        run.log(metrics, step=step)
        return

    import wandb

    from force_bench.sac_experts.video import record_rollout

    with tempfile.TemporaryDirectory(prefix="force-bench-sac-") as directory:
        video = Path(directory) / env.rig.name / f"episode-{episodes:06d}.mp4"
        evaluation = record_rollout(env, policy, video)
        metrics.update(evaluation)
        if evaluation["eval/success"]:
            metrics["eval/rollout"] = wandb.Video(str(video), format="mp4",
                                                  caption=f"{args.task}, episode {episodes}")
        run.log(metrics, step=step)


def train(env, args, device, *, wandb_run=None, eval_env=None, reference=None):
    """Train on a BatchedTask.  Steps count transitions over all worlds; wandb videos need an eval_env."""
    import torch

    from force_bench.data.collection import action_metadata, physics_metadata
    from force_bench.sac_experts.sac import PrivilegedSAC

    rng = np.random.default_rng(args.seed)
    torch.manual_seed(args.seed)
    obs = env.reset()
    worlds, obs_dim = obs.shape
    policy = PrivilegedSAC(obs_dim, env.action_dim, noise_level=args.noise_level, lr=args.lr, device=device)
    scene = {"actions": action_metadata(env.rig), "physics": physics_metadata(env.rig)}
    reference_checkpoint = {}
    if reference is not None:
        # Start at the demonstration commands and let SAC learn the corrections.
        with torch.no_grad():
            policy.actor[-1].weight.zero_()
            policy.actor[-1].bias[:env.action_dim].zero_()
            policy.actor[-1].bias[env.action_dim:].fill_(-2.0)
        reference_checkpoint = {"reference": reference, "reference_actions": torch.from_numpy(env.reference)}
    replay = ReplayBuffer(args.replay_size, obs_dim, env.action_dim, rng)
    returns = np.zeros(worlds)
    lengths = np.zeros(worlds, dtype=int)
    step = episodes = successes = 0
    updates_due = 0.0
    args.output.mkdir(parents=True, exist_ok=True)

    while step < args.steps:
        if step < args.warmup_steps:
            actions = rng.uniform(-1.0, 1.0, (worlds, env.action_dim)).astype(np.float32)
        else:
            actions = policy.act(obs)
        next_obs, rewards, terminated, truncated, infos = env.step(actions)
        replay.add(obs, actions, rewards, next_obs, terminated)
        obs = next_obs
        returns += rewards
        lengths += 1
        previous, step = step, step + worlds

        if step >= max(args.warmup_steps, args.batch_size):
            updates_due += args.utd_ratio * worlds
            while updates_due >= 1.0:
                policy.update(*replay.sample(args.batch_size))
                updates_due -= 1.0

        done = np.flatnonzero(terminated | truncated)
        finished = []
        for world in done:
            episodes += 1
            successes += int(infos[world]["success"])
            finished.append(dict(step=previous + int(world) + 1, episodes=episodes, successes=successes,
                                 episode_return=float(returns[world]), episode_length=int(lengths[world]),
                                 success=infos[world]["success"]))
            print(f"step {finished[-1]['step']} | episode {episodes} | return {returns[world]:.3f} | "
                  f"successes {successes}/{episodes}", flush=True)
        if step // args.save_every > previous // args.save_every or step >= args.steps:
            _save(policy, args.output, args, step, episodes, successes, scene, reference_checkpoint)

        if len(done):
            if wandb_run is not None:
                for episode in finished:
                    _log_episode(wandb_run, eval_env, policy, args, **episode)
            returns[done] = 0.0
            lengths[done] = 0
            if step < args.steps:
                obs[done] = env.reset(done)

    return policy


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("--noise-level", "--noise_level", type=float, default=0.1)
    parser.add_argument("--reference-demo", type=Path, help="successful compatible FR3 episode for residual SAC")
    parser.add_argument("--output", type=Path, help="directory for policy.pt")
    parser.add_argument("--utd-ratio", "--utd_ratio", type=float, default=1.0,
                        help="gradient updates per transition after warmup (may be below 1 with many worlds)")
    parser.add_argument("--worlds", type=int, default=1,
                        help="copies of the scene to simulate together; --steps counts transitions over all of them")
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--batch-size", "--batch_size", type=int, default=256)
    parser.add_argument("--steps", type=int, default=1_000_000)
    parser.add_argument("--warmup-steps", type=int, default=5_000)
    parser.add_argument("--replay-size", type=int, default=250_000)
    parser.add_argument("--save-every", type=int, default=25_000)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--device", default="auto", help="PyTorch device for the learner")
    parser.add_argument("--sim-device", help="Warp device for scene building and simulation")
    parser.add_argument("--wandb", action="store_true", help="log training metrics and rollout videos to W&B")
    parser.add_argument("--wandb-project", default=os.environ.get("WANDB_PROJECT", "force-bench-sac"))
    parser.add_argument("--wandb-entity", help="W&B account or team (defaults to the configured account)")
    parser.add_argument("--video-every", type=int, default=10,
                        help="completed training episodes between W&B rollout videos (0 disables video)")
    args = parser.parse_args(argv)
    if not 0.0 <= args.noise_level <= 1.0:
        parser.error("--noise-level must be in [0, 1]")
    if args.lr <= 0.0 or not math.isfinite(args.lr):
        parser.error("--lr must be finite and positive")
    if args.utd_ratio <= 0.0 or not math.isfinite(args.utd_ratio):
        parser.error("--utd-ratio must be finite and positive")
    for option in ("steps", "batch_size", "replay_size", "save_every", "worlds"):
        if getattr(args, option) < 1:
            parser.error(f"--{option.replace('_', '-')} must be positive")
    if args.warmup_steps < 0 or args.seed < 0:
        parser.error("--warmup-steps and --seed must be nonnegative")
    if args.video_every < 0:
        parser.error("--video-every must be nonnegative")
    if args.replay_size < args.batch_size:
        parser.error("--replay-size must be at least --batch-size")
    if args.steps < max(args.warmup_steps, args.batch_size):
        parser.error("--steps must allow at least one update after warmup and batch collection")

    try:
        import torch
    except ModuleNotFoundError as error:
        if error.name != "torch":
            raise
        parser.exit(1, "SAC training requires PyTorch. Install force-bench[sac].\n")

    import newton
    import warp as wp

    from force_bench.paths import OUTPUTS_ROOT

    args.output = args.output or OUTPUTS_ROOT / "privileged_sac_datasets" / args.task
    if args.wandb:
        try:
            import wandb
        except ModuleNotFoundError as error:
            if error.name != "wandb":
                raise
            parser.exit(1, "W&B tracking requires wandb. Install force-bench[sac,wandb].\n")
    device = ("cuda" if torch.cuda.is_available() else "cpu") if args.device == "auto" else args.device
    wp.init()
    sim_device = wp.get_device(args.sim_device)
    if not sim_device.is_cuda:
        parser.exit(1, "SAC task simulation requires an NVIDIA CUDA device to build collision SDFs.\n")
    newton.use_coord_layout_targets = True
    with wp.ScopedDevice(sim_device):
        env = build_batched_task(args.task, args.worlds)
        reference = set_reference(env, args.task, args.reference_demo) if args.reference_demo is not None else None
        if args.wandb:
            args.output.mkdir(parents=True, exist_ok=True)
            # Batched worlds overlap in space, so videos come from a scene of their own.
            eval_env = build_task(args.task) if args.video_every else env
            if reference is not None and eval_env is not env:
                set_reference(eval_env, args.task, args.reference_demo)
            config = {**vars(args), "output": str(args.output), "fps": env.rig.fps}
            config["reference_demo"] = reference
            with wandb.init(project=args.wandb_project, entity=args.wandb_entity, dir=str(args.output),
                            name=f"{args.task}-seed{args.seed}", config=config) as run:
                train(env, args, device, wandb_run=run, eval_env=eval_env, reference=reference)
        else:
            train(env, args, device, reference=reference)
    print(f"Saved SAC policy to {args.output / 'policy.pt'}", flush=True)


if __name__ == "__main__":
    main()
