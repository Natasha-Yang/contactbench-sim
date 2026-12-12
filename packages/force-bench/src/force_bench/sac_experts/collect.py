"""Collect robot demonstrations from a privileged SAC checkpoint."""

from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import tempfile

from force_bench.sac_experts.scene import TASKS, build_task, verify_checkpoint_scene


def collect_episode(env, policy, args, *, seed, policy_metadata):
    import torch

    from force_bench.data.collection import RigCollector

    torch.manual_seed(seed)
    obs = env.reset()
    # Publish the episode only after the aligned video and arrays are complete.
    with tempfile.TemporaryDirectory(prefix=".sac-episode-", dir=args.output) as staging:
        staging = Path(staging)
        collector = RigCollector(env.rig, staging, task=args.task, seed=seed, source="privileged_sac")
        metadata = collector.writer.metadata
        metadata["reward_semantics"] = "SAC task progress reward"
        metadata["terminal_semantics"] = "task success terminates; the episode limit truncates"
        metadata["policy"] = policy_metadata
        metadata["collection"] = {"start": "nominal", "stochastic": args.stochastic,
                                  "seed_scope": "PyTorch policy sampling"}
        metadata["replay_limitations"] = [
            "Replay requires the matching scene, mechanism state, and physics configuration.",
            "GPU contact ordering can vary across replays.",
        ]
        recorder = None
        if not args.no_video:
            recorder = env.rig.make_recorder(staging / args.task, width=640, height=480,
                                             supersample=1, video_only=True)
        try:
            if recorder is not None:
                recorder.capture(env.rig.s0, 0.0)
            for step in range(1, env.max_frames + 1):
                action = policy.act(obs, deterministic=not args.stochastic)
                obs, reward, terminated, truncated, info = env.step(action, after_control=collector.after_control)
                if info.get("diverged"):
                    return None, "simulation diverged"
                timestamp = step / env.rig.fps
                collector.after_step(timestamp, reward=reward, terminated=terminated, truncated=truncated)
                if recorder is not None:
                    recorder.capture(env.rig.s0, timestamp)
                if terminated or truncated:
                    break

            success = info["success"]
            if not success and not args.keep_failures:
                return None, "task goals were not reached"
            video = None
            if recorder is not None:
                video = Path(recorder.save_video("rollout")["video"])
                metadata["rgb"] = {"path": "artifacts/rollout.mp4", "fps": float(env.rig.fps),
                                   "frames": step + 1, "alignment": "frame i corresponds to observations[i]",
                                   "sha256": hashlib.sha256(video.read_bytes()).hexdigest()}
            outcome = {"status": "passed" if success else "failed", "success": success,
                       "source": "sac_task_goals"}
            episode = collector.finish(outcome=outcome, truncated=truncated)
            if video is not None:
                (episode / "artifacts").mkdir()
                video.rename(episode / metadata["rgb"]["path"])
            destination = args.output / episode.name
            episode.rename(destination)
            return destination, outcome["status"]
        finally:
            if recorder is not None:
                recorder.discard_episode()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--episodes", type=int, default=1, help="number of accepted episodes to record")
    parser.add_argument("--max-attempts", type=int, help="rollout limit (defaults to three attempts per episode)")
    parser.add_argument("--output", type=Path, help="dataset directory")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--stochastic", action="store_true", help="sample actions and observation noise")
    parser.add_argument("--keep-failures", action="store_true", help="also accept finite unsuccessful episodes")
    parser.add_argument("--no-video", action="store_true", help="store state and robot commands without RGB")
    parser.add_argument("--device", default="cpu", help="PyTorch device for policy inference")
    parser.add_argument("--sim-device", help="Warp CUDA device for simulation")
    args = parser.parse_args(argv)
    max_attempts = args.episodes * 3 if args.max_attempts is None else args.max_attempts
    if args.episodes < 1 or max_attempts < args.episodes or args.seed < 0:
        parser.error("episodes must be positive, max-attempts at least episodes, and seed nonnegative")

    try:
        import torch
    except ModuleNotFoundError as error:
        if error.name != "torch":
            raise
        parser.exit(1, "SAC demonstration collection requires PyTorch. Install force-bench[sac].\n")

    import newton
    import warp as wp

    from force_bench.paths import OUTPUTS_ROOT
    from force_bench.sac_experts.sac import PrivilegedSAC

    checkpoint = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    args.task = checkpoint.get("task")
    if args.task not in TASKS:
        parser.error(f"checkpoint task {args.task!r} does not use a supported FR3 scene")
    args.output = args.output or OUTPUTS_ROOT / "datasets" / f"{args.task}_sac"
    args.output.mkdir(parents=True, exist_ok=True)
    policy_metadata = {"checkpoint": args.checkpoint.name,
                       "checkpoint_sha256": hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                       "training_steps": checkpoint["steps"], "training_seed": checkpoint["seed"],
                       "noise_level": checkpoint["config"]["noise_level"] if args.stochastic else 0.0,
                       "reference": checkpoint.get("reference")}
    wp.init()
    sim_device = wp.get_device(args.sim_device)
    if not sim_device.is_cuda:
        parser.exit(1, "SAC task simulation requires an NVIDIA CUDA device to build collision SDFs.\n")
    newton.use_coord_layout_targets = True
    with wp.ScopedDevice(sim_device):
        env = build_task(args.task)
        verify_checkpoint_scene(env, checkpoint)
        policy = PrivilegedSAC(**checkpoint["config"], device=args.device)
        policy.load_state_dict(checkpoint["state_dict"])
        policy.eval()
        accepted = 0
        for attempt in range(max_attempts):
            path, verdict = collect_episode(env, policy, args, seed=args.seed + attempt,
                                            policy_metadata=policy_metadata)
            if path is None:
                print(f"Attempt {attempt + 1}: {verdict}", flush=True)
                # Deterministic policies retry the same fixed start and actions.
                if not args.stochastic:
                    break
            else:
                print(f"Saved {verdict} episode to {path}", flush=True)
                accepted += 1
                if accepted == args.episodes:
                    return 0
    print(f"Collected {accepted}/{args.episodes} requested episodes.", flush=True)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
