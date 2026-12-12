"""Record a deterministic evaluation rollout for SAC tracking."""

from pathlib import Path


def record_rollout(env, policy, output):
    """Write an MP4 with the task's primary camera and return evaluation metrics."""
    output = Path(output)
    rig = env.rig
    recorder = rig.make_recorder(output.parent, width=640, height=480, supersample=1,
                                 video_only=True)
    try:
        obs = env.reset()
        recorder.capture(rig.s0, 0.0)
        episode_return = 0.0
        for frame in range(1, env.max_frames + 1):
            obs, reward, terminated, truncated, info = env.step(policy.act(obs, deterministic=True))
            episode_return += reward
            # Keep the last valid frame when the simulator terminates on divergence.
            if not terminated or info["success"]:
                recorder.capture(rig.s0, frame / rig.fps)
            if terminated or truncated:
                break
        recorder.save_video(output.stem)
        return {"eval/episode_return": episode_return, "eval/success": int(info["success"]),
                "eval/episode_length": frame}
    finally:
        recorder.discard_episode()
