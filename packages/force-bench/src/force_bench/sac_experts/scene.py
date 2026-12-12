"""Build the FR3 scenes used by both SAC trainers and demonstration collection."""

from __future__ import annotations

import importlib

HOOK_TASK = "tighten_nut_with_wrench_from_hook"
TASKS = ("card_pick", "keychain_hang", "nut_bolt_arm", "plug_insert_arm",
         "slide_off_edge", HOOK_TASK, "wrench_nut_arm")


def build_task(name):
    """Build the single-world environment of a task."""
    from force_bench.data.collection import action_metadata

    if name not in TASKS:
        raise ValueError(f"{name!r} is not a supported FR3 SAC task")
    if name == HOOK_TASK:
        from .wrench_hook import build_task as build_hook
        env = build_hook()
    else:
        module = importlib.import_module(f"force_bench.tasks.{name}")
        env = module.main(for_sac=True)
    if (action_metadata(env.rig)["action_dim"] != env.action_dim or env.velocity_drives
            or tuple(drive.index for drive in env.position_drives) != tuple(range(9))):
        raise ValueError("SAC experts require seven FR3 arm targets followed by two finger targets")
    return env


def build_batched_task(name, worlds):
    """Build `worlds` copies of a task that step together."""
    from force_bench.rig import batched_worlds

    from .worlds import BatchedTask

    with batched_worlds(worlds):
        return BatchedTask(build_task(name))


def set_reference(env, name, path):
    import numpy as np

    from force_bench.data.collection import RigObservation, action_metadata, physics_metadata
    from force_bench.data.episode import load_episode

    demo = load_episode(path)
    metadata = demo.metadata
    if metadata["task"] != name or metadata.get("outcome", {}).get("success") is not True:
        raise ValueError("reference episode must be a successful demonstration of the selected task")
    action = action_metadata(env.rig)
    if (metadata.get("action_type") != action["action_type"] or metadata.get("action_names") != action["action_names"]
            or not np.isclose(metadata["fps"], env.rig.fps)):
        raise ValueError("reference episode must use the scene's FR3 joint targets and frame rate")
    observation = RigObservation(env.rig)
    initial = observation.sample()
    if (metadata.get("observation_names") != observation.metadata["observation_names"]
            or demo["observations"][0].shape != initial.shape
            or not np.allclose(demo["observations"][0], initial, atol=5e-5, rtol=1e-5)):
        raise ValueError("reference episode must start in the same robot and object configuration")
    physics = physics_metadata(env.rig)
    for key in ("substeps", "effective_solver_options", "collide_every_substep_at_start", "gel_config"):
        if metadata.get("physics", {}).get(key) != physics[key]:
            raise ValueError(f"reference episode has different physics settings ({key})")
    if any(np.any(demo.arrays[key]) for key in ("action_target_velocity", "action_feedforward")
           if key in demo.arrays):
        raise ValueError("reference episode must use position targets alone")
    scale = [0.00012] * 7 + [0.000004] * 2
    env.set_reference(demo["actions"], scale=scale)
    return {"episode_id": metadata["episode_id"], "arrays_sha256": metadata.get("arrays_sha256"),
            "residual_scale": scale}


def verify_checkpoint_scene(env, checkpoint):
    from force_bench.data.collection import action_metadata, physics_metadata

    scene = checkpoint.get("scene")
    if scene is not None:
        expected = {"actions": action_metadata(env.rig), "physics": physics_metadata(env.rig)}
        if scene != expected:
            raise ValueError("the checkpoint was trained with different robot commands or physics settings")
    if "reference_actions" in checkpoint:
        env.set_reference(checkpoint["reference_actions"].cpu().numpy(),
                          scale=checkpoint["reference"]["residual_scale"])
    if env.action_dim != checkpoint["config"]["action_dim"]:
        raise ValueError("checkpoint action dimension does not match the FR3 scene")
    if env.reset().size != checkpoint["config"]["obs_dim"]:
        raise ValueError("checkpoint observation dimension does not match the FR3 scene")
