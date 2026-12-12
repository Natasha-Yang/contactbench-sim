"""Recorded episodes -> what pi0.5-DROID sees and does at every 15 Hz step, camera frames included.

Episodes store joint angles and object poses but no images the policy could use: the rollout video is one
presentation view, and there is no wrist camera. This rebuilds each episode's scene, sets it to the recorded state
at every 15 Hz step and renders DROID's two cameras. Nothing is simulated, so the frames match the recorded states
exactly, and episodes collected before this existed work too. Run it in the simulator's environment:

    python packages/pi05-finetune/render_episodes.py outputs/datasets/nut_arm_recovery --out outputs/pi05/frames/nut

One `<episode id>.npz` per episode (droid.IMAGE_KEYS and VECTOR_KEYS) and a `<episode id>.json` beside it. Episodes
already rendered are skipped. Only successful ones are taken. Scripted and SAC episodes of the FR3 scenes are
supported; teleoperation episodes are not, since they do not record how their scene was built.

`--preview` writes a contact sheet per episode: look at it before training on a task for the first time. The
exterior camera is the task's presentation camera, which its author chose to see the action (`--orbit`,
`--pull-back` and `--lower` move it). A policy must later be driven with the same one; the json records it.
"""

import argparse
import json
import os
import pathlib
import random
import subprocess
import sys
import tempfile

import numpy as np

import droid

#: DROID stores 1280x720 ZED frames at 320x180.
WIDTH, HEIGHT = 320, 180
#: The wrist camera on the flange (position in m, quaternion wxyz of a camera looking along -z with +y up) and the
#: ZED Mini's vertical field of view: the median hand-eye calibration of 51 raw DROID episodes from 13 labs
#: (vla_residual_rl's openpi_sim/droid_wrist_calibration.py). Frame 0 of 2,242 DROID episodes gives the same pose to
#: 2 mm and 0.4 deg. DROID's gripper sits square on the flange and the Franka Hand at -45 deg, so here the pose is
#: taken in the hand's frame, which with droid.JOINT7_OFFSET is DROID's flange (test_pi05_finetune.py checks it).
#: The Franka Hand is ~5 cm shorter than the Robotiq, so its fingertips sit lower in the frame than DROID's.
WRIST_POS = (-0.0765, 0.0318, 0.0170)
WRIST_QUAT_WXYZ = (0.11753, 0.69995, -0.69407, -0.12052)
WRIST_FOVY = 52.39
#: fr3_link7 -> fr3_hand (the URDF's fixed joints, merged into link7 by the importer).
FLANGE_Z = 0.107
HAND_YAW = -np.pi / 4
EXTERIOR_FOVY = 50.0

#: (pull_back, lower) where the presentation camera is too far off to show the parts at 224 pixels, or aims above
#: them; --pull-back and --lower say otherwise.
EXTERIOR = {"thread_nut_onto_screw_from_table": (0.4, 0.2)}

#: The instruction for each scene; a benchmark task takes its title from the registry unless it is named here.
PROMPTS = {
    "hang_keychain": "hang the keychain on the hook",
    "hang_wrench": "hang the wrench on the hook",
    "hang_ruler": "hang the ruler on the hook",
    "card_pick": "retrieve single card from deck",
    "keychain_hang": "hang the keychain on the hook",
    "nut_bolt_arm": "thread nut onto screw",
    "plug_insert_arm": "plug in charger",
    "slide_off_edge": "pick up object from platform",
    "wrench_nut_arm": "tighten nut with wrench",
}


class Rendered(BaseException):
    """Leaves the task module once its episode is rendered (not an Exception: tasks catch those)."""


def prompt_for(task):
    if task in PROMPTS:
        return PROMPTS[task]
    from force_bench.appendix_tasks.registry import BY_NAME

    return BY_NAME[task].appendix_task.lower()


def unsupported(metadata):
    """Why an episode cannot be rendered, or None."""
    if metadata.get("outcome", {}).get("success") is not True:
        return "not a success"
    if metadata["source"] not in ("scripted_expert", "privileged_sac"):
        return f"source {metadata['source']} does not record its scene"
    if metadata["action_dim"] != 9 or metadata["fps"] != droid.SIM_HZ:
        return "not an FR3 episode at 60 Hz"
    if metadata.get("collection", {}).get("segment_count", 1) != 1:
        return "one of several segments of a run"
    return None


def exterior_pose(rig, args):
    """(position, target) of the exterior camera: the task's presentation camera, moved along and around its view."""
    camera = rig._recording_camera
    target = np.asarray(camera["cam_target"], dtype=float)
    position = np.asarray(camera["cam_pos"], dtype=float)
    x, y, z = (position - target) * args.pull_back
    target[2] -= args.lower
    c, s = np.cos(np.radians(args.orbit)), np.sin(np.radians(args.orbit))
    return target + np.array([c * x - s * y, s * x + c * y, z]), target


def make_cameras(rig, args):
    import warp as wp

    from force_bench.recorder import RolloutRecorder, _resolve_frame_kernel

    class PolicyCameras(RolloutRecorder):
        """The recorder's renderer (lights, colours, supersampling) with DROID's camera pair."""

        def __init__(self, model, out_dir, pos, target):
            # `video_only=False` with the second view on allocates two cameras; the wrist takes the second.
            super().__init__(model, out_dir, pos, target, width=WIDTH, height=HEIGHT, supersample=4,
                             cam2_pos=pos, cam2_target=target)
            if not self.multiview:
                raise SystemExit("unset TB_MULTIVIEW: the wrist camera is the recorder's second view")
            self.rays = self.cam.utils.compute_camera_rays_pinhole(
                self.width * self.ss, self.height * self.ss,
                camera_fovs=np.radians([EXTERIOR_FOVY, WRIST_FOVY]))
            self.link7 = [str(label) for label in model.body_label].index("fr3/fr3_link7")
            w, x, y, z = WRIST_QUAT_WXYZ
            hand = wp.transform(wp.vec3(0.0, 0.0, FLANGE_Z),
                                wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), HAND_YAW))
            self.wrist = wp.transform_multiply(hand, wp.transform(wp.vec3(*WRIST_POS), wp.quat(x, y, z, w)))
            self.exterior = self.cam_tf.numpy()[0, 0].copy()

        def render_pair(self, state):
            """(exterior, wrist), each HEIGHT x WIDTH x 3 uint8."""
            from force_bench import kit_look

            if self._look_pending:
                self._look_pending = False
                if kit_look.apply_colors(self.model, self._look_name):
                    self.bg_top, self.bg_bottom = kit_look.background(self._look_name)
            link7 = wp.transform(*state.body_q.numpy()[self.link7].tolist())
            wrist = np.array([*wp.transform_multiply(link7, self.wrist)], dtype=np.float32)
            self.cam_tf.assign(np.stack([self.exterior, wrist])[:, None])
            self.model.bvh_refit_shapes(state)
            self.cam.update(state, self.cam_tf, self.rays, color_image=self.color, shape_index_image=self.sidx,
                            clear_data=type(self.cam).GRAY_CLEAR_DATA)
            for camera in range(2):
                wp.launch(_resolve_frame_kernel, dim=(self.height, self.width), inputs=[
                    self.color, self.sidx, self.out_mv, self.ss, self.height * self.ss,
                    wp.vec3f(*self.bg_top), wp.vec3f(*self.bg_bottom), camera, camera * self.width])
            both = self.out_mv.numpy()
            return both[:, :self.width].copy(), both[:, self.width:].copy()

    # The folder's name picks the kit colours, so it must stay the rig's own.
    return PolicyCameras(rig.model, rig.out_dir, *exterior_pose(rig, args))


def resize_with_pad(image):
    """openpi_client.image_tools.resize_with_pad for one 16:9 frame: what a DROID client sends."""
    from PIL import Image

    size = droid.IMAGE_SIZE
    height = int(size * image.shape[0] / image.shape[1])
    out = np.zeros((size, size, 3), dtype=np.uint8)
    top = (size - height) // 2
    out[top:top + height] = np.asarray(Image.fromarray(image).resize((size, height), Image.BILINEAR))
    return out


def render(rig, episode, args):
    """The episode's arrays, rendered in its rebuilt (and never stepped) scene."""
    import newton

    from force_bench.data.collection import RigObservation

    observation = RigObservation(rig)
    if observation.metadata["observation_names"] != episode.metadata["observation_names"]:
        raise SystemExit("the rebuilt scene has other bodies than the episode: was the task changed since?")
    observations = episode["observations"]
    start_error = float(np.abs(observation.sample() - observations[0]).max())
    if start_error > 1e-3:
        raise SystemExit(f"the rebuilt scene starts {start_error:.4f} away from the episode's first observation: "
                         "was the task, or its random start, changed since?")

    cameras = make_cameras(rig, args)
    state = rig.model.state()
    obs_rows, action_rows = droid.downsample(observations, episode["actions"])
    images = {key: [] for key in droid.IMAGE_KEYS}
    joint_q = rig.model.joint_q.numpy()
    for row in obs_rows:
        # The robot's links from its joints, every other body where the episode recorded it.
        joint_q[:9] = observations[row, :9]
        state.joint_q.assign(joint_q)
        newton.eval_fk(rig.model, state.joint_q, rig.model.joint_qd, state)
        body_q = state.body_q.numpy()
        body_q[observation.body_indices] = observations[row, 18:].reshape(-1, 7)
        state.body_q.assign(body_q)
        for key, image in zip(droid.IMAGE_KEYS, cameras.render_pair(state)):
            images[key].append(resize_with_pad(image))
    joint_position, gripper_position = droid.state_to_droid(observations[obs_rows, :9])
    return {**{key: np.stack(value) for key, value in images.items()},
            "joint_position": joint_position, "gripper_position": gripper_position,
            "actions": droid.action_to_droid(episode["actions"][action_rows])}


def write(arrays, episode, args):
    metadata = episode.metadata
    stem = args.out / metadata["episode_id"]
    if args.preview:
        from PIL import Image

        picks = np.linspace(0, len(arrays["actions"]) - 1, 8).astype(int)
        Image.fromarray(np.concatenate([np.concatenate(list(arrays[key][picks]), axis=1)
                                        for key in droid.IMAGE_KEYS])).save(f"{stem}.png")
    partial = f"{stem}.partial.npz"
    np.savez_compressed(partial, **arrays)
    os.replace(partial, f"{stem}.npz")
    # Written last: to_lerobot.py takes the episodes that have one.
    pathlib.Path(f"{stem}.json").write_text(json.dumps({
        "episode": str(episode.path.resolve()), "task": metadata["task"], "seed": metadata["seed"],
        "source": metadata["source"], "prompt": args.prompt or prompt_for(metadata["task"]),
        "arrays_sha256": metadata["arrays_sha256"], "fps": droid.FPS, "frames": len(arrays["actions"]),
        "exterior": {"orbit": args.orbit, "pull_back": args.pull_back, "lower": args.lower},
    }, indent=1))
    print(f"[render] {stem.name}: {len(arrays['actions'])} frames", flush=True)


def worker(args):
    """One episode in a process of its own, as collection runs them: the scene's knobs are read at import."""
    from force_bench.data import collection
    from force_bench.data.episode import load_episode

    episode = load_episode(args.episodes[0])
    metadata = episode.metadata
    pull_back, lower = EXTERIOR.get(metadata["task"], (1.0, 0.0))
    args.pull_back = pull_back if args.pull_back is None else args.pull_back
    args.lower = lower if args.lower is None else args.lower
    for field in ("action_feedforward", "action_target_velocity"):
        if field in episode.arrays and np.any(episode[field]):
            print(f"[render] warning: {metadata['episode_id']} also commands {field}, which the policy cannot", flush=True)

    if metadata["source"] == "privileged_sac":
        import newton
        import warp as wp

        from force_bench.sac_experts.scene import build_task

        wp.init()
        newton.use_coord_layout_targets = True
        write(render(build_task(metadata["task"]).rig, episode, args), episode, args)
        return

    # A collected task asks for its collector once the scene stands in its start state, before the first control.
    def render_instead(rig):
        write(render(rig, episode, args), episode, args)
        raise Rendered

    collection.collector_from_env = render_instead
    import runpy

    from force_bench.data.collect import _spec

    spec = _spec(metadata["task"])
    random.seed(metadata["seed"])
    np.random.seed(metadata["seed"])
    sys.argv = [spec.dotted, *metadata["collection"]["task_arguments"]]
    try:
        runpy.run_module(spec.dotted, run_name="__main__", alter_sys=True)
    except Rendered:
        return
    raise SystemExit(f"{metadata['task']} finished without offering its scene")


def main():
    from force_bench.data.episode import discover_episodes

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("episodes", type=pathlib.Path, nargs="+", help="episode directories, or directories of them")
    parser.add_argument("--out", type=pathlib.Path, required=True, help="e.g. outputs/pi05/frames/<name>")
    parser.add_argument("--prompt", help="the instruction for every episode (default: the task's, see PROMPTS)")
    parser.add_argument("--orbit", type=float, default=0.0,
                        help="turn the exterior camera about the vertical through its target, deg")
    parser.add_argument("--pull-back", type=float,
                        help="scale the exterior camera's distance from its target (default: EXTERIOR, else 1)")
    parser.add_argument("--lower", type=float,
                        help="lower the exterior camera and its target by this, m (default: EXTERIOR, else 0)")
    parser.add_argument("--preview", action="store_true", help="also write a contact sheet per episode")
    parser.add_argument("--overwrite", action="store_true", help="render episodes again that are already in --out")
    parser.add_argument("--_worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args._worker:
        worker(args)
        return

    args.out.mkdir(parents=True, exist_ok=True)
    flags = [f"--out={args.out}", f"--orbit={args.orbit}", 
             *([f"--pull-back={args.pull_back}"] if args.pull_back is not None else []),
             *([f"--lower={args.lower}"] if args.lower is not None else []), *(["--preview"] if args.preview else []),
             *([f"--prompt={args.prompt}"] if args.prompt else [])]
    failed = 0
    for path in [p for root in args.episodes for p in discover_episodes(root)]:
        metadata = json.loads((path / "metadata.json").read_text())
        name, reason = metadata["episode_id"], unsupported(metadata)
        if reason is None and (args.out / f"{name}.json").exists() and not args.overwrite:
            reason = "already rendered"
        if reason is not None:
            print(f"[render] skip {name}: {reason}", flush=True)
            continue
        with tempfile.TemporaryDirectory(prefix="pi05-render-") as scratch:
            env = {**os.environ, **metadata["physics"]["environment"], "TB_OUT_ROOT": scratch,
                   "TB_COLLECT_DIR": scratch, "PYTHONHASHSEED": str(metadata["seed"])}
            log = args.out / f"{name}.log"
            with log.open("w") as stream:
                code = subprocess.run([sys.executable, __file__, "--_worker", str(path), *flags], env=env,
                                      stdout=stream, stderr=subprocess.STDOUT, check=False).returncode
            lines = [line for line in log.read_text().splitlines() if line.startswith("[render]")]
            print("\n".join(lines), flush=True)
        if code or not (args.out / f"{name}.json").exists():
            failed += 1
            print(f"[render] FAILED {name}: see {log}", flush=True)
        else:
            log.unlink()
    if failed:
        raise SystemExit(f"{failed} episodes failed")


if __name__ == "__main__":
    main()
