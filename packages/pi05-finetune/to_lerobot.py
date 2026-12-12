"""Rendered episodes -> a LeRobot dataset openpi can fine-tune pi0.5-DROID on.

Takes the directories `render_episodes.py` wrote, and needs openpi's environment (lerobot):

    $OPENPI_PYTHON packages/pi05-finetune/to_lerobot.py outputs/pi05/frames/nut --out outputs/pi05/lerobot/nut

Several directories go into one dataset, each episode under its own prompt. The feature names are openpi's for a
DROID dataset, which `finetune_config.DroidJointPositionDataConfig` repacks; images are stored losslessly. `<out>/demos.json`
says which recorded episode every dataset episode is.
"""

import argparse
import json
import pathlib
import shutil

import numpy as np

import droid

FEATURES = {
    **{key: {"dtype": "image", "shape": (droid.IMAGE_SIZE, droid.IMAGE_SIZE, 3), "names": ["height", "width", "channel"]}
       for key in droid.IMAGE_KEYS},
    **{key: {"dtype": "float32", "shape": (n,), "names": [key]} for key, n in droid.VECTOR_KEYS.items()},
}


def load(json_path):
    """(info, arrays) of one rendered episode, checked."""
    info = json.loads(json_path.read_text())
    with np.load(json_path.with_suffix(".npz")) as archive:
        arrays = {key: archive[key] for key in FEATURES}
    for key, feature in FEATURES.items():
        if arrays[key].shape != (info["frames"], *feature["shape"]):
            raise SystemExit(f"{json_path}: {key} has shape {arrays[key].shape}, not {(info['frames'], *feature['shape'])}")
    if info["fps"] != droid.FPS:
        raise SystemExit(f"{json_path} was rendered at {info['fps']} Hz, not {droid.FPS}")
    return info, arrays


def convert(sources, out):
    """Write the dataset at `out`; returns what demos.json holds."""
    from lerobot.common.datasets.lerobot_dataset import LeRobotDataset

    paths = [path for source in sources for path in sorted(source.glob("*.json"))]
    if not paths:
        raise SystemExit(f"no rendered episodes in {', '.join(map(str, sources))}")
    # The repo id is only a label here: train.py finds the dataset by its path.
    dataset = LeRobotDataset.create(repo_id=f"{out.parent.name}/{out.name}", root=out, robot_type="panda",
                                    fps=droid.FPS, features=FEATURES, image_writer_threads=8)
    episodes, seen = [], {}
    for path in paths:
        info, arrays = load(path)
        # The same recording rendered into two directories would be counted twice.
        if info["arrays_sha256"] in seen:
            raise SystemExit(f"{path} and {seen[info['arrays_sha256']]} are the same recorded episode")
        seen[info["arrays_sha256"]] = path
        for i in range(info["frames"]):
            dataset.add_frame({**{key: value[i] for key, value in arrays.items()}, "task": info["prompt"]})
        dataset.save_episode()
        episodes.append(info)
        print(f"[{len(episodes)}/{len(paths)}] {path.stem}: {info['frames']} frames, {info['prompt']!r}", flush=True)
    meta = {"fps": droid.FPS, "episodes": episodes}
    (out / "demos.json").write_text(json.dumps(meta, indent=1))
    return meta


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sources", type=pathlib.Path, nargs="+", help="render_episodes.py --out directories")
    parser.add_argument("--out", type=pathlib.Path, required=True, help="e.g. outputs/pi05/lerobot/<name>")
    parser.add_argument("--overwrite", action="store_true", help="replace an existing dataset at --out")
    args = parser.parse_args()
    out = args.out.resolve()
    if out.exists():
        if not args.overwrite:
            raise SystemExit(f"{out} exists; pass --overwrite to replace it")
        if not (out / "meta" / "info.json").is_file():
            raise SystemExit(f"{out} is not a LeRobot dataset; not deleting it")
        shutil.rmtree(out)
    meta = convert(args.sources, out)
    print(f"{len(meta['episodes'])} episodes, {sum(e['frames'] for e in meta['episodes'])} frames -> {out}")


if __name__ == "__main__":
    main()
