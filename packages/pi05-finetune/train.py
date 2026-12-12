"""Fine-tune pi0.5 on a to_lerobot.py dataset: every weight, from pi05_base, or with --lora adapters on pi0.5-DROID.

openpi's own training loop (its `scripts/train.py`), given a config of `finetune_config.py`. Run it in openpi's
environment:

    $OPENPI_PYTHON packages/pi05-finetune/train.py outputs/pi05/lerobot/nut --exp-name nut
    $OPENPI_PYTHON packages/pi05-finetune/train.py outputs/pi05/lerobot/nut --exp-name nut --lora

Ported from vla_residual_rl's openpi_sim/train_lora.py. Checkpoints land in
`outputs/pi05/checkpoints/<config name>/<exp name>/<step>/`.

Full fine-tuning does not fit a 24-32 GB card: openpi quotes >70 GB (an 80 GB A100 or H100), or several GPUs with
`--fsdp-devices N`, which shards the model over N of them. `--lora` needs >22.5 GB. Either takes 90% of the card
unless XLA_PYTHON_CLIENT_MEM_FRACTION says otherwise.

A checkpoint is written before the last one is deleted, and holds the optimizer's state for --resume: ~55 GB each
for a full run, ~9 GB for LoRA. A run is refused unless the checkpoint directory's disk has room for two.

A dataset of several tasks trains one policy on all of them, each frame under its own prompt. Episodes differ in
length between tasks, so with frames drawn uniformly the long tasks dominate; `--balance-tasks` repeats the
shorter tasks' frames so every task supplies as many as the largest.

`--episodes N` trains on N of the dataset's episodes, drawn at random by `--seed`, which also seeds openpi's batch
order and its noise. The choice is written next to the checkpoints, as `selected_episodes.json`, and a `--resume`
that would train on other episodes is refused.
"""

import argparse
import contextlib
import importlib.util
import json
import os
import pathlib
import shutil
from unittest import mock

import numpy as np

#: In a run's checkpoint directory: the episodes it trains on.
SELECTION_FILE = "selected_episodes.json"
#: Room for two checkpoints: the latest, and the next while it is being written.
MIN_FREE_GB = {"full": 115, "lora": 20}
#: openpi's figures for the GPU memory each kind of run needs.
MIN_GPU_GB = {"full": 70, "lora": 22.5}


def _openpi_train():
    """openpi's scripts/train.py as a module; it is a script, not part of the installed package."""
    import openpi

    path = pathlib.Path(openpi.__file__).resolve().parents[2] / "scripts" / "train.py"
    if not path.is_file():
        raise SystemExit(f"no scripts/train.py next to {openpi.__file__}: openpi must be an editable install")
    spec = importlib.util.spec_from_file_location("openpi_scripts_train", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def balance_tasks(episodes: list[int], tasks: list[str], starts: list[int], seed: int) -> list[int]:
    """Frame indices of `episodes`, with each task's frames repeated up to the largest task's count.

    A task with c frames, of the largest's `target`, gets each of them target // c times and a seeded
    random draw of the remaining target % c, so every frame appears and a seed always draws the same.
    """
    rng = np.random.default_rng(seed)
    by_task: dict[str, list[int]] = {}
    for e in episodes:
        by_task.setdefault(tasks[e], []).extend(range(starts[e], starts[e + 1]))
    target = max(len(frames) for frames in by_task.values())
    print("balancing tasks to %d frames each: " % target + ", ".join(f"{t!r} {len(f)}" for t, f in sorted(by_task.items())))
    out = []
    for task in sorted(by_task):
        frames = np.asarray(by_task[task])
        reps, extra = divmod(target, len(frames))
        out += np.tile(frames, reps).tolist() + rng.choice(frames, size=extra, replace=False).tolist()
    return out


def select_episodes(dataset: pathlib.Path, n: int | None, seed: int, balance: bool = False) -> tuple[list[int], list[int]]:
    """`n` of a LeRobot dataset's episodes, drawn without replacement by `seed` (None: all of them).

    Returns the episode indices, sorted, and the dataset indices of their frames: each once, or with
    `balance` repeated so that every task supplies as many frames as the largest (`balance_tasks`).
    """
    rows = sorted((json.loads(line) for line in (dataset / "meta" / "episodes.jsonl").read_text().splitlines() if line.strip()),
                  key=lambda row: row["episode_index"])
    lengths = [row["length"] for row in rows]
    if n is None:
        episodes = list(range(len(lengths)))
    elif not 0 < n <= len(lengths):
        raise SystemExit(f"--episodes {n}: {dataset} has {len(lengths)} episodes")
    else:
        episodes = sorted(np.random.default_rng(seed).choice(len(lengths), size=n, replace=False).tolist())
    # Frames are stored in episode order, so an episode's are one run of indices.
    starts = np.concatenate([[0], np.cumsum(lengths)]).tolist()
    if balance:
        return episodes, balance_tasks(episodes, [row["tasks"][0] for row in rows], starts, seed)
    return episodes, [i for e in episodes for i in range(starts[e], starts[e + 1])]


@contextlib.contextmanager
def training_episodes(dataset: pathlib.Path, checkpoint_dir: pathlib.Path, n: int | None, seed: int,
                      balance: bool = False):
    """Make openpi train on `select_episodes(dataset, n, seed)` and record that in `checkpoint_dir`.

    openpi builds its dataset from the config alone and has no way to name a subset, and lerobot's own
    `episodes=` mis-indexes a choice that is not a run of episodes from 0. So the whole dataset is opened as usual and wrapped in a `Subset`
    of the chosen episodes' frames, which leaves each frame's action chunk ending where its own
    episode does.
    """
    import torch.utils.data
    from openpi.training import data_loader as _data_loader

    episodes, frames = select_episodes(dataset, n, seed, balance)
    record = {"dataset": str(dataset), "episodes": n, "seed": seed if n is not None or balance else None,
              "balance_tasks": balance, "frames": len(frames), "selected_episodes": episodes}
    create = _data_loader.create_torch_dataset

    def create_subset(*args, **kwargs):
        full = create(*args, **kwargs)
        # By now openpi has set the checkpoint directory up: wiped by --overwrite, kept by --resume.
        path = checkpoint_dir / SELECTION_FILE
        if path.exists():
            before = json.loads(path.read_text())
            if before["selected_episodes"] != episodes or before.get("balance_tasks", False) != balance:
                raise SystemExit(
                    f"{checkpoint_dir} was trained on {len(before['selected_episodes'])} episodes "
                    f"(balance_tasks={before.get('balance_tasks', False)}, {path.name}) and this run would use "
                    f"{len(episodes)}, or other ones, or balance differently: resume with the same "
                    "--episodes, --seed and --balance-tasks"
                )
        checkpoint_dir.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(record, indent=1))
        return full if n is None and not balance else torch.utils.data.Subset(full, frames)

    with mock.patch.object(_data_loader, "create_torch_dataset", create_subset):
        yield episodes


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dataset", type=pathlib.Path, help="a to_lerobot.py dataset directory")
    p.add_argument("--exp-name", required=True, help="names the checkpoint directory and the wandb run")
    p.add_argument("--lora", action="store_true", help="train LoRA adapters on pi05_droid_jointpos instead of every weight")
    p.add_argument("--base", default=None,
                   help="checkpoint to start from, the directory with params/ (default: pi05_base; with --lora, "
                        "pi05_droid_jointpos)")
    p.add_argument("--fsdp-devices", type=int, default=1, help="shard the model over this many GPUs")
    # openpi's pi05_droid_finetune: 20k steps at batch 32.
    p.add_argument("--steps", type=int, default=20_000)
    p.add_argument("--batch-size", type=int, default=32)
    p.add_argument("--num-workers", type=int, default=8, help="data loader processes")
    p.add_argument("--save-interval", type=int, default=5000, help="steps between checkpoints; the last step is always saved")
    p.add_argument("--keep-period", type=int, default=None,
                   help="keep the checkpoints at multiples of this many steps (default: only the latest)")
    p.add_argument("--checkpoint-dir", type=pathlib.Path, default=None,
                   help="where <config name>/<exp name>/<step>/ goes (default: outputs/pi05/checkpoints)")
    p.add_argument("--episodes", type=int, default=None,
                   help="train on this many of the dataset's episodes, drawn at random by --seed (default: all)")
    p.add_argument("--balance-tasks", action="store_true",
                   help="for a multi-task dataset: repeat the shorter tasks' frames so each task supplies as many "
                        "as the largest (default: every frame once, so long-episode tasks dominate)")
    p.add_argument("--seed", type=int, default=42, help="for the --episodes draw, the batch order and the model's noise")
    p.add_argument("--resume", action="store_true", help="continue --exp-name from its latest checkpoint")
    p.add_argument("--overwrite", action="store_true", help="delete --exp-name's checkpoints and start over")
    p.add_argument("--no-wandb", action="store_true")
    args = p.parse_args()

    dataset = args.dataset.resolve()
    if not (dataset / "meta" / "info.json").is_file():
        raise SystemExit(f"{dataset} is not a LeRobot dataset (no meta/info.json): write it with to_lerobot.py")
    # openpi opens a dataset by repo id alone, which lerobot looks up under HF_LEROBOT_HOME; lerobot
    # reads that once, at import.
    os.environ["HF_LEROBOT_HOME"] = str(dataset.parent.parent)
    # openpi's recommendation for training; JAX takes 75% otherwise.
    os.environ.setdefault("XLA_PYTHON_CLIENT_MEM_FRACTION", "0.9")

    import finetune_config
    import jax

    kind = "lora" if args.lora else "full"
    memory = [d.memory_stats()["bytes_limit"] / 1e9 for d in jax.local_devices() if d.platform == "gpu"]
    if sum(memory[:args.fsdp_devices]) < 0.9 * MIN_GPU_GB[kind]:
        raise SystemExit(f"a {kind} fine-tune needs ~{MIN_GPU_GB[kind]} GB of GPU memory and JAX may use "
                         f"{sum(memory[:args.fsdp_devices]):.0f} GB over {args.fsdp_devices} GPU(s): use a larger GPU, "
                         "--fsdp-devices over several, or --lora")

    checkpoints = (args.checkpoint_dir or finetune_config.CHECKPOINT_DIR).resolve()
    # Found out now, not at the first save, thousands of steps in.
    on_disk = next(d for d in (checkpoints, *checkpoints.parents) if d.exists())
    free_gb = shutil.disk_usage(on_disk).free / 1e9
    if free_gb < MIN_FREE_GB[kind]:
        raise SystemExit(f"{checkpoints} has {free_gb:.1f} GB free and a {kind} run needs {MIN_FREE_GB[kind]}: "
                         "free some, or pass --checkpoint-dir")

    config = finetune_config.train_config(
        finetune_config.LORA if args.lora else finetune_config.FULL,
        f"{dataset.parent.name}/{dataset.name}",
        base=args.base,
        checkpoint_base_dir=str(checkpoints),
        exp_name=args.exp_name,
        num_train_steps=args.steps,
        batch_size=args.batch_size,
        num_workers=args.num_workers,
        save_interval=args.save_interval,
        keep_period=args.keep_period,
        fsdp_devices=args.fsdp_devices,
        seed=args.seed,
        resume=args.resume,
        overwrite=args.overwrite,
        wandb_enabled=not args.no_wandb,
    )
    train = _openpi_train()
    with training_episodes(dataset, config.checkpoint_dir, args.episodes, args.seed, args.balance_tasks) as episodes:
        if args.episodes is not None:
            print(f"training on {len(episodes)} episodes of {dataset.name} (seed {args.seed}): {episodes}")
        train.main(config)


if __name__ == "__main__":
    main()
