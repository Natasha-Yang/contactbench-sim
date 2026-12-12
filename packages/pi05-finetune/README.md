# Fine-tuning pi0.5 on ContactBench demonstrations

Recorded FR3 episodes ([docs/data.md](../../docs/data.md)) become a DROID-style LeRobot dataset, and openpi's training
loop fine-tunes pi0.5 on it. By default every weight trains, starting from `pi05_base`; `--lora` trains adapters on
`pi05_droid_jointpos` instead. Scripts, not an installed package.

Two environments are involved: the simulator's (`force_bench`), and one with openpi and lerobot, set as
`OPENPI_PYTHON`. openpi must be an editable install of a checkout with `scripts/train.py`, such as the one
`vla_residual_rl/openpi_sim/install.sh` builds:

```bash
export OPENPI_PYTHON=~/vla_residual_rl/openpi_sim/.venv/bin/python

# 1. demonstrations, with any of the collectors
force-bench collect --task thread_nut_onto_screw_from_table --episodes 50 --perturb-mm 5 --output outputs/datasets/nut

# 2. what the policy sees and does, at 15 Hz (simulator environment, needs the GPU); ~10 s an episode
python packages/pi05-finetune/render_episodes.py outputs/datasets/nut --out outputs/pi05/frames/nut --preview

# 3. a LeRobot dataset; several frame directories make a multi-task one
$OPENPI_PYTHON packages/pi05-finetune/to_lerobot.py outputs/pi05/frames/nut --out outputs/pi05/lerobot/nut

# 4. train
$OPENPI_PYTHON packages/pi05-finetune/train.py outputs/pi05/lerobot/nut --exp-name nut           # every weight
$OPENPI_PYTHON packages/pi05-finetune/train.py outputs/pi05/lerobot/nut --exp-name nut --lora    # adapters
```

| | full (default) | `--lora` |
|---|---|---|
| starts from | `pi05_base` | `pi05_droid_jointpos` |
| GPU memory (openpi's figures) | > 70 GB, or several GPUs with `--fsdp-devices N` | > 22.5 GB |
| checkpoint, with optimizer state | ~55 GB (estimated) | ~9 GB |
| config name | `pi05_contactbench` | `pi05_droid_jointpos_lora` |
| stock openpi config that serves it | `pi05_droid_jointpos_polaris` | none (vla_residual_rl's `serve_batched.py` knows it) |

Defaults are openpi's: 20k steps at batch 32. The loss starts near 2.7 with `--lora`, because the DROID checkpoint
outputs noise in the 24 unused action channels, and should be near 0.1 after a few hundred steps.

## What the policy sees and does

- **Frames are re-rendered**, not recorded: each episode's scene is rebuilt and set to its recorded states, so
  existing episodes work. Only successful scripted and SAC episodes are taken.
- **Wrist camera**: DROID's hand-eye calibration and field of view, on the FR3's flange. The gripper stays the Franka
  Hand, about 5 cm shorter than DROID's Robotiq, so its fingertips sit lower in the frame.
- **Exterior camera**: the task's presentation camera, adjusted per task in `EXTERIOR` (`render_episodes.py`). Look at
  the `--preview` sheets before training on a new task.
- **State and actions** follow DROID: 15 Hz absolute joint targets, joint 7 less pi/4, gripper 0 open to 1 closed.
  `droid.py` has the conversions, and normalization uses `pi05_droid_jointpos`'s statistics.

## Running the policy in the simulator

There is no closed-loop evaluation here yet. One must undo the conversions: send `droid.state_to_droid(...)` and the
two camera frames, rendered with the settings in the frames' json; turn each returned action into joint targets with
`droid.action_to_sim`, and spread it over the 60 Hz frames with `droid.interpolate_targets`. Do not binarize the
gripper as openpi's DROID client does: the tasks use partial openings.

## Tests

```bash
python -m pytest packages/pi05-finetune                              # conversions, wrist camera pose against DROID's
JAX_PLATFORMS=cpu $OPENPI_PYTHON -m pytest packages/pi05-finetune    # dataset, transforms, episode selection
```
