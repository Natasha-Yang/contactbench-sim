# force-bench

The simulation package of ContactBench 1.0 (import name `force_bench`): the benchmark tasks, the simulated
3D-printable assets, scripted policies with automatic success checks, rendering, teleoperation and
demonstration recording, on NVIDIA Newton with the MuJoCo Warp solver.

It is developed and documented as part of the repository it lives in; install it from a checkout so that it
finds the asset meshes at the repository root:

```bash
pip install -e packages/hydrogel -e "packages/force-bench[hydrogel,teleop]"
force-bench list
force-bench run plug_in_usb_2
```

See the repository's [README](../../README.md) and [docs/](../../docs/): installation, getting started, the task
catalogue, the assets, tactile sensing, teleoperation, data recording and the developer guide.

## Train a privileged SAC expert

```bash
pip install -e 'packages/force-bench[sac]'
force-bench train-sac plug_insert_arm --steps 1000000 --noise-level 0.1 --utd-ratio 1
```

Use `force-bench train-sac --help` to see the FR3 tasks and training options. The
simulator requires an NVIDIA CUDA device. The actor uses measured simulator state
to drive the robot through seven arm joint targets and two finger targets.
Task progress rewards use measured milestones such as seating and extracting
the plug.

`--worlds N` simulates N copies of the scene in one GPU model, each with its own
actions, contacts and episode restarts. `--steps`, `--warmup-steps` and `--save-every`
count transitions over all worlds, and `--utd-ratio` is updates per transition:

```bash
force-bench train-sac plug_insert_arm --worlds 16 --utd-ratio 0.25
```

With many worlds the learner becomes the slower half, so a ratio below 1 shortens
training at the cost of fewer updates per sample. Batching needs the bare-finger scenes
(`TB_GELSIGHT` unset). Checkpoints do not depend on the number of worlds; `collect-sac`
and W&B videos run a single world.

The trainer saves `policy.pt` under `outputs/privileged_sac_datasets/<task>/` by
default. Use `force-bench collect-sac --checkpoint PATH --episodes 5` to collect
successful episodes with the same aligned robot targets and observations used by
the scripted demonstration dataset. See [the demonstration format](../../docs/data.md#collect-from-a-privileged-sac-policy).

To log training metrics and evaluate the policy every 10 completed training
episodes, run

```bash
pip install -e 'packages/force-bench[sac,wandb]'
wandb login
force-bench train-sac plug_insert_arm --wandb --video-every 10
```

`--video-every` sets the episode interval. W&B gets evaluation metrics each time
and an MP4 when the evaluation completes the task. Use `0` for training metrics only.
The default project is `force-bench-sac`. Set `--wandb-project` or
`--wandb-entity` to use a different project or account.
