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

## Fast-contact settings: QA and force validation

`Rig` narrows Newton's contact gap from 0.1 m to 10 mm and replays each frame as one CUDA graph. **Both are on for
every task and rig**, including teleoperation, which builds on the same rigs ([rig.py](src/force_bench/rig.py)).
**The forces are only checked for the rigs in `VALIDATED_FAST_CONTACT_RIGS`; for every other task they are untested.**
Those tasks may report slightly different forces than the published outputs in `outputs/appendix_tasks`, which were
made with the old settings. A rig builds with a one-line notice when its forces are untested.

- `TB_FAST_CONTACT=0` restores the old gap and eager stepping for one run.
- `TB_RIGID_GAP=<metres>` and `TB_CUDA_GRAPH=0|1` set one of the two (A/B runs).
- A rig that regresses goes into `EXCLUDED_FROM_FAST_CONTACT` and keeps the old settings.
- Episode `metadata.json` records the gap, whether graphs were used and whether the rig is validated
  (`contact_settings`).

### Validating the untested tasks

```bash
python -m force_bench.validate_fast_contact run --workers 3   # old and new settings, 2 runs each, resumable
python -m force_bench.validate_fast_contact report            # summary.md and summary.json from the runs so far
```

Results go to `outputs/fast_contact_validation/`. This was started on 2026-12-12 and takes many hours; the report
shows what has finished. Each finished task is classified as *same QA verdict*, *forces differ*, *REGRESSED* (QA
passed with the old settings only) or *crashed*. When a task is judged, move it into the validated set (or
exclude it) in [rig.py](src/force_bench/rig.py) and add it to the tables below.

### Tasks validated by hand (2026-12-11)

Each listed rig was run with the old settings (the published outputs in `outputs/appendix_tasks`, or a fresh
100 mm eager run) and with the new ones. GPU runs are not bit-reproducible, so a force channel counts as
*different* only when the old-versus-new RMS difference is more than 1.5 times the difference between two runs of
the same settings.

| Rig | QA with old → new settings | Forces, old vs new |
|---|---|---|
| hang_keychain | pass → pass | within run-to-run noise |
| pick_up_object_on_platform | pass → pass | within noise |
| retrieve_card_from_deck | pass → pass | within noise |
| plug_in_charger | pass → pass | **`pad_narrow_N` differs** |
| thread_nut_onto_screw_from_table | pass → pass | within noise (two old runs differ from each other more than old from new) |
| tighten_nut_with_wrench_from_hook | pass → pass | within noise, widest spread (below); gap only, still eager |
| nut_bolt_arm, slide_off_edge_card | pass → pass | within noise |
| retrieve_card_from_deck with GelSight | **fail → fail** | **`card_picked_N` differs**; tactile channels within noise |
| keychain_hang | **fail → fail** | within noise |
| wrench_nut_arm | **fail → fail** | within noise |

`card_pick` and `plug_insert_arm` are the scenes `retrieve_card_from_deck` and `plug_in_charger` derive from, so
they ran as those two.

### Failed QA

None of these failures comes from the new settings: each fails the same way with the old gap, and the two scene
failures also at the committed code before the change.

- **keychain_hang** (0 of 5 runs). `task_success` fails on `hang_phase` and `final_hang`: the ring never goes onto
  the peg and falls to the table. The other checks pass.
- **wrench_nut_arm** (0 of 5). `load_path_is_the_tool` fails: the 95th-percentile jaw load is 0.11–0.25 N and the
  check needs more than 0.5 N. `jaw_square_to_the_flats` is marginal and failed in most runs.
- **retrieve_card_from_deck with GelSight.** `gel_pads_loaded` and `gel_probe_crosscheck` fail, and the appendix
  check `single_card_on_table` fails. The same rig without GelSight passes.

### Passed QA, forces differ

- **plug_in_charger, `pad_narrow_N`.** Old versus new RMS is 0.22 N against 0.12 N between repeats (ratio 1.84).
  The mean barely moves: 3.60 N old, 3.61 and 3.64 N new. The 95th percentile is 4.61 N old, 4.60 and 4.72 N new.
- **tighten_nut_with_wrench_from_hook, seat and thread force.** The mean seat force is 1.75 and 1.71 N with the
  old gap, and 1.76 and 1.91 N with 10 mm. That is inside the run-to-run spread, but the second new run is the
  highest. The published run read 1.43 N; it differs from all four reruns because of code edits made after it was
  published, not because of the gap.

Every other channel of every rig above stays within the noise.

### Batched worlds

`train-sac --worlds N` was checked by replaying a recorded demonstration in one world and in four batched worlds.
The seven SAC tasks are in three groups.

- **Match the single world** (same ending frame, same outcome, finger forces within run-to-run noise):
  plug_insert_arm, nut_bolt_arm, slide_off_edge, keychain_hang (it fails its goal in both) and card_pick.
- **wrench_nut_arm** (6 single runs against 8 batched worlds). The batched worlds end 1273–1275 frames in, the
  single runs 1274–1276, and every run reaches the goal with the same return. The left-finger mean force falls into
  two groups from run to run even in one world (about 19.8 N and 21.5 N), and the batched worlds fall into the
  same two groups.
- **tighten_nut_with_wrench_from_hook** (2 single runs against 4 batched worlds). Batched worlds use a GPU version
  of its nut-seat stiction law, which matches the original to 5e-7 N·m in isolation. Every world completes all five
  goals with the same return (26.0), and the mean finger force is 5.80 to 5.86 N against 5.86 N in the single runs.
  One batched world finishes on the same frame as the single runs (3286); the other three finish 7, 22 and 34 frames
  later. Two single runs agree exactly, so that spread may be larger than the single world's own, and it is the one
  open difference.

GelSight scenes cannot be batched, and `collect-sac` and W&B videos run a single world.
