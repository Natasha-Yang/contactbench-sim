"""Fine-tuning pi0.5 on this repo's demos, with pi0.5-DROID's joint-position interface: the openpi train configs.

Both configs predict 15-step (1 s) chunks of 7 joint positions + gripper from DROID's two views, like openpi's
`pi05_droid_jointpos_polaris`:

    pi05_contactbench          every weight trains, starting from pi05_base (the default)
    pi05_droid_jointpos_lora   LoRA on top of pi05_droid_jointpos, as in vla_residual_rl's openpi_sim/pi05_lora.py:
                               the language model and the action expert are frozen but for their adapters, while
                               SigLIP and the action/time projections train in full

Absolute joint targets become offsets from the current joints, and everything is normalized with
pi05_droid_jointpos's DROID statistics whichever checkpoint training starts from. They describe this very action
space; pi05_base's own `droid` ones do not (its action quantiles are ~1.6x wider), and statistics of a few demos of one task
would be near-degenerate in the joints that hardly move. They are saved with every checkpoint.

The configs live here rather than in openpi's `training/config.py`, so no openpi checkout is edited.
"""

import dataclasses
import pathlib

from openpi.models import model as _model
from openpi.models import pi0_config
from openpi.policies import droid_policy
from openpi.training import config as _config
from openpi.training import weight_loaders
import openpi.transforms as _transforms

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]

FULL = "pi05_contactbench"
LORA = "pi05_droid_jointpos_lora"
#: The checkpoint each config starts from (12 GB, downloaded to ~/.cache/openpi unless it is there).
BASE_CHECKPOINTS = {
    FULL: "gs://openpi-assets/checkpoints/pi05_base",
    LORA: "gs://openpi-assets/checkpoints/pi05_droid_jointpos",
}
NORM_STATS = "gs://openpi-assets/checkpoints/pi05_droid_jointpos/assets"
#: Checkpoints go to CHECKPOINT_DIR/<config name>/<exp name>/<step>.
CHECKPOINT_DIR = REPO_ROOT / "outputs" / "pi05" / "checkpoints"


@dataclasses.dataclass(frozen=True)
class DroidJointPositionDataConfig(_config.DataConfigFactory):
    """A to_lerobot.py dataset, transformed as openpi's DROID joint-position training data is."""

    def create(self, assets_dirs: pathlib.Path, model_config: _model.BaseModelConfig) -> _config.DataConfig:
        repack_transform = _transforms.Group(
            inputs=[
                _transforms.RepackTransform(
                    {
                        "observation/exterior_image_1_left": "exterior_image_1_left",
                        "observation/wrist_image_left": "wrist_image_left",
                        "observation/joint_position": "joint_position",
                        "observation/gripper_position": "gripper_position",
                        "actions": "actions",
                        "prompt": "prompt",
                    }
                )
            ]
        )
        # The dataset's actions are absolute joint targets; the model predicts them relative to the
        # current joints (the gripper stays absolute).
        delta_action_mask = _transforms.make_bool_mask(7, -1)
        data_transforms = _transforms.Group(
            inputs=[droid_policy.DroidInputs(model_type=model_config.model_type)],
            outputs=[droid_policy.DroidOutputs()],
        ).push(
            inputs=[_transforms.DeltaActions(delta_action_mask)],
            outputs=[_transforms.AbsoluteActions(delta_action_mask)],
        )
        return dataclasses.replace(
            self.create_base_config(assets_dirs, model_config),
            repack_transforms=repack_transform,
            data_transforms=data_transforms,
            model_transforms=_config.ModelTransformFactory()(model_config),
        )


def train_config(name: str = FULL, repo_id: str | None = None, *, base: str | None = None,
                 **overrides) -> _config.TrainConfig:
    """The config called `name`. `repo_id` is the dataset, under HF_LEROBOT_HOME; a server needs none.

    `base` is the checkpoint to start from (the directory with `params/`; default: BASE_CHECKPOINTS).
    `overrides` are further `TrainConfig` fields.
    """
    shape = {"pi05": True, "action_horizon": 15}
    if name == LORA:
        model = pi0_config.Pi0Config(**shape, paligemma_variant="gemma_2b_lora", action_expert_variant="gemma_300m_lora")
        # openpi turns EMA off for LoRA fine-tuning.
        training = {"freeze_filter": model.get_freeze_filter(), "ema_decay": None}
    elif name == FULL:
        model = pi0_config.Pi0Config(**shape)
        training = {}
    else:
        raise ValueError(f"{name!r} is neither {FULL} nor {LORA}")
    return _config.TrainConfig(
        name=name,
        model=model,
        data=DroidJointPositionDataConfig(
            **({} if repo_id is None else {"repo_id": repo_id}),
            base_config=_config.DataConfig(prompt_from_task=True),
            assets=_config.AssetsConfig(assets_dir=NORM_STATS, asset_id="droid"),
        ),
        weight_loader=weight_loaders.CheckpointWeightLoader(f"{base or BASE_CHECKPOINTS[name]}/params"),
        **{"checkpoint_base_dir": str(CHECKPOINT_DIR), **training, **overrides},
    )


def get_config(name: str) -> _config.TrainConfig:
    """openpi's `get_config`, which also knows the two configs here: for a server of their checkpoints."""
    return train_config(name) if name in BASE_CHECKPOINTS else _config.get_config(name)
