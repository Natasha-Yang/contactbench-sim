"""How this repo's FR3 episodes map onto what pi0.5-DROID reads and writes.

Everything the two disagree on is here, in both directions, so that a policy fine-tuned on these demos is
driven with the inverse of what it was trained with. NumPy only: the simulator's and openpi's Python both import it.

                    ContactBench episode                  pi0.5-DROID (joint position)
    rate            60 Hz                                 15 Hz
    joint 7         Franka Hand, mounted at -45 deg       Robotiq, mounted square: the same gripper
                                                          orientation is pi/4 less on joint 7
    gripper         two finger joints, m (0.04 open)      one value, 0 open .. 1 closed

The gripper stays continuous. openpi's DROID client binarizes it at 0.5, which must NOT be done here: the tasks
pre-open the fingers by a few mm (12 mm of 40 is already 0.7 closed) and set the grip force by how far the target
overdrives the pinch.
"""

import numpy as np

SIM_HZ = 60
FPS = 15
STRIDE = SIM_HZ // FPS
IMAGE_SIZE = 224
#: The arrays of one converted episode, one row per 15 Hz step; images are uint8 HWC.
IMAGE_KEYS = ("exterior_image_1_left", "wrist_image_left")
VECTOR_KEYS = {"joint_position": 7, "gripper_position": 1, "actions": 8}

FINGER_OPEN_M = 0.04
JOINT7_OFFSET = np.pi / 4


def joints_to_droid(q):
    q = np.array(q, dtype=np.float64)
    q[..., 6] -= JOINT7_OFFSET
    return q


def joints_to_sim(q):
    q = np.array(q, dtype=np.float64)
    q[..., 6] += JOINT7_OFFSET
    return q


def fingers_to_droid(fingers):
    """Finger joints [..., 2] in m -> closedness [..., 1]."""
    return np.clip(1.0 - np.mean(fingers, axis=-1, keepdims=True) / FINGER_OPEN_M, 0.0, 1.0)


def state_to_droid(robot_q):
    """The robot's 9 measured joints -> (joint_position [..., 7], gripper_position [..., 1]), as the policy reads."""
    robot_q = np.asarray(robot_q)
    return (joints_to_droid(robot_q[..., :7]).astype(np.float32),
            fingers_to_droid(robot_q[..., 7:9]).astype(np.float32))


def action_to_droid(targets):
    """The 9 joint targets of an episode -> the policy's 8-dim action."""
    joints, gripper = state_to_droid(targets)
    return np.concatenate([joints, gripper], axis=-1)


def action_to_sim(action):
    """The policy's 8-dim action (absolute joints + closedness) -> the rig's 9 joint targets."""
    action = np.asarray(action, dtype=np.float64)
    finger = (1.0 - np.clip(action[..., 7:8], 0.0, 1.0)) * FINGER_OPEN_M
    return np.concatenate([joints_to_sim(action[..., :7]), finger, finger], axis=-1)


def interpolate_targets(previous, target):
    """The STRIDE 60 Hz targets [STRIDE, 9] that carry out one 15 Hz action, ending on it.

    An action is the expert's target at the END of its 15 Hz step (`downsample`), so holding it for the whole step
    would run ahead of the demonstration; the straight line from the previous target does not.
    """
    previous, target = np.asarray(previous, dtype=np.float64), np.asarray(target, dtype=np.float64)
    return previous + np.arange(1, STRIDE + 1)[:, None] / STRIDE * (target - previous)


def downsample(observations, actions):
    """(observation rows, action rows) of an episode's 15 Hz steps.

    Step k sees observation 4k and is labelled with the target applied just before observation 4(k+1).
    A tail shorter than a step is dropped.
    """
    if len(observations) != len(actions) + 1:
        raise ValueError("an episode has one more observation than actions")
    first = np.arange(len(actions) // STRIDE) * STRIDE
    return first, first + STRIDE - 1
