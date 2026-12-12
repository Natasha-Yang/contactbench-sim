"""Simulator observation, action and episode contracts for SAC experts."""

from __future__ import annotations

from copy import copy
from dataclasses import dataclass
from typing import Callable

import newton
import numpy as np


def state_vector(rig, bodies=None, *, robot=False):
    """Measured q and qd, then world poses (xyzw) and twists of task bodies."""
    state = rig.s0
    indices = ([i for i, label in enumerate(rig.labels) if not label.startswith("fr3/")]
               if bodies is None else [rig.body_index(label) for label in bodies])
    joints = slice(9) if robot else slice(None)
    return np.concatenate((
        state.joint_q.numpy()[joints], state.joint_qd.numpy()[joints],
        state.body_q.numpy()[indices].ravel(), state.body_qd.numpy()[indices].ravel(),
    )).astype(np.float32, copy=False)


@dataclass(frozen=True)
class Goal:
    """A measured progress function that reaches one when its goal is met."""

    progress: Callable[[newton.State], float]
    hold_frames: int = 1
    on_reached: Callable[[], None] | None = None


def travel_goals(position, start, end, *, return_to=None, hold_frames=1):
    """Move a measured coordinate from start to end, optionally back to a second target."""
    outbound = Goal(lambda state: (position(state) - start) / (end - start), hold_frames)
    if return_to is None:
        return (outbound,)
    return outbound, Goal(lambda state: (position(state) - end) / (return_to - end))


@dataclass(frozen=True)
class PositionDrive:
    index: int
    speed: float
    lower: float
    upper: float
    feedforward_index: int | None = None


@dataclass(frozen=True)
class VelocityDrive:
    index: int
    speed: float


def fr3_drives(rig):
    lower = rig.model.joint_limit_lower.numpy()
    upper = rig.model.joint_limit_upper.numpy()
    speeds = (2.175, 2.175, 2.175, 2.175, 2.610, 2.610, 2.610, 0.05, 0.05)
    return tuple(PositionDrive(i, speed, lower[i], upper[i]) for i, speed in enumerate(speeds))


class Task:
    """Headless environment with bounded joint targets and ordered task goals."""

    def __init__(self, rig, privileged_info, goals, duration, position_drives, velocity_drives=()):
        self.rig = rig
        self._read_privileged_info = privileged_info
        self.goals = tuple(goals)
        self.max_frames = max(1, round(duration * rig.fps))
        self.position_drives = tuple(position_drives)
        self.velocity_drives = tuple(velocity_drives)
        self.action_dim = len(self.position_drives) + len(self.velocity_drives)
        self._start_state = rig.model.state()
        self._start_state.assign(rig.s0)
        self._start_q = rig.control.joint_target_q.numpy().copy()
        self._start_qd = rig.control.joint_target_qd.numpy().copy()
        self._start_force = rig.control.joint_f.numpy().copy() if rig.control.joint_f is not None else None
        self._phase = np.eye(len(self.goals), dtype=np.float32)
        self.reference = None
        self._done = True

    def on_world(self, rig):
        """This task on one world of a batched rig (see worlds.BatchedTask, which owns the physics)."""
        task = copy(self)
        task.rig = rig
        return task

    def set_reference(self, actions, *, scale):
        """Use a recorded robot trajectory as the centre of the actor's action range."""
        actions = np.asarray(actions, dtype=np.float32)
        scale = np.asarray(scale, dtype=np.float32)
        if (actions.ndim != 2 or actions.shape[1] != self.action_dim or len(actions) == 0
                or not np.isfinite(actions).all()):
            raise ValueError("reference must contain finite robot joint targets at every frame")
        if scale.shape != (self.action_dim,) or not np.isfinite(scale).all() or np.any(scale <= 0):
            raise ValueError("reference residual scales must be finite and positive")
        self.reference = actions.copy()
        self._reference_scale = scale.copy()
        self.max_frames = min(self.max_frames, len(actions) + round(3.0 * self.rig.fps))

    def _reference_target(self):
        return self.reference[min(self.frame, len(self.reference) - 1)]

    def privileged_info(self):
        return self._read_privileged_info(self.rig)

    def reset(self):
        rig = self.rig
        rig.s0.assign(self._start_state)
        rig.s1.assign(self._start_state)
        rig.control.joint_target_q.assign(self._start_q)
        rig.control.joint_target_qd.assign(self._start_qd)
        if self._start_force is not None:
            rig.control.joint_f.assign(self._start_force)
        rig.solver.reset(rig.s0, flags=0)
        for sensor in getattr(rig, "gel_sensors", {}).values():
            sensor.reset()
        for frames in getattr(rig, "tactile_frames", {}).values():
            frames.clear()
        return self.begin_episode()

    def begin_episode(self):
        """Restart the goals from the restored start state and observe it."""
        self.frame = self.stage = self.held = 0
        self._done = False
        self._progress = self._goal_progress()
        obs = self._observation(self.privileged_info())
        if not np.isfinite(obs).all():
            raise RuntimeError("non-finite initial privileged observation")
        return obs

    def _goal_progress(self):
        return float(np.clip(self.goals[self.stage].progress(self.rig.s0), -1.0, 1.0))

    def _observation(self, state):
        control = self.rig.control
        q = control.joint_target_q.numpy()
        qd = control.joint_target_qd.numpy()
        targets = [q[drive.index] for drive in self.position_drives]
        targets += [qd[drive.index] for drive in self.velocity_drives]
        observation = (
            state, np.asarray(targets, dtype=np.float32), self._phase[self.stage],
            np.asarray((self._progress, self.held / self.goals[self.stage].hold_frames), dtype=np.float32),
        )
        if self.reference is not None:
            clock = np.array([min(self.frame / len(self.reference), 1.0)], dtype=np.float32)
            observation += (clock, self._reference_target(),)
        return np.concatenate(observation)

    def _apply_action(self, action):
        q = self.rig.control.joint_target_q.numpy()
        qd = self.rig.control.joint_target_qd.numpy()
        dt = 1.0 / self.rig.fps
        target = None if self.reference is None else self._reference_target() + self._reference_scale * action
        for i, (value, drive) in enumerate(zip(action, self.position_drives)):
            previous = q[drive.index]
            position = previous + dt * drive.speed * value if target is None else target[i]
            q[drive.index] = np.clip(position, drive.lower, drive.upper)
            if drive.feedforward_index is not None:
                qd[drive.feedforward_index] = (q[drive.index] - previous) / dt
        for value, drive in zip(action[len(self.position_drives):], self.velocity_drives):
            qd[drive.index] = drive.speed * value
        self.rig.control.joint_target_q.assign(q)
        self.rig.control.joint_target_qd.assign(qd)

    def command(self, action):
        """Set this frame's drive targets; returns the action that was applied."""
        if self._done:
            raise RuntimeError("reset the task before stepping a finished episode")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (self.action_dim,) or not np.isfinite(action).all():
            raise ValueError(f"expected {self.action_dim} finite action values")
        action = np.clip(action, -1.0, 1.0)
        self._apply_action(action)
        return action

    def step(self, action, *, after_control=None):
        action = self.command(action)
        if after_control is not None:
            after_control()
        self.rig.step_frame()
        return self.observe_step(action)

    def observe_step(self, action):
        """Score the frame that was just simulated."""
        self.frame += 1
        state = self.privileged_info()
        if not np.isfinite(state).all():
            self._done = True
            return self._observation(np.zeros_like(state)), -5.0, True, False, {"success": False, "diverged": True}

        progress = self._goal_progress()
        reward = 4.0 * (progress - self._progress) - 0.001 * float(np.square(action).mean())
        self._progress = progress
        self.held = self.held + 1 if progress >= 1.0 else 0
        reached = self.held >= self.goals[self.stage].hold_frames
        success = reached and self.stage == len(self.goals) - 1
        if reached:
            reward += 2.0
            on_reached = self.goals[self.stage].on_reached
            if on_reached is not None:
                on_reached()
            if not success:
                self.stage += 1
                self.held = 0
                self._progress = self._goal_progress()
        truncated = self.frame >= self.max_frames and not success
        self._done = success or truncated
        return self._observation(state), reward, success, truncated, {"success": success}
