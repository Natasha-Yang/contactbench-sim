"""FR3 SAC task for picking up the hook wrench, tightening, and returning it."""

import numpy as np

from force_bench.appendix_tasks import _wrench_hook as hook
from force_bench.appendix_tasks.tighten_nut_with_wrench_from_hook import MODE

from .task import Goal, Task, fr3_drives, state_vector


class WrenchHookTask(Task):
    def __init__(self, rig, geometry, handles, seat, torque):
        self.seat = seat
        self.plate = geometry.plate
        self.torque_probe = torque
        self.wrench = rig.body_index("wrench")
        self.nut = rig.body_index("nut")
        self.link7 = rig.body_index("fr3/fr3_link7")
        self.robot = [i for i, label in enumerate(rig.labels) if label.startswith("fr3/")]
        self.home = handles["H0"]
        normal, tangent = hook.hang_frame(np.pi / 2)
        self.grip_tcp, _ = geometry.nominal_tcp(self.home, normal, tangent)
        self.tcp_offset = hook.HP.tcp_offset_from_link7(rig)
        self.hook_line = hook.HookPath(hook.PEG_Y).polyline()
        self.probe_frames = round(hook.T_PROBE * rig.fps)
        super().__init__(rig, self._read_state, self._goals(rig.fps), hook.T_BUDGET, fr3_drives(rig))

    def _goals(self, fps):
        return (
            Goal(self._unhook),
            Goal(self._tighten, hook.N_STALL),
            Goal(self._hold_torque, round(0.25 * fps), on_reached=self._engage_seat),
            Goal(self._rehang, round(fps), on_reached=self._begin_probe),
            Goal(self._probe_progress),
        )

    def on_world(self, rig):
        task = super().on_world(rig)
        if rig.worlds > 1:
            task.seat = hook.WorldNutSeat(self.seat, rig.batch, rig.world)
        # the goals and the state reader keep this world's own torque and probe records
        task.goals = task._goals(rig.fps)
        task._read_privileged_info = task._read_state
        return task

    def begin_episode(self):
        self.seat.clear_tracking()
        self.peak_torque = 0.0
        self._begin_probe()
        return super().begin_episode()

    def _read_state(self, rig):
        mechanical = np.array([self.seat.yaw, self.seat.omega, self.seat.tau_b / hook.TAU_TIGHT,
                               self.peak_torque / hook.TAU_TIGHT], dtype=np.float32)
        return np.concatenate((state_vector(rig, ("nut", "wrench"), robot=True), mechanical))

    def _sample(self, probe, state):
        latest = probe.sample(self.rig.contacts, state, self.frame / self.rig.fps)
        probe.history.clear()
        return latest

    def _unhook(self, state):
        wrench = state.body_q.numpy()[self.wrench]
        hole, _, _ = self.plate.frame_of(wrench)
        offset, _ = hook.pierce(self.plate, wrench, self.hook_line)
        moved = np.linalg.norm(hole - self.home) / 0.07
        if moved >= 1.0 and offset > self.plate.r_hole + 0.001:
            grip = min(self._sample(self.rig.probes[pad], state)["force"] for pad in ("padL", "padR"))
            return min(moved, grip / 0.5)
        return min(moved, 0.95)

    def _seat_gap(self, state):
        return float(state.body_q.numpy()[self.nut, 2] - hook.NUT_TOP_OFF - hook.BLOCK_TOP)

    def _tighten(self, state):
        seated = abs(self._seat_gap(state)) <= hook.SEAT_TOL
        yaw_score = min(0.75, -self.seat.yaw / np.radians(130.0))
        if not seated:
            return yaw_score
        torque = -self.torque_probe.sample(self.rig.contacts, state, hook.NUT_AXIS,
                                         self.frame / self.rig.fps)["tau"]
        self.torque_probe.history.clear()
        self.peak_torque = max(self.peak_torque, torque)
        return max(yaw_score, torque / hook.TAU_TIGHT)

    def _hold_torque(self, state):
        return float(abs(self._seat_gap(state)) <= hook.SEAT_TOL)

    def _engage_seat(self):
        preload = np.clip(hook.PRELOAD_FRAC * self.peak_torque, hook.PRELOAD_MIN, hook.PRELOAD_MAX)
        self.seat.engage(preload)

    def _rehang(self, state):
        poses = state.body_q.numpy()
        wrench = poses[self.wrench]
        hole, normal, _ = self.plate.frame_of(wrench)
        offset, x = hook.pierce(self.plate, wrench, self.hook_line)
        hook_distance = np.linalg.norm(hole - self.home)
        if (offset >= self.plate.r_hole - 0.001 or not hook.HP.BAR_X_WALL - 0.001 <= x <= hook.HP.CAP_C[0] + hook.HP.CAP_R
                or abs(normal[2]) > np.sin(np.radians(20.0))):
            return max(0.0, 0.75 - hook_distance / 0.2)
        board = self._sample(self.rig.probes["board"], state)["vec"][2]
        contacts = self._sample(self.rig.probes["robot_object"], state)["force"]
        velocities = state.body_qd.numpy()
        tcp = hook.HP.actual_tcp(poses, self.link7, self.tcp_offset)
        supported = abs(board - self.plate.mass * 9.81) < 0.15 * self.plate.mass * 9.81
        still = np.linalg.norm(velocities[self.robot, :3], axis=1).max() < 0.005
        return 1.0 if (supported and still and contacts < hook.CONTACT_FREE_N
                       and np.linalg.norm(tcp - self.grip_tcp) >= 0.05) else 0.9

    def _begin_probe(self):
        self.probe_steps = 0
        self.measured_probe_steps = 0
        self.probe_yaws = [[], []]
        self.probe_peaks = [0.0, 0.0]

    def _probe_progress(self, state):
        if self.probe_steps > self.measured_probe_steps:
            direction = (self.probe_steps - 1) // self.probe_frames
            self.probe_yaws[direction].append(self.seat.yaw)
            self.probe_peaks[direction] = max(self.probe_peaks[direction], abs(self.seat.tau_probe))
            self.measured_probe_steps = self.probe_steps
        if self.probe_steps < 2 * self.probe_frames:
            return 0.95 * self.probe_steps / (2 * self.probe_frames)
        stable = all(len(yaws) > 1 and np.degrees(np.ptp(yaws)) < hook.STILL_MAX_DEG
                     for yaws in self.probe_yaws)
        tested = min(self.probe_peaks) > 0.9 * hook.PROBE_TAU
        return 1.0 if stable and tested and self._rehang(state) >= 1.0 else 0.95

    def command(self, action):
        if self.stage != len(self.goals) - 1 or self.probe_steps >= 2 * self.probe_frames:
            self.seat.set_probe(0)
            return super().command(action)
        direction = self.probe_steps // self.probe_frames
        if self.probe_steps % self.probe_frames == 0:
            self.probe_yaws[direction].append(self.seat.yaw)
        self.seat.set_probe(1 if direction == 0 else -1)
        self.probe_steps += 1
        return super().command(action)


def build_task():
    return WrenchHookTask(*hook.build_scene(MODE, record=False))
