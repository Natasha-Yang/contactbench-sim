"""Socket-relative geometry and grip checks for the FR3 plug task."""

import numpy as np
from scipy.spatial.transform import Rotation

from force_bench.probes import ForceProbe, read_sensor

from .task import Goal


class PlugInsertion:
    """Measure both blades against their slots and check the finger contacts."""

    SEAT_TOL = 0.0015  # metres, as in the scripted task's seated-hold check
    SLOT_TOL = 0.001   # additional clearance for compliance under load
    ANGLE_TOL = np.radians(10.0)
    GRIP_N = 2.0

    def __init__(self, rig, plug_center, footprints, slots, *, tip_z, plateau_z, face_z, extract_height):
        self.plug_body = rig.body_index("plug")
        self.contacts = rig.contacts
        self.fingers = [
            ForceProbe(rig.model, sensing_body=f"fr3/fr3_{side}finger", counterpart_bodies=["plug"])
            for side in ("left", "right")
        ]
        centers = np.array([blade["center"] for blade in footprints])
        widths = np.array([blade["ext"][:2] for blade in footprints])
        slot_centers = np.array([slot["center"][:2] for slot in slots])
        pairs = np.linalg.norm(centers[:, None, :2] - slot_centers[None, :, :], axis=2).argmin(axis=1)
        self.slot_centers = slot_centers[pairs]
        slot_widths = np.array([slot["size_mm"][:2] for slot in slots])[pairs] / 1000.0
        self.slot_tolerance = np.maximum(0.0, (slot_widths - widths) / 2) + self.SLOT_TOL

        # Track the tip corners and the contact plateau on both sides of the plug.
        self.blade_axes = centers - plug_center
        offsets = np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]])
        footprint_xy = centers[:, None, :2] + offsets * widths[:, None, :] / 2
        xy = footprint_xy.reshape(-1, 2)
        self.tips = np.column_stack((xy, np.full(len(xy), tip_z))) - plug_center
        self.plateau = np.column_stack((xy, np.full(len(xy), plateau_z))) - plug_center
        self.face_z = face_z
        self.start_gap = plateau_z - face_z
        self.seated_tip_height = tip_z - plateau_z
        self.extract_height = extract_height

    def geometry(self, pose):
        rotation = Rotation.from_quat(pose[3:7])
        blade_centers = rotation.apply(self.blade_axes) + pose[:3]
        axis = rotation.as_matrix()[:, 2]
        # Intersect each blade's centre line with the outlet face. The angle
        # score separately rejects poses whose blades no longer point down.
        face_xy = blade_centers[:, :2] + (
            (self.face_z - blade_centers[:, 2]) / max(axis[2], 0.5)
        )[:, None] * axis[:2]
        offset = (face_xy - self.slot_centers) / self.slot_tolerance
        angle = rotation.magnitude() / self.ANGLE_TOL
        plateau_gap = rotation.apply(self.plateau)[:, 2] + pose[2] - self.face_z
        tip_height = (rotation.apply(self.tips)[:, 2] + pose[2] - self.face_z).min()
        return offset, angle, plateau_gap, tip_height

    def observation(self, state):
        pose = state.body_q.numpy()[self.plug_body]
        if not np.isfinite(pose).all() or np.linalg.norm(pose[3:7]) < 1e-6:
            return np.full(7, np.nan, dtype=np.float32)
        offset, angle, gap, tip_height = self.geometry(pose)
        features = np.r_[offset.ravel(), angle, gap.max() / self.start_gap, tip_height / self.start_gap]
        return np.clip(features, -4.0, 4.0).astype(np.float32)

    def _grip(self, state):
        loads = []
        for finger in self.fingers:
            (total,), (friction,) = read_sensor(finger.sensor, state, self.contacts,
                                                "total_force", "total_force_friction")
            loads.append(np.linalg.norm(total - friction))
        return float(min(loads)) / self.GRIP_N

    @staticmethod
    def _alignment(offset, angle):
        error = max(float(np.abs(offset).max()), angle)
        return 2.0 / max(1.0, error) - 1.0

    def insertion(self, state):
        offset, angle, gap, _ = self.geometry(state.body_q.numpy()[self.plug_body])
        depth = (self.start_gap - gap.max()) / (self.start_gap - self.SEAT_TOL)
        penetration = 1.0 - max(0.0, -gap.min() - self.SEAT_TOL) / self.SEAT_TOL
        progress = min(depth, self._alignment(offset, angle), penetration)
        return min(progress, self._grip(state)) if progress >= 1.0 else progress

    def extraction(self, state):
        offset, angle, _, tip_height = self.geometry(state.body_q.numpy()[self.plug_body])
        progress = (tip_height - self.seated_tip_height) / (self.extract_height - self.seated_tip_height)
        if tip_height < 0.0:
            return min(progress, self._alignment(offset, angle))
        return min(progress, self._grip(state)) if progress >= 1.0 else progress

    def goals(self, fps):
        return Goal(self.insertion, fps // 2), Goal(self.extraction, max(1, round(0.1 * fps)))
