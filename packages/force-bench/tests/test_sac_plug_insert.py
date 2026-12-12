from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from force_bench.sac_experts import plug_insert


@pytest.fixture
def plug_score(monkeypatch):
    loads = {"left": 3.0, "right": 3.0}

    def probe(model, *, sensing_body, counterpart_bodies):
        assert counterpart_bodies == ["plug"]
        side = "left" if "left" in sensing_body else "right"
        sensor = SimpleNamespace(
            update=lambda *args: None,
            total_force=SimpleNamespace(numpy=lambda: np.array([[0.0, loads[side], 0.0]])),
            total_force_friction=SimpleNamespace(numpy=lambda: np.zeros((1, 3))),
        )
        return SimpleNamespace(sensor=sensor)

    monkeypatch.setattr(plug_insert, "ForceProbe", probe)
    rig = SimpleNamespace(body_index=lambda label: 0, model=None, contacts=None)
    blades = [{"center": [0.0, y, 0.006], "ext": [0.006, 0.002, 0.0]} for y in (0.0, 0.012)]
    slots = [{"center": [0.0, y, 0.0], "size_mm": [7.0, 2.5, 0.0]} for y in (0.0, 0.012)]
    insertion = plug_insert.PlugInsertion(rig, np.zeros(3), blades, slots,
                                           tip_z=0.004, plateau_z=0.020, face_z=0.0,
                                           extract_height=0.005)
    return insertion, loads


def state(*, x=0.0, z=0.0, yaw=0.0, tilt=0.0):
    rotation = Rotation.from_euler("zx", (yaw, tilt), degrees=True).as_quat()
    pose = np.r_[x, 0.0, z, rotation].reshape(1, 7)
    return SimpleNamespace(body_q=SimpleNamespace(numpy=lambda: pose))


def test_insertion_scores_socket_progress_and_rejects_sideways_shortcut(plug_score):
    insertion, loads = plug_score
    assert insertion.insertion(state(z=-0.010)) > insertion.insertion(state())
    assert insertion.insertion(state(z=-0.020)) >= 1.0
    assert insertion.insertion(state(x=0.040, z=-0.020)) < 0.0
    assert insertion.insertion(state(z=-0.020, yaw=90)) < 1.0
    assert insertion.insertion(state(z=-0.030)) < 1.0
    loads["right"] = 0.0
    assert insertion.insertion(state(z=-0.020)) < 1.0


def test_extraction_needs_both_tips_clear_and_both_fingers_holding(plug_score):
    insertion, loads = plug_score
    assert insertion.extraction(state(z=-0.008)) > insertion.extraction(state(z=-0.018))
    assert insertion.extraction(state(z=0.002)) >= 1.0
    assert insertion.extraction(state(z=0.002, tilt=35)) < 1.0
    assert insertion.extraction(state(x=0.040, z=-0.009)) < 0.0
    loads["left"] = 0.0
    assert insertion.extraction(state(z=0.002)) < 1.0
