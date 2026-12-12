"""CPU checks for force decomposition and task-local tactile configuration."""
import json
import os
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest


def test_probe_normal_is_vector_difference():
    from force_bench.probes import ForceProbe
    probe = ForceProbe.__new__(ForceProbe)
    probe.history = []
    probe.sensor = SimpleNamespace(
        update=lambda *args: None,
        total_force=SimpleNamespace(numpy=lambda: np.array([[3., 0., 4.]])),
        total_force_friction=SimpleNamespace(numpy=lambda: np.array([[3., 0., 0.]])))
    sample = probe.sample(None, None, 0.0)
    assert sample["force"] == pytest.approx(5)
    assert sample["normal"] == pytest.approx(4)
    assert sample["friction"] == pytest.approx(3)


def test_nut_bolt_recovers_from_axial_slip_even_without_contact_force():
    from force_bench.tasks.nut_bolt import AxialRecovery

    recovery = AxialRecovery()
    recovery.update(gap=0.0, force=0.0, phase=0.0, enabled=False)
    correction = recovery.update(gap=0.0, force=0.0, phase=-0.00018, enabled=True)
    assert recovery.active and correction == pytest.approx(-0.00018)
    recovery.update(gap=0.0, force=0.0, phase=-0.00003, enabled=True)
    assert recovery.active
    correction = recovery.update(gap=0.0, force=0.0, phase=-0.00002, enabled=True)
    assert not recovery.active and correction == 0.0


def test_articulated_drop_samples_a_distinct_nearby_carry_waypoint():
    from force_bench.appendix_tasks import thread_nut_onto_screw_from_table as task

    rig = SimpleNamespace(builder=SimpleNamespace(body_label=["nut", "fr3/fr3_link7"]))
    make = lambda seed: task.Expert(rig, 0.0, 0.0, task.SC.NUT_XY0, perturbation="drop", seed=seed)
    first, second = make(0), make(1)
    np.testing.assert_array_equal(first.drop_waypoint, make(0).drop_waypoint)
    assert np.linalg.norm(first.drop_waypoint - second.drop_waypoint) >= 0.010
    for expert in (first, second):
        assert 0.0 < expert.disturb_delay < task.T_CARRY
        assert np.linalg.norm(expert.drop_waypoint - task.SC.BOLT_AXIS) <= 0.070


def test_tilt_waits_for_a_forward_stroke_with_measured_thread_travel():
    from force_bench.appendix_tasks import thread_nut_onto_screw_from_table as task

    rig = SimpleNamespace(builder=SimpleNamespace(body_label=["nut", "fr3/fr3_link7"]))
    expert = task.Expert(rig, 0.0, 0.0, task.SC.NUT_XY0, perturbation="tilt", seed=0)
    assert not expert._tilt_trigger(20.0, 0.0418)
    expert.phase = "thread"
    expert.t_thr0 = 12.0
    expert.thread_entry_z = 0.0433
    expert.thread_entry_yaw = 0.0
    expert.nut_yaw.total = -2.0 * np.pi * 0.50
    segment = {"kind": "stroke", "idx": 0, "t0": 6.0}
    expert.drv = SimpleNamespace(ctl={"seg": segment})
    assert not expert._tilt_trigger(19.0, 0.0418)
    segment["idx"] = 1
    assert not expert._tilt_trigger(19.0, 0.0432)
    assert not expert._tilt_trigger(18.1, 0.0418)
    assert expert._tilt_trigger(19.0, 0.0418)


@pytest.mark.parametrize("first", ["force_bench.rig", "force_bench.tactile.task"])
def test_tactile_defaults_are_local_and_import_order_independent(first):
    source = f"""
import {first}
from force_bench.rig import Rig, MJ_IMPRATIO, COLLIDE_SUBSTEP_FORCE
from force_bench.tactile.task import make_rig
import json
bare = Rig('bare')
gel = make_rig('gel')
print(json.dumps(dict(bare=bare.solver_options,
                     bare_cadence=bare.effective_collide_every_substep(),
                     gel=gel.solver_options,
                     gel_cadence=gel.effective_collide_every_substep(),
                     global_impratio=MJ_IMPRATIO, global_cadence=COLLIDE_SUBSTEP_FORCE)))
"""
    env = {**os.environ, "TB_GELSIGHT": "1"}
    env.pop("TB_MJ_IMPRATIO", None)
    env.pop("TB_COLLIDE_SUBSTEP", None)
    result = subprocess.run([sys.executable, "-c", source], env=env,
                            capture_output=True, text=True, check=True)
    data = json.loads(result.stdout.strip().splitlines()[-1])
    assert data == {"bare": {}, "bare_cadence": False,
                    "gel": {"impratio": 10.0}, "gel_cadence": True,
                    "global_impratio": None, "global_cadence": None}
