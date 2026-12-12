"""Step many copies of one SAC task together.

``rig.batched_worlds(N)`` builds a scene as one Newton model holding N copies.
Here each copy gets a rig-shaped view of its own slice of the state, controls
and contacts, so the task classes and every progress function run per world
exactly as they do for a single scene.  The device is read once per frame, not
once per world.
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import newton
import warp as wp

TARGETS = ("joint_target_q", "joint_target_qd")


def _state_arrays(state):
    """The arrays of a state, including those in solver namespaces, by dotted name."""
    found = {}
    for name, value in vars(state).items():
        if isinstance(value, wp.array):
            found[name] = value
        elif isinstance(value, newton.Model.AttributeNamespace):
            found.update({f"{name}.{key}": item for key, item in vars(value).items()
                          if isinstance(item, wp.array)})
    return {name: array for name, array in found.items() if len(array)}


class _Slice:
    """Array-like access to one world's rows."""

    def __init__(self, read, write=None):
        self.numpy = read
        if write is not None:
            self.assign = write


class WorldBatch:
    """Host copies and per-world resets of one batched rig."""

    def __init__(self, rig):
        self.rig = rig
        self.worlds = rig.worlds
        self._host = {}
        self._require_identical_worlds()
        # Solver noise may separate the copies while a scene settles.  Every
        # world restarts from world 0, the copy the scene code looked at.
        self._start = {name: wp.clone(array) for name, array in _state_arrays(rig.s0).items()}
        self._start_force = None if rig.control.joint_f is None else wp.clone(rig.control.joint_f)
        self._start_targets = {name: getattr(rig.control, name).numpy().copy() for name in TARGETS}
        self.targets = {name: values.copy() for name, values in self._start_targets.items()}

    def _require_identical_worlds(self):
        """Reject scenes that tuned only the first copy after finalize()."""
        if self.worlds == 1:
            return
        arrays = {f"control.{name}": getattr(self.rig.control, name) for name in (*TARGETS, "joint_f")}
        arrays.update({f"model.{name}": value for name, value in vars(self.rig.model).items()
                       if name.startswith(("joint_", "body_", "shape_material_")) and isinstance(value, wp.array)
                       and value.dtype in (wp.float32, wp.vec3, wp.mat33, wp.transform)
                       and len(value) and len(value) % self.worlds == 0})
        for name, array in arrays.items():
            if array is None:
                continue
            copies = array.numpy().reshape(self.worlds, -1)
            if not np.array_equal(copies, np.broadcast_to(copies[:1], copies.shape), equal_nan=True):
                raise ValueError(f"batched worlds differ in {name}; the scene must set it for every world")

    def rows(self, array, world):
        count = len(array) // self.worlds
        return slice(world * count, (world + 1) * count)

    def host(self, array):
        """This frame's host copy of a device array."""
        values = self._host.get(id(array))
        if values is None:
            values = self._host[id(array)] = array.numpy()
        return values

    def forget(self, array=None):
        """Drop host copies after the device changed."""
        if array is None:
            self._host.clear()
        else:
            self._host.pop(id(array), None)

    def step(self):
        for name, values in self.targets.items():
            getattr(self.rig.control, name).assign(values)
        self.rig.step_frame()
        self.forget()

    def reset(self, worlds):
        rig = self.rig
        for state in (rig.s0, rig.s1):
            arrays = _state_arrays(state)
            for name, start in self._start.items():
                self._restore(arrays[name], start, worlds)
        if self._start_force is not None:
            self._restore(rig.control.joint_f, self._start_force, worlds)
        for name, start in self._start_targets.items():
            for world in worlds:
                self.targets[name][self.rows(start, world)] = start[self.rows(start, 0)]
        mask = np.zeros(self.worlds + 1, dtype=bool)
        mask[worlds] = True
        rig.solver.reset(rig.s0, world_mask=wp.array(mask, dtype=wp.bool, device=rig.model.device), flags=0)
        self.forget()

    def _restore(self, array, start, worlds):
        count = len(array) // self.worlds
        for world in worlds:
            wp.copy(array, start, dest_offset=int(world) * count, count=count)

    def sensor(self, sensor, field, world):
        """One world's rows of a contact sensor, evaluated once per frame."""
        key = (id(sensor), field)
        if id(sensor) not in self._host:
            sensor.update(self.rig.s0, self.rig.contacts)
            self._host[id(sensor)] = True
        if key not in self._host:
            self._host[key] = getattr(sensor, field).numpy()
        rows = self._host[key]
        if len(rows) % self.worlds:
            raise ValueError("a batched contact sensor must watch the same objects in every world")
        return rows[self.rows(rows, world)]

    def contacts(self, world):
        """One world's contacts, with shape indices local to that world."""
        everything = self._host.get("contacts")
        if everything is None:
            source = self.rig.contacts
            count = min(int(source.rigid_contact_count.numpy()[0]), source.rigid_contact_max)
            everything = {name: getattr(source, name).numpy()[:count] for name in (
                "rigid_contact_shape0", "rigid_contact_shape1", "rigid_contact_point0", "force")}
            everything["world"] = everything["rigid_contact_shape0"] // (self.rig.model.shape_count // self.worlds)
            self._host["contacts"] = everything
        mine = everything["world"] == world
        offset = world * (self.rig.model.shape_count // self.worlds)
        return {name: values[mine] - offset if "shape" in name else values[mine]
                for name, values in everything.items() if name != "world"}


class WorldState:
    """The s0 of one world."""

    def __init__(self, batch, world):
        self._batch, self._world = batch, world
        for name in ("joint_q", "joint_qd", "body_q", "body_qd"):
            setattr(self, name, _Slice(lambda name=name: self._read(name)))

    def _read(self, name):
        array = getattr(self._batch.rig.s0, name)
        return self._batch.host(array)[self._batch.rows(array, self._world)]

    def read_sensor(self, sensor, field):
        return self._batch.sensor(sensor, field, self._world)


class WorldContacts:
    """The contacts of one world, for probes that resolve individual contacts."""

    def __init__(self, batch, world):
        self._batch, self._world = batch, world

    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        if name == "rigid_contact_count":
            return _Slice(lambda: np.array([len(self._batch.contacts(self._world)["force"])]))
        return _Array(self._batch.contacts(self._world)[name])


class _Array:
    def __init__(self, values):
        self._values = values

    def numpy(self):
        return self._values

    def __len__(self):
        return len(self._values)


class WorldRig:
    """A rig view for one world.  Anything not sliced here belongs to the whole rig."""

    def __init__(self, batch, world):
        rig = batch.rig
        self._rig, self.batch, self.world = rig, batch, world
        self.s0 = WorldState(batch, world)
        self.contacts = WorldContacts(batch, world)
        self.control = SimpleNamespace(**{name: self._target(name) for name in TARGETS},
                                       joint_f=rig.control.joint_f)
        bodies = len(rig.labels)
        joints = rig.model.joint_count // batch.worlds
        self.model = SimpleNamespace(body_label=list(rig.model.body_label)[:bodies],
                                     joint_label=list(rig.model.joint_label)[:joints])

    def _target(self, name):
        values = self.batch.targets[name]
        mine = values[self.batch.rows(values, self.world)]     # a view: writes reach the next step

        def write(new):
            mine[:] = new
        return _Slice(mine.copy, write)

    def __getattr__(self, name):
        return getattr(self._rig, name)


class BatchedTask:
    """N copies of a task stepped together; finished worlds wait for ``reset``."""

    def __init__(self, task):
        self.batch = WorldBatch(task.rig)
        self.worlds = self.batch.worlds
        self.tasks = [task.on_world(WorldRig(self.batch, world)) for world in range(self.worlds)]

    def __getattr__(self, name):
        # action_dim, max_frames, reference, rig, ... agree across worlds
        if name in ("tasks", "batch"):
            raise AttributeError(name)
        return getattr(self.tasks[0], name)

    def set_reference(self, actions, *, scale):
        for task in self.tasks:
            task.set_reference(actions, scale=scale)

    def reset(self, worlds=None):
        """Restart the given worlds (default: all) and return their observations."""
        worlds = range(self.worlds) if worlds is None else [int(world) for world in worlds]
        self.batch.reset(list(worlds))
        return np.stack([self.tasks[world].begin_episode() for world in worlds])

    def step(self, actions):
        """Advance every world one frame.

        Returns observations, rewards, terminated, truncated (arrays) and the
        per-world info dicts.  The observation of a finished world is its last one.
        """
        actions = np.asarray(actions, dtype=np.float32)
        if len(actions) != self.worlds:
            raise ValueError(f"expected actions for {self.worlds} worlds")
        actions = [task.command(action) for task, action in zip(self.tasks, actions)]
        self.batch.step()
        obs, rewards, terminated, truncated, infos = zip(
            *(task.observe_step(action) for task, action in zip(self.tasks, actions)))
        return np.stack(obs), np.array(rewards, dtype=np.float32), np.array(terminated), np.array(truncated), infos
