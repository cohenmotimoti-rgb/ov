"""
Faster versions of the Pegasus Vehicle methods that run on every physics step
(250 times per simulated second, for each drone). Same results, less work:

- update_state(): the drone's orientation comes from the physics pose that is
  already read two lines earlier (get_rigid_body_pose), instead of a second,
  slow read through USD (omni.usd.get_world_transform_matrix). The inverse
  rotation is built once instead of twice.
- update_state(), apply_force(), apply_torque(): the rigid-body handles of the
  body and the rotors are looked up once and kept, instead of by path string on
  every call (5 lookups per step for a quadrotor's forces alone). The kept
  handles are dropped whenever the simulation starts or stops, like Pegasus
  drops its physics interface then.

Self-check: for the first CHECK_STEPS steps of each drone, the orientation is
also read the original way through USD and compared. If they differ, the
original Pegasus methods are put back and an error is logged.

Used by fly_drone.py (apply() before the vehicles are created); turned off with
--no_pegasus_patch. Written for Pegasus v5.1.0 (pegasus/simulator/logic/vehicles/vehicle.py).
"""

import carb
import numpy as np
from scipy.spatial.transform import Rotation

from pegasus.simulator.logic.vehicles import vehicle as _vehicle

CHECK_STEPS = 100   # physics steps per drone compared against the original USD read
CHECK_TOL = 1e-3    # largest allowed difference per quaternion component

_original = {}
_disabled = False   # set by remove(): drones created earlier still call update_state() via their
                    # physics callback (bound at creation), so it must hand over by itself


def _handle(self, body_part):
    handles = self.__dict__.setdefault("_speedup_handles", {})
    h = handles.get(body_part)
    if h is None:
        h = self.get_dc_interface().get_rigid_body(self._stage_prefix + body_part)
        handles[body_part] = h
    return h


def apply_force(self, force, pos=[0.0, 0.0, 0.0], body_part="/body"):
    self.get_dc_interface().apply_body_force(
        _handle(self, body_part), carb._carb.Float3(force), carb._carb.Float3(pos), False)


def apply_torque(self, torque, body_part="/body"):
    self.get_dc_interface().apply_body_torque(_handle(self, body_part), carb._carb.Float3(torque), False)


def sim_start_stop(self, event):
    self.__dict__.pop("_speedup_handles", None)   # physics handles don't survive a start/stop
    return _original["sim_start_stop"](self, event)


def update_state(self, dt: float):
    if _disabled:
        return _original["update_state"](self, dt)
    dc = self.get_dc_interface()
    body = _handle(self, "/body")
    pose = dc.get_rigid_body_pose(body)
    attitude = np.array(pose.r, dtype=float)          # [qx, qy, qz, qw], Pegasus's convention
    ang_vel = np.array(dc.get_rigid_body_angular_velocity(body), dtype=float)
    linear_vel = np.array(dc.get_rigid_body_linear_velocity(body), dtype=float)

    checks = self.__dict__.get("_speedup_checks", 0)
    if checks < CHECK_STEPS:
        self._speedup_checks = checks + 1
        prim = self._world.stage.GetPrimAtPath(self._stage_prefix + "/body")
        q = _vehicle.get_world_transform_xform(prim).GetQuaternion()
        usd = np.array([*q.GetImaginary(), q.GetReal()], dtype=float)
        diff = min(np.abs(usd - attitude).max(), np.abs(usd + attitude).max())   # q and -q are the same rotation
        if diff > CHECK_TOL:
            carb.log_error(f"[pegasus_speedup] orientation differs from Pegasus's USD read by {diff:.4f} "
                           f"({attitude} vs {usd}): switching back to the original Pegasus code")
            remove()
            return _original["update_state"](self, dt)
        if checks + 1 == CHECK_STEPS:
            carb.log_warn(f"[pegasus_speedup] {self._stage_prefix}: self-check passed ({CHECK_STEPS} steps)")

    s = self._state
    rot_inv = Rotation.from_quat(attitude).inv()
    s.linear_acceleration = (linear_vel - s.linear_velocity) / dt   # before linear_velocity is replaced
    s.position = np.array(pose.p, dtype=float)
    s.attitude = attitude
    s.linear_velocity = linear_vel
    s.linear_body_velocity = rot_inv.apply(linear_vel)
    s.angular_velocity = rot_inv.apply(ang_vel)


_PATCHED = {
    "update_state": update_state,
    "apply_force": apply_force,
    "apply_torque": apply_torque,
    "sim_start_stop": sim_start_stop,
}


def apply():
    """Replace the Pegasus methods. Call before the vehicles are created."""
    if _original:
        return
    for name, fn in _PATCHED.items():
        _original[name] = getattr(_vehicle.Vehicle, name)
        setattr(_vehicle.Vehicle, name, fn)
    carb.log_warn("[pegasus_speedup] active: Pegasus vehicle state and forces without per-step USD reads "
                  "and path lookups (--no_pegasus_patch turns it off)")


def remove():
    """Put the original Pegasus methods back (sim_start_stop stays wrapped on existing drones; harmless)."""
    global _disabled
    _disabled = True
    for name, fn in _original.items():
        if name != "sim_start_stop":
            setattr(_vehicle.Vehicle, name, fn)
