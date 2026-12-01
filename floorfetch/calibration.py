"""Estimate lift damping in the MJCF model from timestamped position logs."""

import csv
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import minimize_scalar

from .scenarios import ROOM, scenario
from .simulator import make_world


def read_log(path):
    with Path(path).open() as f:
        rows = list(csv.DictReader(f))
    cols = ("t_s", "command_m", "position_m")
    data = np.array([[float(r[k]) for k in cols] for r in rows])
    if len(rows) < 5 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(
            "Expected at least five finite samples with increasing timestamps"
        )
    if np.ptp(data[:, 1]) < 0.001 or np.any(
        (data[:, 1] < -0.012) | (data[:, 1] > 0.61)
    ):
        raise ValueError("Expected varied commands within lift travel limits")
    return data


class LiftExperiment:
    def __init__(self):
        self.model = make_world(scenario("remote", 0, 0))
        self.dof = self.model.joint("lift").dofadr[0]
        self.joint = self.model.joint("lift").qposadr[0]
        self.nominal = float(self.model.dof_damping[self.dof])

    def replay(self, log, damping):
        m = self.model
        m.dof_damping[self.dof] = damping
        d = mujoco.MjData(m)
        for name, position in zip(("base_x", "base_y", "base_yaw"), ROOM["start_pose"]):
            d.qpos[m.joint(name).qposadr[0]] = position
        d.qpos[self.joint] = log[0, 2]
        # Align irregular measurements to physics ticks, rounding absolute
        # timestamps so resampling error cannot accumulate across the trace.
        ticks = np.rint((log[:, 0] - log[0, 0]) / m.opt.timestep).astype(int)
        if np.any(np.diff(ticks) < 1):
            raise ValueError(
                "Sampling interval is shorter than the simulation timestep"
            )
        positions = [d.qpos[self.joint]]
        for nstep, cmd in zip(np.diff(ticks), log[:-1, 1]):
            d.ctrl[0] = cmd
            mujoco.mj_step(m, d, nstep=int(nstep))
            positions.append(d.qpos[self.joint])
        return np.asarray(positions)


def identify(train_path, test_path, source):
    train, test = read_log(train_path), read_log(test_path)
    if np.array_equal(train, test):
        raise ValueError("Use distinct calibration and held-out sequences")
    experiment = LiftExperiment()

    def rmse(log, damping):
        error = experiment.replay(log, damping) - log[:, 2]
        return float(np.sqrt(np.mean(error**2)))

    fit = minimize_scalar(
        lambda value: rmse(train, value), bounds=(1, 70), method="bounded"
    )
    return {
        "source": source,
        "parameter": "lift_joint_damping_N_s_per_m",
        "fitted": float(fit.x),
        "nominal": experiment.nominal,
        "train_rmse_m": rmse(train, fit.x),
        "held_out_rmse_m": rmse(test, fit.x),
        "nominal_held_out_rmse_m": rmse(test, experiment.nominal),
    }
