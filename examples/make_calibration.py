"""Generate a known-parameter fixture for testing the identification pipeline."""

from pathlib import Path

import numpy as np

from floorfetch.calibration import LiftExperiment

if __name__ == "__main__":
    folder = Path(__file__).with_name("calibration")
    folder.mkdir(exist_ok=True)
    rng = np.random.default_rng(17)
    experiment = LiftExperiment()
    for name, sequence in (
        ("train", [0.24, 0.27, 0.19, 0.25, 0.21]),
        ("held_out", [0.24, 0.205, 0.28, 0.235]),
    ):
        command = np.repeat(sequence, 10)
        log = np.column_stack((np.arange(len(command)) * 0.02, command, command.copy()))
        measured = experiment.replay(log, 26.0)
        noise = rng.normal(0, 0.00015, len(log))
        noise[0] = 0
        log[:, 2] = measured + noise
        np.savetxt(
            folder / f"{name}.csv",
            log,
            delimiter=",",
            fmt="%.8f",
            header="t_s,command_m,position_m",
            comments="",
        )
