"""Deterministic paired trial fixtures, in SI units."""

import json
import math
from dataclasses import asdict, dataclass
from hashlib import sha256

import numpy as np

from .control import ROOT

ROOM = json.loads((ROOT / "config/room.json").read_text())
# Half-length, half-width, half-height in metres, mass in kilograms.
OBJECTS = {
    "remote": (0.056, 0.022, 0.015, 0.085),
    "carton": (0.040, 0.031, 0.035, 0.075),
    "pencil_case": (0.066, 0.025, 0.023, 0.100),
}
SHAPES = {"remote": "box", "carton": "box", "pencil_case": "ellipsoid"}
POLICIES = ("fixed", "depth_corrected")


@dataclass(frozen=True)
class Scenario:
    object_name: str
    index: int
    seed: int
    nominal_xy: tuple
    target_xy: tuple
    yaw: float

    @property
    def key(self):
        return f"{self.seed}-{self.object_name}-{self.index:03d}"

    @property
    def digest(self):
        return sha256(json.dumps(asdict(self), sort_keys=True).encode()).hexdigest()


def scenario(name, index, seed):
    family = list(OBJECTS).index(name)
    rng = np.random.default_rng(np.random.SeedSequence([seed, family, index]))
    nominal = rng.uniform([0.90, 0.24], [1.13, 0.52])
    # Stratify near, medium, and large radial target uncertainty.
    lo, hi = [(0.002, 0.012), (0.028, 0.052), (0.060, 0.095)][(family + index) % 3]
    radius, theta = rng.uniform(lo, hi), rng.uniform(-math.pi, math.pi)
    actual = nominal + [
        ROOM["reach_m"] + radius * math.cos(theta),
        radius * math.sin(theta),
    ]
    return Scenario(
        name, index, seed, tuple(nominal), tuple(actual), rng.uniform(-0.24, 0.24)
    )
