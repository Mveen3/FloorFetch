"""Typed Python boundary for the C++17 base controller."""

import ctypes as ct
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


class Controller:
    def __init__(self):
        library = ROOT / "build/libfloorfetch.so"
        if not library.exists():
            raise RuntimeError("Run make build in the project directory first.")
        self.lib = ct.CDLL(str(library))
        for name, arity in (("drive", 7), ("parking_goal", 6)):
            fn = getattr(self.lib, name)
            fn.argtypes = [ct.c_double] * arity + [ct.POINTER(ct.c_double)]
            fn.restype = ct.c_int

    def drive(self, pose, goal, tolerance):
        cmd = (ct.c_double * 2)()
        status = self.lib.drive(*pose, *goal, tolerance, cmd)
        if status < 0:
            raise ValueError("Invalid drive input")
        return bool(status), tuple(cmd)

    def parking_goal(self, pose, observation, reach):
        goal = (ct.c_double * 2)()
        if self.lib.parking_goal(*pose, *observation, reach, goal):
            return np.array([*goal, pose[2]])
        return None
