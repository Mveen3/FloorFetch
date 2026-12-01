"""Atomic episode releases with checksums and independent snapshot validation."""

import gzip
import hashlib
import json
import math
import os
import platform
from collections import Counter
from dataclasses import asdict
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

from .control import ROOT
from .mission import run_trial
from .scenarios import OBJECTS, POLICIES, ROOM, SHAPES, scenario

SCHEMA = 1
UNITS = {"length": "m", "angle": "rad", "time": "s", "mass": "kg"}
FILES = ("scenarios.json", "episodes.json", "traces.jsonl.gz", "summary.json")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def store_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def summarize(rows):
    groups, pairs = {}, {}
    for row in rows:
        pairs.setdefault(row["scenario"], {})[row["policy"]] = row
    for policy in POLICIES:
        trials = [r for r in rows if r["policy"] == policy]
        times = [r["time_s"] for r in trials if r["success"]]
        groups[policy] = {
            "deliveries": len(times),
            "attempts": len(trials),
            "median_success_time_s": median(times) if times else None,
            "outcomes": dict(Counter(r["outcome"] for r in trials)),
        }
    changes = Counter()
    deltas = []
    for pair in pairs.values():
        fixed, corrected = (pair[p] for p in POLICIES)
        label = {
            (True, True): "both_delivered",
            (False, False): "both_failed",
            (False, True): "corrected_only",
            (True, False): "fixed_only",
        }
        changes[label[fixed["success"], corrected["success"]]] += 1
        if fixed["success"] and corrected["success"]:
            deltas.append(corrected["time_s"] - fixed["time_s"])
    return {
        "policies": groups,
        "paired_outcomes": dict(changes),
        "median_paired_time_delta_s": round(median(deltas), 3) if deltas else None,
    }


def input_paths(include_ros):
    inputs = [
        "config/room.json",
        "models/room.xml",
        "cpp/controller.cpp",
        "cpp/controller.hpp",
    ]
    inputs += [
        str(p.relative_to(ROOT)) for p in sorted((ROOT / "floorfetch").glob("*.py"))
    ]
    if include_ros:
        inputs += [
            str(p.relative_to(ROOT))
            for p in sorted((ROOT / "ros2").rglob("*"))
            if p.is_file() and "__pycache__" not in p.parts
        ]
    return inputs


def benchmark(output, placements, seed=42, planner=None):
    if placements < 1 or seed < 0:
        raise ValueError("Use positive placements and a nonnegative seed")
    output = Path(output)
    if output.exists():
        raise FileExistsError(f"Choose a new output directory: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        folder = Path(tmp) / "snapshot"
        folder.mkdir()
        cases, rows = [], []
        with (
            (folder / "traces.jsonl.gz").open("wb") as raw,
            gzip.GzipFile(filename="", mode="wb", fileobj=raw, mtime=0) as stream,
        ):
            for name in OBJECTS:
                for i in range(placements):
                    case = scenario(name, i, seed)
                    cases.append({"id": case.key, "hash": case.digest, **asdict(case)})
                    for policy in POLICIES:
                        row, trace = run_trial(case, policy, planner)
                        rows.append(row)
                        record = {
                            "scenario": case.key,
                            "policy": policy,
                            "samples": trace,
                        }
                        stream.write(
                            (json.dumps(record, allow_nan=False) + "\n").encode()
                        )
        store_json(folder / "scenarios.json", cases)
        store_json(folder / "episodes.json", rows)
        store_json(folder / "summary.json", summarize(rows))
        inputs = input_paths(bool(planner))
        store_json(
            folder / "manifest.json",
            {
                "schema_version": SCHEMA,
                "source": "simulation",
                "mujoco": mujoco.__version__,
                "python": platform.python_version(),
                "numpy": np.__version__,
                "units": UNITS,
                "frames": ["map", "base_link", "wrist_view"],
                "seed": seed,
                "placements_per_object": placements,
                "room": ROOM,
                "objects_half_extents_m_and_mass_kg": OBJECTS,
                "object_geom_types": SHAPES,
                "planner": type(planner).__name__ if planner else "RoomMap",
                "input_sha256": {f: digest(ROOT / f) for f in inputs},
                "files_sha256": {f: digest(folder / f) for f in FILES},
            },
        )
        validate(folder)
        os.rename(folder, output)
    return summarize(rows)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def validate(folder, check_source=False):
    folder = Path(folder)
    load = lambda f: json.loads((folder / f).read_text())
    manifest = load("manifest.json")
    require(
        manifest["schema_version"] == SCHEMA
        and manifest["units"] == UNITS
        and manifest["source"] == "simulation",
        "Unknown schema, units, or source",
    )
    if check_source:
        inputs = input_paths(manifest["planner"] == "Nav2Planner")
        expected_hashes = {name: digest(ROOT / name) for name in inputs}
        require(
            manifest["input_sha256"] == expected_hashes,
            "Source or configuration differs from release",
        )
    require(set(manifest["files_sha256"]) == set(FILES), "Incomplete snapshot")
    for name in FILES:
        require(
            digest(folder / name) == manifest["files_sha256"][name],
            f"Checksum mismatch: {name}",
        )
    cases, rows = load("scenarios.json"), load("episodes.json")
    expected = [
        scenario(n, i, manifest["seed"])
        for n in OBJECTS
        for i in range(manifest["placements_per_object"])
    ]
    require(bool(expected) and len(expected) == len(cases), "Unexpected scenario count")
    by_case = {}
    for case, record in zip(expected, cases):
        canonical = json.loads(json.dumps(asdict(case)))
        require(
            record == {"id": case.key, "hash": case.digest, **canonical},
            "Scenario mismatch",
        )
        by_case[case.key] = case
    pairs = {(k, p) for k in by_case for p in POLICIES}
    indexed = {(r["scenario"], r["policy"]): r for r in rows}
    require(
        set(indexed) == pairs and len(rows) == len(pairs),
        "Incomplete or duplicate pairs",
    )
    for (k, _), r in indexed.items():
        require(
            r["object"] == by_case[k].object_name
            and r["scenario_hash"] == by_case[k].digest,
            "Episode provenance mismatch",
        )
        require(
            r["success"] is (r["outcome"] == "delivered")
            and math.isfinite(r["time_s"])
            and r["time_s"] > 0
            and math.isfinite(r["path_m"])
            and r["path_m"] >= 0,
            "Invalid episode outcome",
        )
    seen = set()
    with gzip.open(folder / "traces.jsonl.gz", "rt") as stream:
        for line in stream:
            tr = json.loads(line)
            key = tr["scenario"], tr["policy"]
            require(key in indexed and key not in seen, "Unexpected trace")
            seen.add(key)
            samples = tr["samples"]
            require(bool(samples) and samples[0]["t_s"] == 0, "Missing initial sample")
            previous = -1
            for s in samples:
                require(
                    math.isfinite(s["t_s"])
                    and s["t_s"] > previous
                    and (previous < 0 or s["t_s"] - previous <= 0.201),
                    "Invalid sampling interval",
                )
                for field, width in (
                    ("base_pose", 3),
                    ("joint_m", 4),
                    ("command_m", 4),
                    ("item_xyz_m", 3),
                    ("item_quat_wxyz", 4),
                ):
                    require(
                        len(s[field]) == width and all(map(math.isfinite, s[field])),
                        "Invalid telemetry",
                    )
                previous = s["t_s"]
            require(
                abs(previous - indexed[key]["time_s"]) < 0.001
                and samples[-1]["stage"] == indexed[key]["stage"],
                "Incomplete trace",
            )
    require(
        seen == pairs and load("summary.json") == summarize(rows),
        "Inconsistent release",
    )
    return len(rows)
