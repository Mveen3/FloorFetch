import json

import pytest

from floorfetch.calibration import identify
from floorfetch.control import ROOT
from floorfetch.dataset import benchmark, digest, store_json, summarize, validate
from floorfetch.scenarios import POLICIES


def test_pair_time_uses_only_jointly_successful_trials():
    rows = []
    for name, outcomes, times in [
        ("a", (True, True), (10, 12)),
        ("b", (False, True), (3, 50)),
    ]:
        for p, ok, t in zip(POLICIES, outcomes, times):
            rows.append(
                {
                    "scenario": name,
                    "policy": p,
                    "success": ok,
                    "time_s": t,
                    "outcome": "delivered" if ok else "miss",
                }
            )
    assert summarize(rows)["median_paired_time_delta_s"] == 2


def test_synthetic_identification_and_independent_holdout():
    folder = ROOT / "examples/calibration"
    r = identify(folder / "train.csv", folder / "held_out.csv", "synthetic")
    assert abs(r["fitted"] - 26) < 1
    assert r["held_out_rmse_m"] < r["nominal_held_out_rmse_m"]
    with pytest.raises(ValueError, match="distinct"):
        identify(folder / "train.csv", folder / "train.csv", "synthetic")


def test_pilot_release_detects_corruption_and_missing_pairs(tmp_path):
    folder = tmp_path / "run"
    benchmark(folder, 1)
    assert validate(folder) == 6
    with pytest.raises(FileExistsError):
        benchmark(folder, 1)
    episodes = folder / "episodes.json"
    store_json(episodes, json.loads(episodes.read_text())[:-1])
    with pytest.raises(ValueError, match="Checksum"):
        validate(folder)
    manifest = json.loads((folder / "manifest.json").read_text())
    manifest["files_sha256"][episodes.name] = digest(episodes)
    store_json(folder / "manifest.json", manifest)
    with pytest.raises(ValueError, match="pairs"):
        validate(folder)


def test_interruption_does_not_publish_a_partial_release(tmp_path, monkeypatch):
    from floorfetch import dataset

    def interrupted(*_):
        raise RuntimeError("Simulated interruption")

    monkeypatch.setattr(dataset, "run_trial", interrupted)
    with pytest.raises(RuntimeError, match="interruption"):
        benchmark(tmp_path / "release", 1)
    assert list(tmp_path.iterdir()) == []
