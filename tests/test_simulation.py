import math
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from floorfetch.mission import run_trial
from floorfetch.scenarios import ROOM, scenario
from floorfetch.selection import select
from floorfetch.simulator import World


def test_depth_uses_visibility_and_returns_base_frame_coordinates():
    c = scenario("carton", 0, 42)
    w = World(c)
    assert w.observe() is None
    # Rotate the base 90 degrees with the target in the sensor field.
    x, y = c.target_xy
    w.pose = np.array([x + 0.029, y - 0.39, math.pi / 2])
    w.data.qpos[w.base_joints] = w.pose
    mujoco.mj_forward(w.model, w.data)
    np.testing.assert_allclose(w.observe(), [0.39, 0.029], atol=0.012)


def test_camera_click_accepts_object_and_rejects_background():
    c = scenario("remote", 0, 42)
    w = World(c)
    selected = select(w, c, 524, 187)
    assert abs(selected.nominal_xy[0] + ROOM["reach_m"] - c.target_xy[0]) < 0.012
    for pixel in [(2, 2), (-1, 0)]:
        with pytest.raises(ValueError):
            select(w, c, *pixel)


def test_contact_grasp_then_unsupported_release_is_not_scored_as_delivery():
    c = scenario("remote", 0, 42)
    w = World(c)
    assert not w.delivered()
    row, trace = run_trial(c, "depth_corrected")
    assert row["outcome"] == "delivered"
    assert any(s["stage"] == "carry" and s["bilateral_contact"] for s in trace)
    assert not trace[-1]["bilateral_contact"]
    assert trace[-1]["item_xyz_m"][2] > ROOM["tray_top_m"]


def test_fixed_approach_misses_offset_that_depth_corrects():
    c = scenario("remote", 0, 42)
    x, y = c.nominal_xy
    c = replace(c, target_xy=(x + ROOM["reach_m"], y + 0.095))
    assert run_trial(c, "fixed")[0]["outcome"] == "no_bilateral_grasp"
    assert run_trial(c, "depth_corrected")[0]["success"]


def test_missing_target_ends_corrected_trial():
    c = replace(scenario("carton", 0, 42), target_xy=(1.6, 1.1))
    row, _ = run_trial(c, "depth_corrected")
    assert row["outcome"] == "target_not_visible"


@pytest.mark.parametrize("offset, expected", [(0.0, True), (0.135, False)])
def test_release_oracle_checks_whole_object_footprint(offset, expected):
    w = World(scenario("remote", 0, 42))
    free_q = w.model.joint(w.model.body("item").jntadr[0]).qposadr[0]
    tx, ty = ROOM["tray_xy_m"]
    w.data.qpos[free_q : free_q + 7] = [
        tx + offset,
        ty,
        ROOM["tray_top_m"] + 0.016,
        1,
        0,
        0,
        0,
    ]
    mujoco.mj_forward(w.model, w.data)
    for _ in range(12):
        w.tick()
    assert w.touches("tray", "item_shape")
    assert w.delivered() is expected
