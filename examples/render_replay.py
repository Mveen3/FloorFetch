"""Render a compact two-camera GIF from a validated release with EGL or desktop GL."""

import argparse
import gzip
import json
import math
from pathlib import Path

import mujoco
from PIL import Image, ImageDraw, ImageFont

from floorfetch.dataset import validate
from floorfetch.scenarios import scenario
from floorfetch.simulator import World


def camera(at, distance, azimuth, elevation):
    cam = mujoco.MjvCamera()
    cam.lookat[:] = at
    cam.distance, cam.azimuth, cam.elevation = distance, azimuth, elevation
    return cam


def font(size):
    try:
        return ImageFont.truetype("DejaVuSans.ttf", size)
    except OSError:
        return ImageFont.load_default()


def render(folder, output, case_id, policy):
    validate(folder)
    output.parent.mkdir(parents=True, exist_ok=True)
    cases = json.loads((folder / "scenarios.json").read_text())
    record = next(c for c in cases if c["id"] == case_id)
    world = World(scenario(record["object_name"], record["index"], record["seed"]))
    with gzip.open(folder / "traces.jsonl.gz", "rt") as stream:
        trace = next(
            r["samples"]
            for line in stream
            if (r := json.loads(line))["scenario"] == case_id and r["policy"] == policy
        )
    # Uniform temporal stride. Preserve the final settled state.
    frames = []
    indices = sorted({*range(0, len(trace), 3), len(trace) - 1})
    item_q = world.model.joint(world.model.body("item").jntadr[0]).qposadr[0]
    wide = camera([-0.05, -0.05, 0.10], 4.0, 90, -60)
    big, small = font(16), font(13)
    with mujoco.Renderer(world.model, height=224, width=336) as renderer:
        for i in indices:
            s = trace[i]
            d = world.data
            d.qpos[world.base_joints] = s["base_pose"]
            d.qpos[world.joints] = s["joint_m"]
            d.qpos[item_q : item_q + 7] = [*s["item_xyz_m"], *s["item_quat_wxyz"]]
            mujoco.mj_forward(world.model, d)
            x, y, yaw = s["base_pose"]
            close = camera(
                [x + 0.27 * math.cos(yaw), y + 0.27 * math.sin(yaw), 0.29],
                1.15,
                math.degrees(yaw) + 70,
                -21,
            )
            canvas = Image.new("RGB", (672, 278), (20, 33, 40))
            for left, view in [(0, wide), (336, close)]:
                renderer.update_scene(d, camera=view)
                canvas.paste(Image.fromarray(renderer.render()), (left, 30))
            draw = ImageDraw.Draw(canvas)
            draw.text((10, 5), "FloorFetch   /   Room view", font=big, fill="white")
            draw.text((345, 5), "Gripper view", font=big, fill="white")
            draw.text(
                (10, 257),
                f"{record['object_name'].replace('_', ' ')}  |  {policy.replace('_', ' ')}"
                f"  |  {s['stage']}  |  {s['t_s']:.1f} s simulation time",
                font=small,
                fill="white",
            )
            frames.append(canvas)
    frames[0].save(
        output,
        save_all=True,
        append_images=frames[1:],
        loop=0,
        duration=[110] * (len(frames) - 1) + [900],
        optimize=False,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("release", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--case", default="42-remote-000")
    p.add_argument("--policy", default="depth_corrected")
    a = p.parse_args()
    render(a.release, a.output, a.case, a.policy)
