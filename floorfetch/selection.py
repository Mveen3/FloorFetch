"""A pinhole room camera for interactive or scripted selection of one object."""

import math
from dataclasses import replace

import mujoco
import numpy as np

from .scenarios import ROOM


def camera_ray(world, u, v, width, height):
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError("Pixel is outside the image")
    cam = world.model.camera("room_view").id
    origin = world.data.cam_xpos[cam].copy()
    focal = height / (2 * math.tan(math.radians(world.model.cam_fovy[cam]) / 2))
    direction = np.array(
        [(u + 0.5 - width / 2) / focal, (height / 2 - v - 0.5) / focal, -1.0]
    )
    direction = world.data.cam_xmat[cam].reshape(3, 3) @ direction
    return origin, direction / np.linalg.norm(direction)


def select(world, case, u, v, width=640, height=480):
    origin, ray = camera_ray(world, u, v, width, height)
    hit = np.array([-1], np.int32)
    distance = mujoco.mj_ray(world.model, world.data, origin, ray, None, 1, -1, hit)
    if distance < 0 or hit[0] != world.ids["item_shape"]:
        raise ValueError("Select a visible pixel on the orange object")
    point = origin + ray * distance
    nominal = (float(point[0] - ROOM["reach_m"]), float(point[1]))
    return replace(case, nominal_xy=nominal)


def demo(name, policy, pixel=None, image_path=None):
    from .mission import run_trial
    from .scenarios import scenario
    from .simulator import World

    case = scenario(name, 0, 42)
    world = World(case)
    if pixel is None or image_path:
        import matplotlib.pyplot as plt

        with mujoco.Renderer(world.model, height=480, width=640) as renderer:
            renderer.update_scene(world.data, camera="room_view")
            rgb = renderer.render()
        if image_path:
            plt.imsave(image_path, rgb)
        if pixel is None:
            fig, ax = plt.subplots()
            ax.imshow(rgb)
            ax.set_title("Select the orange object for retrieval")
            points = plt.ginput(1, timeout=0)
            plt.close(fig)
            if not points:
                raise ValueError("Selection cancelled")
            pixel = tuple(round(v) for v in points[0])
    selected = select(world, case, *pixel)
    row, _ = run_trial(selected, policy)
    return row
