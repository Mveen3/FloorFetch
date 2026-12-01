"""MuJoCo world, physical gripper, selected-instance depth sensor and scoring."""

import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .control import ROOT
from .scenarios import OBJECTS, ROOM, SHAPES


def vec(values):
    return " ".join(str(v) for v in values)


def make_world(case):
    tree = ET.parse(ROOT / "models/room.xml")

    def geom(name):
        return tree.find(f".//geom[@name='{name}']")

    a, b, h, mass = OBJECTS[case.object_name]
    item = tree.find(".//body[@name='item']")
    item.set("pos", vec([*case.target_xy, h + 0.001]))
    item.set("euler", vec([0, 0, case.yaw]))
    geom("item_shape").set("type", SHAPES[case.object_name])
    geom("item_shape").set("size", vec([a, b, h]))
    geom("item_shape").set("mass", str(mass))
    x, y, w, d = ROOM["obstacle_xywh_m"]
    geom("cabinet").set("pos", vec([x, y, 0.36]))
    geom("cabinet").set("size", vec([w / 2, d / 2, 0.36]))
    geom("tray").set("pos", vec([*ROOM["tray_xy_m"], ROOM["tray_top_m"] - 0.012]))
    geom("tray").set("size", vec([*ROOM["tray_half_size_m"], 0.012]))
    for dx in (-1, 1):
        for dy in (-1, 1):
            tx, ty = ROOM["tray_xy_m"]
            sx, sy = ROOM["tray_half_size_m"]
            z = (ROOM["tray_top_m"] - 0.024) / 2
            ET.SubElement(
                tree.find("worldbody"),
                "geom",
                type="box",
                pos=vec([tx + dx * (sx - 0.022), ty + dy * (sy - 0.022), z]),
                size=vec([0.012, 0.012, z]),
                rgba=".28 .39 .36 1",
            )
    tree.find("option").set("timestep", str(ROOM["physics_period_s"]))
    for part in tree.find(".//body[@name='base']").iter("geom"):
        if part.get("contype") == "0":
            continue
        part.set("contype", "2")
        part.set("conaffinity", "1")
    return mujoco.MjModel.from_xml_string(
        ET.tostring(tree.getroot(), encoding="unicode")
    )


class World:
    def __init__(self, case):
        self.model = make_world(case)
        self.data = mujoco.MjData(self.model)
        self.pose = np.array(ROOM["start_pose"], dtype=float)
        self.dt = ROOM["control_period_s"]
        self.substeps = round(self.dt / self.model.opt.timestep)
        self.ids = {
            name: self.model.geom(name).id
            for name in ("item_shape", "tray", "left_pad", "right_pad", "cabinet")
        }
        self.joints = [
            self.model.joint(n).qposadr[0]
            for n in ("lift", "reach", "left_jaw", "right_jaw")
        ]
        self.camera = self.model.camera("wrist_view").id
        self.data.qpos[self.joints] = [0.54, 0, 0, 0]
        self.data.ctrl[:4] = [0.54, 0, 0, 0]
        self.base_joints = [
            self.model.joint(n).qposadr[0] for n in ("base_x", "base_y", "base_yaw")
        ]
        self.data.qpos[self.base_joints] = self.pose
        mujoco.mj_forward(self.model, self.data)
        self.stage = "initialize"
        self.trace = []
        self.ticks = 0
        self.path_m = 0.0
        self.velocity = np.zeros(2)
        self.cabinet_contact = False
        self.log()

    def contacts(self):
        pairs = set()
        for contact in self.data.contact:
            if contact.dist <= 0.0005:
                pairs.add(frozenset((int(contact.geom1), int(contact.geom2))))
        return pairs

    def touches(self, a, b):
        return frozenset((self.ids[a], self.ids[b])) in self.contacts()

    def holding(self):
        return all(self.touches(pad, "item_shape") for pad in ("left_pad", "right_pad"))

    def tick(self, velocity=(0.0, 0.0)):
        self.velocity += np.clip(
            np.subtract(velocity, self.velocity),
            [-0.8 * self.dt, -3.2 * self.dt],
            [0.8 * self.dt, 3.2 * self.dt],
        )
        v, w = self.velocity
        yaw = self.pose[2] + w * self.dt * 0.5
        self.data.ctrl[4:] = [v * math.cos(yaw), v * math.sin(yaw), w]
        mujoco.mj_step(self.model, self.data, nstep=self.substeps)
        next_pose = self.data.qpos[self.base_joints]
        self.path_m += math.dist(self.pose[:2], next_pose[:2])
        self.pose = next_pose
        mujoco.mj_forward(self.model, self.data)
        self.ticks += 1
        cabinet = self.ids["cabinet"]
        self.cabinet_contact |= any(cabinet in pair for pair in self.contacts())
        if self.ticks % 5 == 0:
            self.log()

    def log(self):
        # One sample per time even at a stage boundary.
        obs = {
            "t_s": round(float(self.data.time), 6),
            "stage": self.stage,
            "base_pose": self.pose.tolist(),
            "joint_m": self.data.qpos[self.joints].tolist(),
            "command_m": self.data.ctrl[:4].tolist(),
            "item_xyz_m": self.data.geom_xpos[self.ids["item_shape"]].tolist(),
            "item_quat_wxyz": self.data.xquat[self.model.body("item").id].tolist(),
            "bilateral_contact": self.holding(),
        }
        if self.trace and self.trace[-1]["t_s"] == obs["t_s"]:
            self.trace[-1] = obs
        else:
            self.trace.append(obs)

    def move_arm(self, lift, reach, jaw, duration):
        initial = self.data.ctrl[:4].copy()
        final = np.array([lift, reach, jaw, jaw])
        count = max(1, math.ceil(duration / self.dt))
        for i in range(1, count + 1):
            t = i / count
            self.data.ctrl[:4] = initial + (final - initial) * t * t * (3 - 2 * t)
            self.tick()
        for _ in range(5):
            self.tick()

    def observe(self):
        """Sample a pinhole depth image. First intersections implement occlusion."""
        m, d = self.model, self.data
        origin = d.cam_xpos[self.camera]
        rotation = d.cam_xmat[self.camera].reshape(3, 3)
        span = math.tan(math.radians(m.cam_fovy[self.camera]) / 2)
        u, v = np.meshgrid(np.linspace(-span, span, 57), np.linspace(-span, span, 57))
        rays = np.column_stack((u.ravel(), v.ravel(), -np.ones(u.size))) @ rotation.T
        rays /= np.linalg.norm(rays, axis=1)[:, None]
        hits = np.full(u.size, -1, np.int32)
        ranges = np.empty(u.size)
        mujoco.mj_multiRay(
            m, d, origin, rays.ravel(), None, 1, -1, hits, ranges, None, u.size, 1.2
        )
        selected = (hits == self.ids["item_shape"]) & (ranges > 0)
        if selected.sum() < 5:
            return None
        points = origin + ranges[selected, None] * rays[selected]
        # A bounding-box midpoint on the visible surface tolerates uneven sampling.
        xy = (points[:, :2].max(axis=0) + points[:, :2].min(axis=0)) / 2 - self.pose[:2]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return (c * xy[0] + s * xy[1], -s * xy[0] + c * xy[1])

    def delivered(self):
        item = self.ids["item_shape"]
        rotation = self.data.geom_xmat[item].reshape(3, 3)
        sizes = self.model.geom_size[item]
        if self.model.geom_type[item] == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
            extent = np.sqrt((rotation**2) @ (sizes**2))
        else:
            extent = np.abs(rotation) @ sizes
        delta = np.abs(self.data.geom_xpos[item, :2] - ROOM["tray_xy_m"])
        contained = np.all(delta + extent[:2] <= ROOM["tray_half_size_m"])
        free_joint = self.model.body("item").dofadr[0]
        velocity = self.data.qvel[free_joint : free_joint + 6]
        settled = (
            np.linalg.norm(velocity[:3]) < 0.015 and np.linalg.norm(velocity[3:]) < 0.1
        )
        return bool(
            contained
            and settled
            and self.touches("tray", "item_shape")
            and not any(
                self.touches(p, "item_shape") for p in ("left_pad", "right_pad")
            )
        )
