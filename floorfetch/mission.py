"""Stage transitions and paired grasp policies."""

import math

from .control import Controller
from .navigation import RoomMap
from .scenarios import OBJECTS, POLICIES, ROOM
from .simulator import World


class MissionFailure(Exception):
    pass


def travel(world, controller, planner, guard, target):
    try:
        points = planner.plan(world.pose[:2], target[:2])
    except ValueError as exc:
        raise MissionFailure("no_route") from exc
    missing_contact_ticks = 0
    for i, point in enumerate(points):
        final = i == len(points) - 1
        heading = (
            target[2]
            if final
            else math.atan2(points[i + 1][1] - point[1], points[i + 1][0] - point[0])
        )
        for _ in range(900):
            done, velocity = controller.drive(
                world.pose, (*point, heading), 0.003 if final else 0.007
            )
            if done:
                break
            before = world.pose[:2].copy()
            world.tick(velocity)
            if not guard.clear(before, world.pose[:2]) or world.cabinet_contact:
                raise MissionFailure("obstruction")
            if world.stage == "carry":
                missing_contact_ticks = (
                    0 if world.holding() else missing_contact_ticks + 1
                )
                if missing_contact_ticks >= 3:
                    raise MissionFailure("lost_in_transit")
        else:
            raise MissionFailure("motion_timeout")


def run_trial(case, policy, planner=None):
    if policy not in POLICIES:
        raise ValueError("Unknown policy")
    world, controller, guard = World(case), Controller(), RoomMap(tracking_margin=0)
    approach = getattr(planner, "parking_goal", controller.parking_goal)
    planner = planner or RoomMap()
    height = OBJECTS[case.object_name][2]
    reach = ROOM["reach_m"]
    pickup_lift = max(-0.012, height - 0.029)
    reason = "delivered"
    observed = None
    try:
        world.stage = "navigate"
        travel(world, controller, planner, guard, (*case.nominal_xy, 0.0))
        if policy == "depth_corrected":
            world.stage = "observe"
            world.tick()
            observed = world.observe()
            if observed is None:
                raise MissionFailure("target_not_visible")
            goal = approach(world.pose, observed, reach)
            if goal is None:
                raise MissionFailure("outside_correction_range")
            world.stage = "align"
            travel(world, controller, planner, guard, goal)
        world.stage = "grasp"
        world.move_arm(0.54, 0.10, 0, 0.4)
        world.move_arm(pickup_lift, 0.10, 0, 1.3)
        world.move_arm(pickup_lift, 0.10, 0.066, 0.5)
        if not world.holding():
            raise MissionFailure("no_bilateral_grasp")
        world.stage = "lift"
        world.move_arm(0.54, 0.10, 0.066, 1.4)
        if not world.holding():
            raise MissionFailure("lost_on_lift")
        world.stage = "carry"
        tx, ty = ROOM["tray_xy_m"]
        travel(world, controller, planner, guard, (tx + reach, ty, math.pi))
        world.stage = "place"
        drop_lift = ROOM["tray_top_m"] + height - 0.021
        world.move_arm(drop_lift, 0.10, 0.066, 0.6)
        world.move_arm(drop_lift, 0.10, 0, 0.4)
        world.move_arm(0.54, 0, 0, 0.7)
        for _ in range(15):
            world.tick()
        if not world.delivered():
            raise MissionFailure("outside_tray_or_unsettled")
    except MissionFailure as exc:
        reason = str(exc)
    world.log()
    row = {
        "scenario": case.key,
        "scenario_hash": case.digest,
        "object": case.object_name,
        "policy": policy,
        "success": reason == "delivered",
        "outcome": reason,
        "stage": world.stage,
        "time_s": round(world.data.time, 3),
        "path_m": round(world.path_m, 4),
        "observation_base_xy_m": observed,
    }
    return row, world.trace
