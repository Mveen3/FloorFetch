"""launch_test ros2/check_planner.py on ROS 2 Jazzy with Nav2 installed."""

import importlib.util
import sys
import time
import unittest
from pathlib import Path

import launch_testing.actions

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from floorfetch.navigation import RoomMap
from floorfetch.ros_bridge import Nav2Planner


def generate_test_description():
    spec = importlib.util.spec_from_file_location(
        "planner_launch", ROOT / "ros2/planner.launch.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    launch = mod.generate_launch_description()
    launch.add_action(launch_testing.actions.ReadyToTest())
    return launch


class TestPlanner(unittest.TestCase):
    def test_route_around_cabinet(self):
        from lifecycle_msgs.srv import GetState

        with Nav2Planner() as planner:
            lifecycle = planner.node.create_client(
                GetState, "/planner_server/get_state"
            )
            self.assertTrue(lifecycle.wait_for_service(timeout_sec=8))
            deadline = time.monotonic() + 18
            while time.monotonic() < deadline:
                if (
                    planner._wait(
                        lifecycle.call_async(GetState.Request())
                    ).current_state.label
                    == "active"
                ):
                    break
                time.sleep(0.2)
            else:
                self.fail("Planner did not activate")
            refined = planner.parking_goal((1.0, 0.0, 0.0), (0.40, 0.03), 0.38)
            self.assertAlmostEqual(refined[0], 1.02)
            self.assertAlmostEqual(refined[1], 0.03)
            self.assertIsNone(planner.parking_goal((1.0, 0.0, 0.0), (0.82, 0.0), 0.38))
            start, goal = (-1.12, -0.58), (1.04, 0.43)
            route = planner.plan(start, goal)
            self.assertGreaterEqual(len(route), 2)
            self.assertEqual(route[-1], goal)
            guard = RoomMap(tracking_margin=0)
            self.assertTrue(
                all(guard.clear(a, b) for a, b in zip([start] + route, route))
            )
