"""Optional ROS 2 Jazzy adapter for Nav2 global planning."""

import math

from .navigation import RoomMap
from .scenarios import ROOM


class Nav2Planner:
    def __init__(self):
        import rclpy
        from floorfetch_control.srv import RefineParking
        from geometry_msgs.msg import PoseStamped
        from nav2_msgs.action import ComputePathToPose
        from nav_msgs.msg import OccupancyGrid
        from rclpy.action import ActionClient
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self.ros, self.action, self.pose_type = rclpy, ComputePathToPose, PoseStamped
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("floorfetch_planner_client", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.client = ActionClient(
            self.node, ComputePathToPose, "/compute_path_to_pose"
        )
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.node.create_publisher(
            OccupancyGrid, "/floorfetch/map", qos
        )
        self.refine_type = RefineParking
        self.refine = self.node.create_client(
            RefineParking, "/floorfetch/refine_parking"
        )
        self.grid = self._map(OccupancyGrid)
        self.publisher.publish(self.grid)
        self.guard = RoomMap()

    def _map(self, grid_type):
        grid = grid_type()
        room = RoomMap(tracking_margin=0.04 + ROOM["resolution_m"] / math.sqrt(2))
        low_x, low_y, high_x, high_y = ROOM["bounds_m"]
        res = ROOM["resolution_m"]
        width, height = (
            math.ceil((high_x - low_x) / res),
            math.ceil((high_y - low_y) / res),
        )
        grid.header.frame_id = "map"
        grid.header.stamp = self.node.get_clock().now().to_msg()
        grid.info.resolution, grid.info.width, grid.info.height = res, width, height
        grid.info.origin.position.x, grid.info.origin.position.y = low_x, low_y
        grid.info.origin.orientation.w = 1.0
        grid.data = [
            0 if room.free((low_x + (i + 0.5) * res, low_y + (j + 0.5) * res)) else 100
            for j in range(height)
            for i in range(width)
        ]
        return grid

    def _pose(self, xy):
        pose = self.pose_type()
        pose.header.frame_id = "map"
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = map(float, xy)
        pose.pose.orientation.w = 1.0
        return pose

    def _wait(self, future, timeout=8.0):
        self.executor.spin_until_future_complete(future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError("Timed out waiting for the Nav2 planner")
        return future.result()

    def parking_goal(self, pose, observation, reach):
        if not self.refine.wait_for_service(timeout_sec=5):
            raise RuntimeError("The C++ final-approach service is unavailable")
        req = self.refine_type.Request()
        req.base_pose = self._pose(pose[:2])
        req.base_pose.pose.orientation.z = math.sin(pose[2] / 2)
        req.base_pose.pose.orientation.w = math.cos(pose[2] / 2)
        req.target_in_base.header.frame_id = "base_link"
        req.target_in_base.header.stamp = req.base_pose.header.stamp
        req.target_in_base.point.x, req.target_in_base.point.y = map(float, observation)
        req.gripper_reach_m = reach
        result = self._wait(self.refine.call_async(req))
        if result.accepted:
            pos = result.parking_pose.pose.position
            return pos.x, pos.y, pose[2]
        return None

    def plan(self, start, goal):
        from action_msgs.msg import GoalStatus

        if not self.client.wait_for_server(timeout_sec=6):
            raise RuntimeError("Start the FloorFetch Nav2 planner launch file")
        request = self.action.Goal()
        request.start, request.goal = self._pose(start), self._pose(goal)
        request.use_start, request.planner_id = True, "GridBased"
        handle = self._wait(self.client.send_goal_async(request))
        if not handle.accepted:
            raise RuntimeError("Nav2 planner is not active")
        response = self._wait(handle.get_result_async())
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code:
            raise ValueError(f"Nav2 could not plan ({response.result.error_code})")
        points = [
            (p.pose.position.x, p.pose.position.y) for p in response.result.path.poses
        ]
        if not points:
            raise ValueError("Empty Nav2 path")
        # Keep exact task endpoints. Remove redundant collinear waypoints only
        # when the direct motion has adequate swept-body clearance.
        raw = [tuple(start), *points, tuple(goal)]
        result, i = [], 0
        while i < len(raw) - 1:
            j = len(raw) - 1
            while j > i and not self.guard.clear(raw[i], raw[j]):
                j -= 1
            if j == i:
                raise ValueError("Nav2 path crosses the controller clearance boundary")
            result.append(raw[j])
            i = j
        return result

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.client.destroy()
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.shutdown()
