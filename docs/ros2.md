# ROS 2 and Nav2 integration

The optional Jazzy backend replaces the global planner and transports the final-approach request over ROS 2. MuJoCo, the experiment protocol, and the base-velocity and arm control loop remain in the benchmark process. The standalone path exercises the underlying C++ algorithm. A separate launch test exercises middleware discovery, service rejection, and obstacle routing.

## Runtime interfaces

| Interface | Message or service | Contract |
| --- | --- | --- |
| `/floorfetch/map` | `nav_msgs/msg/OccupancyGrid` | Latched known-room map with pre-inflated obstacles and a tracking margin |
| `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` | Explicit start and goal in `map`. NavFn searches the costmap. Returned segments undergo a clearance check |
| `/floorfetch/refine_parking` | `floorfetch_control/srv/RefineParking` | Planar base pose in `map`, target point in `base_link`, and gripper reach in metres. Returns an accepted parking pose or a diagnostic |

The client sends a synchronized observation and base pose with a ROS-clock acquisition stamp. The server rejects observations over 1 s old, timestamps more than 50 ms apart, invalid frames, invalid planar quaternions, and corrections over 0.20 m. Experiment logs use MuJoCo time. The planner-only deployment receives explicit poses from the simulation and uses the map frame for its costmap reference. [Nav2 action definition](https://api.nav2.org/actions/jazzy/computepathtopose.html)

## Build and run

Use a ROS 2 Jazzy installation with Nav2 planner, NavFn, lifecycle manager, launch testing, colcon, and ROS interface generation. The Python environment needs to match the ROS Python ABI. The workflow targets Ubuntu 24.04 and Python 3.12. Keep the repository together so the ROS build can compile the shared C++ controller.

```bash
conda activate ml
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="${PYTHONPATH}:/usr/lib/python3/dist-packages"
colcon build --base-paths ros2/floorfetch_control --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
launch_test ros2/check_planner.py
```

To benchmark the integration interactively, launch the servers in one terminal.

```bash
ros2 launch ./ros2/planner.launch.py
```

In a second terminal, activate the same environment, source both the Jazzy installation and the workspace overlay, and run the benchmark.

```bash
make build
python -m floorfetch benchmark --planner nav2 --placements 1 --output runs/nav2-pilot
```

The local pilot used the standalone planner. The repository includes the build and launch test for verification on a Jazzy runner. [Verification workflow](../.github/workflows/verify.yml)
