# FloorFetch

FloorFetch is an assistive mobile-manipulation simulator. Select a dropped object in a room-camera image and a wheeled robot drives around a cabinet, grasps the object from the floor, and delivers it to a raised tray. Object retrieval is a documented priority for people with limited reach. This project evaluates the robot in a controlled simulation. [Georgia Tech object-retrieval study](https://arxiv.org/abs/0902.2186)

![MuJoCo replay of the robot retrieving a remote and placing it on the return tray. The two views show the room and the gripper.](docs/retrieval.gif)

## What the experiment found

A fresh depth observation at the pickup point changed the outcome of **two of six matched scenarios**. The fixed approach completed **2/6 deliveries**. The depth-corrected approach completed **4/6**. Both recovered the remote twice. Only the corrected approach recovered the carton. Both lost sustained contact with the rounded pencil case during transport. On the two pairs where both approaches delivered, correction added a median **3.84 seconds** of simulation time.

This pilot contains 12 episodes, two placements per object, and one room. The counts describe those fixtures. The per-episode results, arm commands, base and object trajectories, and failure labels are included. [Experiment report](docs/experiment.md) · [Pilot snapshot](examples/pilot)

## Run it

Use Linux, a C++17 compiler, GNU Make, and the `ml` Conda environment. The environment specification includes MuJoCo, NumPy, SciPy, GoogleTest, and pytest. From the repository root, install the declared dependencies into the environment and build the controller.

```bash
conda env update -n ml -f environment.yml
conda activate ml
make build
make test
python -m floorfetch validate examples/pilot --check-source
```

Run the small benchmark into a new directory. One placement produces three matched pairs.

```bash
python -m floorfetch benchmark --placements 1 --seed 42 --output runs/first-pilot
```

On a graphical desktop, run the interactive demo and click the orange object. The room-camera ray selects its visible surface. A second camera on the robot supplies the final approach measurement.

```bash
python -m floorfetch demo --object remote
```

For the same scene on a headless machine, the pixel below selects the remote. A fixed seed makes this example repeatable. The benchmark and scripted selection run without a display. Rendering a PNG or GIF uses a working OpenGL backend such as EGL.

```bash
python -m floorfetch demo --object remote --pixel 524 187
MUJOCO_GL=egl python -m examples.render_replay examples/pilot runs/remote.gif
```

## Inside the project

| Area | Implementation |
| --- | --- |
| Mobile navigation and control | Footprint-inflated A*, swept-segment checks, path pruning, a C++17 steering controller, and bounded acceleration |
| Perception | Calibrated pinhole rays, first-hit visibility, masked depth back-projection, and camera-to-base-to-map transforms |
| Manipulation | MuJoCo lift and reach joints, parallel jaws, bilateral grasp detection, contact-based transport monitoring, and a settled-object delivery check |
| Robotics data | Seeded matched scenarios, timestamped telemetry, explicit units and frames, atomic snapshot publication, SHA-256 checksums, and independent validation |
| System identification | Fit lift damping against a command-and-position log, then evaluate a different trajectory. Synthetic calibration data and results are included |
| ROS 2 integration | An optional Jazzy Nav2 global planner and a C++ final-approach service that checks coordinate frames and measurement timestamps |

The verified benchmark uses the standalone planner and the same C++ approach algorithm used by the ROS service. The project includes a ROS launch test and a GitHub Actions job for the middleware path. Local verification covered MuJoCo, the native controller, calibration, data validation, and rendering. Physical trials and a live ROS 2 run remain open. [Technical architecture](docs/architecture.md) · [ROS 2 integration](docs/ros2.md)

## Calibration example

The included logs simulate a lift with an injected damping coefficient of 26 N·s/m. The fit recovered **25.94 N·s/m**. On the held-out command sequence, position RMSE changed from **6.34 mm** with the nominal model to **0.154 mm** with the fitted model. The fixture tests the estimation method under a known parameter change. [Input logs and measured fit](examples/calibration)

```bash
python -m floorfetch calibrate examples/calibration/train.csv examples/calibration/held_out.csv --source synthetic
```
