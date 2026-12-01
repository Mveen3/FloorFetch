# FloorFetch technical architecture

## Mission and acceptance

A mobile manipulator collects a lightweight item from the floor, carries it around a piece of furniture, and releases it on a raised return tray. A coarse user-selected location is the input. A trial succeeds when the released item rests fully inside the tray footprint, in contact with its surface, after the gripper retracts. Track elapsed simulation time, contacts, and the first failed stage.

The research question is whether a second depth observation at the pickup station can compensate for error in the initial target location. Compare two controllers on identical initial poses, object properties, and room geometry. A successful delivery can require extra travel and time. Report that cost alongside success.

## Components and ownership

| Component | Input | Output and responsibility |
| --- | --- | --- |
| Scenario generator | Object family, placement index, root seed | Immutable target, nominal approach pose, initial bearing, and object orientation for both policies |
| Navigation | Known static map, base pose, requested goal | Collision-checked waypoints on a footprint-inflated grid. A C++17 controller converts pose error to bounded forward and angular speeds. An optional Nav2 planner can supply the global path |
| Observation | Base-mounted downward depth camera, selected object mask | Ray hits back-projected into the base frame. The simulator supplies the mask. Center estimation and the final approach use sensor measurements |
| Final approach | Base-frame observation and nominal gripper offset | C++ computes the corrected parking pose. The base drives to that pose and restores the grasp heading |
| Manipulation | Pickup, carry, and placement targets | Position-controlled lift, reach, and parallel jaws. MuJoCo resolves contact, slip, gravity, and tray support |
| Evaluation | Simulator state, actuator and stage history | Independent delivery oracle, failure labels, timestamped traces, versioned dataset manifest, paired policy summaries |
| Calibration | Timestamped joint commands and measured joint positions | Estimate actuator response on a calibration sequence and score a distinct held-out sequence. Preserve the source of the measurements |

## Trial sequence

```mermaid
flowchart LR
    A[Coarse target] --> B[Plan around furniture]
    B --> C[Park at nominal goal]
    C --> D{Approach policy}
    D -->|Fixed| F[Lower and close jaws]
    D -->|Depth corrected| E[Observe and adjust base pose]
    E --> F
    F --> G[Lift and check retention]
    G --> H[Return to tray]
    H --> I[Release and withdraw]
    I --> J[Score object at rest]
```

The simulation uses a known map and a measured base pose from the simulator. The planar base follows a unicycle velocity model. The lift and gripper are dynamic. Ground-truth object pose is available to scenario setup, diagnostics, and scoring. Both policies receive the same nominal location. Only the corrected policy receives the close-range observation. Missing observations, unreachable waypoints, obstruction, grasp loss, and unsuccessful placement end the trial with a recorded outcome.

## Interfaces and data contract

- The map uses metres, radians, and a right-handed frame with Z up. The base has X forward and Y left. Camera rays use the camera's local negative Z viewing axis.
- A control tick advances the base and a fixed number of MuJoCo substeps. Joint targets are held between updates. The simulator clock is the time base for logs and metrics.
- Scenario identifiers are independent of policy and processing order. Store policy, object parameters, seed, units, configuration identity, and simulator version with each dataset release.
- Keep an episode summary and a decimated trace. Validate timestamps, required fields, units, complete policy pairs, and file hashes before reporting.
- The core runs headless. The ROS 2 boundary provides standard navigation interfaces and a separate integration check. The core also has a standalone planner so a benchmark can be reproduced without a ROS installation.

## Evaluation protocol

1. Unit-test frame transforms, approach bounds, planning clearance, sensor visibility, and dataset invariants.
2. Run a small paired pilot covering a remote, a carton, and a pencil case. Preserve failures. Use the same placements and timing rules for both policies.
3. The larger benchmark uses ten placements per object and two policies. Keep its results separate from smaller verification runs.
4. Report deliveries per attempt, paired wins and losses, failure stage, and median delivery time. Compare policy time on pairs where both policies deliver.
5. Validate calibration on separate trajectories. Identify synthetic calibration data explicitly. Physical validation requires measurements from an actual mechanism.

## Scope and transfer

This design isolates final-approach and grasp errors. A single rigid obstacle, geometric object proxies, clean instance masks, and ideal planar odometry define the experimental conditions. Hardware transfer adds measured camera extrinsics, wheel odometry, actuator limits, real segmentation, and measured grasp friction. A tray is a repeatable delivery fixture. Usability by a person and performance in occupied homes require their own evaluation.

## Implementation details

The standalone planner inflates the cabinet by a 0.48 m swept-body radius and a 0.04 m tracking allowance. It searches an eight-connected grid at 0.08 m resolution and prunes waypoints using segment intersection checks. A second clearance check runs during travel. The controller converts the remaining pose error to bounded forward and yaw speeds. MuJoCo applies the corresponding world-frame planar velocity commands through three actuated joints. The cylindrical wheels illustrate the platform. Wheel slip and individual wheel motors are outside this model.

A 57 × 57 downward-looking pinhole sensor measures the first visible surface per ray. At least five target hits are required. The selected-instance mask comes from simulator geometry IDs. The midpoint of the visible limits estimates the horizontal object centre. The C++ controller rotates the base-frame correction into the map and rejects offsets above 0.20 m. Each fixture supplies a nominal object height. Both policies use the same jaw closure target. This setup tests geometric alignment given an identified object.

Physics advances every 2 ms and control updates every 40 ms. The arm uses position servos on lift, reach, and two opposing jaws. Both pads must contact the free object at grasp and after lift. Friction and gravity determine transport. Release scoring uses the object's projected extent, contact with the tray, and residual linear and angular velocity.

The calibration experiment estimates one parameter, lift-joint damping, using bounded scalar minimization of trajectory RMSE. Commands are held between timestamped samples. The held-out sequence and nominal damping form the evaluation baseline. Hardware logs require compatible geometry, metric joint coordinates, an unloaded arm initially at rest, and synchronized commands and measurements. [MuJoCo simulation and ray API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html)
