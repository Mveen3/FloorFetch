# Paired retrieval experiment

## Question and protocol

Can one close-range depth observation recover deliveries when the coarse target location is inaccurate? The benchmark uses the local A* planner, the native C++ controller, and a MuJoCo contact model. Both policies start with the same map, nominal goal, object pose, object mass, initial base pose, and simulation clock. The fixed policy reaches and closes from the nominal parking pose. The corrected policy also measures the target and adjusts that pose before reaching.

The seed for the checked-in pilot is 42. There are two placements for each of three objects. The scenario generator cycles near, medium, and large radial target-location errors across families and indices. The full protocol specifies ten placements per object and 60 episodes. The checked-in measurements cover the pilot.

A delivery requires full footprint containment on the tray, tray contact, jaw release, and a settled object. The linear and angular speed limits are 0.015 m/s and 0.1 rad/s. The robot records a carry-stage failure after three consecutive 40 ms control ticks without bilateral contact. That outcome identifies the observed loss of grasp contact. It does not by itself establish the cause of slip.

## Results

| Object | Fixed approach | Depth-corrected approach | Observed difference |
| --- | --- | --- | --- |
| Remote | 2/2 | 2/2 | Correction added 2.84 s and 4.84 s on the two deliveries |
| Carton | 0/2 | 2/2 | One fixed trial lost contact during lift. The other failed to establish a bilateral grasp |
| Rounded pencil case | 0/2 | 0/2 | Both approaches lifted the object and later lost bilateral contact during transport |
| **Total** | **2/6** | **4/6** | Two corrected-only deliveries and two shared failures |

Median duration among successful deliveries was 37.30 s for the fixed approach and 39.94 s for the corrected approach. These medians cover different sets of objects. Comparing the **same two successful pairs** gives a median additional time of **3.84 s**. All durations use the simulation clock. [Per-episode outcomes](../examples/pilot/episodes.json) · [Paired summary](../examples/pilot/summary.json)

The carton results support an approach-error explanation within these fixtures. The pencil-case traces identify a separate retention problem after lift. A follow-up experiment could vary jaw-pad geometry and turning acceleration independently while holding approach pose and object friction fixed. The pilot provides no population-level success estimate or evidence about performance in a home.

## Reproduce and inspect

Run these commands from the repository root in the documented environment. A fresh release directory protects previous evidence.

```bash
make build
python -m floorfetch benchmark --placements 2 --seed 42 --output runs/reproduction
python -m floorfetch validate runs/reproduction --check-source
```

| File | Contents |
| --- | --- |
| `manifest.json` | Schema version, runtime versions, room and object configuration, planner identity, coordinate frames, units, and source and payload checksums |
| `scenarios.json` | Generated world coordinates and orientation, scenario ID, seed, and digest |
| `episodes.json` | Policy, scenario digest, success, terminating stage, outcome, simulated duration, path length, and close-range observation |
| `traces.jsonl.gz` | One JSON record per episode. Samples contain simulation time, map-frame base pose, four measured and commanded arm joints, world-frame object position and orientation, and contact state |
| `summary.json` | Counts, per-policy successful-delivery medians, paired outcomes, and median time difference on shared successes |

Traces sample every 0.2 s and include the final tick. The four arm channels are lift, reach, left jaw, and right jaw in metres. Base pose is x, y, yaw in metres and radians. Object quaternions are ordered w, x, y, z. Validation checks file integrity, scenario reconstruction, complete pairs, finite values, sampling intervals, terminal timestamps, and recomputed metrics. The optional source check compares the current source and configuration with the recorded snapshot.
