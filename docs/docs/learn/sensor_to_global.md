---
title: From a Sensor Detection to a Global Position
sidebar_position: 13
description: "Turn a radar detection into a latitude, longitude and altitude: custom sensor frame, extrinsics, vehicle attitude and frame_transform."
---

A vehicle knows its global position and attitude. Its radar detects a target. Where is the target on the globe?

The chain is: radar → body (extrinsics) → local NED centered on the vehicle (attitude) → `lla` (vehicle position as origin).

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>

// The radar: its own instance, forward-right-down convention.
struct radar_sensor {};
struct radar : refx::frame<refx::frd_axes, radar_sensor> {};

using namespace refx;

// 1. Ego vehicle: global position and attitude (heading -45 deg).
Coordinate3D<lla> ego_position(44.3040729, 11.9530427, 0.0);
Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(-45.0), 0.0, 0.0));

// 2. Radar extrinsics and detection: 75 m ahead, 10 m to the left of the radar.
Transformation<frd, radar> T_frd_radar(
    Rotation<frd, radar>(YawPitchRoll<double>(deg2rad(2.0), deg2rad(-1.5), 0.0)),
    Vector3D<frd>(1.0, -0.3, 0.15));
Coordinate3D<radar> detection(75.0, -10.0, 0.0);
Coordinate3D<frd> target_body = T_frd_radar * detection;

// 3. Body -> local ned centered on the vehicle -> lla.
Coordinate3D<ned> target_ned = R_ned_frd * target_body;
Coordinate3D<lla> target_lla = frame_transform<lla>(target_ned, ego_position);
```

Output:

```
target (frd): [76.2776, -7.67734, 2.11327] m
target (ned): [48.5077, -59.3651, 2.11327] m
target (lla): [44.30450944, 11.95229873, -2.113271123]
```

Step 3 only rotates: the local NED frame has its origin at the vehicle, so the vehicle position enters as the origin of `frame_transform`, not as a translation.

What the types catch:
- `frame_cast<frd>(detection)` does not compile: the radar is not the body;
- `R_ned_frd * detection` does not compile: the rotation expects an `frd` operand;
- `T_frd_radar * Vector3D<radar>(...)` does not compile: a pose applies to points, use `T_frd_radar.rotation` for vectors.

Code: [`test/doc_test_code/learn/sensor_to_global.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/sensor_to_global.h).
