---
title: Poses and Sensor Extrinsics
sidebar_position: 3
description: "Transformation: a rotation plus a translation. Apply it to points, rotate vectors, chain and invert poses, model sensor extrinsics."
---

`Transformation<To, From>` is a pose (SE(3)): `p_To = rotation * p_From + translation`. The translation is the origin of `From`, expressed in `To`. Typical uses: sensor extrinsics, vehicle pose.

## Apply to points and vectors

```cpp
#include <refx/geometry.h>
using namespace refx;

// Camera (camera_link: forward, left, up) mounted 1.2 m forward, 0.4 m above the body origin.
// FLU -> FRD is a 180 deg roll.
Transformation<frd, camera_link> T_frd_cam(
    Rotation<frd, camera_link>(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0))),
    Vector3D<frd>(1.2, 0.0, -0.4));

Coordinate3D<camera_link> landmark(10.0, 2.0, 0.5);
Coordinate3D<frd> landmark_body = T_frd_cam * landmark;   // [11.2, -2, -0.9]

Vector3D<camera_link> flow(1.0, 0.0, 0.0);
Vector3D<frd> flow_body = T_frd_cam.rotation * flow;      // [1, 0, 0]
```

A point is rotated and translated. A free vector is only rotated: `T * v` with a `Vector3D` does not compile, write `T.rotation * v`.

## Chain and invert

```cpp
// Vehicle pose in the local frame: heading 90 deg, at (50, 20, -1).
Transformation<ned, frd> T_ned_frd(Rotation<ned, frd>(YawPitchRoll<double>(deg2rad(90.0), 0, 0)),
                                   Coordinate3D<ned>(50.0, 20.0, -1.0));

Transformation<ned, camera_link> T_ned_cam = T_ned_frd * T_frd_cam;  // ned <- frd <- camera
T_ned_cam * landmark;                                                // [52, 31.2, -1.9]

Transformation<camera_link, frd> T_cam_frd = T_frd_cam.inverse();
T_cam_frd * landmark_body;                                           // [10, 2, 0.5]
```

`frame_transform(T, p)` is the same as `T * p`.

| Operation | Result |
|---|---|
| `T_a_b * Coordinate3D<b>` | `Coordinate3D<a>` |
| `T_a_b.rotation * Vector3D<b>` | `Vector3D<a>` |
| `T_a_b * T_b_c` | `Transformation<a, c>` |
| `T_a_b.inverse()` | `Transformation<b, a>` |
| `T_a_b * Vector3D<b>` | does not compile |

The translation can be given as a `Vector3D<To>` or a `Coordinate3D<To>`.

See the [Poses](../full_doc/transformation_h) reference. Code: [`test/doc_test_code/learn/poses.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/poses.h).
