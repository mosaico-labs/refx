---
title: Rotations and Attitude
sidebar_position: 2
description: "Rotation: build an attitude from Euler angles, quaternions or axis-angle, rotate vectors, invert and compose rotations with frame checks."
---

`Rotation<To, From>` maps components expressed in `From` into components expressed in `To`. Name variables after it: `R_ned_frd` takes `frd` to `ned`. Both frames must be Cartesian.

## Rotate a vector

```cpp
#include <refx/geometry.h>
using namespace refx;

// Vehicle attitude: heading 30 deg, pitch 5 deg, roll 2 deg (angles in radians).
Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(30.0), deg2rad(5.0), deg2rad(2.0)));

Vector3D<frd> v_body(10.0, 0.0, 0.0);
Vector3D<ned> v_ned = R_ned_frd * v_body;            // [8.6273, 4.98097, -0.871557]
Vector3D<frd> back = R_ned_frd.inverse() * v_ned;    // [10, 0, 0]
```

`R_ned_frd * v_ned` does not compile: the rotation expects an `frd` operand.

## Compose

The inner frames must match:

```cpp
// The IMU is mounted upside down: 180 deg roll between imu and body.
Rotation<frd, imu> R_frd_imu(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0)));
Rotation<ned, imu> R_ned_imu = R_ned_frd * R_frd_imu;   // ned <- frd <- imu
```

## Build and read

| From | Code |
|---|---|
| Yaw, pitch, roll (ZYX, intrinsic) | `Rotation<ned, frd>(YawPitchRoll<double>(yaw, pitch, roll))` |
| Other Euler sequence | `Rotation<ned, frd>(EulerAngles<EulerSequence::XYZ, double>(ax, ay, az))` |
| Quaternion `[w, x, y, z]` | `Rotation<ned, frd>(UnitQuaternion<double>(w, x, y, z))` |
| Axis-angle (axis in `From`) | `Rotation<ned, frd>::from_axis_angle(Vector3D<frd>(0, 0, 1), angle)` |
| Identity | `Rotation<ned, frd>()` |

```cpp
auto ypr = R_ned_frd.to_euler_angles<EulerSequence::ZYX>();
rad2deg(ypr.yaw());                                   // 30
UnitQuaternion<double> q = R_ned_frd.to_quaternion(); // [0.965057, 0.00555388, 0.0466394, 0.257798]
```

All angles are in **radians**. Euler sequences are intrinsic: `ZYX` rotates about z, then about the new y, then about the new x.

:::warning
A rotation is the raw matrix between the two conventions you declared: refx does not add the change of convention for you. A FLU sensor mounted aligned with an FRD body is a 180° roll, not the identity.
:::

## Frame-agnostic quaternions

`UnitQuaternion` has no frames: use it for intermediate math, then wrap the result in a `Rotation`.

```cpp
UnitQuaternion<double> q1 = UnitQuaternion<double>::from_rotation_y(deg2rad(90.0));
UnitQuaternion<double> q2 = UnitQuaternion<double>::from_rotation_z(deg2rad(-10.0));
Rotation<ned, ecef> R_ned_ecef(q1 * q2);
```

`from_rotation_x/y/z(a)` follow the convention `X_1 = R(a) X_2`, where `a` is the angle from frame 1 to frame 2.

See the [Rotations](../full_doc/rotations_h) reference. Code: [`test/doc_test_code/learn/rotations.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/rotations.h).
