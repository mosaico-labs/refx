---
title: IMU Compensation
sidebar_position: 12
description: "Remove gravity and Earth rotation from raw IMU readings, with every vector in the right frame: EarthModel, Rotation, Vector3D."
---

Raw IMU readings are not the motion of the vehicle:
- the accelerometer measures **specific force**: true acceleration minus gravity;
- the gyroscope measures rotation with respect to inertial space, which includes the **Earth rate**.

Both corrections are vectors computed in `ned` or `ecef` and must be rotated into the body frame before subtracting. refx makes the wrong order a compile error.

```cpp
#include <refx/geometry.h>
#include <refx/models.h>
using namespace refx;

// 1. Vehicle state: near Cuneo (Italy), heading North, pitch 5 deg, roll 2 deg.
Coordinate3D<lla> position(44.39, 7.58, 534.0);
Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(0.0, deg2rad(5.0), deg2rad(2.0)));

// 2. Raw readings. The IMU is aligned with the body: identity extrinsic rotation.
Rotation<frd, imu> R_frd_imu;
Vector3D<frd> accel = R_frd_imu * Vector3D<imu>(0.85, 0.1, -9.75);  // specific force [m/s^2]
Vector3D<frd> gyro = R_frd_imu * Vector3D<imu>(0.01, -0.02, 0.03);  // [rad/s]

// 3. Gravity: computed in ned, rotated into the body. The accelerometer senses -g.
EarthModelWGS84<double> earth;
Vector3D<ned> g_ned(0.0, 0.0, earth.gravity(position));
Vector3D<frd> g_body = -(R_ned_frd.inverse() * g_ned);
Vector3D<frd> accel_true = accel - g_body;

// 4. Earth rate: along the ECEF z axis, rotated ecef -> ned -> frd.
// R_ned_ecef from latitude and longitude (Rogers, "Applied Mathematics in Integrated
// Navigation Systems", eq. 3.12).
const UnitQuaternion<double> q_ned_ecef =
    UnitQuaternion<double>::from_rotation_y(deg2rad(90.0)) *
    UnitQuaternion<double>::from_rotation_y(position.latitude(AngleUnit::Rad)) *
    UnitQuaternion<double>::from_rotation_z(-position.longitude(AngleUnit::Rad));
Rotation<ned, ecef> R_ned_ecef(q_ned_ecef);
Vector3D<ecef> earth_rate(0.0, 0.0, earth.reference_ellipsoid().angular_velocity());
Vector3D<frd> earth_rate_body = R_ned_frd.inverse() * R_ned_ecef * earth_rate;
Vector3D<frd> gyro_true = gyro - earth_rate_body;
```

Output:

```
linear acceleration (frd): [-0.00461834, 0.44091, 0.0123817] m/s^2
angular velocity (frd): [0.00994364, -0.0199984, 0.0300462] rad/s
```

What the types catch:
- `accel - g_ned` does not compile: different frames;
- `R_ned_frd * g_ned` does not compile: the rotation goes the other way, use `inverse()`;
- `R_ned_frd.inverse() * earth_rate` does not compile: the Earth rate is in `ecef`, rotate it to `ned` first.

`earth.gravity(position)` ignores the altitude; pass `GravityHeightCorrection::FreeAir` to include it (see [Gravity and Earth Models](earth_models)).

Code: [`test/doc_test_code/learn/imu_compensation.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/imu_compensation.h).
