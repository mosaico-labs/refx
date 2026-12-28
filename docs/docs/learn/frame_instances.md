---
title: Vehicles, Origins and Datums
sidebar_position: 8
description: "Own frame instances to separate vehicles, local origins, moving navigation frames and datums: local_tangent, local_level, user datums."
---

The built-in frames assume **one** vehicle (`vehicle_body`), **one** local origin (`local_tangent<wgs84_datum>`), one IMU, one camera. That is enough for many applications. When a project has several of them, declare one instance each: refx then keeps them apart at compile time.

The problem it solves: two `Coordinate3D<ned>` computed from two different origins have the same type and look alike, but subtracting them gives a meaningless number, with no error. The same holds for the velocities of two vehicles that are both `Vector3D<frd>`. With level-1 frames refx cannot tell them apart, because the type says *how* the components are written, not *which* frame they refer to. An instance adds the *which*.

An instance is any empty struct. It costs nothing at runtime: it only exists in the type.

## A second vehicle

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>

struct drone2 {};
struct drone2_frd : refx::frame<refx::frd_axes, drone2> {};

using namespace refx;

Vector3D<drone2_frd> v2(3.0, 0.0, 0.0);
v2.forward();                    // 3
// Vector3D<frd>(1, 0, 0) + v2;  does not compile: two vehicles
// frame_cast<frd>(v2);          does not compile: two vehicles
```

## Several local origins

The second template parameter of `local_tangent` tells origins apart:

```cpp
struct site_b {};
struct ned_b : refx::frame<refx::ned_axes, refx::local_tangent<refx::wgs84_datum, site_b>> {};

Coordinate3D<lla> origin_a(45.000, 9.0, 0.0);
Coordinate3D<lla> origin_b(45.010, 9.0, 0.0);
Coordinate3D<lla> point(45.005, 9.001, 10.0);

frame_transform<ned>(point, origin_a);    // [555.659, 78.8468, -10]
frame_transform<ned_b>(point, origin_b);  // [-555.66, 78.8331, -10]
// Vector3D<ned>() + Vector3D<ned_b>();   does not compile: two origins
```

The type records *which* origin a frame refers to, not *where* it is: the origin position is still the value you pass to `frame_transform`. Passing `origin_a` when converting to `ned_b` compiles. Keep one origin value per instance, e.g. next to the frame definition.

The value of the origin is a runtime argument; its type only carries the identity.

## A navigation frame that moves

The n-frame of an INS points North/East/Down at the vehicle's *current* position: it has no fixed origin. Declare it with `local_level`: vectors and rotations are allowed, positions are not.

```cpp
struct nav : refx::frame<refx::ned_axes, refx::local_level<refx::wgs84_datum>> {};

Rotation<nav, frd> R_nav_frd(YawPitchRoll<double>(deg2rad(30.0), 0.0, 0.0));
Vector3D<nav> v_nav = R_nav_frd * Vector3D<frd>(5.0, 0.0, 0.0);   // [4.33013, 2.5, 0]
// Coordinate3D<nav> p;   does not compile: no fixed origin
```

## Datums

The datum is the instance of the Earth-centered frames; it carries the ellipsoid used by `frame_transform`. Built-in: `wgs84_datum` (frames `ecef`, `lla`, `lld`) and `etrs89_datum` (GRS-80, no built-in frames).

```cpp
struct etrs_lla : refx::frame<refx::lla_axes, refx::etrs89_datum> {};
struct etrs_ecef : refx::frame<refx::ecef_axes, refx::etrs89_datum> {};

frame_transform<etrs_ecef>(Coordinate3D<etrs_lla>(45, 9, 100));
// [4462041.67877, 706717.973996, 4487419.11943]
```

A user datum is a type with a `name` and an `ellipsoid`:

```cpp
struct my_ellipsoid {
    static constexpr const char* name = "MY-ELL";
    static constexpr double semi_major_axis = 6378137.0;      // a [m]
    static constexpr double inverse_flattening = 298.257;     // 1/f
    static constexpr double angular_velocity = 7.292115e-5;   // [rad/s]
    static constexpr const char* reference_epoch = "2000.00";
};
struct my_datum {
    static constexpr auto name = "my_datum";
    using ellipsoid = my_ellipsoid;
};
struct my_lla : refx::frame<refx::lla_axes, my_datum> {};
struct my_ecef : refx::frame<refx::ecef_axes, my_datum> {};

frame_transform<my_ecef>(Coordinate3D<my_lla>(45, 9, 100));
// [4462041.68434, 706717.974878, 4487419.10255]
```

Frames on different datums never mix: there is no datum transformation.

## Instances at a glance

| Instance | For | Positions |
|---|---|---|
| `wgs84_datum`, `etrs89_datum`, user datum | Earth-centered frames | yes |
| `local_tangent<Datum, Tag = default_origin>` | local frame at a fixed origin | yes |
| `local_level<Datum, Tag = default_origin>` | local frame moving with an entity | no |
| `wander_azimuth<Datum, Tag = default_origin>` | wander-azimuth frame | yes |
| `vehicle_body`, `imu_sensor`, `camera_sensor` | built-in body and sensors | yes |
| any empty struct | your vehicles and sensors | yes |

Code: [`test/doc_test_code/learn/frame_instances.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/frame_instances.h).
