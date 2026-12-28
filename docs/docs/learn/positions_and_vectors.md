---
title: Positions and Vectors
sidebar_position: 1
description: "Coordinate3D (positions) vs Vector3D (free vectors): why two types, delta_ accessors, allowed arithmetic, angle wrap-around on lla."
---

refx has two 3D types, and the difference is the first thing to get right:

| Type | Is | Examples |
|---|---|---|
| `Coordinate3D<F>` | a **position**: a point, located with respect to the origin of `F` | GPS fix, waypoint, landmark, a lidar return |
| `Vector3D<F>` | a **free vector**: a direction and a magnitude, attached to no point | velocity, acceleration, force, displacement |

## Why two types

A position only means something with respect to an origin: `(120, -35, -10)` in `ned` is "120 m north, 35 m west and 10 m above *the origin*". Move the origin and the numbers change. A velocity of `(2, 0.5, 0)` m/s in `ned` does not depend on where the origin is: it is the same wherever the vehicle is.

That changes how the two behave:

- **Change of frame.** Going from a sensor to the body, a position is rotated *and* translated by the lever arm; a vector is only rotated. With one type for both, applying the lever arm to a velocity is a silent bug. In refx `Transformation * Vector3D` does not compile ([Poses](poses)).
- **Arithmetic.** Two positions do not add: "Rome + Milan" means nothing. Their difference is a vector (the displacement from one to the other), and a position plus a vector is a new position. Vectors add freely.
- **Non-Cartesian frames.** On `lla` a position is (latitude, longitude, altitude); the difference of two positions is an *increment* (Δlatitude, Δlongitude, Δaltitude). Same three numbers, different meaning: an increment of 0.5° is not a latitude of 0.5°. See [Geodetic coordinates](#geodetic-coordinates).

## Construction and accessors

Components are given in the order of the frame convention: `ned` is (north, east, down), `lla` is (latitude, longitude, altitude). Named accessors come from the axis labels of the frame; `x()`, `y()`, `z()` always work.

```cpp
#include <refx/geometry.h>
using namespace refx;

Coordinate3D<ned> waypoint(120.0, -35.0, -10.0);    // north, east, down [m]
Coordinate3D<lla> gps_fix(44.4949, 11.3426, 54.0);  // latitude, longitude [deg], altitude [m]
Vector3D<ned> velocity(2.0, 0.5, 0.0);              // [m/s]
Vector3D<frd> thrust(15.0, 0.0, -3.0);              // forward, right, down [N]

waypoint.north();                    // 120
gps_fix.latitude();                  // 44.4949 (degrees)
gps_fix.latitude(AngleUnit::Rad);    // 0.776583
thrust.forward();                    // 15
```

The accessor names also tell positions and vectors apart:

| Frame | `Coordinate3D` | `Vector3D` |
|---|---|---|
| Cartesian, e.g. `ned` | `north()`, `east()`, `down()` | `north()`, `east()`, `down()` |
| geodetic, e.g. `lla` | `latitude()`, `longitude()`, `altitude()` | `delta_latitude()`, `delta_longitude()`, `delta_altitude()` |
| spherical, e.g. `aer` | `azimuth()`, `elevation()`, `range()` | `delta_azimuth()`, `delta_elevation()`, `delta_range()` |

(`ecef` and the wander-azimuth frames have no named accessors: use `x()`, `y()`, `z()`.)

On Cartesian frames the north component of a displacement is still a distance along north, so the name is the same. On geodetic and spherical frames the component of a vector is a difference of angles or of ranges, so it gets the `delta_` prefix: `Vector3D<lla>` has no `latitude()`, and `Coordinate3D<lla>` has no `delta_latitude()`.

Angles are stored in **degrees**. Angular accessors take an optional unit, and `from_radians` builds an object from radians:

```cpp
auto fix = Coordinate3D<lla>::from_radians(0.7766, 0.1980, 54.0);  // [44.4959, 11.3446, 54]
```

## Arithmetic

Both operands must be in the same frame, or the code does not compile.

```cpp
Coordinate3D<ned> home(0.0, 0.0, 0.0);
Vector3D<ned> to_waypoint = waypoint - home;                    // position - position = vector
Coordinate3D<ned> in_ten_seconds = waypoint + velocity * 10.0;  // position + vector = position
Vector3D<ned> ground_velocity = velocity + Vector3D<ned>(1.0, -1.0, 0.0);

to_waypoint.norm();                                   // 125.399
dot(velocity, Vector3D<ned>(1.0, -1.0, 0.0));         // 1.5
cross(velocity, Vector3D<ned>(1.0, -1.0, 0.0));       // [0, 0, -2.5]
```

| Expression | Result |
|---|---|
| `Coordinate3D - Coordinate3D` | `Vector3D` |
| `Coordinate3D + Vector3D` | `Coordinate3D` |
| `Vector3D ± Vector3D`, `-v`, `v * k`, `k * v`, `v / k` | `Vector3D` |
| `dot(a, b)`, `cross(a, b)` | scalar, `Vector3D` (Cartesian frames only) |
| `Coordinate3D + Coordinate3D` | does not compile |

:::note
The scalar must have the vector's type: `velocity * 10.0` compiles, `velocity * 10` does not (`int` vs `double`).
:::

### A Cartesian position is also a vector from the origin

In a Cartesian frame, a position is also the vector from the origin to the point. `as_vector()` gives you that vector, e.g. to get the range of a target:

```cpp
Vector3D<ned> r = waypoint.as_vector();  // [120, -35, -10]
r.norm();                                // 125.399: distance from the origin
```

On non-Cartesian frames there is no such vector: a latitude/longitude/altitude triple is not a vector.

:::warning Not caught yet
On Cartesian frames `Coordinate3D<F>` currently derives from `Vector3D<F>`, so a position also converts *implicitly* to a vector. These compile and return a `Vector3D`, with no error:

```cpp
// Coordinate3D<ned> mid = waypoint * 0.5 + home * 0.5;  // does not compile...
auto mid = waypoint * 0.5 + home * 0.5;                    // ...but this does: a Vector3D
Coordinate3D<ned> midpoint = home + (waypoint - home) * 0.5;  // the right way: [60, -17.5, -5]
```

A function taking `const Vector3D<ned>&` also accepts a position. Use `as_vector()` when you mean the position vector, and keep positions out of vector math. The full list is in [Pitfalls](../full_doc/geometry_h#pitfalls).
:::

## Geodetic coordinates

On `lla`, `lld` and `aer` the difference of two coordinates is an increment, read with the `delta_` accessors:

```cpp
Coordinate3D<lla> fix_t0(44.4949, 11.3426, 54.0);
Coordinate3D<lla> fix_t1(44.4950, 11.3428, 56.0);
Vector3D<lla> moved = fix_t1 - fix_t0;
moved.delta_latitude();   // 0.0001 [deg]
moved.delta_longitude();  // 0.0002 [deg]
moved.delta_altitude();   // 2 [m]
```

The increment is in degrees, not in meters: 0.0001° of latitude is about 11 m, 0.0001° of longitude is fewer meters the farther you are from the equator. To work in meters, move to a local frame with [`frame_transform`](global_and_local), or convert with the radii of curvature of the [Earth model](earth_models).

Coordinate arithmetic knows the domain of each angle:

```cpp
Coordinate3D<lla> a(10.0, 179.5, 0.0);
Coordinate3D<lla> b(10.0, -179.5, 0.0);
Vector3D<lla> step = b - a;
step.delta_longitude();                                       // 1: shortest way, across the antimeridian

Coordinate3D<lla>(80.0, 10.0, 0.0) + Vector3D<lla>(20.0, 0.0, 0.0);  // [80, -170, 0]: over the pole
```

| Component | Domain | Difference | Translation |
|---|---|---|---|
| latitude, elevation | [-90°, 90°] | plain | reflected at the pole, longitude/azimuth shifted by 180° |
| longitude | [-180°, 180°) | shortest angle | wrapped |
| azimuth | [0°, 360°) | shortest angle | wrapped |
| altitude, range | linear | plain | plain |

Arithmetic between two `Vector3D` (also on `lla`) is plain linear arithmetic: increments are not normalized, so a sum of increments can exceed 180°. Normalization happens when an increment is applied to a coordinate.

## Raw access

```cpp
waypoint.x();        // 120
waypoint[1];         // -35
waypoint.data()[2];  // -10, std::array in convention order
for (double c : waypoint) { /* ... */ }
```

See the [Vectors and Coordinates](../full_doc/geometry_h) reference. Code: [`test/doc_test_code/learn/positions_and_vectors.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/positions_and_vectors.h).
