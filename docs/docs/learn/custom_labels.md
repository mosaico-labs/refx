---
title: Custom Labels and Accessors
sidebar_position: 7
description: "Give the axes of a frame your own names with the REFX_*_LABEL macros: Cartesian, linear, angular and unnamed labels."
---

A label describes one axis: its family, the direction it lies on, its sign, its domain and the accessor it generates. Define your own when the accessor names must change.

## Cartesian labels

Marine hull axes, same directions as `Forward`, `Right`, `BodyDown`:

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>

//                  name       accessor   family             axis sign
REFX_CARTESIAN_LABEL(Bow,       bow,       refx::body_family, 0,   +1)
REFX_CARTESIAN_LABEL(Starboard, starboard, refx::body_family, 1,   +1)
REFX_CARTESIAN_LABEL(Keel,      keel,      refx::body_family, 2,   +1)

struct hull : refx::frame<refx::axes<Bow, Starboard, Keel>, refx::vehicle_body> {};

using namespace refx;

Vector3D<hull> current(1.5, -0.2, 0.0);
current.bow();               // 1.5
frame_cast<frd>(current);    // [1.5, -0.2, 0]: same instance, same family
```

`axis` is the abstract direction of the family (0, 1, 2), `sign` says whether the label points along it (`+1`) or opposite (`-1`). Labels of the same family on the same axis are what `frame_cast` uses to map the components.

## Angular and linear labels

A sonar measuring bearing, tilt and slant range:

```cpp
REFX_ANGULAR_LABEL(Bearing, bearing, refx::spherical_family, 0, +1,
                   refx::AxisDomain::WrappedAngular360)
REFX_ANGULAR_LABEL(Tilt, tilt, refx::spherical_family, 1, +1, refx::AxisDomain::WrappedAngular90)
REFX_SEMANTIC_LABEL(SlantRange, slant_range, refx::spherical_family, 2, +1)

struct sonar_sensor {};
struct sonar : refx::frame<refx::axes<Bearing, Tilt, SlantRange>, sonar_sensor> {};
struct sonar_frd : refx::frame<refx::frd_axes, sonar_sensor> {};

Coordinate3D<sonar> echo(60.0, -10.0, 40.0);
echo.bearing();                    // 60 (degrees)
echo.bearing(AngleUnit::Rad);      // 1.0472
frame_transform<sonar_frd>(echo);  // [19.6962, 34.1147, 6.94593]

Vector3D<sonar> change = Coordinate3D<sonar>(350.0, 0.0, 40.0) - echo;
change.delta_bearing();            // -70: shortest angle
```

## The macros

| Macro | For | Coordinate accessor | Vector accessor |
|---|---|---|---|
| `REFX_CARTESIAN_LABEL(Name, acc, Family, axis, sign)` | Cartesian families | `acc()` | `acc()` |
| `REFX_SEMANTIC_LABEL(Name, acc, Family, axis, sign)` | linear component of a non-Cartesian family (height, range) | `acc()` | `delta_acc()` |
| `REFX_ANGULAR_LABEL(Name, acc, Family, axis, sign, Domain)` | angles, stored in degrees | `acc()`, `acc(AngleUnit)` | `delta_acc()`, `delta_acc(AngleUnit)` |
| `REFX_UNNAMED_LABEL(Name, Family, axis, sign)` | no name | `x()`, `y()`, `z()` only | `x()`, `y()`, `z()` only |

`Domain` is `AxisDomain::WrappedAngular90` (latitude-like), `WrappedAngular180` (longitude-like) or `WrappedAngular360` (azimuth-like). It drives the [coordinate arithmetic](positions_and_vectors#geodetic-coordinates).

Reuse an existing family whenever the labels describe the same directions: this keeps `frame_cast` and `frame_transform` with the built-in conventions. A new family (`struct my_family : refx::family_base<true> {};`) works with `frame_cast` between its own conventions and, if Cartesian, with rotations; it never converts to the built-in families.

Code: [`test/doc_test_code/learn/custom_labels.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/custom_labels.h).
