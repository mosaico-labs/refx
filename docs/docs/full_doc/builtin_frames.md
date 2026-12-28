---
title: Built-in Frames
sidebar_position: 2
description: "Catalog of the built-in frames, conventions and axis labels of refx, with their instances and accessors."
---

# Built-in Frames

The frames, conventions and labels that ship with refx, all in namespace `refx` (labels in `refx::labels`). They cover a single context: one WGS-84 datum, one local origin, one vehicle, one IMU, one camera. For more than one of something, see [Instances](frames_h#instances).

```cpp
#include <refx/refx.h>

Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);  // WGS-84 latitude, longitude, height
Coordinate3D<ned> waypoint(120.0, -35.0, -10.0); // local tangent plane at your origin
Vector3D<frd> thrust(15.0, 0.0, -3.0);           // vehicle body
Vector3D<imu> accel(0.1, 0.0, -9.81);            // IMU case: same axes as frd, another frame
```

Every frame has `x()`, `y()`, `z()` plus the named accessors of its labels. On non-Cartesian frames a `Vector3D` (a difference of coordinates) has the `delta_` accessors: `delta_latitude()`, `delta_range()`, ... See [Named accessors](geometry_h#named-accessors).

## How they relate

| From → To | How |
|---|---|
| `ned` ↔ `enu` ↔ `nwu`, `frd` ↔ `flu` ↔ `rfu` ↔ `ssh`, `lla` ↔ `lld`, `camera` ↔ `camera_link`, `wa_ned` ↔ `wa_enu` | `frame_cast`: same frame, other convention |
| `lla`/`lld` ↔ `ecef`, `aer` ↔ `ned`/`enu`/`nwu` | `frame_transform<To>(p)`: same frame, other family |
| `lla`/`lld`/`ecef` ↔ `ned`/`enu`/`nwu` | `frame_transform<To>(p, origin)` |
| `frd` ↔ `ned`, `imu` ↔ `frd`, `camera` ↔ `frd`, `wa_ned` ↔ `ned` | a `Rotation` (vectors) or a `Transformation` (positions) that you provide |

```cpp
frame_cast<enu>(waypoint);                                   // [-35, 120, 10]
frame_transform<ecef>(fix);                                  // ECEF position
Rotation<frd, imu> R_frd_imu;                                // the IMU mounting (identity here)
Vector3D<frd> accel_body = R_frd_imu * accel;                // imu → frd
// frame_cast<frd>(accel);                                   // does not compile: different frames
```

## Frames

| Frame | Convention | Instance | Accessors |
|---|---|---|---|
| `ecef` | `ecef_axes` | `wgs84_datum` | `x()`, `y()`, `z()` only |
| `lla` | `lla_axes` | `wgs84_datum` | `latitude()`, `longitude()`, `altitude()` |
| `lld` | `lld_axes` | `wgs84_datum` | `latitude()`, `longitude()`, `down()` |
| `ned` | `ned_axes` | `local_tangent<wgs84_datum>` | `north()`, `east()`, `down()` |
| `enu` | `enu_axes` | `local_tangent<wgs84_datum>` | `east()`, `north()`, `up()` |
| `nwu` | `nwu_axes` | `local_tangent<wgs84_datum>` | `north()`, `west()`, `up()` |
| `aer` | `aer_axes` | `local_tangent<wgs84_datum>` | `azimuth()`, `elevation()`, `range()` |
| `wa_ned` (alias `wa`) | `wa_ned_axes` | `wander_azimuth<wgs84_datum>` | `x()`, `y()`, `z()` only |
| `wa_enu` | `wa_enu_axes` | `wander_azimuth<wgs84_datum>` | `x()`, `y()`, `z()` only |
| `frd` | `frd_axes` | `vehicle_body` | `forward()`, `right()`, `down()` |
| `flu` | `flu_axes` | `vehicle_body` | `forward()`, `left()`, `up()` |
| `rfu` | `rfu_axes` | `vehicle_body` | `right()`, `forward()`, `up()` |
| `ssh` | `ssh_axes` | `vehicle_body` | `surge()`, `sway()`, `heave()` |
| `imu` | `frd_axes` | `imu_sensor` | `forward()`, `right()`, `down()` |
| `camera` | `rdf_axes` | `camera_sensor` | `right()`, `down()`, `forward()` |
| `camera_link` | `flu_axes` | `camera_sensor` | `forward()`, `left()`, `up()` |

Frames sharing an instance convert with `frame_cast` within a family and with `frame_transform` across families. Each built-in frame has a `static constexpr auto name`.

| Frame | Axes |
|---|---|
| `ecef` | x: equator at the prime meridian; y: equator at 90° E; z: North Pole |
| `lla`, `lld` | latitude [-90°, 90°], longitude [-180°, 180°), height above / depth below the ellipsoid [m] |
| `ned`, `enu`, `nwu` | local tangent plane at the origin; true North, East, Down along gravity |
| `aer` | azimuth from North towards East [0°, 360°), elevation above the horizontal, range [m] |
| `wa_ned`, `wa_enu` | as `ned`/`enu`, horizontal axes rotated by the wander angle |
| `frd`, `flu`, `rfu`, `ssh` | vehicle: forward (roll axis), right (pitch axis), down (yaw axis); `ssh` = surge, sway, heave |
| `imu` | IMU case: forward, right, down |
| `camera` | optical: x right, y down, z along the optical axis |
| `camera_link` | ROS `camera_link`: x forward, y left, z up |

## Conventions

| Convention | Labels | Family |
|---|---|---|
| `ned_axes` | `North`, `East`, `Down` | earth-local |
| `enu_axes` | `East`, `North`, `Up` | earth-local |
| `nwu_axes` | `North`, `West`, `Up` | earth-local |
| `frd_axes` | `Forward`, `Right`, `BodyDown` | body |
| `flu_axes` | `Forward`, `Left`, `BodyUp` | body |
| `rfu_axes` | `Right`, `Forward`, `BodyUp` | body |
| `rdf_axes` | `Right`, `BodyDown`, `Forward` | body |
| `ssh_axes` | `Surge`, `Sway`, `Heave` | body |
| `wa_ned_axes` | `WanderNorth`, `WanderEast`, `WanderDown` | wander |
| `wa_enu_axes` | `WanderEast`, `WanderNorth`, `WanderUp` | wander |
| `ecef_axes` | `ToGreenwich`, `ToEast90`, `ToNorthPole` | geocentric |
| `lla_axes` | `Latitude`, `Longitude`, `EllipsoidalHeight` | geodetic |
| `lld_axes` | `Latitude`, `Longitude`, `EllipsoidalDepth` | geodetic |
| `lla_msl_axes` | `MslLatitude`, `MslLongitude`, `OrthometricHeight` | geodetic MSL |
| `aer_axes` | `Azimuth`, `Elevation`, `Range` | spherical |

A user frame built on a convention gets its accessors: `frame<flu_axes, lidar_sensor>` has `forward()`, `left()`, `up()`.

## Labels

In namespace `refx::labels`. Axis is the abstract direction of the family, sign is `+1` along it, `-1` opposite.

| Family | Label | Accessor | Axis | Sign |
|---|---|---|---|---|
| earth-local | `North` / `South` | `north()` / `south()` | 0 | +1 / -1 |
| | `East` / `West` | `east()` / `west()` | 1 | +1 / -1 |
| | `Down` / `Up` | `down()` / `up()` | 2 | +1 / -1 |
| body | `Forward` / `Backward` | `forward()` / `backward()` | 0 | +1 / -1 |
| | `Right` / `Left` | `right()` / `left()` | 1 | +1 / -1 |
| | `BodyDown` / `BodyUp` | `down()` / `up()` | 2 | +1 / -1 |
| | `Surge`, `Sway`, `Heave` | `surge()`, `sway()`, `heave()` | 0, 1, 2 | +1 |
| wander | `WanderNorth`/`South`, `WanderEast`/`West`, `WanderDown`/`Up` | none | 0, 1, 2 | ±1 |
| geocentric | `ToGreenwich`/`ToAntimeridian`, `ToEast90`/`ToWest90`, `ToNorthPole`/`ToSouthPole` | none | 0, 1, 2 | ±1 |
| geodetic | `Latitude` (`WrappedAngular90`) | `latitude()` | 0 | +1 |
| | `Longitude` (`WrappedAngular180`) | `longitude()` | 1 | +1 |
| | `EllipsoidalHeight` / `EllipsoidalDepth` | `altitude()` / `down()` | 2 | +1 / -1 |
| geodetic MSL | `MslLatitude`, `MslLongitude`, `OrthometricHeight` | `latitude()`, `longitude()`, `altitude()` | 0, 1, 2 | +1 |
| spherical | `Azimuth` (`WrappedAngular360`) | `azimuth()` | 0 | +1 |
| | `Elevation` (`WrappedAngular90`) | `elevation()` | 1 | +1 |
| | `Range` | `range()` | 2 | +1 |

Angular labels store degrees; their accessors take an optional `AngleUnit`.

Code of the examples: [`test/doc_test_code/reference/builtin_frames.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/builtin_frames.h).
