---
sidebar_position: 3
sidebar_label: Core Concepts
description: "The refx model in one page: frames as convention × instance, positions vs vectors, the conversion rule, and the safety levels."
---

# Core Concepts

## A frame is a type

Every object in refx is tagged with a frame type: `Vector3D<ned>`, `Coordinate3D<lla>`, `Rotation<ned, frd>`. The compiler checks that the frames of every operation fit together. A frame is defined in one line:

```cpp
struct ned : frame<ned_axes, local_tangent<wgs84_datum>> {};
```

It has two parts, which answer two different questions:

- **Convention** (`ned_axes`): *how are the components written?* Which three axes, in which order, with which sign. `ned_axes` is `axes<North, East, Down>`.
- **Instance** (`local_tangent<wgs84_datum>`): *which physical frame is it?* A datum, a local origin, a vehicle, a sensor.

Keeping them apart is what lets refx tell two kinds of mismatch apart:

- `ned` and `enu` have the **same instance** and different conventions. They are the same physical frame written two ways, so converting is a matter of swapping and negating components: no information is needed.
- `frd` and `imu` have the **same convention** (forward, right, down) and different instances: the vehicle body and the IMU case. Their components look alike, but converting needs the mounting rotation of the IMU, which only you know.

### Labels and families

The axes of a convention are **labels** (`North`, `Forward`, `Latitude`, ...). Each label belongs to a **family**, the set of labels that describe the same kind of space: `earth_local` (North, East, Down and their opposites), `body` (Forward, Right, Down, ...), `geodetic` (Latitude, Longitude, Altitude), `spherical` (Azimuth, Elevation, Range), and a few more.

The convention is checked at compile time: three labels of one family, no direction repeated, right-handed if the family is Cartesian. The labels also generate the named accessors (`north()`, `latitude()`, ...) and tell `frame_cast` how to permute components.

Reference: [Frames](full_doc/frames_h), [Built-in Frames](full_doc/builtin_frames). Guides: [Custom Frames](learn/custom_frames), [Custom Labels](learn/custom_labels).

## Positions and vectors

| Type | Is | Example |
|---|---|---|
| `Coordinate3D<F>` | a **position**: a point, located with respect to the origin of `F` | GPS fix, waypoint, landmark |
| `Vector3D<F>` | a **free vector**: a direction and a magnitude, attached to no point | velocity, force, displacement |

They are different types because they behave differently:

- **Under a change of frame**, a position is rotated and translated; a vector is only rotated. A velocity measured by a sensor does not change with the sensor's lever arm, a point it detects does.
- **In arithmetic**, the difference of two positions is a vector, a position plus a vector is a position, and two positions do not add. Vectors add, scale, and have `dot` and `cross`.

Accessors follow the same distinction. On Cartesian frames both types use the label names (`north()`, `forward()`). On geodetic and spherical frames a vector is an increment, not a position, so its accessors carry the `delta_` prefix:

```cpp
Coordinate3D<lla> fix_t0(44.4949, 11.3426, 54.0);
Coordinate3D<lla> fix_t1(44.4950, 11.3428, 56.0);
Vector3D<lla> moved = fix_t1 - fix_t0;

fix_t1.latitude();         // 44.495: a latitude
moved.delta_latitude();    // 0.0001: a change of latitude, in degrees
// moved.latitude();       // does not compile: an increment is not a latitude
```

Angles are stored in degrees. Coordinate arithmetic knows the angular domains: the difference of two longitudes takes the shortest way across the antimeridian, and a translation past the pole comes back down on the other side.

Reference: [Vectors and Coordinates](full_doc/geometry_h). Guide: [Positions and Vectors](learn/positions_and_vectors).

## Rotations and poses

`Rotation<To, From>` maps vectors from `From` to `To`: it is the orientation of `From` seen from `To`. `Transformation<To, From>` is a rotation plus a translation (the origin of `From` expressed in `To`), and maps positions. Both need Cartesian frames.

The frame parameters make the chain checkable: `Rotation<A, B> * Rotation<B, C>` gives a `Rotation<A, C>`, `Rotation<A, B> * Vector3D<B>` gives a `Vector3D<A>`, and anything with mismatched inner frames does not compile. `inverse()` swaps the parameters. A `Transformation` cannot be applied to a `Vector3D`: rotate the vector with `T.rotation` instead.

Reference: [Rotations](full_doc/rotations_h), [Poses](full_doc/transformation_h). Guides: [Rotations and Attitude](learn/rotations), [Poses and Sensor Extrinsics](learn/poses).

## The conversion rule

Which function converts between two frames depends only on how the frames relate:

| Frames | Use | Example |
|---|---|---|
| same instance, same family | `frame_cast<To>(x)` | `ned` → `enu`, `frd` → `flu`, `lla` → `lld` |
| same instance, different family | `frame_transform<To>(p)` | `lla` → `ecef`, `aer` → `ned` |
| different instances | context: an origin, a `Rotation`, a `Transformation` | `lla` → `ned` with an origin, `frd` → `ned` with the attitude |

- **`frame_cast`** re-labels the axes: it permutes and negates components, at compile time, with no runtime cost. It works on vectors and positions.
- **`frame_transform<To>(p)`** changes the kind of coordinates within one physical frame, with a model the instance provides: spherical ↔ Cartesian, geodetic ↔ geocentric with the ellipsoid of the datum. You never pass an ellipsoid, so it cannot disagree with the frames.
- **Different instances** need what only you know: where the local origin is (`frame_transform<ned>(p_lla, origin)`), how the vehicle is oriented (`Rotation<ned, frd>`), where the sensor is mounted (`Transformation<frd, imu>`).

Any other combination does not compile, and the error says which case you are in ([Reading Compile Errors](learn/compile_errors)).

Reference: [Conversions](full_doc/transformations_h). Guides: [Changing Convention](learn/changing_convention), [Global and Local Positions](learn/global_and_local).

## Safety levels

You choose how much the type system checks.

**Level 1 (default).** The built-in frames (`ned`, `frd`, `lla`, ...) catch wrong conventions and wrong operations: NED vs ENU, body vs local, a pose applied to a vector. They assume a single context: one local origin, one vehicle, one datum. Two vehicles both using `frd` would mix without complaint.

**Level 2 (opt-in).** When the project has more than one of something, give each its own instance:

```cpp
struct drone2 {};
struct drone2_frd : frame<frd_axes, drone2> {};                                // a second vehicle

struct site_b {};
struct ned_b : frame<ned_axes, local_tangent<wgs84_datum, site_b>> {};        // a second origin

struct nav : frame<ned_axes, local_level<wgs84_datum>> {};                    // moves with the vehicle
```

Now `Vector3D<drone2_frd>` and `Vector3D<frd>` do not mix, and `frame_cast` keeps the instance (`drone2_frd` → its own FLU, never `flu`). `nav` is a local-level frame: it moves with the vehicle, has no fixed origin, and so accepts vectors and rotations but no `Coordinate3D`.

Simple projects stay at level 1 with no extra code; larger ones pay one line per frame for the extra checks.

Guide: [Vehicles, Origins and Datums](learn/frame_instances).
