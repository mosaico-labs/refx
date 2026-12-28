---
title: Conversions
sidebar_position: 6
description: "API reference of frame_cast and frame_transform, and the rule that decides which one applies."
---

# Conversions

```cpp
#include <refx/transformations.h>   // convert.h (frame_cast), transform.h (frame_transform)
```

## The rule

Which function converts between two frames depends only on how the two frames relate:

| Relation between the frames | Function | Context |
|---|---|---|
| same instance, same family | `frame_cast<To>(x)` | none: re-labeling of the axes |
| same instance, different family | `frame_transform<To>(p)` | none: the model comes from the instance |
| different instances | `frame_transform<To>(p, origin)`, `Rotation`, `Transformation` | explicit |

Any other combination does not compile, and the message names the case. For example `frame_cast<ecef>(p_lla)` fails with *"Same physical frame, different family (e.g. lla -> ecef, aer -> ned): this is not a re-labeling of the axes. Use frame_transform."* See [Reading Compile Errors](../learn/compile_errors).

## `frame_cast`

```cpp
template <typename To, typename From, template <class, class> class VecType, typename T>
VecType<To, T> frame_cast(const VecType<From, T>& x);
```

Re-expresses a `Vector3D` or `Coordinate3D` in another convention of the same physical frame. It is a permutation of the components with sign changes, derived from the labels at compile time: zero runtime cost, no model, no context. The result has the same kind as the input (vector stays vector, position stays position).

```cpp
frame_cast<enu>(Coordinate3D<ned>(10.0, 2.0, -1.0));    // [2, 10, 1]
frame_cast<nwu>(Vector3D<ned>(10.0, 2.0, -1.0));        // [10, -2, 1]
frame_cast<lld>(Coordinate3D<lla>(45.0, 9.0, 100.0));   // [45, 9, -100]: altitude → depth

// frame_cast<frd>(Vector3D<ned>());     // does not compile: body and local frame, needs a Rotation
// frame_cast<ecef>(Coordinate3D<lla>()); // does not compile: different family, use frame_transform
```

| Valid pairs | |
|---|---|
| `ned` ↔ `enu` ↔ `nwu` | `frd` ↔ `flu` ↔ `rfu` ↔ `ssh` |
| `lla` ↔ `lld` | `camera` ↔ `camera_link` |
| `wa_ned` ↔ `wa_enu` | user conventions of the same instance and family |

Guide: [Changing Convention](../learn/changing_convention).

## `frame_transform`

Three overloads, one per kind of context.

### Same instance

```cpp
template <typename To, typename From, template <class, class> class VecType, typename T>
VecType<To, T> frame_transform(const VecType<From, T>& p);
```

Converts between two families of the same physical frame. The model is fixed by the instance, so nothing else is passed:

| Conversion | Model |
|---|---|
| spherical ↔ Cartesian (`aer` ↔ `ned`/`enu`/`nwu`, a sensor's azimuth/elevation/range ↔ its Cartesian frame) | azimuth from the first canonical axis (North, Forward) towards the second (East, Right), elevation above their plane |
| geodetic ↔ geocentric (`lla`/`lld` ↔ `ecef`) | ellipsoid of the datum; `Coordinate3D` only |

```cpp
Coordinate3D<lla> origin(45.0, 9.0, 0.0);
frame_transform<ecef>(origin);                                // [4.46197e+06, 706707, 4.48735e+06]
frame_transform<lla>(frame_transform<ecef>(origin));          // [45, 9, ~1e-9]: round trip

frame_transform<ned>(Coordinate3D<aer>(45.0, 0.0, 100.0));    // [70.7107, 70.7107, -0]
frame_transform<aer>(Coordinate3D<enu>(10.0, 10.0, 0.0));     // [45, 0, 14.1421]
```

Conversions within the target family are folded in: `frame_transform<enu>(p_aer)` works directly, there is no need to go through `ned`. Orthometric heights (`lla_msl_axes`) have no model: they do not convert.

:::warning
Spherical ↔ Cartesian also accepts a `Vector3D` today, and converts it as if it were a position: `frame_transform<ned>(Vector3D<aer>(...))` compiles. A difference of azimuth/elevation/range is not a direction in space; convert the two positions and subtract them in the Cartesian frame instead.
:::

### With an origin

```cpp
template <typename To, typename From, typename Origin, typename T>
Coordinate3D<To, T> frame_transform(const Coordinate3D<From, T>& p, const Coordinate3D<Origin, T>& origin);
```

Converts between an Earth-centered frame (`lla`, `lld`, `ecef`) and a local tangent frame (`ned`, `enu`, `nwu`, or a user frame on `local_tangent<Datum, Tag>`), in either direction. The local frame is the tangent plane at `origin`: its type says *which* origin, the argument says *where* it is.

| Argument | Requirement |
|---|---|
| `p` | `Coordinate3D` in the source frame; exactly one of `From` and `To` is the local frame |
| `origin` | geodetic or geocentric position (`lla`, `lld`, `ecef`), otherwise: *"The origin must be a geodetic or geocentric position"* |
| datum | `p`, `origin` and the local frame on the same datum, checked at compile time |

```cpp
Coordinate3D<lla> target(45.001, 9.001, 10.0);

Coordinate3D<ned> t_ned = frame_transform<ned>(target, origin);  // [111.132, 78.8468, -10]
frame_transform<enu>(target, origin);                            // [78.8468, 111.132, 10]
frame_transform<lla>(t_ned, origin);                             // [45.001, 9.001, 10]: back
frame_transform<ned>(target, frame_transform<ecef>(origin));     // same result, origin in ECEF
```

Only positions convert: a vector in `ned` and a vector in `ecef` differ by a rotation that depends on the origin, not by this projection. The origin value is not checked against the frame's `Tag`: keep one origin value per local instance.

A spherical frame is not handled here: `lla` → `aer` takes two steps, `frame_transform<aer>(frame_transform<ned>(p, origin))`.

### With a pose

```cpp
template <typename To, typename From, template <class, class> class VecType, typename T>
VecType<To, T> frame_transform(const Transformation<To, From, T>& pose, const VecType<From, T>& p);
```

Same as `pose * p`; only `Coordinate3D` compiles. It exists so that every change of frame can be written as a `frame_transform`. See [Poses](transformation_h).

No overload takes an `EarthModel` or an ellipsoid: the ellipsoid is always the one of the datum of the frames, so it cannot disagree with them. Guide: [Global and Local Positions](../learn/global_and_local).

Code of the examples: [`test/doc_test_code/reference/conversions.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/conversions.h).
