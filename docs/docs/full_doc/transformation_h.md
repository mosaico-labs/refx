---
title: Poses (Transformation)
sidebar_position: 5
description: "API reference of Transformation: rotation, translation, application to points, composition, inverse."
---

# Poses (`Transformation`)

```cpp
#include <refx/geometry.h>   // or <refx/geometry/transformation.h>
```

```cpp
template <typename ToFrame, typename FromFrame, typename T = double>
struct Transformation;
```

A rigid transformation (SE(3)) between two Cartesian frames with different origins: a rotation plus a translation. It maps a position in `FromFrame` to the same position in `ToFrame`:

```
p_To = rotation * p_From + translation
```

Typical uses: the extrinsics of a sensor (`Transformation<frd, camera_link>`: where the camera is mounted on the vehicle), the pose of a vehicle in a local frame (`Transformation<ned, frd>`: attitude and position). Both frames must be Cartesian, otherwise: *"Transformation operator is only allowed for Cartesian frames"*. Guide: [Poses and Sensor Extrinsics](../learn/poses).

| Member | |
|---|---|
| `Rotation<ToFrame, FromFrame, T> rotation` | orientation of `FromFrame` in `ToFrame` |
| `Vector3D<ToFrame, T> translation` | origin of `FromFrame`, expressed in `ToFrame` |
| `Transformation()` | identity |
| `Transformation(const Rotation<To, From, T>&, const Vector3D<To, T>&)` | |
| `Transformation(const Rotation<To, From, T>&, const Coordinate3D<To, T>&)` | translation given as the position of the `From` origin |
| `inverse()` | `Transformation<FromFrame, ToFrame, T>` |

`rotation` and `translation` are public members: read and update them directly.

| Expression | Result |
|---|---|
| `Transformation<A, B> * Coordinate3D<B>` | `Coordinate3D<A>` |
| `Transformation<A, B> * Transformation<B, C>` | `Transformation<A, C>` |
| `Transformation<A, B> * Vector3D<B>` | does not compile: use `T.rotation * v` |
| `os << T` | prints `{[w, x, y, z]; [tx, ty, tz]}` |

## Sensor extrinsics

```cpp
// A camera mounted 1.2 m ahead of the vehicle origin and 0.4 m above it, upside down.
Transformation<frd, camera_link> T_frd_cam(
    Rotation<frd, camera_link>(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0))),
    Vector3D<frd>(1.2, 0.0, -0.4));

Coordinate3D<camera_link> seen(10.0, 2.0, 0.5);       // a point seen by the camera
T_frd_cam * seen;                                     // [11.2, -2, -0.9] in the vehicle frame
T_frd_cam.inverse() * (T_frd_cam * seen);             // [10, 2, 0.5]: back in the camera frame
```

## Vectors are only rotated

A free vector does not depend on the origin: under a change of frame it is rotated, never translated. That is why the pose does not apply to `Vector3D`; the error says so: *"A Transformation cannot be applied to a Vector3D"*.

```cpp
Vector3D<camera_link> flow(1.0, 0.0, 0.0);            // e.g. a velocity measured by the camera
T_frd_cam.rotation * flow;                            // [1, 0, 0]
// T_frd_cam * flow;                                  // does not compile
```

## Chaining poses

Compose along the chain, reading the frame names right to left:

```cpp
// Vehicle pose in the local frame: heading East, at (50, 20, -2) m.
Transformation<ned, frd> T_ned_frd(
    Rotation<ned, frd>(YawPitchRoll<double>(deg2rad(90.0), 0.0, 0.0)),
    Coordinate3D<ned>(50.0, 20.0, -2.0));

Transformation<ned, camera_link> T_ned_cam = T_ned_frd * T_frd_cam;
T_ned_cam * seen;                                     // [52, 31.2, -2.9]
// T_frd_cam * T_ned_frd;                             // does not compile: camera_link ≠ ned
```

`frame_transform(T, p)` is the same as `T * p` (see [Conversions](transformations_h#with-a-pose)). To go from the local frame to latitude and longitude, follow with `frame_transform<lla>(p_ned, origin)`: [From a Sensor Detection to a Global Position](../learn/sensor_to_global).

Code of the examples: [`test/doc_test_code/reference/transformation.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/transformation.h).
