---
sidebar_position: 1
sidebar_label: Overview
description: "What refx is: a header-only C++17 library that puts coordinate frames in the type system, so frame mistakes become compile errors."
---

# The `refx` Library

`refx` is a header-only C++17 library for robotics and navigation. Every vector, position, rotation and pose carries its coordinate frame in its type: mixing frames, or applying an operation that makes no sense, does not compile.

```cpp
Vector3D<ned> velocity_world(10.0, 5.0, 0.0);
Vector3D<frd> velocity_body(1.0, 0.0, 0.0);

auto sum = velocity_world + velocity_body;  // compile error: different frames
```

## Features

- **Frames as types.** A frame is a convention (which axes, in which order) plus an instance (which datum, origin, vehicle or sensor). See [Core Concepts](short_doc).
- **Positions vs vectors.** [`Coordinate3D`](full_doc/geometry_h#coordinate3d) and [`Vector3D`](full_doc/geometry_h#vector3d) follow affine rules; angular components wrap correctly.
- **Checked rotations and poses.** [`Rotation<To, From>`](full_doc/rotations_h) and [`Transformation<To, From>`](full_doc/transformation_h) compose only along a valid chain.
- **One conversion API.** [`frame_cast`](full_doc/transformations_h#frame_cast) re-labels axes at zero cost; [`frame_transform`](full_doc/transformations_h#frame_transform) handles geodetic, spherical and local conversions.
- **Built-in frames, open to extension.** `lla`, `ecef`, `ned`, `enu`, `frd`, `imu`, `camera`, ... ([catalog](full_doc/builtin_frames)), plus your own frames, labels and datums.
- **Earth models.** WGS-84 and GRS-80 ellipsoids and normal gravity ([Earth Models](full_doc/models_h)).
- **Optional Eigen interop** ([Using refx with Eigen](learn/eigen)).

## Requirements

A C++17 compiler. Nothing else. See [Getting Started](getting_started).
