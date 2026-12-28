---
title: Custom Frames
sidebar_position: 6
description: "Define a frame for a new sensor or a new convention in one line. Accessors and conversions come for free."
---

A frame is `frame<Axes, Instance>`: a **convention** (which label each component carries) attached to an **instance** (the physical frame). A custom frame is one line, and gets accessors, conversions and compile-time checks with no extra code.

## A new sensor

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>

struct lidar_sensor {};                                               // the instance: this lidar
struct lidar : refx::frame<refx::flu_axes, lidar_sensor> {};          // forward, left, up
struct lidar_optical : refx::frame<refx::rdf_axes, lidar_sensor> {};  // right, down, forward

using namespace refx;

Coordinate3D<lidar> hit(12.0, -3.0, 0.4);
hit.forward();                    // 12: accessors come from flu_axes
frame_cast<lidar_optical>(hit);   // [3, -0.4, 12]: same instance, same family
frame_cast<frd>(hit);             // does not compile: the lidar is not the body
```

To reach the body, use the extrinsics: `Transformation<frd, lidar>` (see [Poses](poses)).

**Choose the instance first**: it decides which conversions are legal.

| Situation | Instance |
|---|---|
| a new sensor on the vehicle | a new tag: `struct lidar_sensor {};` |
| another convention of an existing frame | reuse its instance (`camera_sensor`, `vehicle_body`, `wgs84_datum`, ...) |
| a second vehicle, origin or datum | see [Vehicles, Origins and Datums](frame_instances) |

:::warning
Never reuse `vehicle_body` for a sensor to make a cast compile: it removes the check refx exists for.
:::

## A new convention

Compose built-in labels with `axes<L0, L1, L2>`:

```cpp
// x up, y left, z backward, on the same lidar
struct lidar_ulb
    : refx::frame<refx::axes<refx::labels::BodyUp, refx::labels::Left, refx::labels::Backward>,
                  lidar_sensor> {};

frame_cast<lidar_ulb>(hit);   // [0.4, -3, -12]

// Longitude first, on WGS-84
struct lon_lat_alt
    : refx::frame<refx::axes<refx::labels::Longitude, refx::labels::Latitude,
                             refx::labels::EllipsoidalHeight>,
                  refx::wgs84_datum> {};

Coordinate3D<lon_lat_alt> fix(9.0, 45.0, 100.0);
frame_cast<lla>(fix);          // [45, 9, 100]
frame_transform<ecef>(fix);    // works like lla
```

`axes<>` is checked at compile time: labels of one family, no repeated direction, right-handed for Cartesian families. A left-handed convention does not compile: if a datasheet says otherwise, re-read it.

## Spherical measurements

A sensor measuring azimuth, elevation and range gets a spherical convention on its own instance. `frame_transform` converts it to its Cartesian convention:

```cpp
struct radar_sensor {};
struct radar : refx::frame<refx::frd_axes, radar_sensor> {};
struct radar_aer : refx::frame<refx::aer_axes, radar_sensor> {};

frame_transform<radar>(Coordinate3D<radar_aer>(30.0, 0.0, 100.0));   // [86.6025, 50, 0]
```

Azimuth goes from forward towards right, elevation is positive upwards.

:::tip
Prefer `struct X : frame<...> {}` over `using X = frame<...>`: compiler messages show `X`. Two frames with the same convention and instance are the same frame, whatever their name.
:::

Built-in conventions and labels: [Built-in Frames](../full_doc/builtin_frames). Code: [`test/doc_test_code/learn/custom_frames.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/custom_frames.h).
