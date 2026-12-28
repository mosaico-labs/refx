---
title: Global and Local Positions (frame_transform)
sidebar_position: 5
description: "frame_transform between geodetic, geocentric, local tangent and spherical frames: lla/ecef, lla/ned with an origin, ned/aer."
---

`frame_transform` covers the conversions that need a model or a context.

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>
using namespace refx;

Coordinate3D<lla> origin(41.9028, 12.4964, 50.0);  // Rome
Coordinate3D<lla> target(41.9030, 12.4966, 60.0);
```

## Geodetic ↔ geocentric

Same datum, different family. The ellipsoid comes from the datum of the frames (WGS-84 for the built-in ones): no `EarthModel` argument.

```cpp
Coordinate3D<ecef> origin_ecef = frame_transform<ecef>(origin);  // [4.64162e+06, 1.02872e+06, 4.23761e+06]
Coordinate3D<lla> again = frame_transform<lla>(origin_ecef);     // [41.9028, 12.4964, 50]
```

## Global ↔ local tangent

The local frame is anchored to an origin: pass it as the second argument, in `lla` or `ecef`.

```cpp
Coordinate3D<ned> target_ned = frame_transform<ned>(target, origin);       // [22.2145, 16.5955, -10]
Coordinate3D<enu> target_enu = frame_transform<enu>(target, origin_ecef);  // [16.5955, 22.2145, 10]
Coordinate3D<lla> target_lla = frame_transform<lla>(target_ned, origin);   // [41.903, 12.4966, 60]
```

## Cartesian ↔ azimuth, elevation, range

Same local frame, different family:

```cpp
Coordinate3D<aer> target_aer = frame_transform<aer>(target_ned);  // [36.7618, 19.8311, 29.477]
Coordinate3D<ned> back = frame_transform<ned>(target_aer);        // [22.2145, 16.5955, -10]
```

Azimuth goes from North towards East, in [0°, 360°); elevation is positive above the horizontal plane. The result does not depend on the convention of the Cartesian frame (`ned`, `enu` or `nwu`). From `lla` to `aer` go through the local frame: `frame_transform<aer>(frame_transform<ned>(p, origin))`.

## Summary

| From → To | Call |
|---|---|
| `lla` ↔ `ecef` (same datum) | `frame_transform<To>(p)` |
| `lla`/`ecef` → `ned`/`enu`/`nwu` | `frame_transform<To>(p, origin)` |
| `ned`/`enu`/`nwu` → `lla`/`ecef` | `frame_transform<To>(p, origin)` |
| `ned`/`enu`/`nwu` ↔ `aer` | `frame_transform<To>(p)` |
| `ned` ↔ `enu` | `frame_cast<To>(p)` |

What does not compile:
- **orthometric (MSL) heights** ↔ ellipsoidal heights or ECEF: it needs a geoid model, which refx does not provide;
- **two datums** (WGS-84 ↔ ETRS89): there is no datum transformation;
- position, origin and local frame on **different datums**.

Altitudes of `lla` are **ellipsoidal** heights.

See the [Conversions](../full_doc/transformations_h#frame_transform) reference. Code: [`test/doc_test_code/learn/global_and_local.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/global_and_local.h).
