---
title: Gravity and Earth Models
sidebar_position: 9
description: "EarthModel, ReferenceEllipsoid and GravityModel: normal gravity with height corrections, radii of curvature, WGS-84 and GRS-80."
---

`EarthModel` bundles a reference ellipsoid and a gravity model. Use it for physics (gravity, radii of curvature), not for frame conversions: `frame_transform` takes the ellipsoid from the datum.

```cpp
#include <refx/geometry.h>
#include <refx/models.h>
using namespace refx;

EarthModelWGS84<double> earth;
Coordinate3D<lla> drone(45.0, 9.0, 1000.0);
```

## Gravity

```cpp
earth.gravity(deg2rad(45.0));                                  // 9.8062 m/s^2, on the ellipsoid
earth.gravity(drone);                                          // same: no height correction
earth.gravity(drone, GravityHeightCorrection::FreeAir);        // 9.80312
earth.gravity(drone, GravityHeightCorrection::Ellipsoidal);    // 9.80311
```

| `GravityHeightCorrection` | Model |
|---|---|
| `None` (default) | Somigliana, on the ellipsoid surface |
| `FreeAir` | spherical free-air correction |
| `Ellipsoidal` | ellipsoidal correction (Moritz, 1980) |

## Radii of curvature

Turn a velocity into latitude and longitude rates:

```cpp
const double lat = drone.latitude(AngleUnit::Rad);
const double M = earth.meridian_radius(lat);   // 6.36738e+06 m
const double N = earth.normal_radius(lat);     // 6.38884e+06 m

Vector3D<ned> v(10.0, 5.0, 0.0);
const double lat_rate = v.north() / (M + drone.altitude());                    // [rad/s]
const double lon_rate = v.east() / ((N + drone.altitude()) * std::cos(lat));   // [rad/s]
```

Latitudes are in **radians** in the model methods.

## Ellipsoids and other models

```cpp
const ReferenceEllipsoid<double>& wgs84 = earth.reference_ellipsoid();
wgs84.semi_major_axis();    // 6378137 m
wgs84.semi_minor_axis();    // 6356752.314 m, derived from a and 1/f
wgs84.angular_velocity();   // 7.292115e-05 rad/s

EarthModel<double> grs80{ReferenceEllipsoidGRS80<double>(), GravityModelGRS80<double>()};
grs80.gravity(deg2rad(45.0));   // 9.8062
```

Built-in: `EarthModelWGS84`, `ReferenceEllipsoidWGS84`/`GRS80`, `GravityModelWGS84`/`GRS80`. A custom ellipsoid: `ReferenceEllipsoid<double>::from_constants<my_ellipsoid>()`, with `my_ellipsoid` as in [user datums](frame_instances#datums).

:::note
`MagneticFieldModelWMM` is declared but not implemented yet: the default `MagneticFieldModel` returns a zero field.
:::

See the [Models](../full_doc/models_h) reference. Code: [`test/doc_test_code/learn/earth_models.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/earth_models.h).
