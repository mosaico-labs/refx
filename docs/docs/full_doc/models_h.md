---
title: Earth Models
sidebar_position: 7
description: "API reference of the ellipsoid constants, ReferenceEllipsoid, GravityModel, EarthModel and MagneticFieldModel."
---

# Earth Models

```cpp
#include <refx/models.h>
```

Physical models of the Earth: shape (ellipsoid), normal gravity, magnetic field. Use them for physical quantities, such as the gravity to remove from an accelerometer or the radii that turn meters into degrees.

Frame conversions do **not** take these classes: the ellipsoid of a conversion comes from the datum of the frames (`lla` is on `wgs84_datum`, which carries `wgs84_ellipsoid`). Both read the same [constants](#ellipsoid-constants), so they cannot disagree. Guide: [Gravity and Earth Models](../learn/earth_models).

All latitudes passed as plain `T` are in **radians**; altitudes are in meters above the ellipsoid.

## Ellipsoid constants

```cpp
#include <refx/models/reference_ellipsoid/ellipsoids.h>   // no dependencies
```

Compile-time structs with the defining constants of an ellipsoid. They are the single source of the ellipsoid parameters: the datums use them for conversions, `ReferenceEllipsoid` for computations.

| Type | `name` | `semi_major_axis` [m] | `inverse_flattening` | `angular_velocity` [rad/s] | `reference_epoch` |
|---|---|---|---|---|---|
| `wgs84_ellipsoid` | `"WGS-84"` | 6378137.0 | 298.257223563 | 7.292115e-5 | `"2024.00"` |
| `grs80_ellipsoid` | `"GRS-80"` | 6378137.0 | 298.257222101 | 7.292115e-5 | `"1989.00"` |

A user ellipsoid is a struct with the same five `static constexpr` members:

```cpp
struct my_ellipsoid {
    static constexpr const char* name = "MY-ELL";
    static constexpr double semi_major_axis = 6378137.0;
    static constexpr double inverse_flattening = 298.257;
    static constexpr double angular_velocity = 7.292115e-5;
    static constexpr const char* reference_epoch = "2000.00";
};
```

Plug it into a datum to use it in conversions ([Instances](frames_h#instances)), or into `ReferenceEllipsoid::from_constants` for computations.

## `ReferenceEllipsoid`

```cpp
template <typename T = double> struct ReferenceEllipsoid;
template <typename T = double> struct ReferenceEllipsoidWGS84;   // from wgs84_ellipsoid
template <typename T = double> struct ReferenceEllipsoidGRS80;   // from grs80_ellipsoid
```

The runtime ellipsoid: the defining constants plus the derived quantities.

| Member | |
|---|---|
| `ReferenceEllipsoid(name, a, inverse_flattening, angular_velocity, reference_epoch)` | no default constructor |
| `static from_constants<E>()` | from an ellipsoid-constants struct |
| `semi_major_axis()`, `semi_minor_axis()` | `a`, `b` [m] |
| `inverse_flattening()`, `flattening()`, `eccentricity()` | `1/f`, `f`, first eccentricity `e` |
| `angular_velocity()` | Earth rotation rate ω [rad/s] |
| `mean_radius()` | `(2a + b) / 3` [m] |
| `meridian_radius(lat)` | M, radius of curvature along the meridian (north-south) [m] |
| `normal_radius(lat)` | N, prime-vertical radius of curvature (east-west) [m] |
| `name()`, `reference_epoch()` | `std::string_view` |

```cpp
ReferenceEllipsoidWGS84<double> wgs;
wgs.semi_minor_axis();                  // 6.35675e+06
wgs.eccentricity();                     // 0.0818192
wgs.meridian_radius(deg2rad(45.0));     // 6.36738e+06
wgs.normal_radius(deg2rad(45.0));       // 6.38884e+06

auto mine = ReferenceEllipsoid<double>::from_constants<my_ellipsoid>();
mine.name();                            // "MY-ELL"
```

The radii convert a north/east displacement in meters into a change of latitude/longitude, e.g. to integrate a velocity in `lla`:

```cpp
double lat = deg2rad(45.0), h = 0.0;
double dlat = 100.0 / (wgs.meridian_radius(lat) + h);                  // 100 m north
double dlon = 100.0 / ((wgs.normal_radius(lat) + h) * std::cos(lat));  // 100 m east
rad2deg(dlat);   // 0.000899833 [deg]
rad2deg(dlon);   // 0.00126828 [deg]
```

## `GravityModel`

```cpp
template <typename T = double> struct GravityModel;
template <typename T = double> struct GravityModelWGS84;
template <typename T = double> struct GravityModelGRS80;

enum class GravityHeightCorrection { None, FreeAir, Ellipsoidal };
```

Normal gravity: the magnitude of gravity (gravitation plus centrifugal) of the reference ellipsoid. It does not include local anomalies.

| Member | |
|---|---|
| `GravityModel(gamma_e, gamma_p, GM, const ReferenceEllipsoid<T>&)` | no default constructor |
| `gamma_e()`, `gamma_p()` | normal gravity at equator and poles [m/s²] |
| `kappa()` | Somigliana constant |
| `GM()` | gravitational constant times Earth mass [m³/s²] |
| `reference_ellipsoid()` | |
| `normal_gravity_on_ellipsoid(lat)` | Somigliana formula, on the ellipsoid surface [m/s²] |
| `apply_height(gamma_phi, lat, alt, hc)` | corrects a surface value `gamma_phi` for the altitude `alt` |

| `GravityHeightCorrection` | |
|---|---|
| `None` | no correction: value on the ellipsoid |
| `FreeAir` | spherical free-air correction; good for most robotics altitudes |
| `Ellipsoidal` | ellipsoidal correction (Moritz, 1980); more accurate at high altitudes |

```cpp
GravityModelWGS84<double> gm;
double g0 = gm.normal_gravity_on_ellipsoid(deg2rad(45.0));                 // 9.8062
gm.apply_height(g0, deg2rad(45.0), 1000.0, GravityHeightCorrection::FreeAir);  // 9.80312
```

## `EarthModel`

```cpp
template <typename T = double> struct EarthModel;
template <typename T = double> struct EarthModelWGS84;
```

Bundles an ellipsoid, a gravity model and a magnetic model, with shortcuts for the common queries.

| Member | |
|---|---|
| `EarthModel(const ReferenceEllipsoid<T>&, const GravityModel<T>&, const MagneticFieldModel<T>& = {})` | no default constructor |
| `reference_ellipsoid()`, `gravity_model()` | the components |
| `gravity(lat)` | normal gravity on the ellipsoid [m/s²] |
| `gravity(const Coordinate3D<lla, T>&, GravityHeightCorrection = None)` | at a position; latitude taken from the coordinate (degrees, as stored) |
| `equatorial_radius()`, `polar_radius()`, `mean_radius()` | [m] |
| `meridian_radius(lat)`, `normal_radius(lat)` | [m] |

```cpp
EarthModelWGS84<double> earth;
earth.gravity(deg2rad(45.0));                                       // 9.8062
earth.gravity(Coordinate3D<lla>(45.0, 9.0, 1000.0),
              GravityHeightCorrection::Ellipsoidal);                // 9.80311
earth.mean_radius();                                                // 6.37101e+06

// GRS-80: brace initialization, to avoid the "most vexing parse".
EarthModel<double> grs80{ReferenceEllipsoidGRS80<double>(), GravityModelGRS80<double>()};
```

## `MagneticFieldModel`

```cpp
template <typename T = double> struct MagneticFieldModel;     // get_field() returns zero
template <typename T = double> struct MagneticFieldModelWMM;  // declared, not implemented
```

Interface for a magnetic field model:

```cpp
virtual Vector3D<ned, T> get_field(const Coordinate3D<lla, T>& position, T decimal_year) const;
```

The base class returns `[0, 0, 0]`. Derive from it to plug in your own model, and call it directly:

```cpp
struct constant_field : MagneticFieldModel<double> {
    Vector3D<ned, double> get_field(const Coordinate3D<lla, double>&, double) const override {
        return {22000.0, 1500.0, 42000.0};   // nT, north/east/down
    }
};
```

`EarthModel` stores its magnetic model **by value** and has no accessor for it: a derived model passed to its constructor is sliced to the base class. Keep your model as a separate object.

:::warning
`MagneticFieldModelWMM` has no implementation yet: using it fails at link time.
:::

Code of the examples: [`test/doc_test_code/reference/models.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/models.h).
