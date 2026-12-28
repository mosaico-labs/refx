---
title: Vectors and Coordinates
sidebar_position: 3
description: "API reference of Vector3D and Coordinate3D: constructors, accessors, arithmetic operators, dot, cross, norm."
---

# Vectors and Coordinates

```cpp
#include <refx/geometry.h>   // vector.h, coordinate.h, rotations.h, transformation.h
```

`Coordinate3D` is a position, located with respect to the origin of its frame. `Vector3D` is a free vector (velocity, force, displacement), not attached to any point. They are distinct types because they behave differently: under a change of frame a position is rotated and translated while a vector is only rotated, and two positions cannot be added while two vectors can. On geodetic and spherical frames a `Vector3D` is an increment (Δlatitude, Δlongitude, Δaltitude), not a position.

Both store three components of type `T` (default `double`) in a `std::array`, in the order of the frame convention. They have the size of three `T`: the frame exists only in the type. Guide: [Positions and Vectors](../learn/positions_and_vectors).

## `Vector3D`

```cpp
template <typename Frame, typename T = double>
struct Vector3D;
```

A free vector in `Frame`. On non-Cartesian frames it is a difference of coordinates.

| Member | |
|---|---|
| `frame`, `scalar_type`, `container_type` | `Frame`, `T`, `std::array<T, 3>` |
| `Vector3D(T x = 0, T y = 0, T z = 0)` | components in the order of the convention |
| `Vector3D(std::initializer_list<T>)` | missing components are 0; more than three assert in debug builds |
| `Vector3D(const std::array<T, 3>&)` | |
| `static from_radians(T x, T y, T z)` | angular components given in radians, stored in degrees; only for frames with angles |
| `x()`, `y()`, `z()`, `operator[](i)` | mutable and const access by position |
| named accessors | from the labels, see [Named accessors](#named-accessors) |
| `data()` | `const std::array<T, 3>&` |
| `norm()` | Euclidean norm of the components |
| `begin()`, `end()` | iterators over the components |

```cpp
Vector3D<ned> a;                                          // [0, 0, 0]
Vector3D<ned> b(1.0, 2.0, 3.0);                           // north, east, down
Vector3D<ned> c{1.0, 2.0};                                // [1, 2, 0]
Vector3D<ned> d(std::array<double, 3>{4.0, 5.0, 6.0});    // [4, 5, 6]
Vector3D<frd, float> f(1.0f, 0.0f, 0.0f);                 // single precision

Vector3D<ned> v(3.0, 4.0, 0.0);
v.norm();          // 5
v[2] = 1.0;        // [3, 4, 1]
v.data()[1];       // 4
for (double x : v) { /* 3, 4, 1 */ }
std::cout << v;    // [3, 4, 1]
```

## `Coordinate3D`

```cpp
template <typename Frame, typename T = double>
struct Coordinate3D;
```

A position in `Frame`. It does not compile on frames without a fixed origin (`local_level`): *"Coordinate3D is not allowed on a frame without a fixed origin"*.

| Member | |
|---|---|
| `frame`, `scalar_type`, `container_type` | as `Vector3D` |
| constructors | as `Vector3D` |
| `static from_radians(T x, T y, T z)` | as `Vector3D` |
| `x()`, `y()`, `z()`, `operator[](i)`, `data()`, `norm()`, `begin()`, `end()` | as `Vector3D` |
| named accessors | from the labels, see [Named accessors](#named-accessors) |
| `as_vector()` | `Vector3D<Frame, T>` from the origin to the point; Cartesian frames only |

```cpp
Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);    // latitude, longitude [deg], altitude [m]
fix.latitude();                                   // 44.4949
fix.latitude(AngleUnit::Rad);                     // 0.776583
fix.altitude() += 10.0;                           // [44.4949, 11.3426, 64]

auto target = Coordinate3D<aer>::from_radians(1.5707963267948966, 0.0, 100.0);  // [90, 0, 100]

Coordinate3D<ned> p(10.0, 0.0, 0.0);
p.as_vector();                                    // Vector3D<ned> [10, 0, 0]
```

On Cartesian frames `Coordinate3D<F>` derives from `Vector3D<F>`, so a position converts implicitly to a vector and vector operations accept it: see [Pitfalls](#pitfalls). Use `as_vector()` when you need the position vector. On non-Cartesian frames there is no such relation: a geodetic coordinate is not accepted by `dot`, `cross` or the vector operators (`norm()` exists but has no geometric meaning there).

Angular components are stored in **degrees** (built-in labels; `REFX_ANGULAR_LABEL` requires a degree domain).

## Named accessors

Each label of the frame convention generates an accessor, mutable and const:

| Label kind | `Coordinate3D` | `Vector3D` | Examples |
|---|---|---|---|
| Cartesian | `name()` | `name()` | `north()`, `east()`, `forward()`, `up()` |
| angular | `name(AngleUnit = Deg)` | `delta_name(AngleUnit = Deg)` | `latitude()`, `delta_longitude()`, `azimuth(AngleUnit::Rad)` |
| linear, non-Cartesian | `name()` | `delta_name()` | `altitude()`, `delta_altitude()`, `range()`, `delta_range()` |
| unnamed | none | none | `ecef`, wander-azimuth frames: use `x()`, `y()`, `z()` |

On a Cartesian frame a component of a displacement is still a distance along that axis, so it keeps the label's name. On a non-Cartesian frame it is a difference, hence `delta_`, and calling the coordinate accessor on a vector (or the reverse) does not compile. The mutable overload of an angular accessor takes no unit and gives degrees.

```cpp
Vector3D<lla> step(0.001, 0.0, 2.0);
step.delta_latitude();      // 0.001 [deg]
step.delta_altitude();      // 2 [m]
// step.latitude();         // does not compile: an increment is not a latitude
```

The full list per frame is in [Built-in Frames](builtin_frames).

## Operators

All binary operators require the same frame on both sides, otherwise: *"This operation is allowed only for object in the same frame."* The scalar must have type `T` (`v * 2.0`, not `v * 2`).

| Expression | Result | Notes |
|---|---|---|
| `Vector3D + Vector3D` | `Vector3D` | component-wise |
| `Vector3D - Vector3D` | `Vector3D` | component-wise |
| `-Vector3D` | `Vector3D` | |
| `Vector3D * T`, `T * Vector3D` | `Vector3D` | |
| `Vector3D / T` | `Vector3D` | no division-by-zero check |
| `Coordinate3D - Coordinate3D` | `Vector3D` | shortest angle on periodic components |
| `Coordinate3D + Vector3D`, `Vector3D + Coordinate3D` | `Coordinate3D` | result normalized into the domain |
| `Coordinate3D + Coordinate3D` | does not compile | *"The summation between two Coordinate3D is not allowed"* |
| `os << x` | | prints `[x, y, z]` |

There are no compound operators (`+=`, `*=`): write `p = p + v`.

```cpp
Vector3D<ned> v(3.0, 4.0, 1.0), w(1.0, 0.0, 0.0);
v + w;          // [4, 4, 1]
v - w;          // [2, 4, 1]
2.0 * w;        // [2, 0, 0]
v / 2.0;        // [1.5, 2, 0.5]

Coordinate3D<ned> p(10.0, 0.0, 0.0), p0(0.0, 0.0, 0.0);
p - p0;         // Vector3D [10, 0, 0]
p + w;          // Coordinate3D [11, 0, 0]
// p + p0;      // does not compile
// v + Vector3D<enu>(1.0, 0.0, 0.0);   // does not compile: different frames
```

Arithmetic between vectors is linear on every frame: increments of `lla` are not normalized. Coordinate arithmetic follows the [`AxisDomain`](frames_h#axisdomain) of each component:

| Domain | `a - b` | `a + d` |
|---|---|---|
| `Linear` | plain | plain |
| `WrappedAngular180` / `360` (longitude, azimuth) | shortest signed angle | wrapped |
| `WrappedAngular90` (latitude, elevation) | plain | reflected at ±90°, coupled periodic component shifted by 180° |

```cpp
Coordinate3D<lla> g1(0.0, 179.0, 0.0), g2(0.0, -179.0, 0.0);
g2 - g1;                                    // [0, 2, 0]: across the antimeridian, not -358
g1 + Vector3D<lla>(0.0, 3.0, 0.0);          // [0, -178, 0]

Coordinate3D<aer> t(350.0, 10.0, 100.0);
t + Vector3D<aer>(20.0, 0.0, 0.0);          // [10, 10, 100]: azimuth wrapped into [0, 360)
Coordinate3D<aer>(10.0, 0.0, 1.0) - t;      // [20, -10, -99]
```

## `dot`, `cross`

```cpp
template <typename F1, typename F2, typename T> T dot(const Vector3D<F1, T>& a, const Vector3D<F2, T>& b);
template <typename F1, typename F2, typename T> Vector3D<F1, T> cross(const Vector3D<F1, T>& a, const Vector3D<F2, T>& b);
```

Same frame, Cartesian only, otherwise: *"This operation is only allowed for Cartesian frames"*. `cross` follows the right-hand rule, which every Cartesian convention satisfies by construction.

```cpp
dot(v, w);                                       // 3
cross(w, Vector3D<ned>(0.0, 1.0, 0.0));          // [0, 0, 1]: north × east = down
// dot(Vector3D<lla>(), Vector3D<lla>());        // does not compile
```

## Pitfalls

The type system does not catch everything yet. The cases below compile today; the plan is to reject them before 1.0.

**A Cartesian position silently becomes a vector.** `Coordinate3D<F>` derives from `Vector3D<F>` on Cartesian frames, so every operation written for vectors also takes positions and returns a `Vector3D`:

| Compiles | Gives | Why it is wrong |
|---|---|---|
| `p * 0.5`, `p / 2.0`, `-p` | `Vector3D` | scaling a point depends on the origin |
| `p * 0.5 + q * 0.5` | `Vector3D` | bypasses the ban on `p + q`; the midpoint is `p + (q - p) * 0.5` |
| `v - p` | `Vector3D` | vector minus point has no meaning |
| `dot(p, q)`, `cross(p, v)` | scalar, `Vector3D` | depends on the origin |
| `f(p)` with `f(const Vector3D<F>&)`, `std::vector<Vector3D<F>>::push_back(p)` | slicing | a position is accepted where a velocity is expected |
| `Vector3D<F>& r = p; r = v;`, `g(p)` with `g(Vector3D<F>&)` | position overwritten | a vector is written into a position |
| `Rotation<F, F>::from_axis_angle(p, a)` | rotation | a position used as an axis |

The reverse is rejected: a `Vector3D` never converts to a `Coordinate3D`, and `Coordinate3D c = p * 0.5 + q * 0.5;` does not compile. A point can degrade into a vector, never come back as a point by mistake.

**A scalar converts to a vector.** The constructor `(T x = 0, T y = 0, T z = 0)` is not `explicit`: `Vector3D<ned> v = 5.0;` gives `[5, 0, 0]`, and a function taking a `Vector3D` (or a `Coordinate3D`) accepts a `double`.

**A rotation applied to a position ignores the lever arm.** `Rotation<A, B> * Coordinate3D<B>` rotates the point about the common origin. This is right only when the two frames share the origin; between a sensor and the body use a [`Transformation`](transformation_h).

**`frame_transform` takes a spherical `Vector3D`.** `frame_transform<ned>(Vector3D<aer>)` compiles and converts the vector as if it were a position. See [Conversions](transformations_h#same-instance).

## Eigen

With `REFX_ENABLE_EIGEN_SUPPORT` defined (automatic when CMake finds Eigen 3.4 or newer):

| Member | |
|---|---|
| constructor from `Eigen::Matrix<T, 3, 1>` | components copied in convention order |
| `to_eigen()` | `Eigen::Matrix<T, 3, 1>` |

The frame is lost on the Eigen side: convert back to a refx type as soon as the Eigen computation is done. See [Using refx with Eigen](../learn/eigen).

Code of the examples: [`test/doc_test_code/reference/geometry.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/geometry.h).
