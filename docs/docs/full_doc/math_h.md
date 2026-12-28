---
title: Math
sidebar_position: 8
description: "API reference of the angle utilities: AngleUnit, deg2rad, rad2deg, degToDMS, DMSToDeg."
---

# Math

```cpp
#include <refx/math.h>
```

Angle utilities. refx stores the angles of coordinates in degrees and takes rotation angles in radians: these functions bridge the two, and convert to and from degrees/minutes/seconds.

## `AngleUnit`

```cpp
enum class AngleUnit { Deg, Rad };
```

Unit argument of the angular accessors of `Coordinate3D` and `Vector3D`. The default is `Deg`.

```cpp
Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);
fix.latitude();                    // 44.4949
fix.latitude(AngleUnit::Rad);      // 0.776583
```

## `deg2rad`, `rad2deg`

```cpp
template <typename T> auto deg2rad(T deg);
template <typename T> auto rad2deg(T rad);
```

The result has type `T` for floating-point input, `double` for integer input.

```cpp
deg2rad(180);                      // 3.14159 (double)
deg2rad(90.0f);                    // float
rad2deg(1.5707963267948966);       // 90

Rotation<ned, frd> R(YawPitchRoll<double>(deg2rad(30.0), 0.0, 0.0));   // rotations take radians
```

## `degToDMS`, `DMSToDeg`

```cpp
template <typename T> std::tuple<int, int, T> degToDMS(T decimal_deg);
template <typename T> T DMSToDeg(int deg, int min, T sec);
```

Decimal degrees ↔ (degrees, minutes, seconds). The sign goes on the first non-zero component: `degToDMS(-0.5)` gives `(0, -30, 0)`, since `-0` cannot be stored in an `int`. `DMSToDeg` reads a negative sign on any component.

```cpp
auto [d, m, s] = degToDMS(44.4959);     // 44, 29, 45.24
DMSToDeg(44, 29, 45.24);                // 44.4959
auto [d2, m2, s2] = degToDMS(-0.5);     // 0, -30, 0
DMSToDeg(0, -30, 0.0);                  // -0.5
```

Code of the examples: [`test/doc_test_code/reference/math.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/math.h).
