---
title: Changing Convention (frame_cast)
sidebar_position: 4
description: "frame_cast re-labels the axes of the same physical frame: NED/ENU, FRD/FLU, LLA/LLD, camera optical/link. When it compiles and when it does not."
---

`frame_cast<To>(x)` re-expresses a vector or a coordinate in another **convention of the same physical frame**. It is a compile-time permutation with sign changes: no math, no context.

```cpp
#include <refx/geometry.h>
#include <refx/transformations.h>
using namespace refx;

frame_cast<enu>(Vector3D<ned>(10.0, 2.0, -1.0));               // [2, 10, 1]
frame_cast<flu>(Coordinate3D<frd>(1.0, 2.0, 3.0));             // [1, -2, -3]
frame_cast<lld>(Coordinate3D<lla>(45.0, 9.0, 100.0));          // [45, 9, -100]
frame_cast<camera>(Vector3D<camera_link>(5.0, 1.0, 0.5));      // [-1, -0.5, 5]
```

## How the mapping is derived

You never write the permutation. Each axis label knows its family, the abstract direction it lies on, and its sign: `Down` and `Up` lie on the same direction with opposite signs. For each axis of the target convention, `frame_cast` finds the source component on the same direction and negates it if the signs differ. For `ned` → `enu`:

| `enu` component | taken from `ned` | value |
|---|---|---|
| East | East, same sign | `2` |
| North | North, same sign | `10` |
| Up | Down, opposite sign | `-(-1) = 1` |

The same rule turns `lla` altitude into `lld` depth (`-100`), and maps the camera-link axes (forward, left, up) onto the optical axes (right, down, forward). A hand-written matrix can carry a wrong sign; this mapping cannot, because it comes from the definitions of the two conventions. It is resolved at compile time, so at runtime it costs the same as copying three numbers.

Positions and vectors convert the same way: re-labeling the axes does not move the origin.

## When it compiles

Both frames must have the **same instance** (same physical frame) and the **same family** (same vocabulary of axes).

| Compiles | Does not compile | Why |
|---|---|---|
| `ned` ↔ `enu` ↔ `nwu` | `frd` → `ned` | body and local frame: needs the attitude (`Rotation`) |
| `frd` ↔ `flu` ↔ `rfu` ↔ `ssh` | `imu` → `frd` | sensor and body: needs the extrinsics (`Transformation`) |
| `camera` ↔ `camera_link` | `imu` → `camera` | two sensors: needs the extrinsics |
| `lla` ↔ `lld` | `lla` → `ecef` | different family: needs a model (`frame_transform`) |
| `wa_ned` ↔ `wa_enu` | `wa` → `ned` | rotated by the wander angle: needs a `Rotation` |

The error message says which case applies, see [Reading Compile Errors](compile_errors).

See the [Conversions](../full_doc/transformations_h#frame_cast) reference. Code: [`test/doc_test_code/learn/changing_convention.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/changing_convention.h).
