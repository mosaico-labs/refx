---
title: Reading Compile Errors
sidebar_position: 11
description: "What each refx static_assert message means and how to fix the code: frame_cast across instances, missing models, datums, conventions."
---

refx reports misuse with a `static_assert`. Search the compiler output for the message, then fix the cause, not the symptom.

:::danger
Never silence an error by copying raw components into another type (`Vector3D<frd>(v.x(), v.y(), v.z())`): the check goes away, the bug stays.
:::

## Conversions

| Message contains | Cause | Fix |
|---|---|---|
| `re-labels the axes of the SAME physical frame` | `frame_cast` between different instances: two sensors, sensor and body, body and local frame, two vehicles, two datums | the missing context: `Rotation`, `Transformation`, origin |
| `Same physical frame, different family` | `frame_cast` where a model is needed (`lla` → `ecef`, `aer` → `ned`) | `frame_transform<To>(p)` |
| `this is a re-labeling of the axes. Use frame_cast` | `frame_transform` between conventions of one frame (`ned` → `enu`) | `frame_cast<To>(p)` |
| `converts between conventions of the SAME physical frame` | `frame_transform<To>(p)` across instances (`aer` → `frd`) | pass the context: origin, `Rotation`, `Transformation` |
| `frame_transform with an origin converts between an Earth-centered frame ... and a local tangent frame` | origin overload with the wrong frames (e.g. `lla` → `aer`) | go through `ned`: `frame_transform<aer>(frame_transform<ned>(p, origin))` |
| `No model available in the instance` | e.g. MSL height → ECEF | not supported: refx has no geoid model |
| `Point, origin and local frame must refer to the same datum` | inputs on different datums | make the inputs consistent; there is no datum transformation |
| `Geodetic <-> geocentric conversions apply to positions` | `frame_transform<ecef>` on a `Vector3D<lla>` | convert positions, then subtract |

## Arithmetic and types

| Message contains | Cause | Fix |
|---|---|---|
| `allowed only for object in the same frame` | operands in different frames | convert one operand first |
| `summation between two Coordinate3D is not allowed` | point + point | subtract to get a vector, or use `Vector3D` |
| `A Transformation cannot be applied to a Vector3D` | `T * v` | `T.rotation * v` |
| `only allowed for Cartesian frames` | `cross`, `dot`, `Rotation`, `Transformation` on `lla`/`aer` | convert to a Cartesian frame first |
| `not allowed on a frame without a fixed origin` | `Coordinate3D` on a `local_level` frame | use a `local_tangent` frame for positions |
| `from_radians is only available for frames with angular components` | `from_radians` on `ned`, `frd`, ... | use the constructor |
| `Not a refx frame` | the type is not a `frame<Axes, Instance>` | derive it from `refx::frame` |

## Defining frames

| Message contains | Cause |
|---|---|
| `must belong to the same family` | labels of different families in one `axes<>` (`North`, `Right`, `Down`) |
| `Degenerate axes` | two labels on the same direction (`North`, `South`, `Down`) |
| `Cartesian frames must be right-handed` | left-handed convention (`North`, `West`, `Down`) |
| `Angular labels are stored in degrees` | `REFX_ANGULAR_LABEL` with a radian domain |

A mismatched frame in `Rotation * v` or in a composition gives no refx message, but a "no matching operator" error: check that the inner frames match (`R_a_b * v_b`, `R_a_b * R_b_c`).

Each case is checked by a test that must fail to compile: [`test/compile_fail/`](https://github.com/mosaico-labs/refx/tree/main/test/compile_fail).
