---
title: Rotations
sidebar_position: 4
description: "API reference of Rotation, UnitQuaternion, EulerAngles and EulerSequence."
---

# Rotations

```cpp
#include <refx/geometry.h>   // or <refx/geometry/rotations.h>
```

Three types, with different roles:

| Type | Frame-aware | Use |
|---|---|---|
| `Rotation<To, From>` | yes | the rotation between two frames: apply it, compose it, invert it |
| `EulerAngles<Seq>`, `YawPitchRoll` | no | build or read a rotation as three angles |
| `UnitQuaternion` | no | build or read a rotation as a quaternion; intermediate math |

`EulerAngles` and `UnitQuaternion` are plain numbers: they become safe once wrapped in a `Rotation` with its two frames. All angles are in **radians**. Guide: [Rotations and Attitude](../learn/rotations).

## `Rotation`

```cpp
template <typename ToFrame, typename FromFrame, typename T = double>
struct Rotation;
```

`Rotation<To, From>` takes components expressed in `From` and gives the components of the same vector in `To`. Equivalently, it is the orientation of `From` seen from `To`: `Rotation<ned, frd>` is the attitude of the vehicle in the navigation frame. It is stored as a unit quaternion.

Both frames must be Cartesian, otherwise: *"Rotation operator is only allowed for Cartesian frames"*.

| Member | |
|---|---|
| `Rotation()` | identity |
| `explicit Rotation(const UnitQuaternion<T>&)` | the quaternion must be normalized (not checked) |
| `explicit Rotation(const EulerAngles<Seq, T>&)` | any sequence |
| `static from_axis_angle(const Vector3D<FromFrame, T>& axis, T angle)` | right-hand rotation of `angle` about `axis`; `axis` need not be unit; identity if `axis` is (nearly) zero |
| `to_quaternion()` | `UnitQuaternion<T>` |
| `to_euler_angles<Seq>()` | `EulerAngles<Seq, T>` |
| `inverse()` | `Rotation<FromFrame, ToFrame, T>` |
| `normalize()` | re-normalizes the quaternion, e.g. after many compositions |

### Construction

```cpp
// Vehicle heading East (yaw 90°), level.
Rotation<ned, frd> R(YawPitchRoll<double>(deg2rad(90.0), 0.0, 0.0));

// The same rotation from a quaternion [w, x, y, z]...
Rotation<ned, frd> Rq(UnitQuaternion<double>(std::cos(deg2rad(45.0)), 0.0, 0.0, std::sin(deg2rad(45.0))));

// ...or from an axis and an angle (the axis is in the From frame).
auto Ra = Rotation<ned, frd>::from_axis_angle(Vector3D<frd>(0.0, 0.0, 2.0), deg2rad(90.0));

R * Vector3D<frd>(1.0, 0.0, 0.0);    // ≈ [0, 1, 0]: forward points East, for all three
```

### Operations

| Expression | Result |
|---|---|
| `Rotation<A, B> * Vector3D<B>` | `Vector3D<A>` |
| `Rotation<A, B> * Coordinate3D<B>` | `Coordinate3D<A>`: rotation about the common origin, no translation. Between frames with different origins (sensor and body) use a [`Transformation`](transformation_h) |
| `Rotation<A, B> * Rotation<B, C>` | `Rotation<A, C>` |
| `os << R` | prints the quaternion `[w, x, y, z]` |

The inner frames must match: `Rotation<A, B> * Vector3D<C>` and `Rotation<A, B> * Rotation<C, D>` do not compile (*no matching operator*). Read the frame names right to left: `R_ned_frd * R_frd_imu` is `R_ned_imu`.

```cpp
Rotation<frd, imu> R_frd_imu(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0)));  // IMU mounted upside down
Rotation<ned, imu> R_ned_imu = R * R_frd_imu;

R_ned_imu * Vector3D<imu>(0.0, 0.0, 1.0);   // ≈ [0, 0, -1]: the IMU down axis points up
R.inverse() * Vector3D<ned>(1.0, 0.0, 0.0); // ≈ [0, -1, 0]: North is on the vehicle's left

// R * Vector3D<imu>(1.0, 0.0, 0.0);        // does not compile: R expects frd
```

### Reading back

```cpp
auto ypr = R.to_euler_angles<EulerSequence::ZYX>();
rad2deg(ypr.yaw());       // 90
R.to_quaternion();        // [0.707107, 0, 0, 0.707107]
```

With `REFX_ENABLE_EIGEN_SUPPORT`: explicit constructors from `Eigen::Quaternion<T>` and `Eigen::Matrix<T, 3, 3>`, `to_eigen_quat()`, `to_eigen_matrix()`.

## `EulerAngles`

```cpp
enum class EulerSequence { ZYX, ZXY, YZX, YXZ, XYZ, XZY };

template <EulerSequence Seq, typename T = double>
struct EulerAngles;

template <typename T>
using YawPitchRoll = EulerAngles<EulerSequence::ZYX, T>;
```

Tait-Bryan angles, frame-agnostic. The sequence is **intrinsic**: `ZYX` rotates about z, then about the *new* y, then about the *newest* x. The constructor takes the angles in sequence order:

| Sequence | Constructor | `inverse()` returns |
|---|---|---|
| `ZYX` | `(yaw, pitch, roll)` | `EulerAngles<XYZ>` |
| `ZXY` | `(ang_z, ang_x, ang_y)` | `EulerAngles<YXZ>` |
| `YZX` | `(ang_y, ang_z, ang_x)` | `EulerAngles<XZY>` |
| `YXZ` | `(ang_y, ang_x, ang_z)` | `EulerAngles<ZXY>` |
| `XZY` | `(ang_x, ang_z, ang_y)` | `EulerAngles<YZX>` |
| `XYZ` | `(ang_x, ang_y, ang_z)` | `EulerAngles<ZYX>` |

`inverse()` gives the angles of the inverse rotation: the opposite angles in reverse order, hence a different sequence.

| Member | |
|---|---|
| `angle_x()`, `angle_y()`, `angle_z()` | angle about each axis, mutable and const, whatever the sequence |
| `yaw()`, `pitch()`, `roll()` | `ZYX` only: about z, y, x |
| `data()` | `std::array<T, 3>`, stored in the order x, y, z (not the sequence order) |
| `axis_order[3]` | rotation order (`AxisOrder::Axis0..2`) |
| `angles_wrap[3]` | domain of each angle (the middle angle is in [-π/2, π/2]) |
| `os << e` | prints the sequence and the angles in sequence order: `ZYX[yaw, pitch, roll]` |

```cpp
YawPitchRoll<double> e(0.3, 0.2, 0.1);       // yaw, pitch, roll
e.roll();                                    // 0.1
std::cout << e;                              // ZYX[0.3, 0.2, 0.1]
std::cout << e.inverse();                    // XYZ[-0.1, -0.2, -0.3]

EulerAngles<EulerSequence::ZXY, double> z(0.3, 0.1, 0.2);
z.angle_z(); z.angle_x(); z.angle_y();       // 0.3, 0.1, 0.2

Rotation<ned, frd> R1(e);
Rotation<frd, ned> R1_inv(e.inverse());      // R1_inv * R1 is the identity
```

`YawPitchRoll` is the aerospace convention: in `Rotation<ned, frd>(YawPitchRoll<double>(yaw, pitch, roll))`, yaw is the heading from North towards East, pitch is positive nose up, roll is positive right wing down.

## `UnitQuaternion`

```cpp
template <typename T = double>
struct UnitQuaternion;
```

Frame-agnostic quaternion, Hamilton convention, scalar part first.

| Member | |
|---|---|
| `UnitQuaternion()` | identity `[1, 0, 0, 0]` |
| `UnitQuaternion(T w, T x, T y, T z)` | scalar part first; not normalized |
| `w()`, `x()`, `y()`, `z()` | components |
| `static from_rotation_x/y/z(T angle)` | elementary rotation about one axis: `X_1 = R(a) X_2`, with `a` the angle from frame 1 to frame 2 |
| `conjugate()` | the inverse rotation (for a unit quaternion) |
| `normalize()` | in place |
| `operator*=`, `operator*` | Hamilton product, composing like `Rotation`: `q_ab * q_bc = q_ac` |
| `os << q` | prints `[w, x, y, z]` |

```cpp
auto qz = UnitQuaternion<double>::from_rotation_z(deg2rad(90.0));   // [0.707107, 0, 0, 0.707107]
auto qx = UnitQuaternion<double>::from_rotation_x(deg2rad(90.0));
qz * qx;                       // [0.5, 0.5, 0.5, 0.5]
qz.conjugate();                // [0.707107, -0, -0, -0.707107]

UnitQuaternion<double> q(2.0, 0.0, 0.0, 0.0);
q.normalize();                 // [1, 0, 0, 0]
```

With `REFX_ENABLE_EIGEN_SUPPORT`: explicit constructors from `Eigen::Quaternion<T>` and `Eigen::Matrix<T, 3, 3>`, `to_eigen()`.

## Free functions

```cpp
template <EulerSequence Seq, typename T> EulerAngles<Seq, T> quat_to_euler(const UnitQuaternion<T>& q);
template <EulerSequence Seq, typename T> UnitQuaternion<T> euler_to_quat(const EulerAngles<Seq, T>& e);
```

Conversions between the two frame-agnostic representations. `Rotation` uses them internally; call them when you work outside of frames.

```cpp
quat_to_euler<EulerSequence::ZYX>(qz);   // ZYX[1.5708, 0, 0]
euler_to_quat(e);                        // [0.983347, 0.0342708, 0.106021, 0.143572]
```

Code of the examples: [`test/doc_test_code/reference/rotations.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/rotations.h).
