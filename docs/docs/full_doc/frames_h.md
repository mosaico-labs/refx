---
title: Frames
sidebar_position: 1
description: "API reference of the frame model: frame, axes, families, labels, AxisDomain, instances, frame traits."
---

# Frames

```cpp
#include <refx/frames.h>   // or <refx/refx.h>
```

A frame is a **convention** (`axes<L0, L1, L2>`: what the three components mean, in which order) attached to an **instance** (which physical frame it is: a datum, a local origin, a vehicle, a sensor). The two parts decide what the compiler allows: operations need the same frame, `frame_cast` needs the same instance and family, `frame_transform` uses the instance to pick a model. Concepts: [Core Concepts](../short_doc). Built-in frames, conventions and labels: [Built-in Frames](builtin_frames).

All the types on this page are in namespace `refx`; the built-in labels are in `refx::labels`.

## `frame`

```cpp
template <typename Axes, typename Instance>
struct frame {
    using axes_type = Axes;
    using instance_type = Instance;
};
```

| Parameter | |
|---|---|
| `Axes` | an `axes<L0, L1, L2>`: the convention |
| `Instance` | any type: a datum, `local_tangent<>`, `local_level<>`, `vehicle_body`, a user tag, ... |

A frame is a pure type: it has no data and no runtime cost. Use it directly, or derive a named type, which gives shorter compiler messages:

```cpp
struct drone2 {};                                  // an instance: any empty struct
struct drone2_frd : frame<frd_axes, drone2> {};    // named frame
using drone2_flu = frame<flu_axes, drone2>;        // unnamed frame, also valid

static_assert(is_same_instance_v<drone2_frd, drone2_flu>);       // same drone
static_assert(!is_same_instance_v<drone2_frd, frd>);             // not the built-in vehicle
static_assert(is_same_frame_v<frame<frd_axes, drone2>, drone2_frd>);
```

Two frames with the same `Axes` and the same `Instance` are the same frame, even when declared as different types. A built-in frame also has a `static constexpr auto name` (`ned::name` is `"ned"`); user frames may add one.

## `axes`

```cpp
template <typename L0, typename L1, typename L2>
struct axes;
```

The convention: the labels of the first, second and third component. Each label lies on one of the three *abstract directions* of its family (0, 1, 2) with a sign: `Forward` is direction 0 with `+1`, `Backward` is direction 0 with `-1`.

| Member | |
|---|---|
| `family` | the family of the labels |
| `label0`, `label1`, `label2` | the labels |
| `abstract_axis[3]` | abstract direction (0, 1, 2) of each component |
| `sign[3]` | `+1` / `-1` of each component with respect to its direction |
| `domain[3]` | `AxisDomain` of each component |
| `handedness()` | `+1` if right-handed, `-1` otherwise |
| `slot_of(a)` | index of the component on abstract direction `a` |

```cpp
// A body convention: right, backward, down.
using rbd_axes = axes<labels::Right, labels::Backward, labels::BodyDown>;

static_assert(std::is_same_v<rbd_axes::family, body_family>);
static_assert(rbd_axes::slot_of(0) == 1);       // the forward direction is the 2nd component...
static_assert(rbd_axes::sign[1] == -1);         // ...with opposite sign (Backward)
static_assert(rbd_axes::handedness() == +1);

Coordinate3D<frame<rbd_axes, vehicle_body>> q(1.0, 2.0, 3.0);
frame_cast<frd>(q);   // [-2, 1, 3]
```

`frame_cast` uses `slot_of` and `sign` to build the permutation between two conventions.

The convention is checked when the `axes` type is instantiated:

| Rule | Error message |
|---|---|
| every parameter is a label | *`axes<>` accepts only axis labels* |
| all labels in one family | *All the labels of a frame must belong to the same family* |
| no two labels on the same direction | *Degenerate axes: two labels lie on the same abstract direction.* |
| right-handed, if the family is Cartesian | *Cartesian frames must be right-handed.* |

`is_axes_v<T>` is `true` if `T` is an `axes<>`.

## Families

```cpp
template <bool Cartesian>
struct family_base { static constexpr bool cartesian = Cartesian; };
```

A family is the vocabulary of a set of labels: labels of one family can be permuted into each other with `frame_cast`; labels of different families cannot be mixed in a convention.

| Family | Cartesian | Describes |
|---|---|---|
| `earth_local_family` | yes | North, East, Down and opposites |
| `body_family` | yes | Forward, Right, Down and opposites (bodies and sensors) |
| `wander_family` | yes | wander-azimuth horizontal axes and vertical |
| `geocentric_family` | yes | ECEF axes |
| `geodetic_family` | no | latitude, longitude, ellipsoidal height |
| `geodetic_msl_family` | no | latitude, longitude, orthometric height |
| `spherical_family` | no | azimuth, elevation, range |

Cartesian families allow `dot`, `cross`, `Rotation` and `Transformation`. A user family derives from `family_base`:

```cpp
struct my_family : family_base<true> {};   // a new Cartesian vocabulary
```

A user family has no model to other families: its frames convert with `frame_cast` among themselves, and with rotations if Cartesian.

## Labels

```cpp
template <typename Family, std::size_t Axis, int Sign, AxisDomain Domain>
struct label_base;
```

A label is a type that names one axis. It is defined with a macro, which also generates the accessors of `Vector3D` and `Coordinate3D`:

| Macro | Coordinate accessor | Vector accessor | Use for |
|---|---|---|---|
| `REFX_CARTESIAN_LABEL(Name, acc, Family, axis, sign)` | `acc()` | `acc()` | axes of Cartesian families |
| `REFX_SEMANTIC_LABEL(Name, acc, Family, axis, sign)` | `acc()` | `delta_acc()` | linear components of non-Cartesian families (altitude, range) |
| `REFX_ANGULAR_LABEL(Name, acc, Family, axis, sign, Domain)` | `acc()`, `acc(AngleUnit)` | `delta_acc()`, `delta_acc(AngleUnit)` | angles (latitude, azimuth); `Domain` must be a degree domain |
| `REFX_UNNAMED_LABEL(Name, Family, axis, sign)` | none | none | axes without a natural name (ECEF, wander) |

`axis` is the abstract direction (0, 1 or 2), `sign` is `+1` or `-1`. Two labels on the same direction with opposite signs are opposites (`Up` and `Down`): `frame_cast` negates the component.

```cpp
// Marine hull axes: same directions as Forward / Right / BodyDown, with their own names.
REFX_CARTESIAN_LABEL(Bow, bow, body_family, 0, +1)
REFX_CARTESIAN_LABEL(Starboard, starboard, body_family, 1, +1)
REFX_CARTESIAN_LABEL(Keel, keel, body_family, 2, +1)

struct hull : frame<axes<Bow, Starboard, Keel>, vehicle_body> {};

Vector3D<hull> h(1.0, 2.0, 3.0);
h.starboard();          // 2
frame_cast<frd>(h);     // [1, 2, 3]: same vehicle, same directions
```

Call the macros at namespace scope. `is_label_v<T>` is `true` if `T` is a label. Guide: [Custom Labels](../learn/custom_labels).

## `AxisDomain`

```cpp
enum class AxisDomain { Linear, WrappedAngular90, WrappedAngular180, WrappedAngular360,
                        WrappedAngularPi2, WrappedAngularPi, WrappedAngular2Pi };
```

The mathematical domain of a component. Coordinate arithmetic uses it to take the shortest angle in differences and to wrap or reflect after a translation ([Operators](geometry_h#operators)).

| Value | Range | Example |
|---|---|---|
| `Linear` | ℝ | north, altitude, range |
| `WrappedAngular90` | [-90°, 90°], reflected at the limits | latitude, elevation |
| `WrappedAngular180` | [-180°, 180°) | longitude |
| `WrappedAngular360` | [0°, 360°) | azimuth |
| `WrappedAngularPi2`, `WrappedAngularPi`, `WrappedAngular2Pi` | same, in radians | Euler angles |

## Instances

The instance says which physical frame a convention refers to. Frames with different instances never mix and never `frame_cast` into each other.

| Instance | |
|---|---|
| `wgs84_datum` | WGS-84 datum, `ellipsoid = wgs84_ellipsoid` (instance of `lla`, `lld`, `ecef`) |
| `etrs89_datum` | ETRS89 datum, `ellipsoid = grs80_ellipsoid` |
| `local_tangent<Datum, Tag = default_origin>` | local tangent plane at a fixed origin on `Datum` (instance of `ned`, `enu`, `nwu`, `aer`) |
| `local_level<Datum, Tag = default_origin>` | local-level frame moving with an entity: vectors and rotations only, no `Coordinate3D` |
| `wander_azimuth<Datum, Tag = default_origin>` | wander-azimuth frame (instance of `wa_ned`, `wa_enu`) |
| `vehicle_body` | the vehicle (instance of `frd`, `flu`, `rfu`, `ssh`) |
| `imu_sensor`, `camera_sensor` | the built-in sensors (`imu`; `camera`, `camera_link`) |
| `default_origin` | default `Tag` of the local instances |

`Tag` tells apart several origins (or several moving entities) on the same datum:

```cpp
struct site_b {};
struct ned_b : frame<ned_axes, local_tangent<wgs84_datum, site_b>> {};   // a second origin
struct nav : frame<ned_axes, local_level<wgs84_datum>> {};               // moves with the vehicle

// Coordinate3D<nav> p;   // does not compile: a local-level frame has no fixed origin
```

A **datum** is any type with `using ellipsoid = E;`, where `E` has the members of the [ellipsoid constants](models_h#ellipsoid-constants). Conversions between frames of a datum use that ellipsoid:

```cpp
struct my_datum {
    static constexpr auto name = "my_datum";
    using ellipsoid = my_ellipsoid;   // a struct with the 5 ellipsoid constants
};
struct my_lla : frame<lla_axes, my_datum> {};
struct my_ecef : frame<ecef_axes, my_datum> {};
```

Any other type is a valid instance (a vehicle, a sensor). Guide: [Vehicles, Origins and Datums](../learn/frame_instances).

| Trait | |
|---|---|
| `is_datum_v<I>` | `I` carries an ellipsoid |
| `instance_datum_t<I>` | datum of a local instance (`void` if none) |
| `instance_allows_points_v<I>` | `false` for `local_level` |
| `is_local_tangent_v<I>` | `I` is a `local_tangent<>` |

## Frame traits

```cpp
template <typename F>
struct frame_traits {
    using axes_type;        // convention
    using instance_type;    // instance
    using family;           // family of the convention
    static constexpr bool cartesian;
    static constexpr bool allows_points;
};
```

Compile-time queries, useful in `static_assert` and in templates of your own:

| Alias / constant | |
|---|---|
| `is_frame_v<F>` | `F` is a `frame<>` or derives from one |
| `frame_axes_t<F>`, `frame_instance_t<F>`, `frame_family_t<F>` | parts of `F` |
| `is_cartesian_frame_v<F>` | the family of `F` is Cartesian |
| `is_same_instance_v<A, B>` | same physical frame |
| `is_same_family_v<A, B>` | same vocabulary |
| `is_same_frame_v<A, B>` | same instance and same convention |

```cpp
static_assert(is_same_instance_v<ned, enu> && is_same_family_v<ned, enu>);    // frame_cast
static_assert(is_same_instance_v<lla, ecef> && !is_same_family_v<lla, ecef>); // frame_transform
static_assert(!is_same_instance_v<frd, imu>);                                 // needs extrinsics
static_assert(!frame_traits<nav>::allows_points);

template <typename F>
void integrate(Vector3D<F>& v) {
    static_assert(is_cartesian_frame_v<F>, "integrate needs a Cartesian frame");
    // ...
}
```

## Canonical conventions

```cpp
template <typename Family> struct canonical_axes;   // ::type
template <typename Family> using canonical_axes_t = typename canonical_axes<Family>::type;
```

The pivot convention of each built-in family: `frame_transform` converts through it, so a conversion is written once per pair of families instead of once per pair of conventions. `canonical_axes_t<earth_local_family>` is `ned_axes`; the others are `frd_axes`, `wa_ned_axes`, `ecef_axes`, `lla_axes`, `lla_msl_axes`, `aer_axes`.

`supports_spherical_v<Family>` is `true` for the earth-local, body and wander families: spherical coordinates convert to and from them. User families need no `canonical_axes`: `frame_cast` and rotations work without it.

Code of the examples: [`test/doc_test_code/reference/frames.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/reference/frames.h).
