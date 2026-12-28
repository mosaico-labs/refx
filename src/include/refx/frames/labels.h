#ifndef _REFX_FRAMES_LABELS_
#define _REFX_FRAMES_LABELS_

#include <cstddef>
#include <type_traits>

#include "../math/angles.h"
#include "domain.h"

/**
 * @file labels.h
 * @brief Axis labels and families: the vocabulary used to describe the axes of a frame.
 *
 * @details A frame is described by three independent concepts (see `frames.h`):
 * - the **family**: the vocabulary its axes are named with (earth-local, body, geodetic, ...);
 * - the **convention**: three labels of one family, in order (`axes<North, East, Down>`);
 * - the **instance**: the physical frame (a datum, a local origin, a vehicle, a sensor).
 *
 * This header defines the first concept. A **label** is a type that describes one axis:
 * - the family it belongs to;
 * - the *abstract* direction of the family it lies on (0, 1 or 2) and its sign;
 * - its mathematical domain (linear, bounded angle, periodic angle);
 * - the accessor it generates on `Vector3D` and `Coordinate3D` (e.g. `north()`).
 *
 * Two labels of the same family can be compared: `South` is the opposite of `North`, and this
 * is all the library needs to re-label the axes of a frame (`frame_cast`) without any
 * hand-written conversion code.
 *
 * Families and labels are open: users can define new ones with the `REFX_*_LABEL` macros.
 */

namespace refx {

//==============================================================================
// Families
//==============================================================================

/**
 * @brief Base for family types.
 * @tparam Cartesian `true` if the family describes a Cartesian vector space. The abstract basis
 * (0, 1, 2) of a Cartesian family must be right-handed: the library then rejects left-handed
 * conventions at compile time.
 */
template <bool Cartesian>
struct family_base {
    static constexpr bool cartesian = Cartesian;
};

/// @brief Local level directions on the Earth: North, East, Down (and opposites).
struct earth_local_family : family_base<true> {};
/// @brief Directions relative to a rigid body: Forward, Right, Down (and opposites). Also used by
/// sensors, which are rigid bodies themselves.
struct body_family : family_base<true> {};
/// @brief Horizontal axes rotated by the wander angle, plus the vertical.
struct wander_family : family_base<true> {};
/// @brief Earth-centered Cartesian axes (ECEF).
struct geocentric_family : family_base<true> {};
/// @brief Geodetic latitude, longitude and **ellipsoidal** height.
struct geodetic_family : family_base<false> {};
/// @brief Geodetic latitude, longitude and **orthometric** height (above the geoid / MSL).
/// @details It is a separate family because converting it to/from the ellipsoidal height needs a
/// geoid model: it is never a simple re-labeling.
struct geodetic_msl_family : family_base<false> {};
/// @brief Spherical coordinates: azimuth, elevation, range.
struct spherical_family : family_base<false> {};

//==============================================================================
// Labels
//==============================================================================

/**
 * @brief Base for all axis labels.
 * @tparam Family The family (vocabulary) of the label.
 * @tparam Axis The abstract direction of the family the label lies on (0, 1 or 2).
 * @tparam Sign `+1` if the label points along the abstract direction, `-1` if opposite.
 * @tparam Domain The mathematical domain of the component.
 */
template <typename Family, std::size_t Axis, int Sign, AxisDomain Domain>
struct label_base {
    static_assert(Axis < 3, "The abstract axis of a label must be 0, 1 or 2.");
    static_assert(Sign == 1 || Sign == -1, "The sign of a label must be +1 or -1.");
    using family = Family;
    static constexpr std::size_t axis = Axis;
    static constexpr int sign = Sign;
    static constexpr AxisDomain domain = Domain;
};

namespace internal {

/// @brief Accessor mixin of a label without a named accessor (only `x()`, `y()`, `z()`).
template <typename Base, std::size_t I>
struct no_accessor : Base {
    using Base::Base;
};

template <typename T, typename = void>
struct is_label : std::false_type {};
template <typename T>
struct is_label<
    T, std::void_t<typename T::family, decltype(T::axis), decltype(T::sign), decltype(T::domain)>>
    : std::true_type {};

constexpr bool is_degree_domain(AxisDomain d) {
    return d == AxisDomain::WrappedAngular90 || d == AxisDomain::WrappedAngular180 ||
           d == AxisDomain::WrappedAngular360;
}

}  // namespace internal

/// @brief `true` if `T` is an axis label.
template <typename T>
inline constexpr bool is_label_v = internal::is_label<T>::value;

}  // namespace refx

//==============================================================================
// Label definition macros
//==============================================================================

/// @cond INTERNAL
#define REFX_DETAIL_PLAIN_ACCESSOR(MIXIN, ACC)                           \
    template <typename Base, std::size_t I>                              \
    struct MIXIN : Base {                                                \
        using Base::Base;                                                \
        typename Base::scalar_type& ACC() { return this->data[I]; }      \
        typename Base::scalar_type ACC() const { return this->data[I]; } \
    };

#define REFX_DETAIL_ANGULAR_ACCESSOR(MIXIN, ACC)                                                \
    template <typename Base, std::size_t I>                                                     \
    struct MIXIN : Base {                                                                       \
        using Base::Base;                                                                       \
        typename Base::scalar_type& ACC() { return this->data[I]; }                             \
        typename Base::scalar_type ACC(::refx::AngleUnit unit = ::refx::AngleUnit::Deg) const { \
            return (unit == ::refx::AngleUnit::Rad) ? ::refx::deg2rad(this->data[I])            \
                                                    : this->data[I];                            \
        }                                                                                       \
    };
/// @endcond

/**
 * @brief Defines a label of a Cartesian family. Coordinates and vectors get the same accessor.
 * @details Example: `REFX_CARTESIAN_LABEL(North, north, earth_local_family, 0, +1)` generates
 * `north()` on both `Vector3D` and `Coordinate3D`.
 */
#define REFX_CARTESIAN_LABEL(NAME, ACC, FAMILY, AXIS, SIGN)                            \
    struct NAME : ::refx::label_base<FAMILY, AXIS, SIGN, ::refx::AxisDomain::Linear> { \
        REFX_DETAIL_PLAIN_ACCESSOR(coordinate_accessor, ACC)                           \
        template <typename Base, std::size_t I>                                        \
        using vector_accessor = coordinate_accessor<Base, I>;                          \
    };

/**
 * @brief Defines a linear label of a non-Cartesian family.
 * @details Coordinates get `ACC()`, vectors (differences of coordinates) get `delta_ACC()`.
 * Example: `REFX_SEMANTIC_LABEL(EllipsoidalHeight, altitude, geodetic_family, 2, +1)`.
 */
#define REFX_SEMANTIC_LABEL(NAME, ACC, FAMILY, AXIS, SIGN)                             \
    struct NAME : ::refx::label_base<FAMILY, AXIS, SIGN, ::refx::AxisDomain::Linear> { \
        REFX_DETAIL_PLAIN_ACCESSOR(coordinate_accessor, ACC)                           \
        REFX_DETAIL_PLAIN_ACCESSOR(vector_accessor, delta_##ACC)                       \
    };

/**
 * @brief Defines an angular label, stored in **degrees**.
 * @details Coordinates get `ACC()` / `ACC(AngleUnit)`, vectors get `delta_ACC()` /
 * `delta_ACC(AngleUnit)`. `DOMAIN` must be one of the degree domains of `AxisDomain`.
 * Example: `REFX_ANGULAR_LABEL(Longitude, longitude, geodetic_family, 1, +1,
 * ::refx::AxisDomain::WrappedAngular180)`.
 */
#define REFX_ANGULAR_LABEL(NAME, ACC, FAMILY, AXIS, SIGN, DOMAIN)                        \
    struct NAME : ::refx::label_base<FAMILY, AXIS, SIGN, DOMAIN> {                       \
        static_assert(::refx::internal::is_degree_domain(DOMAIN),                        \
                      "Angular labels are stored in degrees: use a degree AxisDomain."); \
        REFX_DETAIL_ANGULAR_ACCESSOR(coordinate_accessor, ACC)                           \
        REFX_DETAIL_ANGULAR_ACCESSOR(vector_accessor, delta_##ACC)                       \
    };

/**
 * @brief Defines a label without a named accessor (components are read with `x()`, `y()`,
 * `z()`).
 */
#define REFX_UNNAMED_LABEL(NAME, FAMILY, AXIS, SIGN)                                   \
    struct NAME : ::refx::label_base<FAMILY, AXIS, SIGN, ::refx::AxisDomain::Linear> { \
        template <typename Base, std::size_t I>                                        \
        using coordinate_accessor = ::refx::internal::no_accessor<Base, I>;            \
        template <typename Base, std::size_t I>                                        \
        using vector_accessor = ::refx::internal::no_accessor<Base, I>;                \
    };

namespace refx {

/**
 * @brief Built-in axis labels.
 * @details They live in their own namespace because their names (`Up`, `Range`, `Left`, ...)
 * are common words that would otherwise clash with user code doing `using namespace refx;`.
 */
namespace labels {

// --- Earth-local (local level) directions ---
REFX_CARTESIAN_LABEL(North, north, earth_local_family, 0, +1)
REFX_CARTESIAN_LABEL(South, south, earth_local_family, 0, -1)
REFX_CARTESIAN_LABEL(East, east, earth_local_family, 1, +1)
REFX_CARTESIAN_LABEL(West, west, earth_local_family, 1, -1)
REFX_CARTESIAN_LABEL(Down, down, earth_local_family, 2, +1)
REFX_CARTESIAN_LABEL(Up, up, earth_local_family, 2, -1)

// --- Body directions (also used by sensors) ---
REFX_CARTESIAN_LABEL(Forward, forward, body_family, 0, +1)
REFX_CARTESIAN_LABEL(Backward, backward, body_family, 0, -1)
REFX_CARTESIAN_LABEL(Right, right, body_family, 1, +1)
REFX_CARTESIAN_LABEL(Left, left, body_family, 1, -1)
REFX_CARTESIAN_LABEL(BodyDown, down, body_family, 2, +1)
REFX_CARTESIAN_LABEL(BodyUp, up, body_family, 2, -1)
// Aliases: same directions as Forward / Right / BodyDown, named after the marine convention.
REFX_CARTESIAN_LABEL(Surge, surge, body_family, 0, +1)
REFX_CARTESIAN_LABEL(Sway, sway, body_family, 1, +1)
REFX_CARTESIAN_LABEL(Heave, heave, body_family, 2, +1)

// --- Wander-azimuth directions (horizontal axes rotated by the wander angle) ---
REFX_UNNAMED_LABEL(WanderNorth, wander_family, 0, +1)
REFX_UNNAMED_LABEL(WanderSouth, wander_family, 0, -1)
REFX_UNNAMED_LABEL(WanderEast, wander_family, 1, +1)
REFX_UNNAMED_LABEL(WanderWest, wander_family, 1, -1)
REFX_UNNAMED_LABEL(WanderDown, wander_family, 2, +1)
REFX_UNNAMED_LABEL(WanderUp, wander_family, 2, -1)

// --- Geocentric (ECEF) directions ---
REFX_UNNAMED_LABEL(ToGreenwich, geocentric_family, 0, +1)  ///< equator, prime meridian
REFX_UNNAMED_LABEL(ToEast90, geocentric_family, 1, +1)     ///< equator, 90 deg East
REFX_UNNAMED_LABEL(ToNorthPole, geocentric_family, 2, +1)  ///< rotation axis, North
REFX_UNNAMED_LABEL(ToAntimeridian, geocentric_family, 0, -1)
REFX_UNNAMED_LABEL(ToWest90, geocentric_family, 1, -1)
REFX_UNNAMED_LABEL(ToSouthPole, geocentric_family, 2, -1)

// --- Geodetic, ellipsoidal height ---
REFX_ANGULAR_LABEL(Latitude, latitude, geodetic_family, 0, +1, AxisDomain::WrappedAngular90)
REFX_ANGULAR_LABEL(Longitude, longitude, geodetic_family, 1, +1, AxisDomain::WrappedAngular180)
REFX_SEMANTIC_LABEL(EllipsoidalHeight, altitude, geodetic_family, 2, +1)
REFX_SEMANTIC_LABEL(EllipsoidalDepth, down, geodetic_family, 2, -1)

// --- Geodetic, orthometric height (different family: never re-labeled into ellipsoidal) ---
REFX_ANGULAR_LABEL(MslLatitude, latitude, geodetic_msl_family, 0, +1, AxisDomain::WrappedAngular90)
REFX_ANGULAR_LABEL(MslLongitude, longitude, geodetic_msl_family, 1, +1,
                   AxisDomain::WrappedAngular180)
REFX_SEMANTIC_LABEL(OrthometricHeight, altitude, geodetic_msl_family, 2, +1)

// --- Spherical ---
REFX_ANGULAR_LABEL(Azimuth, azimuth, spherical_family, 0, +1, AxisDomain::WrappedAngular360)
REFX_ANGULAR_LABEL(Elevation, elevation, spherical_family, 1, +1, AxisDomain::WrappedAngular90)
REFX_SEMANTIC_LABEL(Range, range, spherical_family, 2, +1)

}  // namespace labels
}  // namespace refx

#endif /* _REFX_FRAMES_LABELS_ */
