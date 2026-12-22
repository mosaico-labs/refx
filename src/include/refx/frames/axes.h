#ifndef _REFX_FRAMES_AXES_
#define _REFX_FRAMES_AXES_

#include <cstddef>
#include <type_traits>

#include "labels.h"

/**
 * @file axes.h
 * @brief The convention of a frame: three labels of one family, validated at compile time.
 *
 * @details `axes<L0, L1, L2>` states which label each component (x, y, z) of a vector carries.
 * It is rejected at compile time if:
 * - the labels belong to different families (e.g. `axes<North, Right, Down>`);
 * - two labels lie on the same abstract direction (degenerate, e.g. `axes<North, South, Up>`);
 * - the family is Cartesian and the convention is left-handed (e.g. `axes<North, West, Down>`).
 *
 * The built-in conventions (`ned_axes`, `frd_axes`, `lla_axes`, ...) are defined here.
 */

namespace refx {

template <typename L0, typename L1, typename L2>
struct axes {
    static_assert(is_label_v<L0> && is_label_v<L1> && is_label_v<L2>,
                  "axes<> accepts only axis labels (see refx/frames/labels.h).");

    using family = typename L0::family;  ///< The family (vocabulary) of the convention.
    using label0 = L0;                   ///< Label of the first component.
    using label1 = L1;                   ///< Label of the second component.
    using label2 = L2;                   ///< Label of the third component.

    static_assert(std::is_same_v<family, typename L1::family> &&
                      std::is_same_v<family, typename L2::family>,
                  "All the labels of a frame must belong to the same family (vocabulary): e.g. "
                  "North (earth-local) and Right (body) cannot be mixed.");
    static_assert(L0::axis != L1::axis && L0::axis != L2::axis && L1::axis != L2::axis,
                  "Degenerate axes: two labels lie on the same abstract direction.");

    /// @brief Abstract direction (0..2) of each component.
    static constexpr std::size_t abstract_axis[3] = {L0::axis, L1::axis, L2::axis};
    /// @brief Sign of each component with respect to its abstract direction.
    static constexpr int sign[3] = {L0::sign, L1::sign, L2::sign};
    /// @brief Mathematical domain of each component.
    static constexpr AxisDomain domain[3] = {L0::domain, L1::domain, L2::domain};

    /// @brief Determinant of the signed permutation from the abstract basis: +1 if right-handed.
    static constexpr int handedness() {
        const bool even = (L0::axis == 0 && L1::axis == 1) || (L0::axis == 1 && L1::axis == 2) ||
                          (L0::axis == 2 && L1::axis == 0);
        return (even ? 1 : -1) * L0::sign * L1::sign * L2::sign;
    }
    static_assert(!family::cartesian || handedness() == 1,
                  "Cartesian frames must be right-handed.");

    /// @brief Index of the component lying on the abstract direction `a`.
    static constexpr std::size_t slot_of(std::size_t a) {
        return abstract_axis[0] == a ? 0 : (abstract_axis[1] == a ? 1 : 2);
    }
};

namespace internal {
template <typename T>
struct is_axes : std::false_type {};
template <typename L0, typename L1, typename L2>
struct is_axes<axes<L0, L1, L2>> : std::true_type {};
}  // namespace internal

/// @brief `true` if `T` is an `axes<>` convention.
template <typename T>
inline constexpr bool is_axes_v = internal::is_axes<T>::value;

//==============================================================================
// Built-in conventions
//==============================================================================
// Each convention lists the named accessors it gives to Vector3D and Coordinate3D, in any frame
// that uses it (built-in or user-defined). x(), y(), z() are always available as well.

// --- Earth-local ---
/// @brief Accessors: north(), east(), down().
using ned_axes = axes<labels::North, labels::East, labels::Down>;
/// @brief Accessors: east(), north(), up().
using enu_axes = axes<labels::East, labels::North, labels::Up>;
/// @brief Accessors: north(), west(), up().
using nwu_axes = axes<labels::North, labels::West, labels::Up>;

// --- Body / sensor ---
/// @brief Accessors: forward(), right(), down().
using frd_axes = axes<labels::Forward, labels::Right, labels::BodyDown>;
/// @brief Accessors: forward(), left(), up().
using flu_axes = axes<labels::Forward, labels::Left, labels::BodyUp>;
/// @brief Accessors: right(), forward(), up().
using rfu_axes = axes<labels::Right, labels::Forward, labels::BodyUp>;
/// @brief Accessors: right(), down(), forward() (camera optical).
using rdf_axes = axes<labels::Right, labels::BodyDown, labels::Forward>;
/// @brief Accessors: surge(), sway(), heave().
using ssh_axes = axes<labels::Surge, labels::Sway, labels::Heave>;

// --- Wander azimuth ---
/// @brief Accessors: x(), y(), z() only.
using wa_ned_axes = axes<labels::WanderNorth, labels::WanderEast, labels::WanderDown>;
/// @brief Accessors: x(), y(), z() only.
using wa_enu_axes = axes<labels::WanderEast, labels::WanderNorth, labels::WanderUp>;

// --- Earth-centered ---
/// @brief Accessors: x(), y(), z() only.
using ecef_axes = axes<labels::ToGreenwich, labels::ToEast90, labels::ToNorthPole>;
/// @brief Accessors: Coordinate3D: latitude(), longitude(), altitude(); Vector3D: delta_latitude(),
/// delta_longitude(), delta_altitude().
using lla_axes = axes<labels::Latitude, labels::Longitude, labels::EllipsoidalHeight>;
/// @brief Accessors: Coordinate3D: latitude(), longitude(), down(); Vector3D: delta_latitude(),
/// delta_longitude(), delta_down().
using lld_axes = axes<labels::Latitude, labels::Longitude, labels::EllipsoidalDepth>;
/// @brief Accessors: Coordinate3D: latitude(), longitude(), altitude() (orthometric); Vector3D:
/// delta_latitude(), delta_longitude(), delta_altitude().
using lla_msl_axes = axes<labels::MslLatitude, labels::MslLongitude, labels::OrthometricHeight>;

// --- Spherical ---
/// @brief Accessors: Coordinate3D: azimuth(), elevation(), range(); Vector3D: delta_azimuth(),
/// delta_elevation(), delta_range().
using aer_axes = axes<labels::Azimuth, labels::Elevation, labels::Range>;

/**
 * @brief The canonical convention of a family, used internally as the pivot of conversions.
 * @details Specialize it for user-defined families that take part in `frame_transform`.
 */
template <typename Family>
struct canonical_axes;

template <>
struct canonical_axes<earth_local_family> {
    using type = ned_axes;
};
template <>
struct canonical_axes<body_family> {
    using type = frd_axes;
};
template <>
struct canonical_axes<wander_family> {
    using type = wa_ned_axes;
};
template <>
struct canonical_axes<geocentric_family> {
    using type = ecef_axes;
};
template <>
struct canonical_axes<geodetic_family> {
    using type = lla_axes;
};
template <>
struct canonical_axes<geodetic_msl_family> {
    using type = lla_msl_axes;
};
template <>
struct canonical_axes<spherical_family> {
    using type = aer_axes;
};

template <typename Family>
using canonical_axes_t = typename canonical_axes<Family>::type;

/**
 * @brief `true` for Cartesian families whose canonical convention is "x forward / north,
 * y right / east, z down": spherical coordinates (azimuth from x towards y, elevation above the
 * x-y plane) can be converted to/from them.
 */
template <typename Family>
inline constexpr bool supports_spherical_v =
    std::is_same_v<Family, earth_local_family> || std::is_same_v<Family, body_family> ||
    std::is_same_v<Family, wander_family>;

}  // namespace refx

#endif /* _REFX_FRAMES_AXES_ */
