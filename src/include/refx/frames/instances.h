#ifndef _REFX_FRAMES_INSTANCES_
#define _REFX_FRAMES_INSTANCES_

#include <type_traits>

#include "../models/reference_ellipsoid/ellipsoids.h"

/**
 * @file instances.h
 * @brief Frame instances: the *physical* frames a convention is attached to.
 *
 * @details Two frames are the same physical frame if and only if they have the same instance.
 * This is what `frame_cast` checks: it re-labels the axes of one physical frame, and refuses to
 * "convert" between different physical frames (two sensors, a sensor and the body, two local
 * origins, two datums), which always requires a context (a rotation, a calibration, an origin).
 *
 * Instances are plain tag types. Users can define their own (e.g. one per vehicle, or one per
 * local origin) to reach the safety level their application needs:
 * @code
 * struct drone2 {};                                   // a second vehicle
 * struct drone2_frd : refx::frame<refx::frd_axes, drone2> {};
 * @endcode
 */

namespace refx {

//==============================================================================
// Earth: datums
//==============================================================================

/**
 * @brief The WGS-84 datum. Instance of the built-in Earth-centered frames (`ecef`, `lla`, `lld`).
 * @details The datum (not only its ellipsoid) is the instance: two realizations sharing almost
 * the same ellipsoid (e.g. WGS-84 and ETRS89) differ by about one meter at the ground.
 */
struct wgs84_datum {
    static constexpr auto name = "wgs84";
    /// The ellipsoid of the datum: its constants are defined once, in `ellipsoids.h`.
    using ellipsoid = wgs84_ellipsoid;
};

/// @brief The ETRS89 datum (European Terrestrial Reference System 1989, GRS-80 ellipsoid).
struct etrs89_datum {
    static constexpr auto name = "etrs89";
    using ellipsoid = grs80_ellipsoid;
};

//==============================================================================
// Local frames
//==============================================================================

/// @brief Default tag for local instances: the single local origin of the application.
struct default_origin {};

/**
 * @brief A local tangent plane anchored to a **fixed** origin on a datum.
 * @details The value of the origin is a runtime argument of the conversions; the type only carries
 * its identity (`Tag`) and its datum. Positions (`Coordinate3D`) and vectors are both allowed.
 * @tparam Datum The datum of the origin.
 * @tparam Tag Distinguishes different origins on the same datum (opt-in, default: one origin).
 */
template <typename Datum, typename Tag = default_origin>
struct local_tangent {
    using datum = Datum;
    using origin_tag = Tag;
};

/**
 * @brief A local level frame that **moves** with an entity (e.g. the n-frame of an INS).
 * @details Its axes point North/East/Down at the *current* position of the entity, so it has no
 * fixed origin: vectors (velocities, accelerations) and rotations can be expressed in it, but
 * positions cannot. `Coordinate3D` on a `local_level` frame does not compile.
 * @tparam Datum The datum the directions refer to.
 * @tparam Tag Distinguishes the entities the frame moves with.
 */
template <typename Datum, typename Tag = default_origin>
struct local_level {
    using datum = Datum;
    using origin_tag = Tag;
    static constexpr bool allows_points = false;
};

/**
 * @brief The wander-azimuth frame: same origin as the local frame, horizontal axes rotated by the
 * (time-varying) wander angle. It is a different physical frame from the local tangent frame:
 * going to/from it requires a `Rotation`.
 */
template <typename Datum, typename Tag = default_origin>
struct wander_azimuth {
    using datum = Datum;
    using origin_tag = Tag;
};

//==============================================================================
// Body and sensors
//==============================================================================

/// @brief The vehicle body. Instance of the built-in body frames (`frd`, `flu`, `rfu`, `ssh`).
struct vehicle_body {};

/// @brief The IMU. Instance of the built-in `imu` frame.
struct imu_sensor {};

/// @brief The camera. Instance of the built-in `camera` (optical) and `camera_link` frames.
struct camera_sensor {};

//==============================================================================
// Instance traits
//==============================================================================

namespace internal {
template <typename I, typename = void>
struct is_datum : std::false_type {};
template <typename I>
struct is_datum<I, std::void_t<typename I::ellipsoid>> : std::true_type {};

template <typename I, typename = void>
struct instance_datum {
    using type = void;
};
template <typename I>
struct instance_datum<I, std::void_t<typename I::datum>> {
    using type = typename I::datum;
};

template <typename I, typename = void>
struct instance_allows_points : std::true_type {};
template <typename I>
struct instance_allows_points<I, std::void_t<decltype(I::allows_points)>>
    : std::bool_constant<I::allows_points> {};

template <typename I>
struct is_local_tangent : std::false_type {};
template <typename D, typename Tag>
struct is_local_tangent<local_tangent<D, Tag>> : std::true_type {};
}  // namespace internal

/// @brief `true` if the instance is an Earth datum (it carries an ellipsoid).
template <typename I>
inline constexpr bool is_datum_v = internal::is_datum<I>::value;

/// @brief The datum a local instance refers to (`void` if none).
template <typename I>
using instance_datum_t = typename internal::instance_datum<I>::type;

/// @brief `false` for instances without a fixed origin (e.g. `local_level`).
template <typename I>
inline constexpr bool instance_allows_points_v = internal::instance_allows_points<I>::value;

/// @brief `true` if the instance is a `local_tangent<Datum, Tag>`.
template <typename I>
inline constexpr bool is_local_tangent_v = internal::is_local_tangent<I>::value;

}  // namespace refx

#endif /* _REFX_FRAMES_INSTANCES_ */
