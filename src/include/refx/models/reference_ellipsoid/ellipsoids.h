#ifndef _REFX_MODELS_REFERENCE_ELLIPSOID_ELLIPSOIDS_
#define _REFX_MODELS_REFERENCE_ELLIPSOID_ELLIPSOIDS_

/**
 * @file ellipsoids.h
 * @brief The defining constants of the built-in reference ellipsoids, as compile-time values.
 * @details This is the **single source** of the ellipsoid constants of refx:
 * - the datums of the frames (`wgs84_datum`, `etrs89_datum`) refer to these types, so that the
 *   conversions between Earth-centered frames know their ellipsoid at compile time;
 * - the runtime `ReferenceEllipsoid<T>` (and the `EarthModel` / `GravityModel` built on it) is
 *   constructed from them.
 *
 * Only the **defining** constants are stored (`a`, `1/f`, `ω`); every derived quantity (`b`, `f`,
 * `e`, the radii of curvature) is computed by `ReferenceEllipsoid<T>`, in one place.
 *
 * This header has no dependencies, so that the frame definitions can include it.
 *
 * A user ellipsoid is a struct with the same members:
 * @code
 * struct my_ellipsoid {
 *     static constexpr const char* name = "MY-ELL";
 *     static constexpr double semi_major_axis = 6378137.0;
 *     static constexpr double inverse_flattening = 298.257;
 *     static constexpr double angular_velocity = 7.292115e-5;
 *     static constexpr const char* reference_epoch = "2000.00";
 * };
 * @endcode
 */

namespace refx {

/// @brief The **WGS-84** ellipsoid (GPS).
struct wgs84_ellipsoid {
    static constexpr const char* name = "WGS-84";
    static constexpr double semi_major_axis = 6378137.0;         ///< a [m]
    static constexpr double inverse_flattening = 298.257223563;  ///< 1/f
    static constexpr double angular_velocity = 7.292115e-5;      ///< ω [rad/s]
    static constexpr const char* reference_epoch = "2024.00";
};

/// @brief The **GRS-80** ellipsoid (ETRS89, NAD83).
struct grs80_ellipsoid {
    static constexpr const char* name = "GRS-80";
    static constexpr double semi_major_axis = 6378137.0;         ///< a [m]
    static constexpr double inverse_flattening = 298.257222101;  ///< 1/f
    static constexpr double angular_velocity = 7.292115e-5;      ///< ω [rad/s]
    static constexpr const char* reference_epoch = "1989.00";
};

}  // namespace refx

#endif /* _REFX_MODELS_REFERENCE_ELLIPSOID_ELLIPSOIDS_ */
