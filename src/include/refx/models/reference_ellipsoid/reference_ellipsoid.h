#ifndef _REFX_MODELS_REFERENCE_ELLIPSOID_REFERENCE_ELLIPSOID_
#define _REFX_MODELS_REFERENCE_ELLIPSOID_REFERENCE_ELLIPSOID_

#include <cmath>
#include <string_view>

#include "ellipsoids.h"

/**
 * @file reference_ellipsoid.h
 * @brief Defines the ReferenceEllipsoid class for modeling the Earth's geometry.
 * @details This file provides the `refx::ReferenceEllipsoid` class: the defining constants of an
 * Earth-approximating ellipsoid, the quantities derived from them and the radii of curvature.
 * It is the single implementation of the ellipsoid geometry: the conversions between
 * Earth-centered frames, the `EarthModel` and the `GravityModel` all use it.
 *
 * The constants of the built-in ellipsoids are in `ellipsoids.h`.
 */

namespace refx {

/**
 * @brief A mathematical model of the Earth's shape as an oblate spheroid.
 * @tparam T The scalar type for all constants (e.g., `float`, `double`).
 *
 * @details An ellipsoid is a simplified mathematical surface that approximates the Earth's true
 * shape (the geoid). It serves as the fundamental geometric reference for a geodetic datum.
 *
 * It is defined by its semi-major axis `a` and inverse flattening `1/f` (plus the angular velocity
 * `ω` of the Earth, used by the gravity model). The semi-minor axis and the eccentricity are
 * **derived** from them, so that they are always consistent:
 * - `f = 1 / (1/f)`, `b = a (1 - f)`, `e = sqrt(f (2 - f))`.
 */
template <typename T = double>
struct ReferenceEllipsoid {
    /**
     * @brief Constructs a reference ellipsoid from its defining constants.
     * @param name The official name of the ellipsoid standard (e.g., "WGS-84"). Not copied: it
     * must outlive the ellipsoid (a string literal).
     * @param semi_major_axis The equatorial radius, denoted 'a', in [m].
     * @param inverse_flattening The inverse of the flattening factor, `1/f`.
     * @param angular_velocity The mean angular velocity of the Earth, `ω`, in [rad/s].
     * @param reference_epoch The official epoch for which the constants are defined. Not copied.
     */
    ReferenceEllipsoid(std::string_view name, T semi_major_axis, T inverse_flattening,
                       T angular_velocity, std::string_view reference_epoch)
        : m_semi_major_axis(semi_major_axis),
          m_inverse_flattening(inverse_flattening),
          m_angular_velocity(angular_velocity),
          m_reference_epoch(reference_epoch),
          m_name(name) {
        const T f = T(1) / m_inverse_flattening;
        m_semi_minor_axis = m_semi_major_axis * (T(1) - f);
        m_eccentricity = std::sqrt(f * (T(2) - f));
    }

    /**
     * @brief Constructs the ellipsoid from compile-time constants (e.g. `wgs84_ellipsoid`).
     * @tparam E A type with the static members `name`, `semi_major_axis`, `inverse_flattening`,
     * `angular_velocity`, `reference_epoch` (see `ellipsoids.h`).
     */
    template <typename E>
    static ReferenceEllipsoid from_constants() {
        return ReferenceEllipsoid(E::name, static_cast<T>(E::semi_major_axis),
                                  static_cast<T>(E::inverse_flattening),
                                  static_cast<T>(E::angular_velocity), E::reference_epoch);
    }

    /**
     * @brief The default constructor is deleted to ensure that an ellipsoid is
     * always explicitly initialized with a complete and valid set of constants.
     */
    ReferenceEllipsoid() = delete;

    // --- Defining constants ---

    /// @brief Returns the semi-major axis (equatorial radius 'a') in [m].
    T semi_major_axis() const { return m_semi_major_axis; }

    /// @brief Returns the inverse flattening `1/f`, a measure of the ellipsoid's compression.
    T inverse_flattening() const { return m_inverse_flattening; }

    /// @brief Returns the mean angular velocity of the Earth `ω` in [rad/s].
    T angular_velocity() const { return m_angular_velocity; }

    /// @brief Returns the reference epoch (e.g., "2024.00") for the constant definitions.
    std::string_view reference_epoch() const { return m_reference_epoch; }

    /// @brief Returns the official name of the reference ellipsoid (e.g., "WGS-84").
    std::string_view name() const { return m_name; }

    // --- Derived quantities ---

    /// @brief Returns the semi-minor axis (polar radius 'b') in [m], `a (1 - f)`.
    T semi_minor_axis() const { return m_semi_minor_axis; }

    /// @brief Returns the flattening `f`.
    T flattening() const { return T(1) / m_inverse_flattening; }

    /// @brief Returns the first eccentricity `e = sqrt(f (2 - f)) = sqrt(a²-b²)/a`.
    T eccentricity() const { return m_eccentricity; }

    /// @brief Returns the mean radius `(2a + b) / 3`, in [m].
    T mean_radius() const { return (2.0 * m_semi_major_axis + m_semi_minor_axis) / 3.0; }

    /**
     * @brief Computes the meridian radius of curvature at a given latitude.
     * @details This is the radius of the curve formed by slicing the ellipsoid along a
     * meridian (a line of constant longitude). It is essential for calculating how
     * North-South velocity translates into a change in latitude.
     * @param latitude The geodetic latitude in **radians**.
     * @return The meridian radius of curvature in [m].
     */
    T meridian_radius(T latitude) const {
        const T slat = std::sin(latitude);
        const T ecc_sqr = m_eccentricity * m_eccentricity;
        const T sin_sqr = slat * slat;
        const T num = m_semi_major_axis * (1.0 - ecc_sqr);
        const T den_inner = 1.0 - ecc_sqr * sin_sqr;
        // compute den^(3/2) as sqrt(den) * den
        const T den = std::sqrt(den_inner) * den_inner;
        return num / den;
    }

    /**
     * @brief Computes the transverse (or prime vertical) radius of curvature.
     * @details This is the radius of the curve formed by slicing the ellipsoid
     * perpendicular to the meridian at a given latitude. It is essential for
     * calculating how East-West velocity translates into a change in longitude.
     * @param latitude The geodetic latitude in **radians**.
     * @return The transverse radius of curvature in [m].
     */
    T normal_radius(T latitude) const {
        const T ecc_sqr = m_eccentricity * m_eccentricity;
        const T slat = std::sin(latitude);
        const T sin_sqr = slat * slat;
        const T den = std::sqrt(1.0 - ecc_sqr * sin_sqr);
        return m_semi_major_axis / den;
    }

   private:
    T m_semi_major_axis;
    T m_inverse_flattening;
    T m_angular_velocity;
    std::string_view m_reference_epoch;
    std::string_view m_name;
    T m_semi_minor_axis;
    T m_eccentricity;
};

/*==========================================================================*/
/*============== Pre-defined Reference Ellipsoid Standards =================*/
/*==========================================================================*/

/**
 * @brief The **World Geodetic System 1984 (WGS-84)** reference ellipsoid.
 * @details This is the standard reference ellipsoid for the Global Positioning System
 * (GPS) and is the most widely used datum in modern navigation, robotics, and GIS.
 * Unless an application specifically requires a different datum, this should be the
 * default choice. Constants: `wgs84_ellipsoid`.
 */
template <typename T = double>
struct ReferenceEllipsoidWGS84 : public ReferenceEllipsoid<T> {
    /// @brief Constructs a WGS-84 ellipsoid with its standard defining constants.
    ReferenceEllipsoidWGS84()
        : ReferenceEllipsoid<T>(ReferenceEllipsoid<T>::template from_constants<wgs84_ellipsoid>()) {
    }
};

/**
 * @brief The **Geodetic Reference System 1980 (GRS-80)** reference ellipsoid.
 * @details A global reference ellipsoid adopted by the International Union of Geodesy
 * and Geophysics. It is very similar to WGS-84, with minor differences in some
 * defining constants. It is widely used in geodesy and serves as the basis for
 * datums like NAD-83 and ETRS89. Constants: `grs80_ellipsoid`.
 */
template <typename T = double>
struct ReferenceEllipsoidGRS80 : public ReferenceEllipsoid<T> {
    /// @brief Constructs a GRS-80 ellipsoid with its standard defining constants.
    ReferenceEllipsoidGRS80()
        : ReferenceEllipsoid<T>(ReferenceEllipsoid<T>::template from_constants<grs80_ellipsoid>()) {
    }
};

}  // namespace refx

#endif /* _REFX_MODELS_REFERENCE_ELLIPSOID_REFERENCE_ELLIPSOID_ */
