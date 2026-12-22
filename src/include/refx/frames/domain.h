#ifndef _REFX_FRAMES_DOMAIN_
#define _REFX_FRAMES_DOMAIN_

/**
 * @file domain.h
 * @brief Defines `AxisDomain`: the mathematical domain of a component (linear, bounded angle,
 * periodic angle).
 * @details Every axis label (see `labels.h`) carries a domain. The coordinate arithmetic uses it
 * to apply the correct logic to each component, e.g. the shortest-angle difference between two
 * longitudes, or the reflection of a latitude across a pole.
 */

namespace refx {

/**
 * @brief Defines the mathematical domain and properties of a single component.
 * @details This enumeration is a key part of the library's metaprogramming
 * infrastructure. It is carried by the axis labels to tag each component
 * of a vector or coordinate, allowing generic functions like the arithmetic
 * operators to apply mathematically correct logic at compile-time.
 *
 * For example, when subtracting two coordinates, this enum allows the operator to
 * perform standard linear subtraction for a `Linear` component but apply
 * specialized shortest-angle logic for a `WrappedAngular180` component (like
 * longitude), thus preventing critical errors in navigation calculations.
 */
enum class AxisDomain {
    /**
     * @brief A standard linear, Euclidean component where standard arithmetic applies.
     * @details This is the default for all components in Cartesian frames.
     * Examples: North component in NED, Altitude in LLA.
     */
    Linear,

    /**
     * @brief An angular component that is clamped to a 90-degree total range
     * (e.g., `[-90°, +90°]`).
     * @details Arithmetic operations may involve clamping or normalization.
     * Example: Geodetic latitude, Elevation.
     */
    WrappedAngular90,

    /**
     * @brief An angular component that wraps around at `±180°`.
     * @details Arithmetic on this component, especially subtraction, must use
     * shortest-angle logic to handle the discontinuity.
     * Example: Geodetic longitude.
     */
    WrappedAngular180,

    /**
     * @brief An angular component that wraps around at `360°`, typically in the
     * range `[0°, 360°)`.
     * @details Arithmetic involves modulo operations to handle the wrap-around.
     * Example: Azimuth.
     */
    WrappedAngular360,

    // --------- Radians ---------

    /**
     * @brief An angular component that is clamped to a pi/2 total range
     * (e.g., `[-pi/2°, +pi/2°]`).
     * @details Arithmetic operations may involve clamping or normalization.
     */
    WrappedAngularPi2,

    /**
     * @brief An angular component that wraps around at `±pi°`.
     * @details Arithmetic on this component, especially subtraction, must use
     * shortest-angle logic to handle the discontinuity.
     */
    WrappedAngularPi,

    /**
     * @brief An angular component that wraps around at `2*pi`, typically in the
     * range `[0°, 2*pi°)`.
     * @details Arithmetic involves modulo operations to handle the wrap-around.
     */
    WrappedAngular2Pi
};

}  // namespace refx

#endif /* _REFX_FRAMES_DOMAIN_ */
