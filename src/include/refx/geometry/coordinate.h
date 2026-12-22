#ifndef _REFX_GEOMETRY_COORDINATE_
#define _REFX_GEOMETRY_COORDINATE_

#include <type_traits>

#include "../frames/frames.h"
#include "../frames/internal/traits.h"
#include "../frames/internal/validators.h"
#include "../geometry/vector.h"
#include "../internal/always_false.h"
#include "../math/angles.h"

/**
 * @file coordinate.h
 * @brief Defines the Coordinate3D class for representing type-safe 3D positions.
 * @details This file introduces `refx::Coordinate3D`, a class designed to represent
 * a point or position in a specific reference frame. It is the conceptual counterpart
 * to `refx::Vector3D`.
 *
 * The key distinction is semantic and enforced by the type system:
 * - `Vector3D`: Represents quantities in a vector space (e.g., displacement,
 * velocity, force). Standard vector arithmetic (addition, scaling) is always valid.
 * - `Coordinate3D`: Represents a position in an affine space (a point). Vector
 * arithmetic is not always meaningful (e.g., adding two GPS coordinates).
 */

namespace refx {

namespace internal {

/// @brief Base of a coordinate in a non-Cartesian frame: container + coordinate accessors.
template <typename Frame, typename T>
using coordinate_accessors_t = typename frame_axes_t<Frame>::label0::template coordinate_accessor<
    typename frame_axes_t<Frame>::label1::template coordinate_accessor<
        typename frame_axes_t<Frame>::label2::template coordinate_accessor<VectorContainer3D<T>, 2>,
        1>,
    0>;

/**
 * @brief Base of `Coordinate3D<Frame, T>`.
 * @details In a Cartesian frame a coordinate is built on `Vector3D` (same accessors). In a
 * non-Cartesian frame (e.g. `lla`, `aer`) it is built directly on the data container, so that
 * vector operations (dot, cross, ...) do not apply to it, and its accessors are the coordinate
 * ones (`latitude()`, not `delta_latitude()`).
 */
template <typename Frame, typename T, bool Cartesian = is_cartesian_frame_v<Frame>>
struct coordinate_base {
    using type = Vector3D<Frame, T>;
};
template <typename Frame, typename T>
struct coordinate_base<Frame, T, false> {
    using type = coordinate_accessors_t<Frame, T>;
};

template <typename Frame, typename T>
using coordinate_base_t = typename coordinate_base<Frame, T>::type;

}  // namespace internal

/**
 * @brief A type-safe representation of a 3D position in a specific reference frame.
 * @tparam Frame The reference frame (e.g., `ned`, `enu`, `lla`, or a user-defined frame).
 * @tparam T The underlying scalar type for the components (e.g., `float`, `double`).
 *
 * @details There is a single class template for all frames. Its accessors are generated from
 * the labels of the frame convention, e.g.:
 * | Frame          | Accessors                                                         |
 * |----------------|-------------------------------------------------------------------|
 * | `ned`          | `north()`, `east()`, `down()`                                     |
 * | `lla`          | `latitude()`, `longitude()` (degrees, or `AngleUnit`), `altitude()` |
 * | `lld`          | `latitude()`, `longitude()`, `down()`                             |
 * | `aer`          | `azimuth()`, `elevation()`, `range()`                             |
 *
 * Angular components are stored in degrees; their accessors accept an optional `AngleUnit`.
 * Positions are not allowed on frames without a fixed origin (e.g. `local_level`).
 */
template <typename Frame, typename T = double>
struct Coordinate3D : public internal::coordinate_base_t<Frame, T> {
    static_assert(frame_traits<Frame>::allows_points,
                  "Coordinate3D is not allowed on a frame without a fixed origin (e.g. a "
                  "local_level frame, which moves with the vehicle): only vectors and "
                  "rotations can be expressed in it.");

    using base_type = internal::coordinate_base_t<Frame, T>;
    typedef Frame frame;
    typedef T scalar_type;
    using container_type = typename internal::VectorContainer3D<T>::container_type;
    /// @brief Inherits all constructors (components in the order of the frame convention).
    using base_type::base_type;

    /**
     * @brief Constructs a coordinate from components whose angles are given in radians.
     * @details Only available for frames with angular components (e.g. `lla`, `aer`): angular
     * components are converted to degrees, linear ones are kept.
     */
    static Coordinate3D from_radians(T x, T y, T z) {
        static_assert(internal::has_angular_component<Frame>(),
                      "from_radians is only available for frames with angular components.");
        return Coordinate3D(internal::component_from_radians<Frame, 0>(x),
                            internal::component_from_radians<Frame, 1>(y),
                            internal::component_from_radians<Frame, 2>(z));
    }

    /**
     * @brief Provides const access to the underlying data container.
     * @return A const reference to the internal `std::array` storing the components in the order
     * of the frame convention.
     */
    const container_type& data() const { return internal::VectorContainer3D<T>::data; }

    /// @brief The position vector of the coordinate (Cartesian frames only).
    Vector3D<Frame, T> as_vector() const {
        static_assert(is_cartesian_frame_v<Frame>,
                      "as_vector is only available for coordinates in Cartesian frames.");
        return *this;
    }
};

/* =========================================================================
   OPERATORS FOR MATHEMATICALLY CONSISTENT COORDINATE ARITHMETIC
   ========================================================================= */

/**
 * @brief Disabled operator to prevent the addition of two absolute coordinates.
 * @details In affine geometry, the addition of two points (positions) is a
 * mathematically undefined and physically meaningless operation. It prevents logical
 * errors at compile-time, such as attempting to add two GPS coordinates together.
 * @return This operator is deleted and will cause a compile-time error if used.
 */
template <typename Frame1, typename Frame2, typename T>
Coordinate3D<Frame1, T> operator+(const Coordinate3D<Frame1, T>& a,
                                  const Coordinate3D<Frame2, T>& b) {
    static_assert(internal::always_false_v<Frame1, Frame2, T>,
                  "The summation between two Coordinate3D is not allowed. Maybe you wanted to sum "
                  "two Vector3D. Check the documentation for details.");
}

/**
 * @brief Computes the displacement vector between two coordinates.
 * @details This operator correctly implements the mathematical principle that the
 * difference between two points (`to - from`) is a displacement vector. The
 * underlying implementation uses the domain of each component of `Frame`.
 *
 * - For **linear frames** (e.g., `NED`, `ECEF`), this performs a standard
 * component-wise subtraction, yielding a true Euclidean `Vector3D`.
 * - For **non-linear frames** (e.g., `LLA`), this yields a `Vector3D<lla>` which represents
 * the coordinate increment `{Δlat, Δlon, Δalt}`. Periodic components (longitude, azimuth)
 * use the shortest-angle difference (e.g. across the antimeridian); bounded components
 * (latitude, elevation) use the plain difference.
 *
 * @param a The destination coordinate (`to`).
 * @param b The origin coordinate (`from`).
 * @return A `Vector3D<Frame, T>` representing the displacement from `b` to `a`.
 */
template <typename Frame1, typename Frame2, typename T>
Vector3D<Frame1, T> operator-(const Coordinate3D<Frame1, T>& a, const Coordinate3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    const auto d = internal::CoordinateOperator<Frame1, T>::difference(
        {a.x(), a.y(), a.z()}, {b.x(), b.y(), b.z()});
    return Vector3D<Frame1, T>(d[0], d[1], d[2]);
}

/**
 * @brief Translates a coordinate by a displacement vector.
 * @details This operator correctly implements the mathematical principle that adding
 * a displacement vector to a point yields a new point. The underlying implementation
 * uses the domain of each component of `Frame`.
 *
 * - For **linear frames**, this is a standard component-wise addition.
 * - For **non-linear frames**, this applies the increment to the coordinate and normalizes
 * the result: periodic components (longitude, azimuth) are wrapped into their range, and a
 * bounded component crossing its limit (e.g. latitude beyond a pole) is reflected back, with
 * the coupled periodic component shifted by 180°. For example
 * `(lat 80°, lon 10°) + (Δlat 20°, Δlon 0°) = (lat 80°, lon -170°)`.
 *
 * @param a The starting coordinate (point).
 * @param b The displacement vector to apply.
 * @return A new `Coordinate3D<Frame, T>` representing the translated position.
 */
template <typename Frame1, typename Frame2, typename T>
Coordinate3D<Frame1, T> operator+(const Coordinate3D<Frame1, T>& a, const Vector3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    const auto res = internal::CoordinateOperator<Frame1, T>::translate(
        {a.x(), a.y(), a.z()}, {b.x(), b.y(), b.z()});
    return Coordinate3D<Frame1, T>(res[0], res[1], res[2]);
}

/**
 * @brief Translates a coordinate by a displacement vector (commutative version).
 * @details Provides a commutative version of the `Coordinate + Vector` operation for
 * convenience and completeness.
 * @param a The displacement vector to apply.
 * @param b The starting coordinate (point).
 * @return A new `Coordinate3D<Frame, T>` representing the translated position.
 */
template <typename Frame1, typename Frame2, typename T>
Coordinate3D<Frame1, T> operator+(const Vector3D<Frame1, T>& a, const Coordinate3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    // Forward the call to the canonical version.
    return b + a;
}

}  // namespace refx

#endif /* _REFX_GEOMETRY_COORDINATE_ */
