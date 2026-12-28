#ifndef _REFX_GEOMETRY_VECTOR_
#define _REFX_GEOMETRY_VECTOR_

#include <array>
#include <cstddef>

#include "../frames/frames.h"
#include "../frames/internal/traits.h"
#include "../frames/internal/validators.h"
#include "../math/angles.h"
#include "internal/operators.h"
#include "internal/vector_base.h"

/**
 * @file vector.h
 * @brief Defines a compile-time, frame-aware 3D vector class.
 * @details This file provides the core `refx::Vector3D` class. Its key feature is
 * **frame awareness**, which leverages the C++ type system to prevent common and often
 * hard-to-debug errors arising from mixing vectors from different coordinate frames.
 *
 * There is a single class template for all frames. Its semantic accessors are generated from the
 * labels of the frame convention (see `refx/frames/labels.h`): `Vector3D<ned>` has `.north()`,
 * `.east()`, `.down()`; `Vector3D<frd>` has `.forward()`, `.right()`, `.down()`; a vector in a
 * non-Cartesian frame (a difference of coordinates) has `delta_` accessors, e.g.
 * `Vector3D<lla>::delta_latitude()`. The generic accessors `.x()`, `.y()`, `.z()` are always
 * available. A user-defined frame gets its accessors with no extra code.
 *
 * All arithmetic operators are overloaded to enforce that operations are only performed
 * between vectors of the same frame, failing at compile-time otherwise.
 */

namespace refx {

namespace internal {

/**
 * @brief Base of `Vector3D<Frame, T>`: the data container plus one accessor mixin per label.
 * @details The mixins form a single inheritance chain (no empty-base layout issues): the vector
 * stays a plain array of three scalars.
 */
template <typename Frame, typename T>
using vector_base_t = typename frame_axes_t<Frame>::label0::template vector_accessor<
    typename frame_axes_t<Frame>::label1::template vector_accessor<
        typename frame_axes_t<Frame>::label2::template vector_accessor<VectorContainer3D<T>, 2>, 1>,
    0>;

/// @brief Converts the I-th component of a frame from radians, if it is an angle in degrees.
template <typename Frame, std::size_t I, typename T>
T component_from_radians(T value) {
    if constexpr (is_degree_domain(frame_axes_t<Frame>::domain[I])) {
        return rad2deg(value);
    } else {
        return value;
    }
}

template <typename Frame>
constexpr bool has_angular_component() {
    return is_degree_domain(frame_axes_t<Frame>::domain[0]) ||
           is_degree_domain(frame_axes_t<Frame>::domain[1]) ||
           is_degree_domain(frame_axes_t<Frame>::domain[2]);
}

}  // namespace internal

/**
 * @brief A type-safe, 3D vector defined in a specific reference frame.
 * @tparam Frame The coordinate frame of the vector (e.g., `refx::ned`, `refx::frd`, or a
 * user-defined `refx::frame<Axes, Instance>`).
 * @tparam T The underlying scalar type for the vector's components (e.g., `float`, `double`).
 *
 * @details The benefit of this class is that it encodes the reference frame into the
 * type itself. This allows the compiler to catch logical errors, such as adding a
 * vector in the robot's body frame (`frd`) to a vector in a global navigation
 * frame (`ned`).
 *
 * Besides `.x()`, `.y()`, `.z()`, the vector has one named accessor per axis label of its frame
 * (mutable and const), e.g.:
 * | Frame                 | Accessors                                                   |
 * |-----------------------|-------------------------------------------------------------|
 * | `ned` / `enu` / `nwu` | `north()`, `east()`, `down()` / `up()`, `west()`            |
 * | `frd` / `flu` / `rfu` | `forward()`, `right()` / `left()`, `down()` / `up()`        |
 * | `ssh`                 | `surge()`, `sway()`, `heave()`                              |
 * | `lla` / `lld`         | `delta_latitude()`, `delta_longitude()`, `delta_altitude()` /
 * `delta_down()` | | `aer`                 | `delta_azimuth()`, `delta_elevation()`,
 * `delta_range()`     |
 *
 * Angular `delta_` accessors accept an optional `AngleUnit` (degrees by default).
 */
template <typename Frame, typename T = double>
struct Vector3D : public internal::vector_base_t<Frame, T> {
    using base_type = internal::vector_base_t<Frame, T>;  ///< container + accessor mixins
    typedef Frame frame;                                  ///< The frame of the vector.
    using scalar_type = T;                                ///< The scalar type.
    using container_type =
        typename internal::VectorContainer3D<T>::container_type;  ///< The underlying data
                                                                  ///< container.
    using base_type::base_type;

    /**
     * @brief Constructs a vector from its components, in the order of the frame convention.
     * @param x First component (e.g. North for `ned`, Forward for `frd`) (default: 0).
     * @param y Second component (default: 0).
     * @param z Third component (default: 0).
     */
    Vector3D(T x = 0, T y = 0, T z = 0) : base_type(x, y, z) {}

    /**
     * @brief Constructs a vector from components whose angles are given in radians.
     * @details Only available for frames with angular components (e.g. a difference of `lla`
     * coordinates): angular components are converted to degrees, linear ones are kept.
     */
    static Vector3D from_radians(T x, T y, T z) {
        static_assert(internal::has_angular_component<Frame>(),
                      "from_radians is only available for frames with angular components.");
        return Vector3D(internal::component_from_radians<Frame, 0>(x),
                        internal::component_from_radians<Frame, 1>(y),
                        internal::component_from_radians<Frame, 2>(z));
    }

    /**
     * @brief Provides const access to the underlying data container.
     * @return A const reference to the internal `std::array` storing the components in the order
     * of the frame convention.
     */
    const container_type& data() const { return internal::VectorContainer3D<T>::data; }
};

/* ========================================================================== */
/* =================== USER-FACING VECTOR OPERATORS ========================= */
/* ========================================================================== */

/**
 * @brief Performs compile-time safe, trait-aware vector addition.
 * @details This operator serves as the user-facing entry point for vector addition.
 * It enforces that both operands belong to the exact same reference frame, failing
 * at compile-time if they do not match.
 *
 * The actual calculation is delegated to the `internal::FramedVecOperator`, which performs a
 * plain component-wise addition.
 *
 * @tparam Frame The shared reference frame of the vectors.
 * @tparam T The scalar type of the vectors.
 * @param a The left-hand side vector.
 * @param b The right-hand side vector.
 * @return A new `Vector3D<Frame, T>` containing the trait-aware sum.
 * @warning A compile-time error will occur if `a` and `b` have different frame types.
 */

template <typename Frame1, typename Frame2, typename T>
Vector3D<Frame1, T> operator+(const Vector3D<Frame1, T>& a, const Vector3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    return internal::FramedVecOperator<Vector3D<Frame1, T>>::add(a, b);
}

/**
 * @brief Performs compile-time safe, trait-aware vector sign change.
 * @details This operator serves as the user-facing entry point for vector sign change.
 *
 * @tparam Frame The shared reference frame of the vectors.
 * @tparam T The scalar type of the vectors.
 * @param v The vector to be sign-changed.
 * @return A new `Vector3D<Frame, T>` containing the trait-aware opposite vector.
 */
template <typename Frame, typename T>
Vector3D<Frame, T> operator-(const Vector3D<Frame, T>& v) {
    return static_cast<T>(-1.0) * v;
}

/**
 * @brief Performs compile-time safe, trait-aware vector subtraction.
 * @details This operator serves as the user-facing entry point for vector subtraction.
 * It enforces that both operands belong to the same reference frame.
 *
 * The calculation is delegated to the `internal::FramedVecOperator`, which performs a
 * plain component-wise subtraction. (The shortest-angle logic for periodic components
 * applies to the difference between two *coordinates*, see `Coordinate3D`.)
 *
 * @tparam Frame The shared reference frame of the vectors.
 * @tparam T The scalar type of the vectors.
 * @param a The minuend (vector to subtract from).
 * @param b The subtrahend (vector to subtract).
 * @return A new `Vector3D<Frame, T>` containing the trait-aware difference.
 * @warning A compile-time error will occur if `a` and `b` have different frame types.
 */
template <typename Frame1, typename Frame2, typename T>
Vector3D<Frame1, T> operator-(const Vector3D<Frame1, T>& a, const Vector3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    return internal::FramedVecOperator<Vector3D<Frame1, T>>::sub(a, b);
}

/**
 * @brief Performs trait-aware scalar multiplication (vector * scalar).
 * @details Scales a vector by a scalar value (plain component-wise product).
 * @tparam Frame The reference frame of the vector.
 * @tparam T The scalar type.
 * @param a The vector to be scaled.
 * @param b The scalar multiplier.
 * @return A new `Vector3D<Frame, T>` representing the scaled vector.
 */
template <typename Frame, typename T>
Vector3D<Frame, T> operator*(const Vector3D<Frame, T>& a, T b) {
    return internal::FramedVecOperator<Vector3D<Frame, T>>::scalar_mul(a, b);
}

/**
 * @brief Performs trait-aware scalar multiplication (scalar * vector).
 * @details Scales a vector by a scalar value. This is the commutative version of
 * the `vector * scalar` operator.
 * @tparam Frame The reference frame of the vector.
 * @tparam T The scalar type.
 * @param a The scalar multiplier.
 * @param b The vector to be scaled.
 * @return A new `Vector3D<Frame, T>` representing the scaled vector.
 */
template <typename Frame, typename T>
Vector3D<Frame, T> operator*(T a, const Vector3D<Frame, T>& b) {
    return internal::FramedVecOperator<Vector3D<Frame, T>>::scalar_mul(a, b);
}

/**
 * @brief Performs trait-aware scalar division (vector / scalar).
 * @details Divides each component of the vector by a scalar value. The operation
 * is handled by the `internal::FramedVecOperator`.
 * @tparam Frame The reference frame of the vector.
 * @tparam T The scalar type.
 * @param a The vector dividend.
 * @param b The scalar divisor.
 * @return A new `Vector3D<Frame, T>` with each component divided by `b`.
 * @note This function does not check for division by zero.
 */
template <typename Frame, typename T>
Vector3D<Frame, T> operator/(const Vector3D<Frame, T>& a, T b) {
    return internal::FramedVecOperator<Vector3D<Frame, T>>::scalar_div(a, b);
}

/**
 * @brief Computes the geometric cross product of two vectors.
 * @details The cross product produces a new vector that is orthogonal to both input
 * vectors, following the right-hand rule.
 *
 * @tparam Frame The shared reference frame of the vectors.
 * @tparam T The scalar type.
 * @param a The left-hand side vector in the cross product (`a x b`).
 * @param b The right-hand side vector in the cross product (`a x b`).
 * @return `a x b`, a new `Vector3D<Frame, T>` representing the orthogonal vector.
 * @note This operation is only defined for vectors in Cartesian reference frames
 * (e.g., `NED`, `FRD`, `ECEF`): using it on non-Cartesian types like `Vector3D<lla>` is a
 * compile-time error, as is using it with `a` and `b` of different frame types.
 */
template <typename Frame1, typename Frame2, typename T>
Vector3D<Frame1, T> cross(const Vector3D<Frame1, T>& a, const Vector3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    internal::CartesianFrameValidator<Frame1>::validate();
    return Vector3D<Frame1, T>(a.y() * b.z() - a.z() * b.y(), a.z() * b.x() - a.x() * b.z(),
                               a.x() * b.y() - a.y() * b.x());
}

/**
 * @brief Computes the geometric dot product of two vectors.
 *
 * @tparam Frame The shared reference frame of the vectors.
 * @tparam T The scalar type.
 * @param a The left-hand side vector in the dot product (`a · b`).
 * @param b The right-hand side vector in the dot product (`a · b`).
 * @return a scalar representing the dot product `a . b`.
 * @note This operation is only defined for vectors in Cartesian reference frames
 * (e.g., `NED`, `FRD`, `ECEF`): using it on non-Cartesian types like `Vector3D<lla>` is a
 * compile-time error, as is using it with `a` and `b` of different frame types.
 */
template <typename Frame1, typename Frame2, typename T>
T dot(const Vector3D<Frame1, T>& a, const Vector3D<Frame2, T>& b) {
    internal::FrameValidator<Frame1, Frame2>::validate();
    internal::CartesianFrameValidator<Frame1>::validate();
    return T(a.x() * b.x() + a.y() * b.y() + a.z() * b.z());
}

}  // namespace refx

#endif /* _REFX_GEOMETRY_VECTOR_ */
