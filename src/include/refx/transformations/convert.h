#ifndef _REFX_TRANSFORMATIONS_CONVERT_
#define _REFX_TRANSFORMATIONS_CONVERT_

#include "../frames/internal/validators.h"
#include "../geometry/coordinate.h"
#include "internal/frame_converter.hpp"
/**
 * @file convert.h
 * @brief Provides the high-level `frame_cast` function: re-labeling the axes of one frame.
 * @details `frame_cast` re-expresses a vector or coordinate in another convention of the **same
 * physical frame** (same instance) and the **same family**: e.g. NED <-> ENU, FRD <-> FLU,
 * LLA <-> LLD, camera optical <-> camera link. It is a zero-cost permutation of the components,
 * with sign changes, derived at compile time from the axis labels.
 *
 * @note It does not compile between different physical frames (two sensors, a sensor and the
 * body, the body and the local frame, two datums): those need a context (a `Rotation`, a
 * `Transformation`, an origin). Nor between families of the same frame (e.g. LLA -> ECEF,
 * AER -> NED): those need a model, use `refx::frame_transform`.
 */

namespace refx {

/**
 * @brief Re-expresses a vector or coordinate in another convention of the same frame.
 * @details It uses a syntax similar to C++'s `static_cast` for familiarity and ease of use.
 * The mapping between the components is derived from the labels of the two conventions: a
 * component is taken from the source component on the same abstract direction, negated if the
 * two labels point in opposite directions (e.g. `Up` vs `Down`).
 *
 * @tparam frameTo The destination frame (e.g., `enu`).
 * @tparam frameFrom The source frame (e.g., `ned`).
 * @tparam VecType The high-level template type (`Vector3D` or `Coordinate3D`).
 * @tparam T The underlying scalar type (e.g., `double`).
 * @param from The object (vector or coordinate) to be converted.
 * @return A new object of `VecType<frameTo, T>` representing the original quantity
 * in the new convention.
 */
template <typename frameTo, typename frameFrom, template <class, class> class VecType, typename T>
VecType<frameTo, T> frame_cast(const VecType<frameFrom, T>& from) {
    internal::FrameCastValidator<frameTo, frameFrom>::validate();
    if constexpr (is_same_instance_v<frameTo, frameFrom> && is_same_family_v<frameTo, frameFrom>) {
        return internal::FrameConverter<frameTo, frameFrom>::convert(from);
    } else {
        return VecType<frameTo, T>{};  // unreachable: the validator has already failed
    }
}

}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_CONVERT_ */
