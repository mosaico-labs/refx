#ifndef _REFX_TRANSFORMATIONS_INTERNAL_SHUFFLER_HELPER_
#define _REFX_TRANSFORMATIONS_INTERNAL_SHUFFLER_HELPER_

#include <cstddef>
#include <type_traits>

#include "../../frames/internal/traits.h"

namespace refx {
namespace internal {

/**
 * @brief Value of the source vector/coordinate along the I-th label of the target frame.
 * @details The target label lies on an abstract direction of the family: the source component
 * lying on the same direction is taken, negated if the two labels have opposite signs. The same
 * logic serves Cartesian frames (North vs South) and semantic ones (EllipsoidalHeight vs
 * EllipsoidalDepth).
 */
template <typename To, std::size_t I, typename From, typename V>
constexpr auto value_along(const V& v) {
    using A = frame_axes_t<To>;
    using B = frame_axes_t<From>;
    constexpr std::size_t j = B::slot_of(A::abstract_axis[I]);
    constexpr bool same_sign = (A::sign[I] * B::sign[j]) > 0;
    if constexpr (same_sign) {
        return +v[j];
    } else {
        return -v[j];
    }
}

/**
 * @brief Re-labels the axes of a vector/coordinate from `From` to `To` (no validation).
 * @details Precondition (checked by the callers): `To` and `From` have the same family.
 */
template <typename To, typename From, template <class, class> class VecType, typename T>
VecType<To, T> shuffle_axes(const VecType<From, T>& v) {
    if constexpr (std::is_same_v<To, From>) {
        return v;
    } else {
        static_assert(is_same_family_v<To, From>, "Axes can only be re-labeled within a family.");
        return VecType<To, T>(value_along<To, 0, From>(v), value_along<To, 1, From>(v),
                              value_along<To, 2, From>(v));
    }
}

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_SHUFFLER_HELPER_ */
