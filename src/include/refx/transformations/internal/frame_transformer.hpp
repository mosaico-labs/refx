#ifndef _REFX_TRANSFORMATIONS_INTERNAL_FRAME_TRANSFORMER_
#define _REFX_TRANSFORMATIONS_INTERNAL_FRAME_TRANSFORMER_

#include <cmath>
#include <type_traits>

#include "../../frames/internal/traits.h"
#include "../../geometry/coordinate.h"
#include "../../internal/always_false.h"
#include "../../math/angles.h"
#include "canonical_frames.h"
#include "datum_ellipsoid.hpp"
#include "geocentric_transformer.hpp"
#include "shuffler_helper.hpp"

/**
 * @file frame_transformer.hpp
 * @brief Conversions between two families on the same instance (`frame_transform(p)`).
 * @details The model of the conversion comes from the instance itself, no context is needed:
 * - spherical <-> Cartesian (e.g. `aer` <-> `ned`, or az/el/range of a sensor <-> its `frd`):
 *   azimuth from the first axis towards the second, elevation above their plane, the third axis
 *   pointing down;
 * - geodetic <-> geocentric (e.g. `lla` <-> `ecef`): the ellipsoid of the datum.
 */

namespace refx {
namespace internal {

template <typename F>
inline constexpr bool is_spherical_frame_v = std::is_same_v<frame_family_t<F>, spherical_family>;

/// @brief Canonical spherical (az, el, range) -> canonical Cartesian (x-fwd, y-right, z-down).
template <typename CartCanon, typename SphCanon, template <class, class> class VecType, typename T>
VecType<CartCanon, T> spherical_to_cartesian(const VecType<SphCanon, T>& from) {
    const T az = deg2rad(from.x());
    const T el = deg2rad(from.y());
    const T rg = from.z();
    const T r_cos_el = rg * std::cos(el);
    const T rgt = r_cos_el * std::sin(az);
    const T fwd = r_cos_el * std::cos(az);
    const T dwn = -rg * std::sin(el);
    return VecType<CartCanon, T>{fwd, rgt, dwn};
}

/// @brief Canonical Cartesian (x-fwd, y-right, z-down) -> canonical spherical (az, el, range).
template <typename SphCanon, typename CartCanon, template <class, class> class VecType, typename T>
VecType<SphCanon, T> cartesian_to_spherical(const VecType<CartCanon, T>& from) {
    const T rgt = from.y(), fwd = from.x(), up = -from.z();
    const T r = std::hypot(rgt, fwd);
    const T rg = std::hypot(r, up);
    const T el = std::atan2(up, r);
    const T two_pi = T(2) * pi_v<T>;
    const T az = std::fmod(two_pi + std::fmod(std::atan2(rgt, fwd), two_pi), two_pi);
    return VecType<SphCanon, T>{rad2deg(az), rad2deg(el), rg};
}

/**
 * @brief Converts between two families of the same instance, with the model of the instance.
 * @details Preconditions (same instance, different family) are checked by `frame_transform`.
 */
template <typename To, typename From, template <class, class> class VecType, typename T>
VecType<To, T> transform_same_instance(const VecType<From, T>& from) {
    using Instance = frame_instance_t<From>;
    if constexpr (is_spherical_frame_v<From> && supports_spherical_v<frame_family_t<To>>) {
        using SphCanon = canonical_frame_t<spherical_family, Instance>;
        return shuffle_axes<To>(
            spherical_to_cartesian<canonical_of_t<To>>(shuffle_axes<SphCanon>(from)));
    } else if constexpr (is_spherical_frame_v<To> && supports_spherical_v<frame_family_t<From>>) {
        using SphCanon = canonical_frame_t<spherical_family, Instance>;
        return shuffle_axes<To>(
            cartesian_to_spherical<SphCanon>(shuffle_axes<canonical_of_t<From>>(from)));
    } else if constexpr (is_earth_centered_frame_v<To> && is_earth_centered_frame_v<From>) {
        static_assert(std::is_same_v<VecType<From, T>, Coordinate3D<From, T>>,
                      "Geodetic <-> geocentric conversions apply to positions (Coordinate3D).");
        return convert_earth_centered<To>(from, datum_ellipsoid<Instance, T>());
    } else {
        static_assert(always_false_v<To, From, T>,
                      "No model available in the instance for this change of family (e.g. "
                      "orthometric <-> ellipsoidal height needs a geoid model, which refx does "
                      "not provide).");
        return VecType<To, T>{};
    }
}

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_FRAME_TRANSFORMER_ */
