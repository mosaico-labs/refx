#ifndef _REFX_TRANSFORMATIONS_TRANSFORM_
#define _REFX_TRANSFORMATIONS_TRANSFORM_

#include "../frames/internal/traits.h"
#include "../frames/internal/validators.h"
#include "../geometry/transformation.h"
#include "../internal/always_false.h"
#include "internal/datum_ellipsoid.hpp"
#include "internal/frame_transformer.hpp"
#include "internal/geocentric_transformer.hpp"
#include "internal/local_tangent_transformer.hpp"

/**
 * @file transform.h
 * @brief Provides the high-level `frame_transform` function for conversions that need a model
 * or a context.
 * @details `frame_transform` covers what `frame_cast` (a re-labeling of the axes) cannot do:
 * - **same instance, different family**: `frame_transform<To>(p)`. The model comes from the
 *   instance: spherical <-> Cartesian (`aer` <-> `ned`), geodetic <-> geocentric (`lla` <->
 *   `ecef`, with the ellipsoid of the datum);
 * - **different instances**: an explicit context. An origin for Earth-centered <-> local
 *   tangent frames (`frame_transform<ned>(p_lla, origin)`), a `Transformation` for Cartesian
 *   frames (`frame_transform(T_ned_frd, p_frd)`).
 *
 * No conversion takes an ellipsoid (or an `EarthModel`) as an argument: the ellipsoid is always
 * the one of the datum of the frames, so it cannot disagree with them.
 */

namespace refx {

/**
 * @brief Converts between two families of the same physical frame, with the model provided by
 * the frame instance.
 * @details
 * - spherical <-> Cartesian on the same instance: `aer` <-> `ned`/`enu`/`nwu`, or the
 *   azimuth/elevation/range of a sensor <-> its Cartesian frame;
 * - geodetic <-> geocentric on the same datum: `lla`/`lld` <-> `ecef`. The ellipsoid is the one
 *   of the datum: no `EarthModel` is needed.
 *
 * @tparam frameTo The destination frame (e.g., `aer`, `ecef`).
 * @tparam frameFrom The source frame (e.g., `ned`, `lla`).
 * @tparam T The underlying scalar type.
 * @param from The coordinate (or, for spherical conversions, vector) to be transformed.
 * @return A new `VecType<frameTo>` representing the transformed entity.
 * @note Different instances (e.g. `aer` -> `frd`) do not compile: they need a context. Two
 * conventions of the same family (e.g. `ned` -> `enu`) do not compile either: use `frame_cast`.
 */
template <typename frameTo, typename frameFrom, template <class, class> class VecType, typename T>
VecType<frameTo, T> frame_transform(const VecType<frameFrom, T>& from) {
    internal::FrameTransformValidator<frameTo, frameFrom>::validate();
    if constexpr (is_same_instance_v<frameTo, frameFrom> && !is_same_family_v<frameTo, frameFrom>) {
        return internal::transform_same_instance<frameTo>(from);
    } else {
        return VecType<frameTo, T>{};  // unreachable: the validator has already failed
    }
}

/**
 * @brief Transforms a coordinate between an Earth-centered frame and a local tangent frame.
 * @details Projects a global coordinate (like LLA or ECEF) onto a local Cartesian plane
 * (like NED or ENU) centered at a specific `origin`, or performs the inverse operation.
 * The local frame instance (`local_tangent<Datum, Tag>`) carries the datum, which carries the
 * ellipsoid: position, origin and local frame must refer to the same datum (checked at compile
 * time).
 *
 * @code
 * Coordinate3D<ned> p = frame_transform<ned>(p_lla, origin_lla);
 * @endcode
 *
 * @tparam frameTo The destination frame (can be local or Earth-centered).
 * @tparam frameFrom The source frame (can be local or Earth-centered).
 * @tparam frameOrigin The frame of the provided `origin` coordinate (geodetic or geocentric).
 * @tparam T The underlying scalar type.
 * @param from The coordinate to be transformed.
 * @param origin The coordinate that defines the origin (0,0,0) of the local tangent frame.
 * @return A new `Coordinate3D<frameTo>` representing the transformed position.
 */
template <typename frameTo, typename frameFrom, typename frameOrigin, typename T>
Coordinate3D<frameTo, T> frame_transform(const Coordinate3D<frameFrom, T>& from,
                                         const Coordinate3D<frameOrigin, T>& origin) {
    using Datum = frame_instance_t<frameOrigin>;
    if constexpr (is_datum_v<Datum>) {
        return internal::convert_local_tangent<frameTo>(from, origin,
                                                        internal::datum_ellipsoid<Datum, T>());
    } else {
        static_assert(internal::always_false_v<frameTo, frameFrom, frameOrigin, T>,
                      "The origin must be a geodetic or geocentric position (e.g. lla, ecef).");
        return {};
    }
}

/**
 * @brief Transforms a coordinate between two Cartesian frames using a full SE(3) pose.
 * @details This function serves as operator for transforming positions between two
 * Cartesian frames (e.g., from a vehicle's body to the world). It uses a `Transformation`
 * object to provide the complete pose (the SE(3) context) that defines the relationship
 * between the source and destination frames. It is equivalent to `pose * p_from`.
 * @note Only `Coordinate3D` is accepted: passing a `Vector3D` is a compile-time error, since
 * a vector is only rotated by a change of frame (use `pose.rotation * v`).
 * @tparam frameTo The destination (target) Cartesian frame.
 * @tparam frameFrom The source Cartesian frame.
 * @tparam VecType The underlying type (must be `Coordinate3D`).
 * @tparam T The underlying scalar type for calculations (e.g., double, float).
 * @param pose The `Transformation<frameTo, frameFrom, T>` object that defines
 * the complete pose (orientation and position) of the `frameFrom`
 * relative to the `frameTo`.
 * @param p_from The `Coordinate3D` to be transformed.
 * @return A new `Coordinate3D<frameTo>` representing the same point expressed
 * in the destination frame.
 */
template <typename frameTo, typename frameFrom, template <class, class> class VecType, typename T>
VecType<frameTo, T> frame_transform(const Transformation<frameTo, frameFrom, T>& pose,
                                    const VecType<frameFrom, T>& p_from) {
    return pose * p_from;
}

}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_TRANSFORM_ */
