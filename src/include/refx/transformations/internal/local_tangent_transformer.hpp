#ifndef _REFX_TRANSFORMATIONS_INTERNAL_LOCAL_TANGENT_TRANSFORMER_
#define _REFX_TRANSFORMATIONS_INTERNAL_LOCAL_TANGENT_TRANSFORMER_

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
 * @file local_tangent_transformer.hpp
 * @brief Conversions between Earth-centered positions and a local tangent plane.
 * @details The local frame must be attached to a `local_tangent<Datum, Tag>` instance: the
 * position, the origin and the local frame must all refer to the same datum.
 */

namespace refx {
namespace internal {

/// @brief `true` for Cartesian earth-local frames anchored to a fixed origin.
template <typename F>
inline constexpr bool is_local_tangent_frame_v =
    std::is_same_v<frame_family_t<F>, earth_local_family> &&
    is_local_tangent_v<frame_instance_t<F>>;

/**
 * @brief Compile-time checks shared by the local tangent conversions.
 * @tparam Local The local frame, @tparam Global the Earth-centered frame of the position,
 * @tparam Origin the Earth-centered frame of the origin.
 */
template <typename Local, typename Global, typename Origin>
struct LocalTangentValidator {
    static constexpr bool value =
        is_local_tangent_frame_v<Local> && is_earth_centered_frame_v<Global> &&
        is_earth_centered_frame_v<Origin> &&
        std::is_same_v<instance_datum_t<frame_instance_t<Local>>, frame_instance_t<Global>> &&
        std::is_same_v<frame_instance_t<Origin>, frame_instance_t<Global>>;

    static void validate() {
        static_assert(is_local_tangent_frame_v<Local>,
                      "The local frame must be an earth-local Cartesian frame (e.g. ned, enu, "
                      "nwu) anchored to a fixed origin (instance local_tangent<Datum, Tag>).");
        static_assert(is_earth_centered_frame_v<Global> && is_earth_centered_frame_v<Origin>,
                      "The position and the origin must be geodetic (ellipsoidal height) or "
                      "geocentric frames.");
        static_assert(
            std::is_same_v<instance_datum_t<frame_instance_t<Local>>, frame_instance_t<Global>> &&
                std::is_same_v<frame_instance_t<Origin>, frame_instance_t<Global>>,
            "Point, origin and local frame must refer to the same datum.");
    }
};

/// @brief Canonical geodetic position -> canonical local frame (north, east, down).
template <typename LocalCanon, typename Lla, typename T>
Coordinate3D<LocalCanon, T> geodetic_to_local(const Coordinate3D<Lla, T>& from,
                                              const Coordinate3D<Lla, T>& orig_lla,
                                              const ReferenceEllipsoid<T>& s) {
    const T lat_0 = orig_lla.latitude(AngleUnit::Rad), alt_0 = orig_lla.altitude();
    const auto& delta_pos = from - orig_lla;
    const T north = delta_pos.delta_latitude(AngleUnit::Rad) * (s.meridian_radius(lat_0) + alt_0);
    const T east = delta_pos.delta_longitude(AngleUnit::Rad) * (s.normal_radius(lat_0) + alt_0) *
                   std::cos(lat_0);
    const T down = -delta_pos.delta_altitude();
    return Coordinate3D<LocalCanon, T>(north, east, down);
}

/// @brief Canonical local frame (north, east, down) -> canonical geodetic position.
template <typename Lla, typename LocalCanon, typename T>
Coordinate3D<Lla, T> local_to_geodetic(const Coordinate3D<LocalCanon, T>& from,
                                       const Coordinate3D<Lla, T>& orig_lla,
                                       const ReferenceEllipsoid<T>& s) {
    const T lat_0 = orig_lla.latitude(AngleUnit::Rad), alt_0 = orig_lla.altitude();
    const T den_lat = s.meridian_radius(lat_0) + alt_0;
    const T delta_lat = static_cast<T>(from.north()) / den_lat;
    const T den_lon = (s.normal_radius(lat_0) + alt_0) * std::cos(lat_0);
    const T delta_lon = static_cast<T>(from.east()) / den_lon;
    const T lat = lat_0 + delta_lat;
    const T lon = orig_lla.longitude(AngleUnit::Rad) + delta_lon;
    const T alt = alt_0 - from.down();  // down to up
    return Coordinate3D<Lla, T>::from_radians(lat, lon, alt);
}

/**
 * @brief Position conversion between an Earth-centered frame and a local tangent frame.
 * @details Exactly one of `To`/`From` is the local frame; the origin is an Earth-centered
 * position (geodetic or geocentric) on the same datum.
 */
template <typename To, typename From, typename Origin, typename T>
Coordinate3D<To, T> convert_local_tangent(const Coordinate3D<From, T>& from,
                                          const Coordinate3D<Origin, T>& origin,
                                          const ReferenceEllipsoid<T>& s) {
    if constexpr (is_local_tangent_frame_v<To> && !is_local_tangent_frame_v<From>) {
        LocalTangentValidator<To, From, Origin>::validate();
        if constexpr (LocalTangentValidator<To, From, Origin>::value) {
            using LocalCanon = canonical_of_t<To>;
            return shuffle_axes<To>(geodetic_to_local<LocalCanon>(
                to_canonical_geodetic(from, s), to_canonical_geodetic(origin, s), s));
        } else {
            return {};  // unreachable: the validator has already failed
        }
    } else if constexpr (is_local_tangent_frame_v<From> && !is_local_tangent_frame_v<To>) {
        LocalTangentValidator<From, To, Origin>::validate();
        if constexpr (LocalTangentValidator<From, To, Origin>::value) {
            using LocalCanon = canonical_of_t<From>;
            using Lla = canonical_frame_t<geodetic_family, frame_instance_t<To>>;
            return convert_earth_centered<To>(
                local_to_geodetic<Lla>(shuffle_axes<LocalCanon>(from),
                                       to_canonical_geodetic(origin, s), s),
                s);
        } else {
            return {};  // unreachable: the validator has already failed
        }
    } else {
        static_assert(always_false_v<To, From, Origin, T>,
                      "frame_transform with an origin converts between an Earth-centered frame "
                      "(e.g. lla, ecef) and a local tangent frame (e.g. ned, enu): exactly one of "
                      "the two frames must be local.");
        return {};
    }
}

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_LOCAL_TANGENT_TRANSFORMER_ */
