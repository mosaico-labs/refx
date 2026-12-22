#ifndef _REFX_TRANSFORMATIONS_INTERNAL_GEOCENTRIC_TRANSFORMER_
#define _REFX_TRANSFORMATIONS_INTERNAL_GEOCENTRIC_TRANSFORMER_

#include <cmath>
#include <type_traits>

#include "../../frames/internal/traits.h"
#include "../../geometry/coordinate.h"
#include "../../internal/always_false.h"
#include "../../math/angles.h"
#include "canonical_frames.h"
#include "datum_ellipsoid.hpp"
#include "shuffler_helper.hpp"

/**
 * @file geocentric_transformer.hpp
 * @brief Conversions between the Earth-centered conventions of one datum.
 * @details The only physics here is the pair geodetic (lat, lon, ellipsoidal height) <->
 * geocentric (ECEF) on the canonical conventions; any other convention of the two families (e.g.
 * `lld`, a user lon/lat/alt frame) is reached by re-labeling.
 */

namespace refx {
namespace internal {

template <typename F>
inline constexpr bool is_geodetic_frame_v = std::is_same_v<frame_family_t<F>, geodetic_family>;
template <typename F>
inline constexpr bool is_geocentric_frame_v = std::is_same_v<frame_family_t<F>, geocentric_family>;
/// @brief `true` for frames whose position can be converted with an ellipsoid alone.
template <typename F>
inline constexpr bool is_earth_centered_frame_v =
    is_datum_v<frame_instance_t<F>> && (is_geodetic_frame_v<F> || is_geocentric_frame_v<F>);

/// @brief Geodetic (canonical) -> geocentric (canonical).
template <typename Ecef, typename Lla, typename T>
Coordinate3D<Ecef, T> geodetic_to_geocentric(const Coordinate3D<Lla, T>& lla,
                                             const ReferenceEllipsoid<T>& s) {
    const T ecc_sqr = s.eccentricity() * s.eccentricity();
    const T lat = lla.latitude(AngleUnit::Rad), lon = lla.longitude(AngleUnit::Rad),
            alt = lla.altitude();
    const T slat = std::sin(lat), clat = std::cos(lat);
    const T slon = std::sin(lon), clon = std::cos(lon);
    // auxiliary (prime vertical) radius
    const T beta_comp = s.normal_radius(lat);
    const T xe = (beta_comp + alt) * clat * clon;
    const T ye = (beta_comp + alt) * clat * slon;
    const T ze = (beta_comp * (1.0 - ecc_sqr) + alt) * slat;
    return Coordinate3D<Ecef, T>(xe, ye, ze);
}

/// @brief Geocentric (canonical) -> geodetic (canonical), Bowring's method.
template <typename Lla, typename Ecef, typename T>
Coordinate3D<Lla, T> geocentric_to_geodetic(const Coordinate3D<Ecef, T>& ecef_,
                                            const ReferenceEllipsoid<T>& s) {
    const T a = s.semi_major_axis();
    const T b = s.semi_minor_axis();
    const T e = s.eccentricity();
    const T e2 = e * e;
    const T ep2 = (a * a - b * b) / (b * b);  // second eccentricity squared

    const T x = ecef_.x();
    const T y = ecef_.y();
    const T z = ecef_.z();

    T lon = std::atan2(y, x);
    T p = std::sqrt(x * x + y * y);
    T theta = std::atan2(z * a, p * b);

    T sinTheta = std::sin(theta);
    T cosTheta = std::cos(theta);

    T lat = std::atan2(z + ep2 * b * sinTheta * sinTheta * sinTheta,
                       p - e2 * a * cosTheta * cosTheta * cosTheta);

    T sinLat = std::sin(lat);
    T cosLat = std::cos(lat);
    T N = a / std::sqrt(1.0 - e2 * sinLat * sinLat);

    // Height along the ellipsoid normal, numerically stable at every latitude (including the
    // poles, where p -> 0 and cos(lat) -> 0).
    T alt = p * cosLat + z * sinLat - a * a / N;

    return Coordinate3D<Lla, T>::from_radians(lat, lon, alt);
}

/**
 * @brief Converts a position between two Earth-centered conventions of the same datum.
 * @tparam To, From Geodetic or geocentric frames on the same datum instance.
 */
template <typename To, typename From, typename T>
Coordinate3D<To, T> convert_earth_centered(const Coordinate3D<From, T>& from,
                                           const ReferenceEllipsoid<T>& s) {
    static_assert(is_earth_centered_frame_v<To> && is_earth_centered_frame_v<From>,
                  "Only geodetic (ellipsoidal height) and geocentric frames on a datum can be "
                  "converted with an ellipsoid. Orthometric (MSL) heights need a geoid model.");
    static_assert(is_same_instance_v<To, From>,
                  "The two frames refer to different datums: a datum transformation is needed.");
    using Datum = frame_instance_t<From>;
    using Lla = canonical_frame_t<geodetic_family, Datum>;
    using Ecef = canonical_frame_t<geocentric_family, Datum>;

    if constexpr (!(is_earth_centered_frame_v<To> && is_earth_centered_frame_v<From> &&
                    is_same_instance_v<To, From>)) {
        return {};  // unreachable: a static_assert above has already failed
    } else if constexpr (is_same_family_v<To, From>) {
        return shuffle_axes<To>(from);
    } else if constexpr (is_geodetic_frame_v<From>) {
        return shuffle_axes<To>(geodetic_to_geocentric<Ecef>(shuffle_axes<Lla>(from), s));
    } else {
        return shuffle_axes<To>(geocentric_to_geodetic<Lla>(shuffle_axes<Ecef>(from), s));
    }
}

/// @brief Any Earth-centered position -> canonical geodetic of its datum.
template <typename From, typename T>
Coordinate3D<canonical_frame_t<geodetic_family, frame_instance_t<From>>, T> to_canonical_geodetic(
    const Coordinate3D<From, T>& from, const ReferenceEllipsoid<T>& s) {
    return convert_earth_centered<canonical_frame_t<geodetic_family, frame_instance_t<From>>>(from,
                                                                                              s);
}

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_GEOCENTRIC_TRANSFORMER_ */
