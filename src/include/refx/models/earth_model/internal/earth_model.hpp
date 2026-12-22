#ifndef _REFX_MODELS_EARTH_MODEL_INTERNAL_EARTH_MODEL_
#define _REFX_MODELS_EARTH_MODEL_INTERNAL_EARTH_MODEL_

#include <cmath>

#include "../earth_model.h"

namespace refx {

template <typename T>
const ReferenceEllipsoid<T>& EarthModel<T>::reference_ellipsoid() const {
    return m_datum;
}

template <typename T>
const GravityModel<T>& EarthModel<T>::gravity_model() const {
    return m_gravity_model;
}

template <typename T>
T EarthModel<T>::equatorial_radius() const {
    return m_datum.semi_major_axis();
}

template <typename T>
T EarthModel<T>::polar_radius() const {
    return m_datum.semi_minor_axis();
}

template <typename T>
T EarthModel<T>::mean_radius() const {
    return m_datum.mean_radius();
}

template <typename T>
T EarthModel<T>::meridian_radius(T latitude) const {
    return m_datum.meridian_radius(latitude);
}

template <typename T>
T EarthModel<T>::normal_radius(T latitude) const {
    return m_datum.normal_radius(latitude);
}

template <typename T>
T EarthModel<T>::gravity(const T lat) const {
    return m_gravity_model.normal_gravity_on_ellipsoid(lat);
}

template <typename T>
T EarthModel<T>::gravity(const Coordinate3D<lla, T>& latlonalt,
                         const GravityHeightCorrection& hc) const {
    const T lat = latlonalt.latitude(AngleUnit::Rad);
    const T grav_0 = m_gravity_model.normal_gravity_on_ellipsoid(lat);
    return m_gravity_model.apply_height(grav_0, lat, latlonalt.altitude(), hc);
}

}  // namespace refx

#endif /* _REFX_MODELS_EARTH_MODEL_INTERNAL_EARTH_MODEL_ */
