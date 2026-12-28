#ifndef _LEARN_EARTH_MODELS_
#define _LEARN_EARTH_MODELS_

// Code of the documentation page: Learn > Gravity and Earth Models
#include <refx/geometry.h>
#include <refx/models.h>

#include <iostream>

namespace learn::earth_models {

using namespace refx;

inline void run() {
    EarthModelWGS84<double> earth;
    Coordinate3D<lla> drone(45.0, 9.0, 1000.0);

    // Normal gravity: on the ellipsoid, or corrected for the height.
    std::cout << "gravity on ellipsoid: " << earth.gravity(deg2rad(45.0)) << " m/s^2" << std::endl;
    std::cout << "gravity free-air: " << earth.gravity(drone, GravityHeightCorrection::FreeAir)
              << " m/s^2" << std::endl;
    std::cout << "gravity ellipsoidal: "
              << earth.gravity(drone, GravityHeightCorrection::Ellipsoidal) << " m/s^2"
              << std::endl;

    // Radii of curvature: e.g. to turn a velocity into latitude / longitude rates.
    const double lat = drone.latitude(AngleUnit::Rad);
    const double M = earth.meridian_radius(lat);
    const double N = earth.normal_radius(lat);
    Vector3D<ned> v(10.0, 5.0, 0.0);  // [m/s]
    const double lat_rate = v.north() / (M + drone.altitude());
    const double lon_rate = v.east() / ((N + drone.altitude()) * std::cos(lat));
    std::cout << "M " << M << " m, N " << N << " m" << std::endl;
    std::cout << "lat rate " << rad2deg(lat_rate) << " deg/s, lon rate " << rad2deg(lon_rate)
              << " deg/s" << std::endl;

    // The ellipsoid alone.
    const ReferenceEllipsoid<double>& wgs84 = earth.reference_ellipsoid();
    std::cout << wgs84.name() << ": a " << wgs84.semi_major_axis() << " m, b "
              << wgs84.semi_minor_axis() << " m, omega " << wgs84.angular_velocity() << " rad/s"
              << std::endl;

    // A model on another ellipsoid.
    EarthModel<double> grs80{ReferenceEllipsoidGRS80<double>(), GravityModelGRS80<double>()};
    std::cout << "GRS-80 gravity: " << grs80.gravity(deg2rad(45.0)) << " m/s^2" << std::endl;
}

}  // namespace learn::earth_models

#endif /* _LEARN_EARTH_MODELS_ */
