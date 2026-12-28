#ifndef _LEARN_CUSTOM_LABELS_
#define _LEARN_CUSTOM_LABELS_

// Code of the documentation page: Learn > Custom Labels and Accessors
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::custom_labels {

// Marine hull axes: same directions as Forward / Right / BodyDown, with their own names.
REFX_CARTESIAN_LABEL(Bow, bow, refx::body_family, 0, +1)
REFX_CARTESIAN_LABEL(Starboard, starboard, refx::body_family, 1, +1)
REFX_CARTESIAN_LABEL(Keel, keel, refx::body_family, 2, +1)

struct hull : refx::frame<refx::axes<Bow, Starboard, Keel>, refx::vehicle_body> {};

// A sonar measuring bearing, tilt and slant range: angular and linear labels of the spherical
// family, on its own instance.
REFX_ANGULAR_LABEL(Bearing, bearing, refx::spherical_family, 0, +1,
                   refx::AxisDomain::WrappedAngular360)
REFX_ANGULAR_LABEL(Tilt, tilt, refx::spherical_family, 1, +1, refx::AxisDomain::WrappedAngular90)
REFX_SEMANTIC_LABEL(SlantRange, slant_range, refx::spherical_family, 2, +1)

struct sonar_sensor {};
struct sonar : refx::frame<refx::axes<Bearing, Tilt, SlantRange>, sonar_sensor> {};
struct sonar_frd : refx::frame<refx::frd_axes, sonar_sensor> {};

using namespace refx;

inline void run() {
    Vector3D<hull> current(1.5, -0.2, 0.0);
    std::cout << "bow " << current.bow() << ", starboard " << current.starboard() << std::endl;
    std::cout << "as frd: " << frame_cast<frd>(current) << std::endl;  // same instance, same family

    Coordinate3D<sonar> echo(60.0, -10.0, 40.0);
    std::cout << "bearing " << echo.bearing() << " deg = " << echo.bearing(AngleUnit::Rad)
              << " rad, slant range " << echo.slant_range() << " m" << std::endl;
    std::cout << "echo frd: " << frame_transform<sonar_frd>(echo) << std::endl;

    Vector3D<sonar> change = Coordinate3D<sonar>(350.0, 0.0, 40.0) - echo;
    std::cout << "delta bearing: " << change.delta_bearing() << " deg" << std::endl;
}

}  // namespace learn::custom_labels

#endif /* _LEARN_CUSTOM_LABELS_ */
