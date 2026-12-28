#ifndef _INCLUDE_GETTING_STARTED_
#define _INCLUDE_GETTING_STARTED_

// Code of the documentation page: Getting Started (and the README example)
#include <refx/geometry.h>         // Vector3D, Coordinate3D, Rotation, YawPitchRoll
#include <refx/transformations.h>  // frame_cast, frame_transform

#include <iostream>

namespace getting_started {

using namespace refx;

inline void test_geometry_transform() {
    // Vectors carry their frame in the type.
    Vector3D<ned> velocity_ned{10.0, -2.0, 0.5};  // {N, E, D}
    Vector3D<frd> omega_body{0.0, 0.0, 0.03};     // {F, R, D}

    // velocity_ned + omega_body;  // does not compile: different frames

    // Attitude of the body in NED: 45° yaw.
    Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(45.0), 0.0, 0.0));

    // NED -> body needs the inverse: R_ned_frd * velocity_ned does not compile.
    Vector3D<frd> velocity_body = R_ned_frd.inverse() * velocity_ned;
    std::cout << "Velocity in body: " << velocity_body << std::endl;

    Vector3D<frd> centripetal = cross(omega_body, velocity_body);
    std::cout << "Centripetal acceleration: " << centripetal << std::endl;

    // Same frame, other convention: frame_cast.
    Vector3D<enu> velocity_enu = frame_cast<enu>(velocity_ned);
    std::cout << "Velocity in ENU: " << velocity_enu << std::endl;

    // Global -> local: frame_transform with an origin. The ellipsoid comes from the datum (WGS-84).
    Coordinate3D<lla> origin(41.9028, 12.4964, 50.0);  // deg, deg, m
    Coordinate3D<lla> target(41.9030, 12.4966, 60.0);
    Coordinate3D<ned> target_ned = frame_transform<ned>(target, origin);
    std::cout << "Target in NED: " << target_ned << std::endl;

    // Same frame, other family: frame_transform without context.
    Coordinate3D<ecef> origin_ecef = frame_transform<ecef>(origin);
    std::cout << "Origin in ECEF: " << origin_ecef << std::endl;

    // The origin can also be given in ECEF.
    std::cout << "Target in NED: " << frame_transform<ned>(target, origin_ecef) << std::endl;
}

}  // namespace getting_started

#endif /* _INCLUDE_GETTING_STARTED_ */
