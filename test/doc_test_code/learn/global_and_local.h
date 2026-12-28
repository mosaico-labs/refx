#ifndef _LEARN_GLOBAL_AND_LOCAL_
#define _LEARN_GLOBAL_AND_LOCAL_

// Code of the documentation page: Learn > Global and Local Positions (frame_transform)
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::global_and_local {

using namespace refx;

inline void run() {
    Coordinate3D<lla> origin(41.9028, 12.4964, 50.0);  // Rome
    Coordinate3D<lla> target(41.9030, 12.4966, 60.0);

    // Same datum, different family: the model (WGS-84 ellipsoid) comes from the datum.
    Coordinate3D<ecef> origin_ecef = frame_transform<ecef>(origin);
    Coordinate3D<lla> origin_again = frame_transform<lla>(origin_ecef);
    std::cout << "origin ecef: " << origin_ecef << std::endl;
    std::cout << "origin lla again: " << origin_again << std::endl;

    // Earth-centered <-> local tangent: the origin is the context.
    Coordinate3D<ned> target_ned = frame_transform<ned>(target, origin);
    Coordinate3D<enu> target_enu = frame_transform<enu>(target, origin_ecef);  // ecef origin too
    Coordinate3D<lla> target_lla = frame_transform<lla>(target_ned, origin);
    std::cout << "target ned: " << target_ned << std::endl;
    std::cout << "target enu: " << target_enu << std::endl;
    std::cout << "target lla: " << target_lla << std::endl;

    // Local Cartesian <-> azimuth, elevation, range (same local frame).
    Coordinate3D<aer> target_aer = frame_transform<aer>(target_ned);
    Coordinate3D<ned> target_ned_again = frame_transform<ned>(target_aer);
    std::cout << "target aer: " << target_aer << std::endl;
    std::cout << "target ned again: " << target_ned_again << std::endl;
}

}  // namespace learn::global_and_local

#endif /* _LEARN_GLOBAL_AND_LOCAL_ */
