#ifndef _LEARN_CHANGING_CONVENTION_
#define _LEARN_CHANGING_CONVENTION_

// Code of the documentation page: Learn > Changing Convention (frame_cast)
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::changing_convention {

using namespace refx;

inline void run() {
    // Local frame: NED <-> ENU (vectors and positions).
    Vector3D<ned> v_ned(10.0, 2.0, -1.0);
    Vector3D<enu> v_enu = frame_cast<enu>(v_ned);
    std::cout << "ned -> enu: " << v_enu << std::endl;

    // Body: FRD <-> FLU.
    Coordinate3D<flu> p_flu = frame_cast<flu>(Coordinate3D<frd>(1.0, 2.0, 3.0));
    std::cout << "frd -> flu: " << p_flu << std::endl;

    // Geodetic: altitude up <-> depth down.
    Coordinate3D<lld> p_lld = frame_cast<lld>(Coordinate3D<lla>(45.0, 9.0, 100.0));
    std::cout << "lla -> lld: " << p_lld << std::endl;

    // Camera: optical (right, down, forward) <-> camera_link (forward, left, up).
    Vector3D<camera> ray_optical = frame_cast<camera>(Vector3D<camera_link>(5.0, 1.0, 0.5));
    std::cout << "camera_link -> camera: " << ray_optical << std::endl;
}

}  // namespace learn::changing_convention

#endif /* _LEARN_CHANGING_CONVENTION_ */
