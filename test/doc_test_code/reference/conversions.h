#ifndef _REFERENCE_CONVERSIONS_
#define _REFERENCE_CONVERSIONS_

// Code of the documentation page: API Reference > Conversions
#include <refx/geometry.h>
#include <refx/transformations.h>

#include "show.h"

namespace reference::conversions {

using namespace refx;

inline void run() {
    // --- frame_cast ---
    show("ned -> enu", frame_cast<enu>(Coordinate3D<ned>(10.0, 2.0, -1.0)));   // [2, 10, 1]
    show("ned -> nwu", frame_cast<nwu>(Vector3D<ned>(10.0, 2.0, -1.0)));       // [10, -2, 1]
    show("lla -> lld", frame_cast<lld>(Coordinate3D<lla>(45.0, 9.0, 100.0)));  // [45, 9, -100]

    // --- frame_transform: same instance ---
    Coordinate3D<lla> origin(45.0, 9.0, 0.0);
    show("lla -> ecef", frame_transform<ecef>(origin));  // [4.46197e+06, 706707, 4.48735e+06]
    show("round trip", frame_transform<lla>(frame_transform<ecef>(origin)));  // [45, 9, ~1e-9]
    show("aer -> ned", frame_transform<ned>(Coordinate3D<aer>(45.0, 0.0, 100.0)));  // [70.7107, 70.7107, -0]
    show("enu -> aer", frame_transform<aer>(Coordinate3D<enu>(10.0, 10.0, 0.0)));   // [45, 0, 14.1421]
    show("aer -> enu", frame_transform<enu>(Coordinate3D<aer>(45.0, 0.0, 100.0)));  // direct

    // --- frame_transform: with an origin ---
    Coordinate3D<lla> target(45.001, 9.001, 10.0);
    Coordinate3D<ned> t_ned = frame_transform<ned>(target, origin);
    show("t_ned", t_ned);                                                // [111.132, 78.8468, -10]
    show("enu", frame_transform<enu>(target, origin));                   // [78.8468, 111.132, 10]
    show("back to lla", frame_transform<lla>(t_ned, origin));            // [45.001, 9.001, 10]
    show("ecef origin", frame_transform<ned>(target, frame_transform<ecef>(origin)));  // same

    // lla -> aer takes two steps
    show("lla -> aer", frame_transform<aer>(frame_transform<ned>(target, origin)));
}

}  // namespace reference::conversions

#endif /* _REFERENCE_CONVERSIONS_ */
