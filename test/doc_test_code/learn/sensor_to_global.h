#ifndef _LEARN_SENSOR_TO_GLOBAL_
#define _LEARN_SENSOR_TO_GLOBAL_

// Code of the documentation page: Learn > From a Sensor Detection to a Global Position
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::sensor_to_global {

// The radar: its own instance, forward-right-down convention.
struct radar_sensor {};
struct radar : refx::frame<refx::frd_axes, radar_sensor> {};

using namespace refx;

inline void run() {
    // 1. Ego vehicle: global position and attitude (heading -45 deg).
    Coordinate3D<lla> ego_position(44.3040729, 11.9530427, 0.0);
    Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(-45.0), 0.0, 0.0));

    // 2. Radar extrinsics and detection: 75 m ahead, 10 m to the left of the radar.
    Transformation<frd, radar> T_frd_radar(
        Rotation<frd, radar>(YawPitchRoll<double>(deg2rad(2.0), deg2rad(-1.5), 0.0)),
        Vector3D<frd>(1.0, -0.3, 0.15));
    Coordinate3D<radar> detection(75.0, -10.0, 0.0);
    Coordinate3D<frd> target_body = T_frd_radar * detection;

    // 3. Body -> local ned centered on the vehicle -> lla.
    Coordinate3D<ned> target_ned = R_ned_frd * target_body;
    Coordinate3D<lla> target_lla = frame_transform<lla>(target_ned, ego_position);

    std::cout << "target (frd): " << target_body << " m" << std::endl;
    std::cout << "target (ned): " << target_ned << " m" << std::endl;
    std::cout.precision(10);
    std::cout << "target (lla): " << target_lla << std::endl;
    std::cout.precision(6);
}

}  // namespace learn::sensor_to_global

#endif /* _LEARN_SENSOR_TO_GLOBAL_ */
