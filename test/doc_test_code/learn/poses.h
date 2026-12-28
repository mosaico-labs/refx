#ifndef _LEARN_POSES_
#define _LEARN_POSES_

// Code of the documentation page: Learn > Poses and Sensor Extrinsics
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::poses {

using namespace refx;

inline void run() {
    // Extrinsics of the camera (ROS camera_link convention: forward, left, up) on the vehicle
    // (frd): mounted 1.2 m forward and 0.4 m above the body origin. FLU -> FRD is a 180 deg roll.
    Transformation<frd, camera_link> T_frd_cam(
        Rotation<frd, camera_link>(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0))),
        Vector3D<frd>(1.2, 0.0, -0.4));

    // A point seen by the camera: rotated AND translated.
    Coordinate3D<camera_link> landmark(10.0, 2.0, 0.5);
    Coordinate3D<frd> landmark_body = T_frd_cam * landmark;
    std::cout << "landmark in body: " << landmark_body << std::endl;

    // A free vector (e.g. a velocity) is only rotated.
    Vector3D<camera_link> flow(1.0, 0.0, 0.0);
    Vector3D<frd> flow_body = T_frd_cam.rotation * flow;
    std::cout << "flow in body: " << flow_body << std::endl;

    // Pose of the vehicle in the local frame, then chain: camera -> body -> ned.
    Transformation<ned, frd> T_ned_frd(Rotation<ned, frd>(YawPitchRoll<double>(deg2rad(90.0), 0, 0)),
                                       Coordinate3D<ned>(50.0, 20.0, -1.0));
    Transformation<ned, camera_link> T_ned_cam = T_ned_frd * T_frd_cam;
    std::cout << "landmark in ned: " << T_ned_cam * landmark << std::endl;

    // Inverse: from body to camera.
    Transformation<camera_link, frd> T_cam_frd = T_frd_cam.inverse();
    std::cout << "back in camera: " << T_cam_frd * landmark_body << std::endl;
}

}  // namespace learn::poses

#endif /* _LEARN_POSES_ */
