#ifndef _REFERENCE_TRANSFORMATION_
#define _REFERENCE_TRANSFORMATION_

// Code of the documentation page: API Reference > Poses (Transformation)
#include <refx/geometry.h>
#include <refx/transformations.h>

#include "show.h"

namespace reference::transformation {

using namespace refx;

inline void run() {
    // --- Sensor extrinsics ---
    // A camera mounted 1.2 m ahead of the vehicle origin and 0.4 m above it, upside down.
    Transformation<frd, camera_link> T_frd_cam(
        Rotation<frd, camera_link>(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0))),
        Vector3D<frd>(1.2, 0.0, -0.4));

    Coordinate3D<camera_link> seen(10.0, 2.0, 0.5);
    show("T_frd_cam * seen", T_frd_cam * seen);                              // [11.2, -2, -0.9]
    show("round trip", T_frd_cam.inverse() * (T_frd_cam * seen));            // [10, 2, 0.5]

    // --- Vectors are only rotated ---
    Vector3D<camera_link> flow(1.0, 0.0, 0.0);
    show("T_frd_cam.rotation * flow", T_frd_cam.rotation * flow);  // [1, 0, 0]

    // --- Chaining poses ---
    Transformation<ned, frd> T_ned_frd(
        Rotation<ned, frd>(YawPitchRoll<double>(deg2rad(90.0), 0.0, 0.0)),
        Coordinate3D<ned>(50.0, 20.0, -2.0));

    Transformation<ned, camera_link> T_ned_cam = T_ned_frd * T_frd_cam;
    show("T_ned_cam * seen", T_ned_cam * seen);                          // [52, 31.2, -2.9]
    show("frame_transform(T_ned_cam, seen)", frame_transform(T_ned_cam, seen));  // same
}

}  // namespace reference::transformation

#endif /* _REFERENCE_TRANSFORMATION_ */
