#ifndef _REFERENCE_BUILTIN_FRAMES_
#define _REFERENCE_BUILTIN_FRAMES_

// Code of the documentation page: API Reference > Built-in Frames
#include <refx/refx.h>

#include "show.h"

namespace reference::builtin_frames {

using namespace refx;

inline void run() {
    Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);    // WGS-84 latitude, longitude, height
    Coordinate3D<ned> waypoint(120.0, -35.0, -10.0);  // local tangent plane at your origin
    Vector3D<frd> thrust(15.0, 0.0, -3.0);            // vehicle body
    Vector3D<imu> accel(0.1, 0.0, -9.81);             // IMU case: same axes as frd, another frame

    show("frame_cast<enu>(waypoint)", frame_cast<enu>(waypoint));  // [-35, 120, 10]
    show("frame_transform<ecef>(fix)", frame_transform<ecef>(fix));
    Rotation<frd, imu> R_frd_imu;                  // the IMU mounting (identity here)
    Vector3D<frd> accel_body = R_frd_imu * accel;  // imu -> frd
    show("accel_body", accel_body);
    show("thrust", thrust);
}

}  // namespace reference::builtin_frames

#endif /* _REFERENCE_BUILTIN_FRAMES_ */
