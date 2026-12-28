#ifndef _REFERENCE_ROTATIONS_
#define _REFERENCE_ROTATIONS_

// Code of the documentation page: API Reference > Rotations
#include <refx/geometry.h>

#include <cmath>

#include "show.h"

namespace reference::rotations {

using namespace refx;

inline void run() {
    // --- Construction ---
    Rotation<ned, frd> R(YawPitchRoll<double>(deg2rad(90.0), 0.0, 0.0));
    Rotation<ned, frd> Rq(
        UnitQuaternion<double>(std::cos(deg2rad(45.0)), 0.0, 0.0, std::sin(deg2rad(45.0))));
    auto Ra = Rotation<ned, frd>::from_axis_angle(Vector3D<frd>(0.0, 0.0, 2.0), deg2rad(90.0));

    show("R * forward", R * Vector3D<frd>(1.0, 0.0, 0.0));    // ~[0, 1, 0]
    show("Rq * forward", Rq * Vector3D<frd>(1.0, 0.0, 0.0));  // ~[0, 1, 0]
    show("Ra * forward", Ra * Vector3D<frd>(1.0, 0.0, 0.0));  // ~[0, 1, 0]

    // --- Operations ---
    Rotation<frd, imu> R_frd_imu(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0)));
    Rotation<ned, imu> R_ned_imu = R * R_frd_imu;
    show("R_ned_imu * down", R_ned_imu * Vector3D<imu>(0.0, 0.0, 1.0));    // ~[0, 0, -1]
    show("R.inverse() * north", R.inverse() * Vector3D<ned>(1.0, 0.0, 0.0));  // ~[0, -1, 0]

    // --- Reading back ---
    auto ypr = R.to_euler_angles<EulerSequence::ZYX>();
    show("rad2deg(ypr.yaw())", rad2deg(ypr.yaw()));  // 90
    show("R.to_quaternion()", R.to_quaternion());    // [0.707107, 0, 0, 0.707107]

    // --- Sign convention of YawPitchRoll ---
    Rotation<ned, frd> R_pitch(YawPitchRoll<double>(0.0, deg2rad(10.0), 0.0));
    Rotation<ned, frd> R_roll(YawPitchRoll<double>(0.0, 0.0, deg2rad(10.0)));
    show("pitch up: forward", R_pitch * Vector3D<frd>(1.0, 0.0, 0.0));  // down < 0: nose up
    show("roll right: right", R_roll * Vector3D<frd>(0.0, 1.0, 0.0));   // down > 0: wing down

    // --- EulerAngles ---
    YawPitchRoll<double> e(0.3, 0.2, 0.1);  // yaw, pitch, roll
    show("e.roll()", e.roll());              // 0.1
    show("e", e);                            // ZYX[0.3, 0.2, 0.1]
    show("e.inverse()", e.inverse());        // XYZ[-0.1, -0.2, -0.3]

    EulerAngles<EulerSequence::ZXY, double> z(0.3, 0.1, 0.2);
    show("z.angle_z()", z.angle_z());  // 0.3
    show("z.angle_x()", z.angle_x());  // 0.1
    show("z.angle_y()", z.angle_y());  // 0.2

    Rotation<ned, frd> R1(e);
    Rotation<frd, ned> R1_inv(e.inverse());  // R1_inv * R1 is the identity
    show("R1_inv * R1 * v", R1_inv * R1 * Vector3D<frd>(1.0, 2.0, 3.0));  // [1, 2, 3]

    // --- UnitQuaternion ---
    auto qz = UnitQuaternion<double>::from_rotation_z(deg2rad(90.0));
    auto qx = UnitQuaternion<double>::from_rotation_x(deg2rad(90.0));
    show("qz", qz);                          // [0.707107, 0, 0, 0.707107]
    show("qz * qx", qz * qx);                // [0.5, 0.5, 0.5, 0.5]
    show("qz.conjugate()", qz.conjugate());  // [0.707107, -0, -0, -0.707107]

    UnitQuaternion<double> q(2.0, 0.0, 0.0, 0.0);
    q.normalize();
    show("q", q);  // [1, 0, 0, 0]

    // --- Free functions ---
    show("quat_to_euler<ZYX>(qz)", quat_to_euler<EulerSequence::ZYX>(qz));  // ZYX[1.5708, 0, 0]
    show("euler_to_quat(e)", euler_to_quat(e));  // [0.983347, 0.0342708, 0.106021, 0.143572]
}

}  // namespace reference::rotations

#endif /* _REFERENCE_ROTATIONS_ */
