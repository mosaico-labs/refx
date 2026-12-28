#ifndef _LEARN_ROTATIONS_
#define _LEARN_ROTATIONS_

// Code of the documentation page: Learn > Rotations and Attitude
#include <refx/geometry.h>

#include <iostream>

namespace learn::rotations {

using namespace refx;

inline void run() {
    // The attitude of the vehicle: maps body (frd) components into navigation (ned) components.
    // Heading 30 deg, pitch up 5 deg, roll 2 deg.
    Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(30.0), deg2rad(5.0), deg2rad(2.0)));

    // Re-express a body vector in the navigation frame, and back.
    Vector3D<frd> v_body(10.0, 0.0, 0.0);
    Vector3D<ned> v_ned = R_ned_frd * v_body;
    Vector3D<frd> v_body_again = R_ned_frd.inverse() * v_ned;
    std::cout << "v_ned: " << v_ned << std::endl;
    std::cout << "round trip error: " << (v_body_again - v_body).norm() << std::endl;

    // Compose rotations: the inner frames must match (frd here).
    // The IMU is mounted upside down: a 180 deg roll between imu and body.
    Rotation<frd, imu> R_frd_imu(YawPitchRoll<double>(0.0, 0.0, deg2rad(180.0)));
    Rotation<ned, imu> R_ned_imu = R_ned_frd * R_frd_imu;
    std::cout << "imu forward in ned: " << R_ned_imu * Vector3D<imu>(1.0, 0.0, 0.0) << std::endl;

    // Read the attitude back as Euler angles or as a quaternion.
    auto ypr = R_ned_frd.to_euler_angles<EulerSequence::ZYX>();
    std::cout << "yaw " << rad2deg(ypr.yaw()) << ", pitch " << rad2deg(ypr.pitch()) << ", roll "
              << rad2deg(ypr.roll()) << " [deg]" << std::endl;
    UnitQuaternion<double> q = R_ned_frd.to_quaternion();
    std::cout << "quaternion [w, x, y, z]: " << q << std::endl;

    // Build a rotation from a quaternion, an axis-angle, or another Euler sequence.
    Rotation<ned, frd> R_from_q(q);
    auto R_yaw_90 = Rotation<ned, frd>::from_axis_angle(Vector3D<frd>(0.0, 0.0, 1.0), deg2rad(90.0));
    Rotation<ned, frd> R_xyz(
        EulerAngles<EulerSequence::XYZ, double>(deg2rad(10.0), 0.0, deg2rad(45.0)));
    std::cout << "axis-angle: " << R_yaw_90 * Vector3D<frd>(1.0, 0.0, 0.0) << std::endl;
    (void)R_from_q;
    (void)R_xyz;
}

}  // namespace learn::rotations

#endif /* _LEARN_ROTATIONS_ */
