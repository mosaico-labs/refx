#ifndef _LEARN_IMU_COMPENSATION_
#define _LEARN_IMU_COMPENSATION_

// Code of the documentation page: Learn > IMU Compensation
#include <refx/geometry.h>
#include <refx/models.h>

#include <iostream>

namespace learn::imu_compensation {

using namespace refx;

inline void run() {
    // 1. Vehicle state: position near Cuneo (Italy), heading North, pitch 5 deg, roll 2 deg.
    Coordinate3D<lla> position(44.39, 7.58, 534.0);
    Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(0.0, deg2rad(5.0), deg2rad(2.0)));

    // 2. Raw IMU readings. The IMU is aligned with the body: identity extrinsic rotation.
    Rotation<frd, imu> R_frd_imu;
    Vector3D<frd> accel = R_frd_imu * Vector3D<imu>(0.85, 0.1, -9.75);  // specific force [m/s^2]
    Vector3D<frd> gyro = R_frd_imu * Vector3D<imu>(0.01, -0.02, 0.03);  // [rad/s]

    // 3. Gravity: computed in ned, rotated into the body. The accelerometer senses -g.
    EarthModelWGS84<double> earth;
    Vector3D<ned> g_ned(0.0, 0.0, earth.gravity(position));
    Vector3D<frd> g_body = -(R_ned_frd.inverse() * g_ned);
    Vector3D<frd> accel_true = accel - g_body;

    // 4. Earth rate: along the ECEF z axis, rotated ecef -> ned -> frd.
    // R_ned_ecef from latitude and longitude (Rogers, "Applied Mathematics in Integrated
    // Navigation Systems", eq. 3.12).
    const UnitQuaternion<double> q_ned_ecef =
        UnitQuaternion<double>::from_rotation_y(deg2rad(90.0)) *
        UnitQuaternion<double>::from_rotation_y(position.latitude(AngleUnit::Rad)) *
        UnitQuaternion<double>::from_rotation_z(-position.longitude(AngleUnit::Rad));
    Rotation<ned, ecef> R_ned_ecef(q_ned_ecef);
    Vector3D<ecef> earth_rate(0.0, 0.0, earth.reference_ellipsoid().angular_velocity());
    Vector3D<frd> earth_rate_body = R_ned_frd.inverse() * R_ned_ecef * earth_rate;
    Vector3D<frd> gyro_true = gyro - earth_rate_body;

    std::cout << "linear acceleration (frd): " << accel_true << " m/s^2" << std::endl;
    std::cout << "angular velocity (frd): " << gyro_true << " rad/s" << std::endl;
}

}  // namespace learn::imu_compensation

#endif /* _LEARN_IMU_COMPENSATION_ */
