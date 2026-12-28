#ifndef _LEARN_FRAME_INSTANCES_
#define _LEARN_FRAME_INSTANCES_

// Code of the documentation page: Learn > Vehicles, Origins and Datums
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::frame_instances {

// A second vehicle: its own instance, so it never mixes with refx::frd (vehicle_body).
struct drone2 {};
struct drone2_frd : refx::frame<refx::frd_axes, drone2> {};

// A second local origin on WGS-84.
struct site_b {};
struct ned_b : refx::frame<refx::ned_axes, refx::local_tangent<refx::wgs84_datum, site_b>> {};

// The navigation frame of an INS: moves with the vehicle, no fixed origin.
struct nav : refx::frame<refx::ned_axes, refx::local_level<refx::wgs84_datum>> {};

// Frames on the ETRS89 datum (GRS-80 ellipsoid).
struct etrs_lla : refx::frame<refx::lla_axes, refx::etrs89_datum> {};
struct etrs_ecef : refx::frame<refx::ecef_axes, refx::etrs89_datum> {};

// A user datum: a name and an ellipsoid with the defining constants.
struct my_ellipsoid {
    static constexpr const char* name = "MY-ELL";
    static constexpr double semi_major_axis = 6378137.0;
    static constexpr double inverse_flattening = 298.257;
    static constexpr double angular_velocity = 7.292115e-5;
    static constexpr const char* reference_epoch = "2000.00";
};
struct my_datum {
    static constexpr auto name = "my_datum";
    using ellipsoid = my_ellipsoid;
};
struct my_lla : refx::frame<refx::lla_axes, my_datum> {};
struct my_ecef : refx::frame<refx::ecef_axes, my_datum> {};

using namespace refx;

inline void run() {
    // Two origins: the same point has different local coordinates.
    Coordinate3D<lla> origin_a(45.000, 9.0, 0.0);
    Coordinate3D<lla> origin_b(45.010, 9.0, 0.0);
    Coordinate3D<lla> point(45.005, 9.001, 10.0);
    Coordinate3D<ned> p_a = frame_transform<ned>(point, origin_a);
    Coordinate3D<ned_b> p_b = frame_transform<ned_b>(point, origin_b);
    std::cout << "from A: " << p_a << std::endl;
    std::cout << "from B: " << p_b << std::endl;

    // local_level: vectors and rotations only.
    Rotation<nav, frd> R_nav_frd(YawPitchRoll<double>(deg2rad(30.0), 0.0, 0.0));
    Vector3D<nav> v_nav = R_nav_frd * Vector3D<frd>(5.0, 0.0, 0.0);
    std::cout << "velocity in nav: " << v_nav << std::endl;

    // Datums: the ellipsoid comes from the datum of the frames.
    std::cout.precision(12);
    std::cout << "etrs89 ecef: " << frame_transform<etrs_ecef>(Coordinate3D<etrs_lla>(45, 9, 100))
              << std::endl;
    std::cout << "my datum ecef: " << frame_transform<my_ecef>(Coordinate3D<my_lla>(45, 9, 100))
              << std::endl;
    std::cout.precision(6);

    Vector3D<drone2_frd> v2(3.0, 0.0, 0.0);
    std::cout << "drone2 forward: " << v2.forward() << std::endl;
}

}  // namespace learn::frame_instances

#endif /* _LEARN_FRAME_INSTANCES_ */
