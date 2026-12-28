#ifndef _LEARN_POSITIONS_AND_VECTORS_
#define _LEARN_POSITIONS_AND_VECTORS_

// Code of the documentation page: Learn > Positions and Vectors
#include <refx/geometry.h>

#include <iostream>

namespace learn::positions_and_vectors {

using namespace refx;

inline void run() {
    // --- Positions ---
    Coordinate3D<ned> waypoint(120.0, -35.0, -10.0);    // north, east, down [m]
    Coordinate3D<lla> gps_fix(44.4949, 11.3426, 54.0);  // latitude, longitude [deg], altitude [m]

    std::cout << "waypoint north: " << waypoint.north() << " m" << std::endl;
    std::cout << "gps latitude: " << gps_fix.latitude() << " deg = "
              << gps_fix.latitude(AngleUnit::Rad) << " rad" << std::endl;

    // --- Free vectors ---
    Vector3D<ned> velocity(2.0, 0.5, 0.0);  // [m/s]
    Vector3D<frd> thrust(15.0, 0.0, -3.0);  // [N], forward, right, down

    std::cout << "thrust forward: " << thrust.forward() << " N" << std::endl;

    // --- Arithmetic ---
    Coordinate3D<ned> home(0.0, 0.0, 0.0);
    Vector3D<ned> to_waypoint = waypoint - home;                 // point - point = vector
    Coordinate3D<ned> in_ten_seconds = waypoint + velocity * 10.0;  // point + vector = point
    Vector3D<ned> wind(1.0, -1.0, 0.0);
    Vector3D<ned> ground_velocity = velocity + wind;  // vector + vector = vector

    std::cout << "to waypoint: " << to_waypoint << ", distance " << to_waypoint.norm() << " m"
              << std::endl;
    std::cout << "in ten seconds: " << in_ten_seconds << std::endl;
    std::cout << "ground velocity: " << ground_velocity << std::endl;
    std::cout << "dot: " << dot(velocity, wind) << ", cross: " << cross(velocity, wind) << std::endl;

    // --- Cartesian position as a vector from the origin ---
    Vector3D<ned> r = waypoint.as_vector();
    std::cout << "position vector: " << r << ", range " << r.norm() << " m" << std::endl;

    // --- Geodetic increments: delta_ accessors on vectors ---
    Coordinate3D<lla> fix_t0(44.4949, 11.3426, 54.0);
    Coordinate3D<lla> fix_t1(44.4950, 11.3428, 56.0);
    Vector3D<lla> moved = fix_t1 - fix_t0;
    std::cout << "moved: dlat " << moved.delta_latitude() << " deg, dlon "
              << moved.delta_longitude() << " deg, dalt " << moved.delta_altitude() << " m"
              << std::endl;

    // --- Geodetic coordinates: angles in degrees, wrapped by the arithmetic ---
    Coordinate3D<lla> west_of_antimeridian(10.0, 179.5, 0.0);
    Coordinate3D<lla> east_of_antimeridian(10.0, -179.5, 0.0);
    Vector3D<lla> step = east_of_antimeridian - west_of_antimeridian;
    std::cout << "step across the antimeridian: " << step.delta_longitude() << " deg" << std::endl;

    Coordinate3D<lla> near_pole(80.0, 10.0, 0.0);
    std::cout << "over the pole: " << near_pole + Vector3D<lla>(20.0, 0.0, 0.0) << std::endl;

    auto from_rad = Coordinate3D<lla>::from_radians(0.7766, 0.1980, 54.0);
    std::cout << "from radians: " << from_rad << std::endl;

    // --- Raw access ---
    std::cout << "x(): " << waypoint.x() << ", [1]: " << waypoint[1]
              << ", data()[2]: " << waypoint.data()[2] << std::endl;
}

}  // namespace learn::positions_and_vectors

#endif /* _LEARN_POSITIONS_AND_VECTORS_ */
