#ifndef _LEARN_CUSTOM_FRAMES_
#define _LEARN_CUSTOM_FRAMES_

// Code of the documentation page: Learn > Custom Frames
#include <refx/geometry.h>
#include <refx/transformations.h>

#include <iostream>

namespace learn::custom_frames {

// A new sensor: one instance (the physical lidar), one or more conventions attached to it.
struct lidar_sensor {};
struct lidar : refx::frame<refx::flu_axes, lidar_sensor> {};          // forward, left, up
struct lidar_optical : refx::frame<refx::rdf_axes, lidar_sensor> {};  // right, down, forward

// A convention composed from the built-in labels: x up, y left, z backward.
struct lidar_ulb
    : refx::frame<refx::axes<refx::labels::BodyUp, refx::labels::Left, refx::labels::Backward>,
                  lidar_sensor> {};

// A radar measuring azimuth, elevation and range, and its Cartesian convention.
struct radar_sensor {};
struct radar : refx::frame<refx::frd_axes, radar_sensor> {};
struct radar_aer : refx::frame<refx::aer_axes, radar_sensor> {};

// Another convention of the WGS-84 geodetic frame: longitude first.
struct lon_lat_alt
    : refx::frame<refx::axes<refx::labels::Longitude, refx::labels::Latitude,
                             refx::labels::EllipsoidalHeight>,
                  refx::wgs84_datum> {};

using namespace refx;

inline void run() {
    // Accessors come from the convention.
    Coordinate3D<lidar> hit(12.0, -3.0, 0.4);
    std::cout << "forward " << hit.forward() << ", left " << hit.left() << ", up " << hit.up()
              << std::endl;

    // Same instance, same family: frame_cast.
    std::cout << "optical: " << frame_cast<lidar_optical>(hit) << std::endl;
    std::cout << "ulb: " << frame_cast<lidar_ulb>(hit) << std::endl;

    // Same instance, different family: frame_transform.
    Coordinate3D<radar_aer> detection(30.0, 0.0, 100.0);
    std::cout << "radar frd: " << frame_transform<radar>(detection) << std::endl;

    // A user convention of a built-in frame converts to the built-in ones.
    Coordinate3D<lon_lat_alt> fix(9.0, 45.0, 100.0);
    std::cout << "lla: " << frame_cast<lla>(fix) << std::endl;
    std::cout << "ecef: " << frame_transform<ecef>(fix) << std::endl;
}

}  // namespace learn::custom_frames

#endif /* _LEARN_CUSTOM_FRAMES_ */
