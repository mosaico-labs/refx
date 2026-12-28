#ifndef _INCLUDE_MY_ROBOT_FRAMES_
#define _INCLUDE_MY_ROBOT_FRAMES_

// Include 'developer-level' headers
#include <refx/frames.h>

namespace my_robot {

// Custom axis labels for the laser scanner: they belong to the body vocabulary (a sensor is a
// rigid body), and give the vectors and coordinates of the laser frame their own accessors.
REFX_CARTESIAN_LABEL(LaserFront, laser_front, refx::body_family, 0, +1)  // forward
REFX_CARTESIAN_LABEL(LaserSide, laser_side, refx::body_family, 1, -1)    // left
REFX_CARTESIAN_LABEL(LaserUp, laser_up, refx::body_family, 2, -1)        // up

// The physical laser scanner (the instance), and two conventions attached to it.
struct laser_sensor {};

// A custom frame for a 2D laser scanner: front-side-up (an FLU convention).
struct laser_scanner : refx::frame<refx::axes<LaserFront, LaserSide, LaserUp>, laser_sensor> {
    static constexpr auto name = "laser_scanner";
};

// The same laser, in the optical convention (right-down-front).
struct laser_scanner_optical : refx::frame<refx::rdf_axes, laser_sensor> {
    static constexpr auto name = "laser_scanner_optical";
};

// A custom frame for a radar sensor in forward-right-down axis configuration
struct radar_sensor {};
struct radar : refx::frame<refx::frd_axes, radar_sensor> {
    static constexpr auto name = "radar";
};

}  // namespace my_robot

#endif /* _INCLUDE_MY_ROBOT_FRAMES_ */
