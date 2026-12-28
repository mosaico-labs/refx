#ifndef _REFX_FRAMES_FRAMES_
#define _REFX_FRAMES_FRAMES_

#include "axes.h"
#include "domain.h"
#include "instances.h"
#include "labels.h"

/**
 * @file frames.h
 * @brief Defines the frame model and the built-in coordinate reference frames.
 * @details A frame is the combination of two independent pieces of information:
 * - a **convention** (`axes<L0, L1, L2>`): which label each component carries, e.g.
 *   `axes<North, East, Down>`. The labels belong to a **family** (vocabulary) and carry the
 *   accessor names and the mathematical domain of each component;
 * - an **instance**: the physical frame the convention is attached to, e.g. a datum, a local
 *   origin, the vehicle body, a sensor.
 *
 * @code
 * template <typename Axes, typename Instance> struct frame;
 * struct ned : frame<ned_axes, local_tangent<wgs84_datum>> {};
 * @endcode
 *
 * From these two pieces of information the library derives, with no per-frame code:
 * - the accessors of `Vector3D` and `Coordinate3D` (`north()`, `latitude()`, ...);
 * - the domain of each component (linear, bounded or periodic angle), used by the arithmetic;
 * - the conversions. The rule is:
 *   | relation between the frames      | operation              | context needed            |
 *   |----------------------------------|------------------------|---------------------------|
 *   | same instance, same family       | `frame_cast`           | none (re-labeling)        |
 *   | same instance, different family  | `frame_transform(p)`   | a model from the instance |
 *   | different instances              | `frame_transform`, ops | an origin, a rotation ... |
 *
 * A user-defined frame is one line:
 * @code
 * struct radar_sensor {};
 * struct radar : refx::frame<refx::frd_axes, radar_sensor> {};   // or: using radar = frame<...>;
 * @endcode
 *
 * The accessors are generated at compile time from the labels, so some IDEs do not list them in
 * autocompletion. Each built-in frame documents its accessors in an `@par Accessors` section,
 * and each built-in convention (`ned_axes`, `frd_axes`, ...) does the same: a user frame such as
 * `radar` above gets the accessors of its convention (`forward()`, `right()`, `down()`). The
 * exact catalog is checked by `test/include/frames/test_accessors.hpp`.
 */

namespace refx {

/**
 * @brief A coordinate frame: a convention attached to a physical instance.
 * @tparam Axes The convention, an `axes<L0, L1, L2>`.
 * @tparam Instance The physical frame (see `instances.h`).
 * @details Frames can be used directly (`Vector3D<frame<frd_axes, drone2>>`) or through a named
 * type deriving from them, which gives shorter compiler messages. Two frames with the same
 * convention and the same instance are the same frame, whatever their name.
 */
template <typename Axes, typename Instance>
struct frame {
    static_assert(is_axes_v<Axes>, "The first parameter of frame<> must be an axes<> convention.");
    using axes_type = Axes;          ///< The convention.
    using instance_type = Instance;  ///< The physical frame.
};

/*==========================================================================*/
/*====================== Geocentric / Global Frames ========================*/
/*==========================================================================*/

/**
 * @brief **Earth-Centered, Earth-Fixed (ECEF)** reference frame (WGS-84 datum).
 * @details A global, right-handed Cartesian frame whose origin is at the Earth's
 * center of mass. It rotates with the Earth.
 * - **+X-axis**: Points to the intersection of the equator and the prime meridian.
 * - **+Y-axis**: Points to 90° East longitude on the equator.
 * - **+Z-axis**: Points to the North Pole, aligned with the Earth's rotation axis.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `x()`, `y()`, `z()` only (these axes have no natural name).
 */
struct ecef : frame<ecef_axes, wgs84_datum> {
    static constexpr auto name = "ecef";
};

/**
 * @brief Geodetic **Latitude, Longitude, and Altitude (LLA)** frame (WGS-84 datum).
 * @details A geographic coordinate system for specifying a point on or near the
 * Earth's surface using angular coordinates and a height.
 * - **Latitude**: Angle from the equatorial plane (-90° to +90°).
 * - **Longitude**: Angle from the prime meridian (-180° to +180°).
 * - **Altitude**: Height in meters above the WGS-84 ellipsoid.
 * @note This is not a Cartesian frame. Arithmetic on `Coordinate3D<lla>` is
 * specialized to handle angular wrap-around.
 * @par Accessors
 * - `Coordinate3D`: `latitude()`, `longitude()`, `altitude()`, plus `x()`, `y()`, `z()`.
 * - `Vector3D` (difference of coordinates): `delta_latitude()`, `delta_longitude()`,
 * `delta_altitude()`.
 * - Angles are stored in degrees; `latitude(AngleUnit)`, `longitude(AngleUnit)` and
 * `delta_latitude(AngleUnit)`, `delta_longitude(AngleUnit)` return them in the requested unit.
 */
struct lla : frame<lla_axes, wgs84_datum> {
    static constexpr auto name = "lla";
};

/**
 * @brief Geodetic **Latitude, Longitude, and Down (LLD)** frame (WGS-84 datum).
 * @details A variant of LLA where the third component is a positive-downward
 * distance (depth) from the reference ellipsoid. `lla` and `lld` are the same physical frame:
 * `frame_cast` converts between them.
 * @note This is not a Cartesian frame. Arithmetic on `Coordinate3D<lld>` is
 * specialized to handle angular wrap-around.
 * @par Accessors
 * - `Coordinate3D`: `latitude()`, `longitude()`, `down()`, plus `x()`, `y()`, `z()`.
 * - `Vector3D` (difference of coordinates): `delta_latitude()`, `delta_longitude()`,
 * `delta_down()`.
 * - Angles are stored in degrees; `latitude(AngleUnit)`, `longitude(AngleUnit)` and
 * `delta_latitude(AngleUnit)`, `delta_longitude(AngleUnit)` return them in the requested unit.
 */
struct lld : frame<lld_axes, wgs84_datum> {
    static constexpr auto name = "lld";
};

/*==========================================================================*/
/*================== Local Tangent Frames (LTP) ============================*/
/*==========================================================================*/

/**
 * @brief **North-East-Down (NED)** local tangent frame.
 * @details A right-handed Cartesian frame defined on a plane tangent to the
 * Earth's surface at the (single, default) local origin.
 * - **+X-axis**: Points to geographic (true) North.
 * - **+Y-axis**: Points to geographic East.
 * - **+Z-axis**: Points Down, towards the Earth's center (parallel to gravity).
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `north()`, `east()`, `down()`, plus `x()`, `y()`, `z()`.
 */
struct ned : frame<ned_axes, local_tangent<wgs84_datum>> {
    static constexpr auto name = "ned";
};

/**
 * @brief **East-North-Up (ENU)** local tangent frame.
 * @details A right-handed Cartesian frame defined on a plane tangent to the
 * Earth's surface at the (single, default) local origin.
 * - **+X-axis**: Points to geographic East.
 * - **+Y-axis**: Points to geographic North.
 * - **+Z-axis**: Points Up, away from the Earth's center (opposite to gravity).
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `east()`, `north()`, `up()`, plus `x()`, `y()`, `z()`.
 */
struct enu : frame<enu_axes, local_tangent<wgs84_datum>> {
    static constexpr auto name = "enu";
};

/**
 * @brief **North-West-Up (NWU)** local tangent frame.
 * @details A right-handed Cartesian frame defined on a plane tangent to the
 * Earth's surface at the (single, default) local origin.
 * - **+X-axis**: Points to geographic North.
 * - **+Y-axis**: Points to geographic West.
 * - **+Z-axis**: Points Up.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `north()`, `west()`, `up()`, plus `x()`, `y()`, `z()`.
 */
struct nwu : frame<nwu_axes, local_tangent<wgs84_datum>> {
    static constexpr auto name = "nwu";
};

/**
 * @brief The Wander-Azimuth frame, in the NED convention (x wander-north, y wander-east, z down).
 * @details A WA frame is a local, right-handed Cartesian frame whose horizontal axes are rotated
 * by the (time-varying) wander angle with respect to geographic North. It is a different physical
 * frame from the local tangent frames: aligning it with `ned`/`enu` requires a `Rotation`, and
 * `frame_cast` between them does not compile.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `x()`, `y()`, `z()` only (these axes have no natural name).
 */
struct wa_ned : frame<wa_ned_axes, wander_azimuth<wgs84_datum>> {
    static constexpr auto name = "wa_ned";
};

/**
 * @brief The standard alias for Wander-Azimuth frame (NED related).
 */
using wa = wa_ned;

/**
 * @brief The Wander-Azimuth frame in the ENU convention (x wander-east, y wander-north, z up).
 * `wa_ned` and `wa_enu` are the same physical frame: `frame_cast` converts between them.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `x()`, `y()`, `z()` only (these axes have no natural name).
 */
struct wa_enu : frame<wa_enu_axes, wander_azimuth<wgs84_datum>> {
    static constexpr auto name = "wa_enu";
};

/**
 * @brief **Azimuth, Elevation, Range (AER)** spherical frame, on the local origin.
 * @details A spherical coordinate system for specifying a point relative to the local origin.
 * - **Azimuth**: Horizontal angle, clockwise from North.
 * - **Elevation**: Vertical angle from the horizontal plane.
 * - **Range**: Straight-line distance from the origin to the point.
 * @par Accessors
 * - `Coordinate3D`: `azimuth()`, `elevation()`, `range()`, plus `x()`, `y()`, `z()`.
 * - `Vector3D` (difference of coordinates): `delta_azimuth()`, `delta_elevation()`,
 * `delta_range()`.
 * - Angles are stored in degrees; `azimuth(AngleUnit)`, `elevation(AngleUnit)` and
 * `delta_azimuth(AngleUnit)`, `delta_elevation(AngleUnit)` return them in the requested unit.
 */
struct aer : frame<aer_axes, local_tangent<wgs84_datum>> {
    static constexpr auto name = "aer";
};

/*==========================================================================*/
/*====================== Body / Vehicle-Fixed Frames =======================*/
/*==========================================================================*/

/**
 * @brief **Forward-Right-Down (FRD)** body-fixed frame.
 * @details A right-handed Cartesian frame attached to the moving vehicle.
 * - **+X-axis**: Points out the front of the vehicle (roll axis).
 * - **+Y-axis**: Points out the right side of the vehicle (pitch axis).
 * - **+Z-axis**: Points down through the vehicle (yaw axis).
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `forward()`, `right()`, `down()`, plus `x()`, `y()`, `z()`.
 */
struct frd : frame<frd_axes, vehicle_body> {
    static constexpr auto name = "frd";
};

/**
 * @brief **Forward-Left-Up (FLU)** body-fixed frame.
 * @details A right-handed Cartesian frame attached to the moving vehicle.
 * - **+X-axis**: Points out the front of the vehicle.
 * - **+Y-axis**: Points out the left side of the vehicle.
 * - **+Z-axis**: Points up through the vehicle.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `forward()`, `left()`, `up()`, plus `x()`, `y()`, `z()`.
 */
struct flu : frame<flu_axes, vehicle_body> {
    static constexpr auto name = "flu";
};

/**
 * @brief **Right-Forward-Up (RFU)** body-fixed frame.
 * @details A body-fixed frame used in computer vision and some robotics libraries.
 * - **+X-axis**: Points out the right side of the vehicle.
 * - **+Y-axis**: Points out the front of the vehicle.
 * - **+Z-axis**: Points up through the vehicle.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `right()`, `forward()`, `up()`, plus `x()`, `y()`, `z()`.
 */
struct rfu : frame<rfu_axes, vehicle_body> {
    static constexpr auto name = "rfu";
};

/**
 * @brief **Surge-Sway-Heave (SSH)** velocity frame.
 * @details A frame used in marine robotics to describe body-fixed linear velocities.
 * Its axes are aligned with the FRD frame.
 * - **+X-axis**: Forward/backward motion (Surge).
 * - **+Y-axis**: Right/left motion (Sway).
 * - **+Z-axis**: Down/up motion (Heave).
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `surge()`, `sway()`, `heave()`, plus `x()`, `y()`, `z()`.
 */
struct ssh : frame<ssh_axes, vehicle_body> {
    static constexpr auto name = "ssh";
};

/*==========================================================================*/
/*============================ Sensor Frames ===============================*/
/*==========================================================================*/

/**
 * @brief Defines a standard reference frame for an Inertial Measurement Unit (IMU).
 * @details This frame is rigidly attached to the IMU sensor. It's used to express
 * measurements of angular velocity and linear acceleration. The convention is:
 * - **+X**: Points forward out of the sensor.
 * - **+Y**: Points to the right.
 * - **+Z**: Points down.
 * @note The IMU is a physical frame of its own: going to the body frame (or to another sensor)
 * requires the extrinsic calibration (`Rotation` / `Transformation`), never a `frame_cast`.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `forward()`, `right()`, `down()`, plus `x()`, `y()`, `z()`.
 */
struct imu : frame<frd_axes, imu_sensor> {
    static constexpr auto name = "imu";
};

/**
 * @brief Defines a standard reference frame for a camera or image sensor (optical convention).
 * @details This frame is rigidly attached to the camera, with its origin at the
 * optical center. It's the reference frame in which 3D points are projected
 * onto the image plane.
 * The standard convention in robotics and computer vision is:
 * - **+Z**: Points forward, out of the lens, along the optical axis.
 * - **+X**: Points to the right from the camera's perspective.
 * - **+Y**: Points down from the camera's perspective.
 * @note Verify this against your specific camera's documentation.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `right()`, `down()`, `forward()`, plus `x()`, `y()`, `z()`.
 */
struct camera : frame<rdf_axes, camera_sensor> {
    static constexpr auto name = "camera";
};

/**
 * @brief The same camera as `camera`, in the body-like convention (x forward, y left, z up).
 * @details This is the ROS `camera_link` convention. `camera_link` and `camera` (optical) are the
 * same physical frame: `frame_cast` converts between them.
 * @par Accessors
 * - `Vector3D` and `Coordinate3D`: `forward()`, `left()`, `up()`, plus `x()`, `y()`, `z()`.
 */
struct camera_link : frame<flu_axes, camera_sensor> {
    static constexpr auto name = "camera_link";
};

}  // namespace refx

#endif /* _REFX_FRAMES_FRAMES_ */
