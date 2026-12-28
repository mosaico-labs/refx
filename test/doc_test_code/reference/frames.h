#ifndef _REFERENCE_FRAMES_
#define _REFERENCE_FRAMES_

// Code of the documentation page: API Reference > Frames
#include <refx/refx.h>

#include <type_traits>

#include "show.h"

namespace reference::frames {

using namespace refx;

// --- frame ---
struct drone2 {};                                // an instance: any empty struct
struct drone2_frd : frame<frd_axes, drone2> {};  // named frame
using drone2_flu = frame<flu_axes, drone2>;      // unnamed frame, also valid

static_assert(is_same_instance_v<drone2_frd, drone2_flu>);  // same drone
static_assert(!is_same_instance_v<drone2_frd, frd>);        // not the built-in vehicle
static_assert(is_same_frame_v<frame<frd_axes, drone2>, drone2_frd>);

// --- axes ---
using rbd_axes = axes<labels::Right, labels::Backward, labels::BodyDown>;

static_assert(std::is_same_v<rbd_axes::family, body_family>);
static_assert(rbd_axes::slot_of(0) == 1);  // the forward direction is the 2nd component...
static_assert(rbd_axes::sign[1] == -1);    // ...with opposite sign (Backward)
static_assert(rbd_axes::handedness() == +1);
static_assert(is_axes_v<ned_axes> && is_label_v<labels::North>);

// --- families ---
struct my_family : family_base<true> {};  // a new Cartesian vocabulary

// --- labels ---
REFX_CARTESIAN_LABEL(Bow, bow, body_family, 0, +1)
REFX_CARTESIAN_LABEL(Starboard, starboard, body_family, 1, +1)
REFX_CARTESIAN_LABEL(Keel, keel, body_family, 2, +1)

struct hull : frame<axes<Bow, Starboard, Keel>, vehicle_body> {};

// --- instances ---
struct site_b {};
struct ned_b : frame<ned_axes, local_tangent<wgs84_datum, site_b>> {};  // a second origin
struct nav : frame<ned_axes, local_level<wgs84_datum>> {};              // moves with the vehicle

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
struct my_lla : frame<lla_axes, my_datum> {};
struct my_ecef : frame<ecef_axes, my_datum> {};

static_assert(is_datum_v<my_datum> && !is_datum_v<drone2>);
static_assert(std::is_same_v<instance_datum_t<frame_instance_t<ned_b>>, wgs84_datum>);
static_assert(std::is_same_v<instance_datum_t<vehicle_body>, void>);
static_assert(!instance_allows_points_v<frame_instance_t<nav>>);
static_assert(is_local_tangent_v<frame_instance_t<ned_b>>);

// --- frame traits ---
static_assert(is_frame_v<ned> && !is_frame_v<int>);
static_assert(is_same_instance_v<ned, enu> && is_same_family_v<ned, enu>);     // frame_cast
static_assert(is_same_instance_v<lla, ecef> && !is_same_family_v<lla, ecef>);  // frame_transform
static_assert(!is_same_instance_v<frd, imu>);                                  // needs extrinsics
static_assert(!frame_traits<nav>::allows_points);

template <typename F>
void integrate(Vector3D<F>& v) {
    static_assert(is_cartesian_frame_v<F>, "integrate needs a Cartesian frame");
    (void)v;
}

// --- canonical conventions ---
static_assert(std::is_same_v<canonical_axes_t<earth_local_family>, ned_axes>);
static_assert(std::is_same_v<canonical_axes_t<wander_family>, wa_ned_axes>);
static_assert(supports_spherical_v<earth_local_family> && supports_spherical_v<body_family> &&
              supports_spherical_v<wander_family> && !supports_spherical_v<geocentric_family>);

inline void run() {
    show("ned::name", ned::name);

    Coordinate3D<frame<rbd_axes, vehicle_body>> q(1.0, 2.0, 3.0);
    show("frame_cast<frd>(q)", frame_cast<frd>(q));  // [-2, 1, 3]

    Vector3D<hull> h(1.0, 2.0, 3.0);
    show("h.starboard()", h.starboard());        // 2
    show("frame_cast<frd>(h)", frame_cast<frd>(h));  // [1, 2, 3]

    Vector3D<ned> v;
    integrate(v);
}

}  // namespace reference::frames

#endif /* _REFERENCE_FRAMES_ */
