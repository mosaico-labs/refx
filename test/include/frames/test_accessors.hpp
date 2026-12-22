#ifndef _FRAMES_TEST_ACCESSORS_
#define _FRAMES_TEST_ACCESSORS_

#include <gtest/gtest.h>

#include <set>
#include <string>
#include <type_traits>
#include <utility>

#include "../tol.h"
#include "refx/frames.h"
#include "refx/geometry.h"

/**
 * @file test_accessors.hpp
 * @brief Catalog of the named accessors of every built-in frame.
 * @details The accessors are generated at compile time from the axis labels, so they are not
 * written anywhere in the source of `Vector3D` / `Coordinate3D`. This file is their reference:
 * for each frame it states the **exact** set of accessors of `Vector3D` and `Coordinate3D`
 * (nothing missing, nothing extra), the component each one reads, that it is writable, that the
 * const overload returns by value, and which ones accept an `AngleUnit`.
 *
 * If a label, a convention or a macro changes, the corresponding line here must change too.
 */

namespace accessor_test {

// A user convention built from user labels (body family): Bow-Starboard-Keel.
REFX_CARTESIAN_LABEL(Bow, bow, refx::body_family, 0, +1)
REFX_CARTESIAN_LABEL(Starboard, starboard, refx::body_family, 1, +1)
REFX_CARTESIAN_LABEL(Keel, keel, refx::body_family, 2, +1)
struct boat {};
struct boat_bsk : refx::frame<refx::axes<Bow, Starboard, Keel>, boat> {};

// A user semantic/angular label set: geodetic with the MSL height.
struct lla_msl : refx::frame<refx::lla_msl_axes, refx::wgs84_datum> {};

// A moving frame: vectors only.
using nav_ned = refx::frame<refx::ned_axes, refx::local_level<refx::wgs84_datum>>;

// ---------------------------------------------------------------------------
// Detection of every accessor name the library (and this test) can generate
// ---------------------------------------------------------------------------
// clang-format off
#define REFX_TEST_ACCESSOR_NAMES(X)                                                         \
    X(x) X(y) X(z) X(north) X(south) X(east) X(west) X(down) X(up) X(forward) X(backward) \
        X(right) X(left) X(surge) X(sway) X(heave) X(latitude) X(longitude) X(altitude)     \
            X(azimuth) X(elevation) X(range) X(delta_latitude) X(delta_longitude)           \
                X(delta_altitude) X(delta_down) X(delta_azimuth) X(delta_elevation)         \
                    X(delta_range) X(bow) X(starboard) X(keel)
// clang-format on

#define REFX_TEST_DETECT(ACC)                                                                 \
    template <typename T, typename = void>                                                    \
    struct has_##ACC : std::false_type {};                                                    \
    template <typename T>                                                                     \
    struct has_##ACC<T, std::void_t<decltype(std::declval<T&>().ACC())>> : std::true_type {}; \
    template <typename T, typename = void>                                                    \
    struct has_unit_##ACC : std::false_type {};                                               \
    template <typename T>                                                                     \
    struct has_unit_##ACC<                                                                    \
        T, std::void_t<decltype(std::declval<const T&>().ACC(refx::AngleUnit::Rad))>>         \
        : std::true_type {};
REFX_TEST_ACCESSOR_NAMES(REFX_TEST_DETECT)
#undef REFX_TEST_DETECT

/// Names of the accessors available on T.
template <typename T>
std::set<std::string> accessors_of() {
    std::set<std::string> out;
#define REFX_TEST_COLLECT(ACC) \
    if (has_##ACC<T>::value) out.insert(#ACC);
    REFX_TEST_ACCESSOR_NAMES(REFX_TEST_COLLECT)
#undef REFX_TEST_COLLECT
    return out;
}

/// Names of the accessors of T that also accept an AngleUnit.
template <typename T>
std::set<std::string> unit_accessors_of() {
    std::set<std::string> out;
#define REFX_TEST_COLLECT(ACC) \
    if (has_unit_##ACC<T>::value) out.insert(#ACC);
    REFX_TEST_ACCESSOR_NAMES(REFX_TEST_COLLECT)
#undef REFX_TEST_COLLECT
    return out;
}

template <typename T>
double component(const T& v, int i) {
    return i == 0 ? v.x() : (i == 1 ? v.y() : v.z());
}

}  // namespace accessor_test

/// Checks that OBJ.ACC() reads component SLOT, is writable, and returns by value when const.
#define EXPECT_ACCESSOR(OBJ, ACC, SLOT)                                                      \
    do {                                                                                     \
        auto obj_ = (OBJ);                                                                   \
        static_assert(std::is_same<decltype(obj_.ACC()), double&>::value,                    \
                      #ACC "() must return a reference");                                    \
        static_assert(std::is_same<decltype(std::as_const(obj_).ACC()), double>::value,      \
                      #ACC "() const must return by value");                                 \
        EXPECT_EQ(obj_.ACC(), accessor_test::component(obj_, SLOT)) << #ACC;                 \
        obj_.ACC() = 42.0;                                                                   \
        EXPECT_EQ(accessor_test::component(obj_, SLOT), 42.0) << #ACC " writes slot " #SLOT; \
    } while (0)

namespace refx {
namespace testing {

using accessor_test::accessors_of;
using accessor_test::unit_accessors_of;
using Names = std::set<std::string>;

// ---------------------------------------------------------------------------
// Exact catalog: which accessors exist on each built-in frame
// ---------------------------------------------------------------------------

TEST(AccessorCatalogTest, EarthLocalFrames) {
    for (const auto& n : {accessors_of<Vector3D<ned>>(), accessors_of<Coordinate3D<ned>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "north", "east", "down"}));
    for (const auto& n : {accessors_of<Vector3D<enu>>(), accessors_of<Coordinate3D<enu>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "east", "north", "up"}));
    for (const auto& n : {accessors_of<Vector3D<nwu>>(), accessors_of<Coordinate3D<nwu>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "north", "west", "up"}));
    // local level: vectors only, same vocabulary as ned
    EXPECT_EQ(accessors_of<Vector3D<accessor_test::nav_ned>>(),
              (Names{"x", "y", "z", "north", "east", "down"}));
}

TEST(AccessorCatalogTest, BodyAndSensorFrames) {
    for (const auto& n : {accessors_of<Vector3D<frd>>(), accessors_of<Coordinate3D<frd>>(),
                          accessors_of<Vector3D<imu>>(), accessors_of<Coordinate3D<imu>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "forward", "right", "down"}));
    for (const auto& n :
         {accessors_of<Vector3D<flu>>(), accessors_of<Coordinate3D<flu>>(),
          accessors_of<Vector3D<camera_link>>(), accessors_of<Coordinate3D<camera_link>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "forward", "left", "up"}));
    for (const auto& n : {accessors_of<Vector3D<rfu>>(), accessors_of<Coordinate3D<rfu>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "right", "forward", "up"}));
    for (const auto& n : {accessors_of<Vector3D<camera>>(), accessors_of<Coordinate3D<camera>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "right", "down", "forward"}));
    for (const auto& n : {accessors_of<Vector3D<ssh>>(), accessors_of<Coordinate3D<ssh>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "surge", "sway", "heave"}));
}

TEST(AccessorCatalogTest, FramesWithoutNamedAxes) {
    // ecef and wander-azimuth axes have no natural name: only x, y, z
    for (const auto& n : {accessors_of<Vector3D<ecef>>(), accessors_of<Coordinate3D<ecef>>(),
                          accessors_of<Vector3D<wa_ned>>(), accessors_of<Coordinate3D<wa_ned>>(),
                          accessors_of<Vector3D<wa_enu>>(), accessors_of<Coordinate3D<wa_enu>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z"}));
}

TEST(AccessorCatalogTest, NonCartesianFrames) {
    // coordinates get the plain name, vectors (differences) get delta_
    EXPECT_EQ(accessors_of<Coordinate3D<lla>>(),
              (Names{"x", "y", "z", "latitude", "longitude", "altitude"}));
    EXPECT_EQ(accessors_of<Vector3D<lla>>(),
              (Names{"x", "y", "z", "delta_latitude", "delta_longitude", "delta_altitude"}));

    EXPECT_EQ(accessors_of<Coordinate3D<lld>>(),
              (Names{"x", "y", "z", "latitude", "longitude", "down"}));
    EXPECT_EQ(accessors_of<Vector3D<lld>>(),
              (Names{"x", "y", "z", "delta_latitude", "delta_longitude", "delta_down"}));

    EXPECT_EQ(accessors_of<Coordinate3D<accessor_test::lla_msl>>(),
              (Names{"x", "y", "z", "latitude", "longitude", "altitude"}));
    EXPECT_EQ(accessors_of<Vector3D<accessor_test::lla_msl>>(),
              (Names{"x", "y", "z", "delta_latitude", "delta_longitude", "delta_altitude"}));

    EXPECT_EQ(accessors_of<Coordinate3D<aer>>(),
              (Names{"x", "y", "z", "azimuth", "elevation", "range"}));
    EXPECT_EQ(accessors_of<Vector3D<aer>>(),
              (Names{"x", "y", "z", "delta_azimuth", "delta_elevation", "delta_range"}));
}

TEST(AccessorCatalogTest, UserLabels) {
    using accessor_test::boat_bsk;
    for (const auto& n :
         {accessors_of<Vector3D<boat_bsk>>(), accessors_of<Coordinate3D<boat_bsk>>()})
        EXPECT_EQ(n, (Names{"x", "y", "z", "bow", "starboard", "keel"}));
}

TEST(AccessorCatalogTest, OnlyAngularAccessorsTakeAnAngleUnit) {
    EXPECT_EQ(unit_accessors_of<Coordinate3D<lla>>(), (Names{"latitude", "longitude"}));
    EXPECT_EQ(unit_accessors_of<Vector3D<lla>>(), (Names{"delta_latitude", "delta_longitude"}));
    EXPECT_EQ(unit_accessors_of<Coordinate3D<aer>>(), (Names{"azimuth", "elevation"}));
    EXPECT_EQ(unit_accessors_of<Vector3D<aer>>(), (Names{"delta_azimuth", "delta_elevation"}));
    EXPECT_EQ(unit_accessors_of<Coordinate3D<ned>>(), Names{});
    EXPECT_EQ(unit_accessors_of<Vector3D<frd>>(), Names{});
}

// ---------------------------------------------------------------------------
// Semantics: each accessor reads its own slot, is writable, const returns a value
// ---------------------------------------------------------------------------

TEST(AccessorSemanticsTest, CartesianFrames) {
    EXPECT_ACCESSOR((Vector3D<ned>(1, 2, 3)), north, 0);
    EXPECT_ACCESSOR((Vector3D<ned>(1, 2, 3)), east, 1);
    EXPECT_ACCESSOR((Vector3D<ned>(1, 2, 3)), down, 2);
    EXPECT_ACCESSOR((Coordinate3D<ned>(1, 2, 3)), north, 0);
    EXPECT_ACCESSOR((Coordinate3D<ned>(1, 2, 3)), east, 1);
    EXPECT_ACCESSOR((Coordinate3D<ned>(1, 2, 3)), down, 2);

    EXPECT_ACCESSOR((Vector3D<enu>(1, 2, 3)), east, 0);
    EXPECT_ACCESSOR((Vector3D<enu>(1, 2, 3)), north, 1);
    EXPECT_ACCESSOR((Vector3D<enu>(1, 2, 3)), up, 2);

    EXPECT_ACCESSOR((Vector3D<nwu>(1, 2, 3)), north, 0);
    EXPECT_ACCESSOR((Vector3D<nwu>(1, 2, 3)), west, 1);
    EXPECT_ACCESSOR((Vector3D<nwu>(1, 2, 3)), up, 2);

    EXPECT_ACCESSOR((Vector3D<accessor_test::nav_ned>(1, 2, 3)), north, 0);
    EXPECT_ACCESSOR((Vector3D<accessor_test::nav_ned>(1, 2, 3)), east, 1);
    EXPECT_ACCESSOR((Vector3D<accessor_test::nav_ned>(1, 2, 3)), down, 2);

    EXPECT_ACCESSOR((Vector3D<frd>(1, 2, 3)), forward, 0);
    EXPECT_ACCESSOR((Vector3D<frd>(1, 2, 3)), right, 1);
    EXPECT_ACCESSOR((Vector3D<frd>(1, 2, 3)), down, 2);

    EXPECT_ACCESSOR((Vector3D<flu>(1, 2, 3)), forward, 0);
    EXPECT_ACCESSOR((Vector3D<flu>(1, 2, 3)), left, 1);
    EXPECT_ACCESSOR((Vector3D<flu>(1, 2, 3)), up, 2);

    EXPECT_ACCESSOR((Vector3D<rfu>(1, 2, 3)), right, 0);
    EXPECT_ACCESSOR((Vector3D<rfu>(1, 2, 3)), forward, 1);
    EXPECT_ACCESSOR((Vector3D<rfu>(1, 2, 3)), up, 2);

    EXPECT_ACCESSOR((Vector3D<ssh>(1, 2, 3)), surge, 0);
    EXPECT_ACCESSOR((Vector3D<ssh>(1, 2, 3)), sway, 1);
    EXPECT_ACCESSOR((Vector3D<ssh>(1, 2, 3)), heave, 2);

    EXPECT_ACCESSOR((Vector3D<imu>(1, 2, 3)), forward, 0);
    EXPECT_ACCESSOR((Vector3D<imu>(1, 2, 3)), right, 1);
    EXPECT_ACCESSOR((Vector3D<imu>(1, 2, 3)), down, 2);

    EXPECT_ACCESSOR((Coordinate3D<camera>(1, 2, 3)), right, 0);
    EXPECT_ACCESSOR((Coordinate3D<camera>(1, 2, 3)), down, 1);
    EXPECT_ACCESSOR((Coordinate3D<camera>(1, 2, 3)), forward, 2);

    EXPECT_ACCESSOR((Coordinate3D<camera_link>(1, 2, 3)), forward, 0);
    EXPECT_ACCESSOR((Coordinate3D<camera_link>(1, 2, 3)), left, 1);
    EXPECT_ACCESSOR((Coordinate3D<camera_link>(1, 2, 3)), up, 2);

    EXPECT_ACCESSOR((Vector3D<accessor_test::boat_bsk>(1, 2, 3)), bow, 0);
    EXPECT_ACCESSOR((Vector3D<accessor_test::boat_bsk>(1, 2, 3)), starboard, 1);
    EXPECT_ACCESSOR((Vector3D<accessor_test::boat_bsk>(1, 2, 3)), keel, 2);

    // generic accessors are always there
    EXPECT_ACCESSOR((Coordinate3D<ecef>(1, 2, 3)), x, 0);
    EXPECT_ACCESSOR((Coordinate3D<ecef>(1, 2, 3)), y, 1);
    EXPECT_ACCESSOR((Coordinate3D<ecef>(1, 2, 3)), z, 2);
    EXPECT_ACCESSOR((Vector3D<wa_ned>(1, 2, 3)), x, 0);
}

TEST(AccessorSemanticsTest, NonCartesianFrames) {
    EXPECT_ACCESSOR((Coordinate3D<lla>(10, 20, 30)), latitude, 0);
    EXPECT_ACCESSOR((Coordinate3D<lla>(10, 20, 30)), longitude, 1);
    EXPECT_ACCESSOR((Coordinate3D<lla>(10, 20, 30)), altitude, 2);
    EXPECT_ACCESSOR((Vector3D<lla>(1, 2, 3)), delta_latitude, 0);
    EXPECT_ACCESSOR((Vector3D<lla>(1, 2, 3)), delta_longitude, 1);
    EXPECT_ACCESSOR((Vector3D<lla>(1, 2, 3)), delta_altitude, 2);

    EXPECT_ACCESSOR((Coordinate3D<lld>(10, 20, 30)), down, 2);
    EXPECT_ACCESSOR((Vector3D<lld>(1, 2, 3)), delta_down, 2);

    EXPECT_ACCESSOR((Coordinate3D<aer>(10, 20, 30)), azimuth, 0);
    EXPECT_ACCESSOR((Coordinate3D<aer>(10, 20, 30)), elevation, 1);
    EXPECT_ACCESSOR((Coordinate3D<aer>(10, 20, 30)), range, 2);
    EXPECT_ACCESSOR((Vector3D<aer>(1, 2, 3)), delta_azimuth, 0);
    EXPECT_ACCESSOR((Vector3D<aer>(1, 2, 3)), delta_elevation, 1);
    EXPECT_ACCESSOR((Vector3D<aer>(1, 2, 3)), delta_range, 2);
}

TEST(AccessorSemanticsTest, AngleUnitOverloads) {
    const Coordinate3D<lla> p(10.0, 20.0, 30.0);
    EXPECT_EQ(p.latitude(), 10.0);  // degrees by default
    EXPECT_EQ(p.latitude(AngleUnit::Deg), 10.0);
    EXPECT_NEAR(p.latitude(AngleUnit::Rad), deg2rad(10.0), HARD_TOLERANCE);
    EXPECT_NEAR(p.longitude(AngleUnit::Rad), deg2rad(20.0), HARD_TOLERANCE);

    const Vector3D<aer> d(1.0, 2.0, 3.0);
    EXPECT_NEAR(d.delta_azimuth(AngleUnit::Rad), deg2rad(1.0), HARD_TOLERANCE);
    EXPECT_NEAR(d.delta_elevation(AngleUnit::Rad), deg2rad(2.0), HARD_TOLERANCE);
    EXPECT_EQ(d.delta_range(), 3.0);
}

TEST(AccessorSemanticsTest, WorksWithFloat) {
    Vector3D<ned, float> v(1.0f, 2.0f, 3.0f);
    static_assert(std::is_same<decltype(v.east()), float&>::value, "");
    static_assert(std::is_same<decltype(std::as_const(v).east()), float>::value, "");
    v.east() = 5.0f;
    EXPECT_EQ(v.y(), 5.0f);

    const Coordinate3D<lla, float> p(10.0f, 20.0f, 30.0f);
    static_assert(std::is_same<decltype(p.latitude(AngleUnit::Rad)), float>::value, "");
    EXPECT_NEAR(p.latitude(AngleUnit::Rad), deg2rad(10.0f), 1e-6f);
}

}  // namespace testing
}  // namespace refx

#undef EXPECT_ACCESSOR
#undef REFX_TEST_ACCESSOR_NAMES

#endif /* _FRAMES_TEST_ACCESSORS_ */
