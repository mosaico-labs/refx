#ifndef _FRAMES_TEST_FRAME_MODEL_
#define _FRAMES_TEST_FRAME_MODEL_

#include <gtest/gtest.h>

#include <type_traits>

#include "../tol.h"
#include "refx/frames.h"
#include "refx/geometry.h"
#include "refx/models.h"
#include "refx/transformations.h"

/**
 * @file test_frame_model.hpp
 * @brief Unit tests of the frame model: labels, conventions (axes), instances, conversion rule.
 * @details The negative cases (what must NOT compile) are in test/compile_fail/.
 */

// ---------------------------------------------------------------------------
// User-defined frames used by the tests (outside namespace refx, as in user code)
// ---------------------------------------------------------------------------
namespace frame_model_test {

// Level 2: a second vehicle is a physical frame of its own.
struct drone2 {};
struct drone2_frd : refx::frame<refx::frd_axes, drone2> {};
struct drone2_flu : refx::frame<refx::flu_axes, drone2> {};

// A second local origin on the same datum.
struct site_b {};
using ned_site_b = refx::frame<refx::ned_axes, refx::local_tangent<refx::wgs84_datum, site_b>>;

// Earth-centered frames on another datum.
struct lla_etrs89 : refx::frame<refx::lla_axes, refx::etrs89_datum> {};
struct ecef_etrs89 : refx::frame<refx::ecef_axes, refx::etrs89_datum> {};
using ned_etrs89 = refx::frame<refx::ned_axes, refx::local_tangent<refx::etrs89_datum>>;

// A user convention: longitude first.
using lonlat_axes =
    refx::axes<refx::labels::Longitude, refx::labels::Latitude, refx::labels::EllipsoidalHeight>;
struct lonlat : refx::frame<lonlat_axes, refx::wgs84_datum> {};

// Azimuth / elevation / range measured by a sensor, and the Cartesian frame of the same sensor.
struct radar_sensor {};
struct radar_aer : refx::frame<refx::aer_axes, radar_sensor> {};
struct radar_frd : refx::frame<refx::frd_axes, radar_sensor> {};

// The INS navigation frame: moves with the vehicle (vectors and rotations only).
using nav_ned = refx::frame<refx::ned_axes, refx::local_level<refx::wgs84_datum>>;

}  // namespace frame_model_test

namespace refx {
namespace testing {

using namespace frame_model_test;

// ---------------------------------------------------------------------------
// Conventions (axes) and labels
// ---------------------------------------------------------------------------

TEST(FrameModelTest, ConventionsAreValidatedAndRightHanded) {
    static_assert(ned_axes::handedness() == 1);
    static_assert(enu_axes::handedness() == 1);
    static_assert(nwu_axes::handedness() == 1);
    static_assert(frd_axes::handedness() == 1);
    static_assert(flu_axes::handedness() == 1);
    static_assert(rfu_axes::handedness() == 1);
    static_assert(rdf_axes::handedness() == 1);
    static_assert(ecef_axes::handedness() == 1);
    static_assert(std::is_same_v<ned_axes::family, earth_local_family>);
    static_assert(std::is_same_v<frd_axes::family, body_family>);
    static_assert(std::is_same_v<lla_axes::family, geodetic_family>);
    static_assert(std::is_same_v<lla_msl_axes::family, geodetic_msl_family>);
    // the slot of an abstract direction
    static_assert(enu_axes::slot_of(0) == 1 && enu_axes::slot_of(1) == 0 &&
                  enu_axes::slot_of(2) == 2);
    SUCCEED();
}

TEST(FrameModelTest, DomainsAreDerivedFromLabels) {
    static_assert(frame_axes_t<lla>::domain[0] == AxisDomain::WrappedAngular90);
    static_assert(frame_axes_t<lla>::domain[1] == AxisDomain::WrappedAngular180);
    static_assert(frame_axes_t<lla>::domain[2] == AxisDomain::Linear);
    static_assert(frame_axes_t<aer>::domain[0] == AxisDomain::WrappedAngular360);
    static_assert(frame_axes_t<ned>::domain[0] == AxisDomain::Linear);
    // a user convention gets the right domains with no specialization
    static_assert(frame_axes_t<lonlat>::domain[0] == AxisDomain::WrappedAngular180);
    static_assert(frame_axes_t<lonlat>::domain[1] == AxisDomain::WrappedAngular90);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// Instances, families and the "same frame" relation
// ---------------------------------------------------------------------------

TEST(FrameModelTest, InstancesAndFamiliesOfBuiltInFrames) {
    // same physical frame
    static_assert(is_same_instance_v<ned, enu> && is_same_instance_v<ned, aer>);
    static_assert(is_same_instance_v<frd, ssh> && is_same_instance_v<camera, camera_link>);
    static_assert(is_same_instance_v<lla, ecef> && is_same_instance_v<wa_ned, wa_enu>);
    // different physical frames
    static_assert(!is_same_instance_v<imu, frd> && !is_same_instance_v<imu, camera>);
    static_assert(!is_same_instance_v<wa, ned> && !is_same_instance_v<ned, ned_site_b>);
    static_assert(!is_same_instance_v<lla, lla_etrs89>);
    // families
    static_assert(is_same_family_v<lla, lld> && !is_same_family_v<lla, ecef>);
    static_assert(!is_same_family_v<ned, aer>);
    // cartesian
    static_assert(is_cartesian_frame_v<ned> && is_cartesian_frame_v<ecef>);
    static_assert(!is_cartesian_frame_v<lla> && !is_cartesian_frame_v<aer>);
    SUCCEED();
}

TEST(FrameModelTest, SameConventionAndInstanceIsTheSameFrame) {
    using ned_unnamed = frame<ned_axes, local_tangent<wgs84_datum>>;
    static_assert(is_same_frame_v<ned, ned_unnamed>);
    static_assert(!is_same_frame_v<ned, enu> && !is_same_frame_v<ned, ned_site_b>);

    Vector3D<ned> a(1.0, 2.0, 3.0);
    Vector3D<ned_unnamed> b(0.5, 0.5, 0.5);
    Vector3D<ned> c = a + b;
    EXPECT_NEAR(c.north(), 1.5, HARD_TOLERANCE);
    EXPECT_NEAR(c.down(), 3.5, HARD_TOLERANCE);
}

TEST(FrameModelTest, MemoryLayoutIsThreeScalars) {
    static_assert(sizeof(Vector3D<ned>) == 3 * sizeof(double));
    static_assert(sizeof(Coordinate3D<lla>) == 3 * sizeof(double));
    static_assert(sizeof(Coordinate3D<ned, float>) == 3 * sizeof(float));
    static_assert(sizeof(Vector3D<drone2_frd>) == 3 * sizeof(double));
    static_assert(std::is_standard_layout_v<Vector3D<ned>>);
    static_assert(std::is_standard_layout_v<Coordinate3D<lla>>);
    static_assert(std::is_trivially_copyable_v<Vector3D<frd>>);
    static_assert(std::is_trivially_copyable_v<Coordinate3D<aer>>);
    SUCCEED();
}

// ---------------------------------------------------------------------------
// Accessors generated from the labels
// ---------------------------------------------------------------------------

TEST(FrameModelTest, AccessorsOfCartesianFrames) {
    Vector3D<nwu> v_nwu(1.0, 2.0, 3.0);
    EXPECT_EQ(v_nwu.north(), 1.0);
    EXPECT_EQ(v_nwu.west(), 2.0);
    EXPECT_EQ(v_nwu.up(), 3.0);

    Vector3D<ssh> v_ssh(4.0, 5.0, 6.0);
    EXPECT_EQ(v_ssh.surge(), 4.0);
    EXPECT_EQ(v_ssh.sway(), 5.0);
    EXPECT_EQ(v_ssh.heave(), 6.0);

    // sensors get the body vocabulary
    Coordinate3D<camera> p_cam(1.0, 2.0, 3.0);
    EXPECT_EQ(p_cam.right(), 1.0);
    EXPECT_EQ(p_cam.down(), 2.0);
    EXPECT_EQ(p_cam.forward(), 3.0);
    Vector3D<imu> v_imu(7.0, 8.0, 9.0);
    EXPECT_EQ(v_imu.forward(), 7.0);

    // user frames too, with no extra code
    Vector3D<drone2_flu> v_d(1.0, 2.0, 3.0);
    EXPECT_EQ(v_d.left(), 2.0);

    // accessors are mutable
    v_nwu.west() = -2.0;
    EXPECT_EQ(v_nwu.y(), -2.0);
    p_cam.forward() = 10.0;
    EXPECT_EQ(p_cam.z(), 10.0);
}

TEST(FrameModelTest, AccessorsOfNonCartesianFrames) {
    Coordinate3D<lld> p(10.0, 20.0, 30.0);
    EXPECT_EQ(p.latitude(), 10.0);
    EXPECT_NEAR(p.longitude(AngleUnit::Rad), deg2rad(20.0), HARD_TOLERANCE);
    EXPECT_EQ(p.down(), 30.0);
    p.latitude() = 11.0;
    EXPECT_EQ(p.x(), 11.0);

    // vectors (differences of coordinates) get delta_ accessors
    Vector3D<lld> d = p - Coordinate3D<lld>(10.0, 19.0, 25.0);
    EXPECT_NEAR(d.delta_latitude(), 1.0, HARD_TOLERANCE);
    EXPECT_NEAR(d.delta_longitude(AngleUnit::Rad), deg2rad(1.0), HARD_TOLERANCE);
    EXPECT_NEAR(d.delta_down(), 5.0, HARD_TOLERANCE);

    Coordinate3D<lonlat> q(-170.0, 45.0, 1.0);
    EXPECT_EQ(q.longitude(), -170.0);
    EXPECT_EQ(q.latitude(), 45.0);
    EXPECT_EQ(q.altitude(), 1.0);
}

TEST(FrameModelTest, FromRadiansConvertsOnlyAngularComponents) {
    auto p = Coordinate3D<lonlat>::from_radians(deg2rad(10.0), deg2rad(20.0), 5.0);
    EXPECT_NEAR(p.longitude(), 10.0, HARD_TOLERANCE);
    EXPECT_NEAR(p.latitude(), 20.0, HARD_TOLERANCE);
    EXPECT_NEAR(p.altitude(), 5.0, HARD_TOLERANCE);
    auto d = Vector3D<aer>::from_radians(deg2rad(1.0), deg2rad(2.0), 3.0);
    EXPECT_NEAR(d.delta_azimuth(), 1.0, HARD_TOLERANCE);
    EXPECT_NEAR(d.delta_range(), 3.0, HARD_TOLERANCE);
}

// ---------------------------------------------------------------------------
// frame_cast: same instance, same family
// ---------------------------------------------------------------------------

TEST(FrameModelTest, FrameCastWithinGeodeticFamily) {
    // lla <-> lld is a re-labeling: the height becomes a depth
    Coordinate3D<lla> p(45.0, 10.0, 100.0);
    Coordinate3D<lld> q = frame_cast<lld>(p);
    EXPECT_EQ(q.latitude(), 45.0);
    EXPECT_EQ(q.longitude(), 10.0);
    EXPECT_EQ(q.down(), -100.0);
    Coordinate3D<lla> p_again = frame_cast<lla>(q);
    EXPECT_EQ(p_again.altitude(), 100.0);

    // works on increments too
    Vector3D<lld> dq = frame_cast<lld>(Vector3D<lla>(1.0, 2.0, 3.0));
    EXPECT_EQ(dq.delta_down(), -3.0);

    // a user convention of the same frame
    Coordinate3D<lonlat> r = frame_cast<lonlat>(p);
    EXPECT_EQ(r.longitude(), 10.0);
    EXPECT_EQ(r.latitude(), 45.0);
    EXPECT_EQ(r.altitude(), 100.0);
}

TEST(FrameModelTest, FrameCastAgreesWithTheGeocentricRoundTrip) {
    Coordinate3D<lla> p(-33.5, 151.25, 12.0);
    Coordinate3D<lld> by_cast = frame_cast<lld>(p);
    Coordinate3D<lld> by_ecef = frame_transform<lld>(frame_transform<ecef>(p));
    EXPECT_NEAR(by_cast.latitude(), by_ecef.latitude(), SOFT_TOLERANCE);
    EXPECT_NEAR(by_cast.longitude(), by_ecef.longitude(), SOFT_TOLERANCE);
    EXPECT_NEAR(by_cast.down(), by_ecef.down(), SOFT_TOLERANCE);
}

TEST(FrameModelTest, FrameCastWithinWanderAndUserInstances) {
    Vector3D<wa_ned> v_wa(1.0, 2.0, 3.0);
    Vector3D<wa_enu> v_wa_enu = frame_cast<wa_enu>(v_wa);
    EXPECT_EQ(v_wa_enu.x(), 2.0);
    EXPECT_EQ(v_wa_enu.y(), 1.0);
    EXPECT_EQ(v_wa_enu.z(), -3.0);

    Vector3D<drone2_frd> v_d(1.0, 2.0, 3.0);
    Vector3D<drone2_flu> v_d_flu = frame_cast<drone2_flu>(v_d);
    EXPECT_EQ(v_d_flu.forward(), 1.0);
    EXPECT_EQ(v_d_flu.left(), -2.0);
    EXPECT_EQ(v_d_flu.up(), -3.0);
}

TEST(FrameModelTest, CoordinateArithmeticOnUserConvention) {
    // shortest longitude difference across the antimeridian, with the longitude first
    Coordinate3D<lonlat> a(179.0, 10.0, 0.0), b(-179.0, 10.0, 0.0);
    Vector3D<lonlat> d = a - b;
    EXPECT_NEAR(d.delta_longitude(), -2.0, HARD_TOLERANCE);
    Coordinate3D<lonlat> c = b + Vector3D<lonlat>(-3.0, 0.0, 0.0);
    EXPECT_NEAR(c.longitude(), 178.0, HARD_TOLERANCE);
}

// ---------------------------------------------------------------------------
// frame_transform(p): same instance, different family (model from the instance)
// ---------------------------------------------------------------------------

TEST(FrameModelTest, GeodeticToGeocentricUsesTheDatumEllipsoid) {
    const Coordinate3D<lla> p(44.3040729, 11.9530427, 534.25);

    // The ellipsoid comes from the datum of the frames: z = (N (1 - e^2) + h) sin(lat).
    Coordinate3D<ecef> e_datum = frame_transform<ecef>(p);
    const ReferenceEllipsoidWGS84<double> wgs84;
    const double lat = p.latitude(AngleUnit::Rad);
    const double e2 = wgs84.eccentricity() * wgs84.eccentricity();
    EXPECT_NEAR(e_datum.z(), (wgs84.normal_radius(lat) * (1.0 - e2) + p.altitude()) * std::sin(lat),
                HARD_TOLERANCE);

    // On the equator / prime meridian, x is exactly the semi-major axis.
    Coordinate3D<ecef> e0 = frame_transform<ecef>(Coordinate3D<lla>(0.0, 0.0, 0.0));
    EXPECT_EQ(e0.x(), 6378137.0);

    // Round trips, through any convention of the two families.
    Coordinate3D<lla> p_again = frame_transform<lla>(e_datum);
    EXPECT_NEAR(p_again.latitude(), p.latitude(), SOFT_TOLERANCE);
    EXPECT_NEAR(p_again.longitude(), p.longitude(), SOFT_TOLERANCE);
    EXPECT_NEAR(p_again.altitude(), p.altitude(), SOFT_TOLERANCE);
    Coordinate3D<lld> q = frame_transform<lld>(e_datum);
    EXPECT_NEAR(q.down(), -p.altitude(), SOFT_TOLERANCE);
    Coordinate3D<lonlat> r = frame_transform<lonlat>(e_datum);
    EXPECT_NEAR(r.longitude(), p.longitude(), SOFT_TOLERANCE);
}

TEST(FrameModelTest, DatumCarriesItsOwnEllipsoid) {
    // ETRS89 frames use the GRS-80 ellipsoid: same a, slightly different flattening.
    const Coordinate3D<lla_etrs89> p(60.0, 25.0, 0.0);
    Coordinate3D<ecef_etrs89> e = frame_transform<ecef_etrs89>(p);
    const Coordinate3D<ecef> e_wgs = frame_transform<ecef>(Coordinate3D<lla>(60.0, 25.0, 0.0));
    // the two ellipsoids differ by ~0.1 mm in the semi-minor axis
    EXPECT_NE(e.z(), e_wgs.z());
    EXPECT_NEAR(e.z(), e_wgs.z(), MM_LEVEL_TOLERANCE);

    // and the result is the one of the GRS-80 ellipsoid: z = N (1 - e^2) sin(lat) at h = 0
    const ReferenceEllipsoidGRS80<double> grs80;
    const double lat = p.latitude(AngleUnit::Rad);
    const double e2 = grs80.eccentricity() * grs80.eccentricity();
    EXPECT_NEAR(e.z(), grs80.normal_radius(lat) * (1.0 - e2) * std::sin(lat), HARD_TOLERANCE);
}

TEST(FrameModelTest, EllipsoidConstantsHaveASingleSource) {
    // The datum of the frames and the EarthModel use the same ellipsoid, bit for bit.
    using E = wgs84_datum::ellipsoid;
    const auto from_datum = ReferenceEllipsoid<double>::from_constants<E>();
    const EarthModelWGS84<double> em;
    const auto& from_model = em.reference_ellipsoid();
    EXPECT_EQ(from_model.semi_major_axis(), E::semi_major_axis);
    EXPECT_EQ(from_model.inverse_flattening(), E::inverse_flattening);
    EXPECT_EQ(from_model.semi_minor_axis(), from_datum.semi_minor_axis());
    EXPECT_EQ(from_model.eccentricity(), from_datum.eccentricity());
    EXPECT_EQ(em.meridian_radius(0.7), from_datum.meridian_radius(0.7));
    EXPECT_EQ(em.normal_radius(0.7), from_datum.normal_radius(0.7));
    EXPECT_EQ(em.gravity_model().reference_ellipsoid().semi_minor_axis(),
              from_datum.semi_minor_axis());

    // b and e are derived from a and 1/f
    const double f = 1.0 / E::inverse_flattening;
    EXPECT_EQ(from_datum.semi_minor_axis(), E::semi_major_axis * (1.0 - f));
    EXPECT_EQ(from_datum.eccentricity(), std::sqrt(f * (2.0 - f)));
    EXPECT_EQ(from_datum.name(), "WGS-84");
    EXPECT_EQ(ReferenceEllipsoidGRS80<double>().name(), "GRS-80");
}

TEST(FrameModelTest, SphericalOnAnyCompatibleInstance) {
    // az/el/range measured by a sensor, converted into the Cartesian frame of the same sensor
    Coordinate3D<radar_aer> m(90.0, 0.0, 10.0);  // 10 m to the right
    Coordinate3D<radar_frd> c = frame_transform<radar_frd>(m);
    EXPECT_NEAR(c.forward(), 0.0, HARD_TOLERANCE);
    EXPECT_NEAR(c.right(), 10.0, HARD_TOLERANCE);
    EXPECT_NEAR(c.down(), 0.0, HARD_TOLERANCE);
    Coordinate3D<radar_aer> m_again = frame_transform<radar_aer>(c);
    EXPECT_NEAR(m_again.azimuth(), 90.0, HARD_TOLERANCE);
    EXPECT_NEAR(m_again.range(), 10.0, HARD_TOLERANCE);

    // local tangent: aer <-> enu goes through the canonical ned
    Coordinate3D<enu> c_enu = frame_transform<enu>(Coordinate3D<aer>(0.0, 90.0, 5.0));
    EXPECT_NEAR(c_enu.up(), 5.0, HARD_TOLERANCE);
}

// ---------------------------------------------------------------------------
// frame_transform with an origin: different instances, explicit context
// ---------------------------------------------------------------------------

TEST(FrameModelTest, LocalTangentUsesTheDatumEllipsoid) {
    const Coordinate3D<lla> origin(45.0, 10.0, 100.0);
    const Coordinate3D<lla> p(45.001, 10.001, 120.0);

    // north = dlat * (M(lat0) + h0), with the meridian radius of the datum ellipsoid
    Coordinate3D<ned> by_datum = frame_transform<ned>(p, origin);
    const ReferenceEllipsoidWGS84<double> wgs84;
    EXPECT_NEAR(by_datum.north(),
                deg2rad(0.001) *
                    (wgs84.meridian_radius(origin.latitude(AngleUnit::Rad)) + origin.altitude()),
                SOFT_TOLERANCE);

    // and back, to any Earth-centered convention
    Coordinate3D<lld> back = frame_transform<lld>(by_datum, origin);
    EXPECT_NEAR(back.latitude(), p.latitude(), HARD_TOLERANCE);
    EXPECT_NEAR(back.down(), -p.altitude(), HARD_TOLERANCE);

    // a local frame on another datum, with a consistent origin
    const Coordinate3D<lla_etrs89> origin_etrs(45.0, 10.0, 100.0);
    Coordinate3D<ned_etrs89> l =
        frame_transform<ned_etrs89>(Coordinate3D<lla_etrs89>(45.001, 10.001, 120.0), origin_etrs);
    EXPECT_NEAR(l.north(), by_datum.north(), MM_LEVEL_TOLERANCE);
}

// ---------------------------------------------------------------------------
// Moving local level frame
// ---------------------------------------------------------------------------

TEST(FrameModelTest, LocalLevelAdmitsVectorsAndRotations) {
    static_assert(!frame_traits<nav_ned>::allows_points);
    static_assert(frame_traits<ned>::allows_points);
    Vector3D<nav_ned> velocity(10.0, 0.0, 0.0);
    Rotation<nav_ned, frd> R_nav_body(YawPitchRoll<double>(deg2rad(90.0), 0.0, 0.0));
    Vector3D<nav_ned> v = R_nav_body * Vector3D<frd>(1.0, 0.0, 0.0);
    EXPECT_NEAR(v.east(), 1.0, HARD_TOLERANCE);
    EXPECT_NEAR((velocity + v).north(), 10.0, HARD_TOLERANCE);
}

}  // namespace testing
}  // namespace refx

#endif /* _FRAMES_TEST_FRAME_MODEL_ */
