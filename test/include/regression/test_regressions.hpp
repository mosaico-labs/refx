#ifndef _REGRESSION_TEST_REGRESSIONS_
#define _REGRESSION_TEST_REGRESSIONS_

#include <cmath>
#include <type_traits>

#include "../tol.h"
#include "gtest/gtest.h"
#include "refx/geometry.h"
#include "refx/math.h"
#include "refx/models.h"
#include "refx/transformations.h"

/**
 * @file test_regressions.hpp
 * @brief Regression tests for fixed bugs.
 */

namespace refx {
namespace testing {

// ---------------------------------------------------------------------------
// Angular arithmetic on non-Cartesian coordinates (lla, aer)
// ---------------------------------------------------------------------------

// The latitude is bounded, not periodic: the difference between two latitudes never wraps.
TEST(RegressionTest, LatitudeDifferenceDoesNotWrap) {
    Coordinate3D<lla> a(80.0, 0.0, 0.0), b(-80.0, 0.0, 0.0);
    EXPECT_NEAR((a - b).delta_latitude(), 160.0, HARD_TOLERANCE);
    EXPECT_NEAR((b - a).delta_latitude(), -160.0, HARD_TOLERANCE);
}

// Crossing a pole reflects the latitude and moves the longitude by 180 degrees.
TEST(RegressionTest, LatitudeTranslationCrossesPole) {
    {
        Coordinate3D<lla> c = Coordinate3D<lla>(80.0, 10.0, 5.0) + Vector3D<lla>(20.0, 0.0, 1.0);
        EXPECT_NEAR(c.latitude(), 80.0, HARD_TOLERANCE);
        EXPECT_NEAR(c.longitude(), -170.0, HARD_TOLERANCE);
        EXPECT_NEAR(c.altitude(), 6.0, HARD_TOLERANCE);
    }
    {
        Coordinate3D<lla> c = Coordinate3D<lla>(-80.0, 10.0, 0.0) + Vector3D<lla>(-20.0, 0.0, 0.0);
        EXPECT_NEAR(c.latitude(), -80.0, HARD_TOLERANCE);
        EXPECT_NEAR(c.longitude(), -170.0, HARD_TOLERANCE);
    }
    {
        // Longitude wraps across the antimeridian.
        Coordinate3D<lla> c = Coordinate3D<lla>(0.0, 170.0, 0.0) + Vector3D<lla>(0.0, 20.0, 0.0);
        EXPECT_NEAR(c.latitude(), 0.0, HARD_TOLERANCE);
        EXPECT_NEAR(c.longitude(), -170.0, HARD_TOLERANCE);
    }
}

// Increments are vectors: their arithmetic is linear, with no angular normalization.
TEST(RegressionTest, GeodeticIncrementArithmeticIsLinear) {
    Vector3D<lla> d1(50.0, 170.0, 1.0), d2(60.0, 20.0, 2.0);
    Vector3D<lla> scaled = d1 * 2.0;
    EXPECT_NEAR(scaled.delta_latitude(), 100.0, HARD_TOLERANCE);
    EXPECT_NEAR(scaled.delta_longitude(), 340.0, HARD_TOLERANCE);
    Vector3D<lla> sum = d1 + d2;
    EXPECT_NEAR(sum.delta_latitude(), 110.0, HARD_TOLERANCE);
    EXPECT_NEAR(sum.delta_longitude(), 190.0, HARD_TOLERANCE);
    Vector3D<lla> neg = -d1;
    EXPECT_NEAR(neg.delta_latitude(), -50.0, HARD_TOLERANCE);
    EXPECT_NEAR(neg.delta_longitude(), -170.0, HARD_TOLERANCE);
}

// c + (b - c) must give back b, also across the antimeridian.
TEST(RegressionTest, CoordinateDifferenceRoundTrip) {
    const Coordinate3D<lla> points[] = {
        {45.0, 10.0, 100.0}, {-33.0, 179.5, 0.0}, {12.0, -179.5, -20.0}, {89.0, -45.0, 3.0}};
    for (const auto& b : points) {
        for (const auto& c : points) {
            Coordinate3D<lla> r = c + (b - c);
            EXPECT_NEAR(r.latitude(), b.latitude(), HARD_TOLERANCE);
            EXPECT_NEAR(r.longitude(), b.longitude(), HARD_TOLERANCE);
            EXPECT_NEAR(r.altitude(), b.altitude(), HARD_TOLERANCE);
        }
    }
}

// The azimuth difference is the shortest angle, in [-180, 180).
TEST(RegressionTest, AzimuthDifferenceIsShortest) {
    Coordinate3D<aer> a(350.0, 10.0, 100.0), b(10.0, 10.0, 100.0);
    EXPECT_NEAR((a - b).delta_azimuth(), -20.0, HARD_TOLERANCE);
    EXPECT_NEAR((b - a).delta_azimuth(), 20.0, HARD_TOLERANCE);
}

// Crossing the zenith reflects the elevation and moves the azimuth by 180 degrees.
TEST(RegressionTest, ElevationTranslationCrossesZenith) {
    Coordinate3D<aer> c = Coordinate3D<aer>(30.0, 80.0, 100.0) + Vector3D<aer>(0.0, 20.0, 0.0);
    EXPECT_NEAR(c.azimuth(), 210.0, HARD_TOLERANCE);
    EXPECT_NEAR(c.elevation(), 80.0, HARD_TOLERANCE);
    EXPECT_NEAR(c.range(), 100.0, HARD_TOLERANCE);
}

// ---------------------------------------------------------------------------
// ECEF -> LLA at the poles
// ---------------------------------------------------------------------------

TEST(RegressionTest, EcefToLlaAtThePoles) {
    EarthModelWGS84<double> earth;
    const double b = earth.polar_radius();
    {
        auto p = frame_transform<lla>(Coordinate3D<ecef>(0.0, 0.0, b + 100.0));
        EXPECT_NEAR(p.latitude(), 90.0, HARD_TOLERANCE);
        EXPECT_NEAR(p.altitude(), 100.0, CM_LEVEL_TOLERANCE);
    }
    {
        auto p = frame_transform<lla>(Coordinate3D<ecef>(0.0, 0.0, -(b + 100.0)));
        EXPECT_NEAR(p.latitude(), -90.0, HARD_TOLERANCE);
        EXPECT_NEAR(p.altitude(), 100.0, CM_LEVEL_TOLERANCE);
    }
    for (double lat : {89.9999999, 89.99, -89.99, 0.0, 45.0}) {
        Coordinate3D<lla> orig(lat, 30.0, 250.0);
        auto rt = frame_transform<lla>(frame_transform<ecef>(orig));
        EXPECT_NEAR(rt.latitude(), lat, SOFT_TOLERANCE);
        EXPECT_NEAR(rt.altitude(), 250.0, CM_LEVEL_TOLERANCE);
    }
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

// Brace and parenthesis initialization must agree: missing components are zero.
TEST(RegressionTest, InitializerListZeroFillsMissingComponents) {
    Vector3D<ecef> v{1.0};
    EXPECT_EQ(v.x(), 1.0);
    EXPECT_EQ(v.y(), 0.0);
    EXPECT_EQ(v.z(), 0.0);
    Vector3D<ecef> w{1.0, 2.0};
    EXPECT_EQ(w.z(), 0.0);
}

// Too many elements: assertion in debug builds, never an out-of-bounds write.
TEST(RegressionTest, InitializerListTooManyElements) {
    auto build_oversized = [] {
        Vector3D<ecef> v{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
        (void)v;
    };
    EXPECT_DEBUG_DEATH(build_oversized(), "");
}

// ---------------------------------------------------------------------------
// Rotations
// ---------------------------------------------------------------------------

// inverse() must keep the scalar type and be callable on const objects.
TEST(RegressionTest, EulerInverseKeepsScalarTypeAndIsConst) {
    const YawPitchRoll<float> e(0.3f, -0.2f, 0.1f);
    const EulerAngles<EulerSequence::XYZ, float> inv = e.inverse();
    auto R = Rotation<ned, frd, float>(e);
    auto R_inv = Rotation<frd, ned, float>(inv);
    UnitQuaternion<float> q = (R * R_inv).to_quaternion();
    EXPECT_NEAR(std::abs(q.w()), 1.0f, 1e-6f);
}

// ---------------------------------------------------------------------------
// Angles
// ---------------------------------------------------------------------------

// Integral inputs are promoted to double instead of being truncated.
TEST(RegressionTest, AngleConversionPromotesIntegers) {
    EXPECT_NEAR(deg2rad(90), M_PI / 2.0, HARD_TOLERANCE);
    EXPECT_NEAR(rad2deg(1), 180.0 / M_PI, HARD_TOLERANCE);
    static_assert(std::is_same_v<decltype(deg2rad(1.0f)), float>);
}

// The sign of angles in (-1, 0) degrees must not be lost.
TEST(RegressionTest, DmsKeepsSignOfSmallNegativeAngles) {
    {
        auto [d, m, s] = degToDMS(-0.5);
        EXPECT_EQ(d, 0);
        EXPECT_EQ(m, -30);
        EXPECT_NEAR(s, 0.0, 1e-6);
    }
    {
        auto [d, m, s] = degToDMS(-12.5);
        EXPECT_EQ(d, -12);
        EXPECT_EQ(m, 30);
        EXPECT_NEAR(s, 0.0, 1e-6);
    }
    for (double angle : {-12.5, 12.5, -0.5, -0.001, 0.001, 179.999}) {
        auto [d, m, s] = degToDMS(angle);
        EXPECT_NEAR(DMSToDeg(d, m, s), angle, 1e-9);
    }
}

// ---------------------------------------------------------------------------
// Models
// ---------------------------------------------------------------------------

// The eccentricity must be consistent with the flattening: e^2 = f (2 - f).
TEST(RegressionTest, EllipsoidEccentricityConsistentWithFlattening) {
    auto check = [](const ReferenceEllipsoid<double>& el) {
        const double f = 1.0 / el.inverse_flattening();
        const double e2 = f * (2.0 - f);
        EXPECT_NEAR(el.eccentricity() * el.eccentricity(), e2, 1e-15) << el.name();
    };
    check(ReferenceEllipsoidWGS84<double>());
    check(ReferenceEllipsoidGRS80<double>());
}

// ---------------------------------------------------------------------------
// Frame model refactoring (labels / conventions / instances)
// ---------------------------------------------------------------------------
// The values below were produced by refx 0.2.4 (before the refactoring) and must be reproduced
// exactly (within 4 ULP) by the conversions that existed then.
//
// Exception: the conversions from geocentric to geodetic coordinates. In 0.2.4 the semi-minor axis
// of the ellipsoid was a hand-written constant (6356752.314245), 1.8e-7 m away from a (1 - f):
// Bowring's method mixed an inconsistent b with e, with errors up to ~1e-7 m. Now b and e are
// derived from a and 1/f, and those results moved by less than 1e-7 m (see
// GeocentricToGeodeticIsConsistent below for the error that was removed).

namespace {
template <class V>
void expect_same_numbers(const V& v, double x, double y, double z) {
    EXPECT_DOUBLE_EQ(v.x(), x);
    EXPECT_DOUBLE_EQ(v.y(), y);
    EXPECT_DOUBLE_EQ(v.z(), z);
}
template <class V>
void expect_near_numbers(const V& v, double x, double y, double z, double tol) {
    EXPECT_NEAR(v.x(), x, tol);
    EXPECT_NEAR(v.y(), y, tol);
    EXPECT_NEAR(v.z(), z, tol);
}
}  // namespace

TEST(RegressionTest, FrameModelKeepsCastResults) {
    expect_same_numbers(frame_cast<enu>(Vector3D<ned>(10.5, -20.25, 30.125)), -20.25, 10.5,
                        -30.125);
    expect_same_numbers(frame_cast<nwu>(Vector3D<ned>(10.5, -20.25, 30.125)), 10.5, 20.25, -30.125);
    expect_same_numbers(frame_cast<rfu>(Vector3D<frd>(1.25, -2.5, 3.75)), -2.5, 1.25, -3.75);
    expect_same_numbers(frame_cast<ssh>(Vector3D<frd>(1.25, -2.5, 3.75)), 1.25, -2.5, 3.75);
}

TEST(RegressionTest, FrameModelKeepsTransformResults) {
    expect_same_numbers(frame_transform<ned>(Coordinate3D<aer>(45.0, 30.0, 100.0)),
                        61.237243569579462, 61.237243569579455, -49.999999999999993);
    expect_same_numbers(frame_transform<aer>(Coordinate3D<enu>(-3.0, 4.0, 12.0)),
                        323.13010235415601, 67.38013505195957, 13.0);
    const Coordinate3D<lla> g(44.3040729, 11.9530427, 534.25);
    expect_same_numbers(frame_transform<ecef>(g), 4473185.1546341181, 946973.84852135216,
                        4432706.7969696485);
    // geocentric -> geodetic: within 1e-11 deg (~1e-6 m) and 1e-6 m
    expect_near_numbers(frame_transform<lld>(Coordinate3D<ecef>(4e6, 1e6, 4.8e6)),
                        49.529337842786724, 14.036243467926479, 38088.399300207384, 1e-11);

    const Coordinate3D<lla> o(45.0, 10.0, 100.0);
    const Coordinate3D<lla> q(45.001, 10.001, 120.0);
    expect_same_numbers(frame_transform<ned>(q, o), 111.13352274316861, 78.848069228504087, -20.0);
    // origin given in ecef: converted to geodetic first (see above)
    expect_near_numbers(frame_transform<nwu>(q, frame_transform<ecef>(o)), 111.13352265314843,
                        -78.848069228502979, 19.999999999068677, 1e-6);
    expect_same_numbers(frame_transform<lla>(Coordinate3D<ned>(111.0, 78.0, -20.0), o),
                        45.000998798537651, 10.000989244261318, 120.0);
    expect_same_numbers(frame_transform<ecef>(Coordinate3D<ned>(111.0, 78.0, -20.0), o),
                        4448951.2437544726, 784549.34227798134, 4487511.7501016688);
}

// Geocentric -> geodetic must be consistent with geodetic -> geocentric to well below 1e-8 m.
// In 0.2.4 (hand-written semi-minor axis) the round trip was off by ~9e-8 m, and a local tangent
// position computed from an origin given in ECEF differed by ~9e-8 m from the same origin in LLA.
TEST(RegressionTest, GeocentricToGeodeticIsConsistent) {
    const double tol_m = 1e-8;
    const double m_per_deg = deg2rad(1.0) * 6378137.0;
    const Coordinate3D<lla> g(44.3040729, 11.9530427, 534.25);
    const Coordinate3D<lla> rt = frame_transform<lla>(frame_transform<ecef>(g));
    EXPECT_NEAR(rt.latitude() * m_per_deg, g.latitude() * m_per_deg, tol_m);
    EXPECT_NEAR(rt.longitude() * m_per_deg, g.longitude() * m_per_deg, tol_m);
    EXPECT_NEAR(rt.altitude(), g.altitude(), tol_m);

    const Coordinate3D<lla> o(45.0, 10.0, 100.0);
    const Coordinate3D<lla> q(45.001, 10.001, 120.0);
    const Coordinate3D<ned> from_lla = frame_transform<ned>(q, o);
    const Coordinate3D<ned> from_ecef = frame_transform<ned>(q, frame_transform<ecef>(o));
    EXPECT_NEAR(from_ecef.north(), from_lla.north(), tol_m);
    EXPECT_NEAR(from_ecef.east(), from_lla.east(), tol_m);
    EXPECT_NEAR(from_ecef.down(), from_lla.down(), tol_m);
}

// `lla` and `lld` are the same physical frame: the conversion is a re-labeling, available as
// frame_cast (it used to require frame_transform with an EarthModel).
TEST(RegressionTest, GeodeticHeightToDepthIsAFrameCast) {
    Coordinate3D<lld> q = frame_cast<lld>(Coordinate3D<lla>(10.0, 20.0, 30.0));
    expect_same_numbers(q, 10.0, 20.0, -30.0);
}

// The wander-azimuth frame is no longer interchangeable with NED, and sensors are no longer
// interchangeable with each other or with the body: see test/compile_fail/ (wa_to_ned_cast,
// imu_to_camera_cast, imu_to_frd_cast), which must fail to compile.

}  // namespace testing
}  // namespace refx

#endif /* _REGRESSION_TEST_REGRESSIONS_ */
