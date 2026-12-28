// Runs the code of the documentation pages (docs/docs), so that the examples always compile and
// their output can be checked against the pages.
#include <iostream>

#include "include/getting_started.h"
#include "learn/changing_convention.h"
#include "learn/custom_frames.h"
#include "learn/custom_labels.h"
#include "learn/earth_models.h"
#include "learn/eigen.h"
#include "learn/frame_instances.h"
#include "learn/global_and_local.h"
#include "learn/imu_compensation.h"
#include "learn/poses.h"
#include "learn/positions_and_vectors.h"
#include "learn/rotations.h"
#include "learn/sensor_to_global.h"
#include "reference/builtin_frames.h"
#include "reference/conversions.h"
#include "reference/frames.h"
#include "reference/geometry.h"
#include "reference/math.h"
#include "reference/models.h"
#include "reference/rotations.h"
#include "reference/transformation.h"

namespace {
void section(const char* name) { std::cout << "\n==== " << name << " ====" << std::endl; }
}  // namespace

int main() {
    section("getting_started");
    getting_started::test_geometry_transform();
    section("learn/positions_and_vectors");
    learn::positions_and_vectors::run();
    section("learn/rotations");
    learn::rotations::run();
    section("learn/poses");
    learn::poses::run();
    section("learn/changing_convention");
    learn::changing_convention::run();
    section("learn/global_and_local");
    learn::global_and_local::run();
    section("learn/custom_frames");
    learn::custom_frames::run();
    section("learn/custom_labels");
    learn::custom_labels::run();
    section("learn/frame_instances");
    learn::frame_instances::run();
    section("learn/earth_models");
    learn::earth_models::run();
    section("learn/eigen");
    learn::eigen::run();
    section("learn/imu_compensation");
    learn::imu_compensation::run();
    section("learn/sensor_to_global");
    learn::sensor_to_global::run();
    section("reference/frames");
    reference::frames::run();
    section("reference/builtin_frames");
    reference::builtin_frames::run();
    section("reference/geometry");
    reference::geometry::run();
    section("reference/rotations");
    reference::rotations::run();
    section("reference/transformation");
    reference::transformation::run();
    section("reference/conversions");
    reference::conversions::run();
    section("reference/models");
    reference::models::run();
    section("reference/math");
    reference::math::run();
    return 0;
}
