---
sidebar_position: 2
description: "Install refx with CMake or Conan and run a first example: frame-aware vectors, a rotation, frame_cast and frame_transform."
---

# Getting Started

:::note Version
These docs describe the API on `main` (the upcoming 0.3). Release `v0.2.4` and the Conan package still ship the previous API (`FrameTag`, `frame_transform` with an `EarthModel`).
:::

## Installation

### CMake

```cmake
include(FetchContent)
FetchContent_Declare(
  refx
  GIT_REPOSITORY https://github.com/mosaico-labs/refx.git
  GIT_TAG        main
)
FetchContent_MakeAvailable(refx)

target_link_libraries(my_target PRIVATE refx::refx)
```

### Conan

refx is available from the [RoboConan](https://github.com/RoboConan/RoboConan) recipes (Conan 2.2 or newer):

```bash
git clone https://github.com/RoboConan/RoboConan.git
conan remote add roboconan "$PWD/RoboConan"
```

Then require `refx/[>=0.2.1 <1]`. Set `refx/*:with_eigen=False` to build without Eigen. Thanks to [@valgur](https://github.com/valgur) for the Conan support.

### Requirements

A C++17 compiler. The tests need [GoogleTest](https://github.com/google/googletest), downloaded by CMake. [Eigen3](learn/eigen) is optional.

:::tip IDE
Named accessors (`north()`, `latitude()`, ...) are generated from the frame definition. If the IDE flags them as missing while the code compiles, its analyzer is not in C++17 mode: in VS Code set `"C_Cpp.default.cppStandard": "c++17"`.
:::

## First example

```cpp
#include <refx/geometry.h>         // Vector3D, Coordinate3D, Rotation, YawPitchRoll
#include <refx/transformations.h>  // frame_cast, frame_transform
#include <iostream>

using namespace refx;

int main() {
    // Vectors carry their frame in the type.
    Vector3D<ned> velocity_ned{10.0, -2.0, 0.5};  // {N, E, D}
    Vector3D<frd> omega_body{0.0, 0.0, 0.03};     // {F, R, D}

    // velocity_ned + omega_body;  // does not compile: different frames

    // Attitude of the body in NED: 45° yaw.
    Rotation<ned, frd> R_ned_frd(YawPitchRoll<double>(deg2rad(45.0), 0.0, 0.0));

    // NED -> body needs the inverse: R_ned_frd * velocity_ned does not compile.
    Vector3D<frd> velocity_body = R_ned_frd.inverse() * velocity_ned;
    std::cout << "Velocity in body: " << velocity_body << std::endl;

    Vector3D<frd> centripetal = cross(omega_body, velocity_body);
    std::cout << "Centripetal acceleration: " << centripetal << std::endl;

    // Same frame, other convention: frame_cast.
    Vector3D<enu> velocity_enu = frame_cast<enu>(velocity_ned);
    std::cout << "Velocity in ENU: " << velocity_enu << std::endl;

    // Global -> local: frame_transform with an origin. The ellipsoid comes from the datum (WGS-84).
    Coordinate3D<lla> origin(41.9028, 12.4964, 50.0);  // deg, deg, m
    Coordinate3D<lla> target(41.9030, 12.4966, 60.0);
    Coordinate3D<ned> target_ned = frame_transform<ned>(target, origin);
    std::cout << "Target in NED: " << target_ned << std::endl;

    // Same frame, other family: frame_transform without context.
    Coordinate3D<ecef> origin_ecef = frame_transform<ecef>(origin);
    std::cout << "Origin in ECEF: " << origin_ecef << std::endl;

    // The origin can also be given in ECEF.
    std::cout << "Target in NED: " << frame_transform<ned>(target, origin_ecef) << std::endl;
}
```

Output:

```
Velocity in body: [5.65685, -8.48528, 0.5]
Centripetal acceleration: [0.254558, 0.169706, -0]
Velocity in ENU: [-2, 10, -0.5]
Target in NED: [22.2145, 16.5955, -10]
Origin in ECEF: [4.64162e+06, 1.02872e+06, 4.23761e+06]
Target in NED: [22.2145, 16.5955, -10]
```

## Next

- [Core Concepts](short_doc): the model in one page.
- [Learn](learn/positions_and_vectors): short guides, one task each.
- [API Reference](category/full-documentation).
