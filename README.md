# refx

**refx** is a modern header-only C++ library designed for mobile robotics and navigation. Its core philosophy is to leverage the C++ type system to provide compile-time safety for all geometric and geodetic calculations. This prevents a wide class of common and difficult-to-debug errors that arise from incorrect handling of coordinate reference frames.

## Documentation

Read the **[Full Documentation](https://mosaico-labs.github.io/refx)**, to dive in — explore APIs and classes to help you build and contribute faster.

To learn by example, start from **[Learn](https://mosaico-labs.github.io/refx/learn/positions_and_vectors)**: short guides, one task each, from basic types to custom frames and full applications.

## Who is this for?

This library is intended for robotics engineers, researchers, and students working on applications that require a high degree of navigational accuracy and reliability, such as:

  * Sensor fusion for Inertial Navigation Systems (INS)
  * UAV/drone flight control and guidance
  * Autonomous ground vehicle (AGV) localization
  * Marine and sub-surface navigation
  * Geodetic surveying and mapping

## Key Features

  * **Type-Safe Frames**: Each coordinate frame (e.g., NED, ECEF, FRD) is a unique type, preventing accidental mixing of incompatible data.
  * **Mathematical Correctness**: A strict semantic distinction is enforced between absolute positions (`Coordinate3D`) and displacement vectors (`Vector3D`). Operations are designed to reflect their true mathematical meaning.
  * **High-Fidelity Models**: Reference ellipsoids and normal gravity models (WGS-84, GRS-80). A World Magnetic Model is planned.
  * **Compile-Time Dispatch**: A powerful template-based system automatically selects the correct mathematical logic for linear vs. angular coordinates, ensuring correctness for geodetic calculations.

## Ecosystem Integration
refx is designed to be a self-contained, lightweight library. However, for maximum utility, it provides optional, first-class support for **Eigen3**.

## Installation

### CMake
Here's the code you'd add to your project's `CMakeLists.txt` file to import the refx library.
```cmake
include(FetchContent)
FetchContent_Declare(
  refx
  GIT_REPOSITORY https://github.com/mosaico-labs/refx.git/
  GIT_TAG        v0.2.4
)
FetchContent_MakeAvailable(refx)
```

From this point on, the `refx::refx` target is available to your project and this command can be used to to link refx.
```cmake
target_link_libraries(my_target PRIVATE refx::refx)
```

### Conan
You can install refx using Conan (v2.2 or newer) via the [RoboConan](https://github.com/RoboConan/RoboConan) recipes repository (formerly Conan Kiln).

- Add RoboConan as a Conan remote (see its [setup instructions](https://github.com/RoboConan/RoboConan#setup)):
  ```bash
  git clone https://github.com/RoboConan/RoboConan.git
  conan remote add roboconan "$PWD/RoboConan"
  ```
- Include `refx/[>=0.2.1 <1]` as a requirement under your `conanfile.txt` or `conanfile.py`.
- Eigen interoperability is enabled by default; set the `refx/*:with_eigen=False` option to build without the Eigen dependency.
- Follow the regular [instructions](https://docs.conan.io/2/tutorial.html) for integrating Conan packages into your project

Special thanks to [@valgur](https://github.com/valgur) for adding Conan support.

## Requirements
Developing with refx requires only a C++17 compatible compiler, running tests requires Google Test as dependency (downloaded automatically by CMake).

> **IDE note.** The named accessors (`north()`, `latitude()`, ...) are generated at compile time from the frame definition. If your IDE reports them as missing members while the code compiles, its code analysis is not running in C++17 mode. In VS Code (C/C++ extension) set `"C_Cpp.default.cppStandard": "c++17"`, or let CMake Tools provide the configuration with `"C_Cpp.default.configurationProvider": "ms-vscode.cmake-tools"`.

## Getting Started

Using `refx` is straightforward. The following example demonstrates the core features of the library: creating frame-aware vectors and coordinates, leveraging compile-time safety, and performing transformations.


### A Practical Example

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

### Expected Output

```
Velocity in body: [5.65685, -8.48528, 0.5]
Centripetal acceleration: [0.254558, 0.169706, -0]
Velocity in ENU: [-2, 10, -0.5]
Target in NED: [22.2145, 16.5955, -10]
Origin in ECEF: [4.64162e+06, 1.02872e+06, 4.23761e+06]
Target in NED: [22.2145, 16.5955, -10]
```

## License

This project is licensed under the MIT License. See the `LICENSE` file for details.
