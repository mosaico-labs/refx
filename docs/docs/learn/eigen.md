---
title: Using refx with Eigen
sidebar_position: 10
description: "Optional Eigen3 interoperability: convert vectors, coordinates, quaternions and rotation matrices to and from Eigen types."
---

When Eigen 3.4 is found, the `refx::refx` CMake target defines `REFX_ENABLE_EIGEN_SUPPORT` and links Eigen (`-DREFX_ENABLE_EIGEN_DETECTION=OFF` to skip the search). Without CMake, define the macro before including refx. With Conan, Eigen support is on by default (`refx/*:with_eigen=False` to turn it off).

```cpp
#include <refx/geometry.h>
using namespace refx;

// Vectors and coordinates <-> Eigen::Vector3d
Vector3D<ned> v(Eigen::Vector3d(1.0, 2.0, 3.0));
Eigen::Vector3d raw = v.to_eigen();

// Rotations <-> Eigen quaternions and rotation matrices
Rotation<ned, frd> R(Eigen::Quaterniond(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ())));
Eigen::Matrix3d dcm = R.to_eigen_matrix();
Rotation<ned, frd> R_from_dcm(dcm);
Eigen::Quaterniond q = R_from_dcm.to_eigen_quat();
```

| refx | From Eigen | To Eigen |
|---|---|---|
| `Vector3D`, `Coordinate3D` | constructor from `Eigen::Matrix<T, 3, 1>` | `to_eigen()` |
| `UnitQuaternion` | constructor from `Eigen::Quaternion<T>` or `Eigen::Matrix<T, 3, 3>` | `to_eigen()` |
| `Rotation` | constructor from `Eigen::Quaternion<T>` or `Eigen::Matrix<T, 3, 3>` | `to_eigen_quat()`, `to_eigen_matrix()` |

Eigen types carry no frame: the frame is the one you write in the refx type. Quaternions must be normalized.

Code: [`test/doc_test_code/learn/eigen.h`](https://github.com/mosaico-labs/refx/blob/main/test/doc_test_code/learn/eigen.h) (built only when Eigen is found).
