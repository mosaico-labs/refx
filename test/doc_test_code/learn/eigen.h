#ifndef _LEARN_EIGEN_
#define _LEARN_EIGEN_

// Code of the documentation page: Learn > Using refx with Eigen
// Compiled only when Eigen3 is found (REFX_ENABLE_EIGEN_SUPPORT is defined by the refx target).
#include <refx/geometry.h>

#include <iostream>

namespace learn::eigen {

#ifdef REFX_ENABLE_EIGEN_SUPPORT

using namespace refx;

inline void run() {
    // Vectors and coordinates <-> Eigen::Vector3d.
    Eigen::Vector3d raw(1.0, 2.0, 3.0);
    Vector3D<ned> v(raw);
    Eigen::Vector3d back = v.to_eigen();

    // Rotations <-> Eigen quaternions and rotation matrices.
    Eigen::Quaterniond q(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));
    Rotation<ned, frd> R(q);
    Eigen::Matrix3d dcm = R.to_eigen_matrix();
    Rotation<ned, frd> R_from_dcm(dcm);
    Eigen::Quaterniond q_back = R_from_dcm.to_eigen_quat();

    std::cout << "back: " << back.transpose() << std::endl;
    std::cout << "q_back: " << q_back.coeffs().transpose() << std::endl;
}

#else

inline void run() { std::cout << "Eigen3 not found: example skipped." << std::endl; }

#endif

}  // namespace learn::eigen

#endif /* _LEARN_EIGEN_ */
