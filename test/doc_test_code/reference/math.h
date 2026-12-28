#ifndef _REFERENCE_MATH_
#define _REFERENCE_MATH_

// Code of the documentation page: API Reference > Math
#include <refx/geometry.h>
#include <refx/math.h>

#include <type_traits>

#include "show.h"

namespace reference::math {

using namespace refx;

inline void run() {
    // --- AngleUnit ---
    Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);
    show("fix.latitude()", fix.latitude());                          // 44.4949
    show("fix.latitude(AngleUnit::Rad)", fix.latitude(AngleUnit::Rad));  // 0.776583

    // --- deg2rad, rad2deg ---
    static_assert(std::is_same_v<decltype(deg2rad(180)), double>);
    static_assert(std::is_same_v<decltype(deg2rad(90.0f)), float>);
    show("deg2rad(180)", deg2rad(180));                      // 3.14159
    show("rad2deg(pi/2)", rad2deg(1.5707963267948966));      // 90
    Rotation<ned, frd> R(YawPitchRoll<double>(deg2rad(30.0), 0.0, 0.0));
    show("R", R);

    // --- degToDMS, DMSToDeg ---
    auto [d, m, s] = degToDMS(44.4959);
    std::cout << "degToDMS(44.4959) -> " << d << " " << m << " " << s << std::endl;  // 44 29 45.24
    show("DMSToDeg(44, 29, 45.24)", DMSToDeg(44, 29, 45.24));  // 44.4959
    auto [d2, m2, s2] = degToDMS(-0.5);
    std::cout << "degToDMS(-0.5) -> " << d2 << " " << m2 << " " << s2 << std::endl;  // 0 -30 0
    show("DMSToDeg(0, -30, 0.0)", DMSToDeg(0, -30, 0.0));  // -0.5
}

}  // namespace reference::math

#endif /* _REFERENCE_MATH_ */
