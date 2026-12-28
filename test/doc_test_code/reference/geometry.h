#ifndef _REFERENCE_GEOMETRY_
#define _REFERENCE_GEOMETRY_

// Code of the documentation page: API Reference > Vectors and Coordinates
#include <refx/geometry.h>

#include <array>
#include <type_traits>

#include "show.h"

namespace reference::geometry {

using namespace refx;

inline void run() {
    // --- Vector3D ---
    Vector3D<ned> a;                                        // [0, 0, 0]
    Vector3D<ned> b(1.0, 2.0, 3.0);                         // north, east, down
    Vector3D<ned> c{1.0, 2.0};                              // [1, 2, 0]
    Vector3D<ned> d(std::array<double, 3>{4.0, 5.0, 6.0});  // [4, 5, 6]
    Vector3D<frd, float> f(1.0f, 0.0f, 0.0f);               // single precision
    show("a", a);
    show("b", b);
    show("c", c);
    show("d", d);
    show("f", f);

    Vector3D<ned> v(3.0, 4.0, 0.0);
    show("v.norm()", v.norm());  // 5
    v[2] = 1.0;
    show("v", v);                   // [3, 4, 1]
    show("v.data()[1]", v.data()[1]);  // 4
    double sum = 0.0;
    for (double x : v) sum += x;  // 3, 4, 1
    show("sum", sum);

    // --- Coordinate3D ---
    Coordinate3D<lla> fix(44.4949, 11.3426, 54.0);
    show("fix.latitude()", fix.latitude());                          // 44.4949
    show("fix.latitude(AngleUnit::Rad)", fix.latitude(AngleUnit::Rad));  // 0.776583
    fix.altitude() += 10.0;
    show("fix", fix);  // [44.4949, 11.3426, 64]

    auto target = Coordinate3D<aer>::from_radians(1.5707963267948966, 0.0, 100.0);
    show("target", target);  // [90, 0, 100]

    Coordinate3D<ned> p(10.0, 0.0, 0.0);
    show("p.as_vector()", p.as_vector());  // [10, 0, 0]

    // --- Named accessors ---
    Vector3D<lla> step(0.001, 0.0, 2.0);
    show("step.delta_latitude()", step.delta_latitude());  // 0.001
    show("step.delta_altitude()", step.delta_altitude());  // 2

    // --- Operators ---
    Vector3D<ned> w(1.0, 0.0, 0.0);
    show("v + w", v + w);      // [4, 4, 1]
    show("v - w", v - w);      // [2, 4, 1]
    show("2.0 * w", 2.0 * w);  // [2, 0, 0]
    show("v / 2.0", v / 2.0);  // [1.5, 2, 0.5]

    Coordinate3D<ned> p0(0.0, 0.0, 0.0);
    show("p - p0", p - p0);  // Vector3D [10, 0, 0]
    show("p + w", p + w);    // Coordinate3D [11, 0, 0]
    static_assert(std::is_same_v<decltype(p - p0), Vector3D<ned>>);
    static_assert(std::is_same_v<decltype(p + w), Coordinate3D<ned>>);

    Coordinate3D<lla> g1(0.0, 179.0, 0.0), g2(0.0, -179.0, 0.0);
    show("g2 - g1", g2 - g1);                                   // [0, 2, 0]
    show("g1 + 3 deg lon", g1 + Vector3D<lla>(0.0, 3.0, 0.0));  // [0, -178, 0]

    Coordinate3D<aer> t(350.0, 10.0, 100.0);
    show("t + 20 deg az", t + Vector3D<aer>(20.0, 0.0, 0.0));        // [10, 10, 100]
    show("aer difference", Coordinate3D<aer>(10.0, 0.0, 1.0) - t);  // [20, -10, -99]

    // --- dot, cross ---
    show("dot(v, w)", dot(v, w));                                    // 3
    show("cross(w, east)", cross(w, Vector3D<ned>(0.0, 1.0, 0.0)));  // [0, 0, 1]
}

}  // namespace reference::geometry

#endif /* _REFERENCE_GEOMETRY_ */
