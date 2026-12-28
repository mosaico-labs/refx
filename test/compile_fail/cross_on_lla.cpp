// Must NOT compile: cross product is defined on Cartesian frames only
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = cross(Vector3D<lla>(1, 2, 3), Vector3D<lla>(3, 2, 1));
    (void)v;
    return 0;
}
