// Must NOT compile: a moving local level frame has no fixed origin
#include <refx/refx.h>

using namespace refx;

using nav_ned = frame<ned_axes, local_level<wgs84_datum>>;

int main() {
    Coordinate3D<nav_ned> p(1, 2, 3);
    (void)p;
    return 0;
}
