// Must NOT compile: aer (local origin) and frd (body) are different instances
#include <refx/refx.h>

using namespace refx;

int main() {
    auto p = frame_transform<frd>(Coordinate3D<aer>(1, 2, 3));
    (void)p;
    return 0;
}
