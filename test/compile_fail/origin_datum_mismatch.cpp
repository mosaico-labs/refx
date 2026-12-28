// Must NOT compile: point, origin and local frame on different datums
#include <refx/refx.h>

using namespace refx;

using lla_etrs89 = frame<lla_axes, etrs89_datum>;

int main() {
    auto p = frame_transform<ned>(Coordinate3D<lla>(1, 2, 3), Coordinate3D<lla_etrs89>(1, 2, 0));
    (void)p;
    return 0;
}
