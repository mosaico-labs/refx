// Must NOT compile: orthometric heights need a geoid model
#include <refx/refx.h>

using namespace refx;

using lla_msl = frame<lla_msl_axes, wgs84_datum>;

int main() {
    auto p = frame_transform<ecef>(Coordinate3D<lla_msl>(1, 2, 3));
    (void)p;
    return 0;
}
