// Must NOT compile: two datums are different physical frames (needs a datum transformation)
#include <refx/refx.h>

using namespace refx;

using lla_etrs89 = frame<lla_axes, etrs89_datum>;

int main() {
    auto p = frame_cast<lla>(Coordinate3D<lla_etrs89>(1, 2, 3));
    (void)p;
    return 0;
}
