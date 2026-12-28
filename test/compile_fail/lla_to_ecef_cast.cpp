// Must NOT compile: same frame, different family: not a re-labeling
#include <refx/refx.h>

using namespace refx;

int main() {
    auto p = frame_cast<ecef>(Coordinate3D<lla>(1, 2, 3));
    (void)p;
    return 0;
}
