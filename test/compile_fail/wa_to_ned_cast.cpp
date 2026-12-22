// Must NOT compile: the wander-azimuth frame is rotated by the (time-varying) wander angle
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = frame_cast<ned>(Vector3D<wa>(1, 2, 3));
    (void)v;
    return 0;
}
