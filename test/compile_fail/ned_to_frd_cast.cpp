// Must NOT compile: local frame and body frame are different physical frames (needs the attitude)
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = frame_cast<ned>(Vector3D<frd>(1, 2, 3));
    (void)v;
    return 0;
}
