// Must NOT compile: a sensor and the body are different physical frames
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = frame_cast<frd>(Vector3D<imu>(1, 2, 3));
    (void)v;
    return 0;
}
