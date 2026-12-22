// Must NOT compile: two sensors are different physical frames (needs the extrinsic calibration)
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = frame_cast<camera>(Vector3D<imu>(1, 2, 3));
    (void)v;
    return 0;
}
