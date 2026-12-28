// Must NOT compile: two vehicles are different physical frames
#include <refx/refx.h>

using namespace refx;

struct drone2 {};
using drone2_frd = frame<frd_axes, drone2>;

int main() {
    auto v = frame_cast<frd>(Vector3D<drone2_frd>(1, 2, 3));
    (void)v;
    return 0;
}
