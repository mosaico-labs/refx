// Must NOT compile: same frame and family: frame_transform is not the right tool
#include <refx/refx.h>

using namespace refx;

int main() {
    auto v = frame_transform<enu>(Coordinate3D<ned>(1, 2, 3));
    (void)v;
    return 0;
}
