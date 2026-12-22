// Must NOT compile: rotations are defined between Cartesian frames only
#include <refx/refx.h>

using namespace refx;

int main() {
    Rotation<ned, lla> R;
    (void)R;
    return 0;
}
