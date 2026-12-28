// Must NOT compile: a type that is not a frame
#include <refx/refx.h>

using namespace refx;

struct not_a_frame {};

int main() {
    Vector3D<not_a_frame> v;
    (void)v;
    return 0;
}
