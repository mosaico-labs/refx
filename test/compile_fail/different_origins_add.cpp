// Must NOT compile: two local origins are different physical frames
#include <refx/refx.h>

using namespace refx;

struct site_b {};
using ned_b = frame<ned_axes, local_tangent<wgs84_datum, site_b>>;

int main() {
    auto v = Vector3D<ned>(1, 2, 3) + Vector3D<ned_b>(1, 2, 3);
    (void)v;
    return 0;
}
