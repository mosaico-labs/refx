// Must NOT compile: two labels on the same abstract direction
#include <refx/refx.h>

using namespace refx;

using bad = axes<labels::North, labels::South, labels::Down>;

int main() {
    (void)bad::handedness();
    return 0;
}
