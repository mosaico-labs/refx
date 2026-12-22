// Must NOT compile: a Cartesian convention must be right-handed
#include <refx/refx.h>

using namespace refx;

using bad = axes<labels::North, labels::West, labels::Down>;

int main() {
    (void)bad::handedness();
    return 0;
}
