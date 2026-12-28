// Must NOT compile: labels of different families in one convention
#include <refx/refx.h>

using namespace refx;

using bad = axes<labels::North, labels::Right, labels::Down>;

int main() {
    (void)bad::handedness();
    return 0;
}
