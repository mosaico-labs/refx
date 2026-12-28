#ifndef _REFERENCE_SHOW_
#define _REFERENCE_SHOW_

#include <iostream>

namespace reference {
// Prints "label -> value": the values are the ones shown in the comments of the reference pages.
template <typename V>
void show(const char* label, const V& value) {
    std::cout << label << " -> " << value << std::endl;
}
}  // namespace reference

#endif /* _REFERENCE_SHOW_ */
