#ifndef _REFX_TRANSFORMATIONS_INTERNAL_FRAME_CONVERTER_
#define _REFX_TRANSFORMATIONS_INTERNAL_FRAME_CONVERTER_

#include "../../geometry/coordinate.h"
#include "shuffler_helper.hpp"

namespace refx {
namespace internal {

/**
 * @brief Conversion engine of `frame_cast`: re-labels the axes of one physical frame.
 * @details It works for every pair of frames of the same family, Cartesian (`ned` -> `enu`) or
 * not (`lla` -> `lld`), with no per-frame code: the mapping is derived from the labels.
 * Preconditions are checked by `frame_cast` (see `FrameCastValidator`).
 */
template <typename frameTo, typename frameFrom>
struct FrameConverter {
    template <template <class, class> class VecType, typename T = double>
    static VecType<frameTo, T> convert(const VecType<frameFrom, T>& from) {
        return shuffle_axes<frameTo>(from);
    }
};

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_FRAME_CONVERTER_ */
