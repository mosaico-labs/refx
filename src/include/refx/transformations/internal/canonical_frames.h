#ifndef _REFX_TRANSFORMATIONS_INTERNAL_CANONICAL_FRAMES_
#define _REFX_TRANSFORMATIONS_INTERNAL_CANONICAL_FRAMES_

#include "../../frames/axes.h"
#include "../../frames/frames.h"
#include "../../frames/internal/traits.h"

namespace refx {
namespace internal {

/**
 * @brief The canonical frame of a family on a given instance: the pivot of the conversions.
 * @details A conversion re-labels the source into the canonical frame of its family, applies
 * the physical model between canonical frames (if the family changes), then re-labels into the
 * target. E.g. `enu -> aer` is `enu -> ned` (re-labeling), `ned -> aer` (spherical model).
 */
template <typename Family, typename Instance>
using canonical_frame_t = frame<canonical_axes_t<Family>, Instance>;

/// @brief Canonical frame of the family of `F`, on the instance of `F`.
template <typename F>
using canonical_of_t = canonical_frame_t<frame_family_t<F>, frame_instance_t<F>>;

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_CANONICAL_FRAMES_ */
