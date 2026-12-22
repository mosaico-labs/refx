#ifndef _REFX_FRAMES_INTERNAL_VALIDATORS_
#define _REFX_FRAMES_INTERNAL_VALIDATORS_

#include <type_traits>

#include "traits.h"

/**
 * @file validators.h
 * @brief Compile-time checks enforcing the frame rules.
 *
 * @details All the checks follow from the conversion rule of the frame model:
 * - **same instance, same family**: the frames differ only by the labeling of their axes:
 *   `frame_cast` re-labels them;
 * - **same instance, different family**: `frame_transform(p)` applies a model provided by the
 *   instance (e.g. the ellipsoid of the datum, or the spherical <-> Cartesian relation);
 * - **different instances**: a context is required (an origin, a `Rotation`, a `Transformation`).
 *
 * The checks are centralized here so that every API reports the same, actionable message.
 */

namespace refx {
namespace internal {

/// @brief The two operands must be the same frame (same instance and same convention).
template <typename frameA, typename frameB>
struct FrameValidator {
    static void validate() {
        static_assert(is_same_frame_v<frameA, frameB>,
                      "This operation is allowed only for object in the same frame.");
    }
};

/// @brief The frames must be Cartesian (vector spaces): required by rotations, dot, cross.
template <typename... Frames>
struct CartesianFrameValidator {
    static void validate() {
        static_assert((is_cartesian_frame_v<Frames> && ...),
                      "This operation is only allowed for Cartesian frames (e.g. ned, frd, ecef). "
                      "Non-Cartesian frames (e.g. lla, aer) must be converted first with "
                      "frame_transform.");
    }
};

/// @brief `frame_cast` preconditions: same physical frame, same vocabulary.
template <typename frameTo, typename frameFrom>
struct FrameCastValidator {
    static void validate() {
        static_assert(is_same_instance_v<frameTo, frameFrom>,
                      "frame_cast only re-labels the axes of the SAME physical frame (same "
                      "instance). Different instances (two sensors, a sensor and the body, the "
                      "body and the local frame, two origins or two datums) need a context: a "
                      "Rotation/Transformation, or an origin with frame_transform.");
        static_assert(is_same_family_v<frameTo, frameFrom>,
                      "Same physical frame, different family (e.g. lla -> ecef, aer -> ned): this "
                      "is not a re-labeling of the axes. Use frame_transform.");
    }
};

/// @brief `frame_transform(p)` preconditions: same physical frame, different vocabulary.
template <typename frameTo, typename frameFrom>
struct FrameTransformValidator {
    static void validate() {
        static_assert(is_same_instance_v<frameTo, frameFrom>,
                      "frame_transform(p) converts between conventions of the SAME physical frame "
                      "(same instance). Different instances need a context: an origin (e.g. "
                      "frame_transform<ned>(p, origin)) or a Rotation/Transformation.");
        static_assert(!is_same_family_v<frameTo, frameFrom>,
                      "Same physical frame and same family: this is a re-labeling of the axes. "
                      "Use frame_cast.");
    }
};

/// @brief Positions are allowed only on frames with a fixed origin.
template <typename Frame>
struct PointFrameValidator {
    static void validate() {
        static_assert(frame_traits<Frame>::allows_points,
                      "Coordinate3D is not allowed on a frame without a fixed origin (e.g. a "
                      "local_level frame, which moves with the vehicle): only vectors and "
                      "rotations can be expressed in it.");
    }
};

}  // namespace internal
}  // namespace refx

#endif /* _REFX_FRAMES_INTERNAL_VALIDATORS_ */
