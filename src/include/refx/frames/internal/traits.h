#ifndef _REFX_FRAMES_INTERNAL_TRAITS_
#define _REFX_FRAMES_INTERNAL_TRAITS_

#include <cstddef>
#include <type_traits>

#include "../axes.h"
#include "../domain.h"
#include "../frames.h"
#include "../instances.h"

/**
 * @file traits.h
 * @brief Compile-time traits of frames, derived from their convention and instance.
 * @details Everything the library knows about a frame comes from here: its labels, family,
 * instance, the domain of each component, whether it is Cartesian, whether it admits positions.
 * Nothing is specialized per frame: both the built-in and the user-defined frames go through the
 * same code.
 */

namespace refx {
namespace internal {

template <typename F, typename = void>
struct is_frame : std::false_type {};
template <typename F>
struct is_frame<F, std::void_t<typename F::axes_type, typename F::instance_type>>
    : std::bool_constant<is_axes_v<typename F::axes_type>> {};

template <typename F, typename = void>
struct frame_definition {};
template <typename F>
struct frame_definition<F, std::enable_if_t<is_frame<F>::value>> {
    using axes_type = typename F::axes_type;
    using instance_type = typename F::instance_type;
};

}  // namespace internal

/// @brief `true` if `F` is a refx frame (a `frame<>` or a type deriving from it).
template <typename F>
inline constexpr bool is_frame_v = internal::is_frame<F>::value;

/**
 * @brief Compile-time description of a frame.
 * @tparam F The frame type.
 */
template <typename F>
struct frame_traits {
    static_assert(is_frame_v<F>,
                  "Not a refx frame: a frame is a refx::frame<Axes, Instance> (or a type deriving "
                  "from it), see refx/frames/frames.h.");
    using axes_type = typename internal::frame_definition<F>::axes_type;          ///< convention
    using instance_type = typename internal::frame_definition<F>::instance_type;  ///< instance
    using family = typename axes_type::family;                                    ///< vocabulary

    /// @brief `true` if the frame is a Cartesian vector space.
    static constexpr bool cartesian = family::cartesian;
    /// @brief `false` if the frame has no fixed origin (positions are not allowed).
    static constexpr bool allows_points = instance_allows_points_v<instance_type>;
};

/// @brief The convention (`axes<>`) of a frame.
template <typename F>
using frame_axes_t = typename frame_traits<F>::axes_type;
/// @brief The instance (physical frame) of a frame.
template <typename F>
using frame_instance_t = typename frame_traits<F>::instance_type;
/// @brief The family (vocabulary) of a frame.
template <typename F>
using frame_family_t = typename frame_traits<F>::family;

/// @brief `true` if `F` is a Cartesian frame.
template <typename F>
inline constexpr bool is_cartesian_frame_v = frame_traits<F>::cartesian;

/// @brief `true` if `A` and `B` are the same physical frame (same instance).
template <typename A, typename B>
inline constexpr bool is_same_instance_v = std::is_same_v<frame_instance_t<A>, frame_instance_t<B>>;

/// @brief `true` if `A` and `B` use the same vocabulary (same family).
template <typename A, typename B>
inline constexpr bool is_same_family_v = std::is_same_v<frame_family_t<A>, frame_family_t<B>>;

/**
 * @brief `true` if `A` and `B` denote the same frame: same instance and same convention.
 * @details E.g. `ned` and `frame<ned_axes, local_tangent<wgs84_datum>>` are the same frame.
 */
template <typename A, typename B>
inline constexpr bool is_same_frame_v =
    std::is_same_v<A, B> ||
    (is_same_instance_v<A, B> && std::is_same_v<frame_axes_t<A>, frame_axes_t<B>>);

}  // namespace refx

#endif /* _REFX_FRAMES_INTERNAL_TRAITS_ */
