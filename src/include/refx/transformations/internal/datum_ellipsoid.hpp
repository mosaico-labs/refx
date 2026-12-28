#ifndef _REFX_TRANSFORMATIONS_INTERNAL_DATUM_ELLIPSOID_
#define _REFX_TRANSFORMATIONS_INTERNAL_DATUM_ELLIPSOID_

#include "../../frames/instances.h"
#include "../../models/reference_ellipsoid/reference_ellipsoid.h"

namespace refx {
namespace internal {

/**
 * @brief The ellipsoid of a datum, used by the conversions between Earth-centered frames.
 * @details The constants come from the datum type (`Datum::ellipsoid`, see `ellipsoids.h`): the
 * conversions never take an ellipsoid as an argument, so it cannot disagree with the frames.
 */
template <typename Datum, typename T>
ReferenceEllipsoid<T> datum_ellipsoid() {
    static_assert(is_datum_v<Datum>, "The instance is not a datum: it carries no ellipsoid.");
    return ReferenceEllipsoid<T>::template from_constants<typename Datum::ellipsoid>();
}

}  // namespace internal
}  // namespace refx

#endif /* _REFX_TRANSFORMATIONS_INTERNAL_DATUM_ELLIPSOID_ */
