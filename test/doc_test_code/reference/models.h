#ifndef _REFERENCE_MODELS_
#define _REFERENCE_MODELS_

// Code of the documentation page: API Reference > Earth Models
#include <refx/geometry.h>
#include <refx/models.h>

#include <cmath>

#include "show.h"

namespace reference::models {

using namespace refx;

struct my_ellipsoid {
    static constexpr const char* name = "MY-ELL";
    static constexpr double semi_major_axis = 6378137.0;
    static constexpr double inverse_flattening = 298.257;
    static constexpr double angular_velocity = 7.292115e-5;
    static constexpr const char* reference_epoch = "2000.00";
};

struct constant_field : MagneticFieldModel<double> {
    Vector3D<ned, double> get_field(const Coordinate3D<lla, double>&, double) const override {
        return {22000.0, 1500.0, 42000.0};  // nT, north/east/down
    }
};

inline void run() {
    // --- ReferenceEllipsoid ---
    ReferenceEllipsoidWGS84<double> wgs;
    show("wgs.semi_minor_axis()", wgs.semi_minor_axis());                // 6.35675e+06
    show("wgs.eccentricity()", wgs.eccentricity());                      // 0.0818192
    show("wgs.meridian_radius(45)", wgs.meridian_radius(deg2rad(45.0)));  // 6.36738e+06
    show("wgs.normal_radius(45)", wgs.normal_radius(deg2rad(45.0)));      // 6.38884e+06

    auto mine = ReferenceEllipsoid<double>::from_constants<my_ellipsoid>();
    show("mine.name()", mine.name());  // MY-ELL

    double lat = deg2rad(45.0), h = 0.0;
    double dlat = 100.0 / (wgs.meridian_radius(lat) + h);                  // 100 m north
    double dlon = 100.0 / ((wgs.normal_radius(lat) + h) * std::cos(lat));  // 100 m east
    show("rad2deg(dlat)", rad2deg(dlat));  // 0.000899833
    show("rad2deg(dlon)", rad2deg(dlon));  // 0.00126828

    // --- GravityModel ---
    GravityModelWGS84<double> gm;
    double g0 = gm.normal_gravity_on_ellipsoid(deg2rad(45.0));
    show("g0", g0);  // 9.8062
    show("free air 1000 m",
         gm.apply_height(g0, deg2rad(45.0), 1000.0, GravityHeightCorrection::FreeAir));  // 9.80312

    // --- EarthModel ---
    EarthModelWGS84<double> earth;
    show("earth.gravity(45)", earth.gravity(deg2rad(45.0)));  // 9.8062
    show("earth.gravity(lla)", earth.gravity(Coordinate3D<lla>(45.0, 9.0, 1000.0),
                                             GravityHeightCorrection::Ellipsoidal));  // 9.80311
    show("earth.mean_radius()", earth.mean_radius());  // 6.37101e+06

    EarthModel<double> grs80{ReferenceEllipsoidGRS80<double>(), GravityModelGRS80<double>()};
    show("grs80 ellipsoid", grs80.reference_ellipsoid().name());  // GRS-80

    // --- MagneticFieldModel ---
    constant_field field;
    show("field", field.get_field(Coordinate3D<lla>(45.0, 9.0, 0.0), 2026.0));
}

}  // namespace reference::models

#endif /* _REFERENCE_MODELS_ */
