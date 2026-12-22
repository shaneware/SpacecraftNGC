// The onboard field model: an axial dipole has a known closed form.
#include <cmath>

#include <gtest/gtest.h>

#include "ngc/geomagnetic.hpp"

namespace ngc {
namespace {

constexpr double kA = 6371.2e3;
constexpr double kG10 = -29404.8;   // nT, roughly the 2020 value

// A table with only g(1,0): a dipole along Earth's spin axis.
FswParams axial_dipole() {
    FswParams p;
    p.field_model = FieldModelKind::IGRF;
    p.igrf_nmax = 1;
    p.igrf_g[1 * (IGRF_NMAX + 1) + 0] = kG10;
    p.epoch_jd = 2460000.5;
    return p;
}

// For V = a (a/r)² g10 cos θ:   B_r = 2 (a/r)³ g10 cos θ,   B_θ = (a/r)³ g10 sin θ.
TEST(OnboardField, AxialDipoleAtTheEquator) {
    OnboardField field;
    ASSERT_TRUE(field.init(axial_dipole()));
    // At the equator B = B_θ θ̂ and θ̂ points south (−z), so B = −g10 ẑ: north.
    const Vec3 B = field.eci(Vec3(kA, 0.0, 0.0), 1234.0);
    EXPECT_NEAR(B.x(), 0.0, 1e-15);
    EXPECT_NEAR(B.y(), 0.0, 1e-15);
    EXPECT_NEAR(B.z(), -kG10 * 1e-9, 1e-13);
}

TEST(OnboardField, AxialDipoleOverThePoleIsTwiceAsStrong) {
    OnboardField field;
    ASSERT_TRUE(field.init(axial_dipole()));
    const Vec3 B = field.eci(Vec3(0.0, 0.0, 2.0 * kA), 0.0);
    // Over the north pole B = B_r ẑ = 2 (1/2)³ g10 ẑ.
    EXPECT_NEAR(B.z(), 2.0 * 0.125 * kG10 * 1e-9, 1e-13);
    EXPECT_NEAR(B.head<2>().norm(), 0.0, 1e-15);
}

TEST(OnboardField, RejectsADegreeOutsideTheTable) {
    FswParams p = axial_dipole();
    OnboardField field;
    p.igrf_nmax = 0;
    EXPECT_FALSE(field.init(p));
    p.igrf_nmax = IGRF_NMAX + 1;
    EXPECT_FALSE(field.init(p));
}

}  // namespace
}  // namespace ngc
