// State estimation: turn a SensorFrame into what the flight software believes.
// Mirrors spacecraft_ngc/estimation.py.  Estimators see the SensorFrame and the position
// from navigation (r_eci, where the field model is evaluated); the
// sim_truth_* fields are read only where the Python estimator reads them (perfect
// knowledge, and a sensor whose feedback switch is off).
#pragma once

#include "ngc/geomagnetic.hpp"
#include "ngc/math.hpp"
#include "ngc/mekf.hpp"
#include "ngc/messages.hpp"

namespace ngc {

// What an estimator returns each step.  A plain struct with default values: copying it
// copies every member, which is cheap for fixed-size types and needs no special code.
struct Knowledge {
    Quat q{identity_quat()};    // estimated attitude, body → ECI
    Vec3 omega{Vec3::Zero()};   // estimated body rate (rad/s)
    Vec3 B{Vec3::Zero()};       // field the controller uses, body axes (T)
    KnowledgeSource q_source{KnowledgeSource::TRUTH};
    KnowledgeSource omega_source{KnowledgeSource::TRUTH};
    KnowledgeSource B_source{KnowledgeSource::TRUTH};
    Vec3 bias{Vec3::Zero()};    // estimated gyro bias, zero if not estimated
    bool has_cov{false};        // P and nis are meaningful
    Mat6 P{Mat6::Zero()};
    double nis{0.0};
    std::uint8_t nis_dof{0};
};

// Perfect knowledge: the truth fields of the frame.  The baseline that shows what the
// controller could do with ideal sensors.
Knowledge perfect_knowledge(const SensorFrame& f);

// Sensor feedback with the rate taken straight from the gyro (bias not removed).
// Attitude: star tracker, else TRIAD/QUEST from Sun + field, else dead reckoning.
class RateFromGyro {
public:
    // The field model is passed by reference and stored as a pointer.  The estimator
    // does not own it: the owner (Fsw) must keep it alive for as long as this object
    // uses it.  A reference member would also work, but it makes the class impossible
    // to assign, so a pointer is the usual choice.
    void init(const FswParams& p, const OnboardField& field);
    Knowledge step(const SensorFrame& f, double dt, const Vec3& r_eci);

private:
    bool use_gyro_{true}, use_mag_{true}, use_star_{true}, use_vector_{true};
    VectorMethod method_{VectorMethod::QUEST};
    double epoch_jd_{0.0};
    const OnboardField* field_{nullptr};
    bool has_q_prev_{false};
    Quat q_prev_{identity_quat()};
};

// The MEKF and its measurement models, driven by the frame.  Tuning comes from the
// parameter table, where the ground computed it from the sensor datasheets.
class MekfEstimator {
public:
    void init(const FswParams& p, const OnboardField& field);
    Knowledge step(const SensorFrame& f, double dt, const Vec3& r_eci);

private:
    Knowledge run(const SensorFrame& f, double dt, const Vec3& r_eci);

    bool use_star_{false}, use_sun_{false}, use_mag_{false};
    double sigma_v_{0.0}, sigma_u_{0.0}, bias_var0_{0.0};
    double sun_sigma_{0.0}, mag_sigma_{0.0};
    Mat3 R_star_{Mat3::Zero()}, R_sun_{Mat3::Zero()}, R_mag_{Mat3::Zero()};
    double epoch_jd_{0.0};
    const OnboardField* field_{nullptr};

    Mekf filter_;
    bool started_{false};       // the filter has had its first fix
    bool has_omega_{false};     // a gyro sample has arrived
    Vec3 omega_{Vec3::Zero()};  // latest gyro sample
    bool has_omega_prev_{false};
    Vec3 omega_prev_{Vec3::Zero()};   // last step's sample: the rate held over the step just ended
};

}  // namespace ngc
