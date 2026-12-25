// Actuator allocation: body-axis requests to per-unit commands.
// Mirrors spacecraft_ngc/fsw/allocation.py.
//
// Rods.  Each rod makes a dipole along its own axis, so rod i is commanded the
// component of the requested dipole on its axis, clipped to its limit:  d_i = a_i · m.
//
// Wheels.  Wheel i spins about a_i; a motor torque u_i on its rotor puts −u_i·a_i on the
// bus.  For a body torque τ, the minimum-norm motor torques solve
//     −A u = τ,   A = [a_1 … a_n]  (3 × n)
//     u = −Aᵀ (A Aᵀ)⁻¹ τ
// With three orthogonal wheels this is u_i = −a_i · τ.  With four or more, the extra
// wheel spreads the load.  An isolated wheel is removed by zeroing its column.  If the
// wheels left do not span 3 axes, A Aᵀ is singular and no torque is commanded.
#pragma once

#include <array>
#include <cstddef>

#include "ngc/math.hpp"
#include "ngc/messages.hpp"

namespace ngc {

// The wheels and rods, read from the parameter table once.  std::array holds the
// largest set the interface carries, so the object has a fixed size.
struct Actuators {
    std::size_t n_wheels{0};
    std::array<Vec3, MAX_WHEELS> wheel_axis{};
    std::array<double, MAX_WHEELS> wheel_tau_max{};
    std::array<double, MAX_WHEELS> wheel_h_max{};
    std::size_t n_rods{0};
    std::array<Vec3, MAX_RODS> rod_axis{};
    std::array<double, MAX_RODS> rod_m_max{};

    void init(const FswParams& p);
};

// healthy[i] is false for a wheel FDIR has isolated.
using WheelHealth = std::array<bool, MAX_WHEELS>;

// True if the healthy wheels can make a torque about every body axis: det(A Aᵀ) ≠ 0.
bool wheels_span(const Actuators& act, const WheelHealth& healthy);

// Motor torque per wheel for the body torque tau, clipped to each motor's limit.
// Entries past n_wheels are set to zero.
void wheel_motor_torques(const Actuators& act, const WheelHealth& healthy, const Vec3& tau,
                         std::array<double, MAX_WHEELS>& u);

// healthy[i] is false for a rod FDIR has isolated.
using RodHealth = std::array<bool, MAX_RODS>;

// Dipole per rod for the body dipole m, clipped to each rod's limit; zero for isolated rods.
void rod_dipoles(const Actuators& act, const Vec3& m, const RodHealth& healthy, std::array<double, MAX_RODS>& d);

// The same with every rod healthy.  An overload (same name, different parameters) instead
// of a default argument: a default argument would have to be a RodHealth built at each call.
void rod_dipoles(const Actuators& act, const Vec3& m, std::array<double, MAX_RODS>& d);

}  // namespace ngc
