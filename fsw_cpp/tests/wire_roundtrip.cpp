// Cross-language wire-format check, driven by tests/test_fsw_interface.py.
//
// Build for Linux/WSL or the Raspberry Pi (no text-mode stdin translation there).
// stdin : SensorFrame, GroundCommand, ActuatorCommand, Telemetry packed by Python, back to back.
// stdout: the same four messages after C++ unpacks and repacks them (must equal stdin).
// stderr: a few decoded fields as text, so the test checks values, not only bytes.
#include <cstdio>
#include <iostream>
#include <iterator>
#include <vector>

#include "ngc/messages.hpp"

namespace {

template <typename Msg>
bool roundtrip(const std::vector<std::uint8_t>& in, std::size_t& offset, std::vector<std::uint8_t>& out, Msg& msg) {
    if (!ngc::unpack(in.data() + offset, in.size() - offset, msg)) return false;
    offset += Msg::kWireSize;
    std::size_t start = out.size();
    out.resize(start + Msg::kWireSize);
    ngc::pack(msg, out.data() + start);
    return true;
}

}  // namespace

int main() {
    std::vector<std::uint8_t> in((std::istreambuf_iterator<char>(std::cin)), std::istreambuf_iterator<char>());
    std::vector<std::uint8_t> out;
    std::size_t offset = 0;

    ngc::SensorFrame frame;
    ngc::GroundCommand command;
    ngc::ActuatorCommand actuators;
    ngc::Telemetry telemetry;
    if (!roundtrip(in, offset, out, frame) || !roundtrip(in, offset, out, command) ||
        !roundtrip(in, offset, out, actuators) || !roundtrip(in, offset, out, telemetry) || offset != in.size()) {
        std::fprintf(stderr, "bad input size %zu\n", in.size());
        return 2;
    }
    std::fprintf(stderr, "t=%.17g\nimu_valid=%d\nimu_omega1=%.17g\nn_wheels=%d\nwheel_h5=%.17g\n",
                 frame.t, frame.imu_valid ? 1 : 0, frame.imu_omega[1], frame.n_wheels, frame.wheel_h[5]);
    std::fprintf(stderr, "q_target3=%.17g\nwheel_torque2=%.17g\nq_source=%d\n", command.q_target[3],
                 actuators.wheel_torque[2], static_cast<int>(telemetry.q_source));
    std::fwrite(out.data(), 1, out.size(), stdout);
    return 0;
}
