#include "ngc/commands.hpp"

#include <cmath>

namespace ngc {

namespace {

constexpr double kPastTolerance = 1.0;   // s: a command due less than this ago still runs

template <typename E>
bool valid(E value, E last) {
    return static_cast<std::uint8_t>(value) <= static_cast<std::uint8_t>(last);
}

}  // namespace

CommandStatus check_command(const GroundCommand& cmd, double t) {
    // Enum bytes from the radio can hold any value; Python's unpack would refuse them, so
    // they are refused here rather than switched on.
    if (!valid(cmd.opcode, Opcode::CLEAR_FAULTS) || !valid(cmd.system_mode, SystemMode::NOMINAL) ||
        !valid(cmd.adcs_mode, AdcsMode::INERTIAL))
        return CommandStatus::REJECTED_BAD_ARGUMENT;
    if (cmd.exec_time != 0.0 && cmd.exec_time < t - kPastTolerance) return CommandStatus::REJECTED_IN_PAST;
    const auto& a = cmd.arg;   // auto& : a reference, not a copy of the array
    bool ok = true;
    switch (cmd.opcode) {
        case Opcode::IMAGE_TARGET:
            ok = -90.0 <= a[0] && a[0] <= 90.0 && -360.0 <= a[1] && a[1] <= 360.0 && -500.0 <= a[2] &&
                 a[2] <= 9000.0 && 0.0 < a[3] && a[3] <= 600.0;
            break;
        case Opcode::START_CALIBRATION: ok = 0.0 < a[0] && a[0] <= 7200.0; break;
        case Opcode::SET_INERTIAL_TARGET:
            ok = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2] + a[3] * a[3]) > 0.5;
            break;
        case Opcode::NONE: ok = false; break;
        case Opcode::SET_SYSTEM_MODE:
        case Opcode::SET_ADCS_MODE:
        case Opcode::CLEAR_FAULTS: break;
    }
    // A NaN fails every comparison above, so NaN arguments are rejected too.
    return ok ? CommandStatus::ACCEPTED : CommandStatus::REJECTED_BAD_ARGUMENT;
}

CommandStatus CommandQueue::receive(const GroundCommand& cmd, double t) {
    const CommandStatus status = check_command(cmd, t);
    if (status != CommandStatus::ACCEPTED) return status;
    for (std::size_t i = 0; i < COMMAND_QUEUE; ++i) {
        if (used_[i]) continue;
        slots_[i] = StoredCommand{cmd.cmd_seq, cmd.opcode, cmd.exec_time, cmd.system_mode, cmd.adcs_mode,
                                  cmd.arg, arrivals_++};
        used_[i] = true;
        return CommandStatus::ACCEPTED;
    }
    return CommandStatus::REJECTED_QUEUE_FULL;
}

bool CommandQueue::pop_due(double t, StoredCommand& out) {
    std::size_t best = COMMAND_QUEUE;   // one past the end: "none found"
    for (std::size_t i = 0; i < COMMAND_QUEUE; ++i) {
        if (!used_[i] || slots_[i].exec_time > t) continue;
        if (best == COMMAND_QUEUE || slots_[i].exec_time < slots_[best].exec_time ||
            (slots_[i].exec_time == slots_[best].exec_time && slots_[i].order < slots_[best].order))
            best = i;
    }
    if (best == COMMAND_QUEUE) return false;
    out = slots_[best];
    used_[best] = false;
    return true;
}

void CommandQueue::clear() { used_.fill(false); }

std::uint8_t CommandQueue::size() const {
    std::uint8_t n = 0;
    for (const bool u : used_) n = static_cast<std::uint8_t>(n + (u ? 1 : 0));
    return n;
}

}  // namespace ngc
