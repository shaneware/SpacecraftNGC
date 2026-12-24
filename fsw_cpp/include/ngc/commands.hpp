// Onboard command handling: time-tagged commands from the ground.
// Mirrors spacecraft_ngc/fsw/commands.py.
//
// Receipt checks answer at once (operators see them while the contact lasts); accepted
// commands wait in a fixed queue and run when their time comes, earliest first, ties in
// order of arrival.  Whether a command can run then (mode, battery, geometry) is checked
// at execution, by the mode manager.
#pragma once

#include <array>
#include <cstdint>

#include "ngc/messages.hpp"

namespace ngc {

struct StoredCommand {
    std::uint8_t seq{0};
    Opcode opcode{Opcode::NONE};
    double exec_time{0.0};
    SystemMode system_mode{SystemMode::SAFE};
    AdcsMode adcs_mode{AdcsMode::DIRECT};
    std::array<double, 4> arg{};
    std::uint32_t order{0};   // arrival count: breaks ties between equal times
};

// Receipt checks: ACCEPTED, or why not.
CommandStatus check_command(const GroundCommand& cmd, double t);

class CommandQueue {
public:
    CommandStatus receive(const GroundCommand& cmd, double t);
    // The earliest command due at t, removed from the queue.  False if none is due.
    bool pop_due(double t, StoredCommand& out);
    void clear();
    std::uint8_t size() const;

private:
    // A fixed array of slots with a "used" flag, not a std::vector or std::priority_queue:
    // those allocate as they grow.  Sixteen slots are searched in full each step; a linear
    // search over so few entries is fast and simple to verify.
    std::array<StoredCommand, COMMAND_QUEUE> slots_{};
    std::array<bool, COMMAND_QUEUE> used_{};
    std::uint32_t arrivals_{0};
};

}  // namespace ngc
