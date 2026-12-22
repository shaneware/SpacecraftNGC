// The flight software as a separate process, talking over its standard input and output.
//
//   stdin : framed messages from the simulation: FswParams once, then
//           SensorFrame + GroundCommand pairs, one pair per step
//   stdout: FswInitResult for the FswParams, then ActuatorCommand + Telemetry per step
//   stderr: text diagnostics only
//
// Framing (spacecraft_ngc/fsw/ICD.md): each message is preceded by its id as a
// little-endian u16.  Sizes are fixed, so the id says how many bytes follow.  The same
// framing can run over a serial line or UDP to a Raspberry Pi.
//
// Exit codes: 0 at end of input, 2 for a malformed stream, 3 for a rejected parameter table.
#include <array>
#include <cstdint>
#include <algorithm>
#include <cstdio>

#include "ngc/fsw.hpp"
#include "ngc/messages.hpp"

namespace {

// The largest message sets the buffer size.  std::max is constexpr since C++14, so the
// size is a compile-time constant and the buffer can be a fixed std::array.
constexpr std::size_t kMaxMessage =
    std::max({ngc::FswParams::kWireSize, ngc::SensorFrame::kWireSize, ngc::GroundCommand::kWireSize,
              ngc::ActuatorCommand::kWireSize, ngc::Telemetry::kWireSize, ngc::FswInitResult::kWireSize});

// File-scope storage, not the stack: static objects are allocated once when the program
// loads.  The Fsw object is several kilobytes; a flight computer's stack is often only a
// few kilobytes per task.
ngc::Fsw g_fsw;
std::array<std::uint8_t, kMaxMessage> g_buffer;

// Read exactly n bytes.  fread may return fewer at end of input.
bool read_exact(std::uint8_t* out, std::size_t n) { return std::fread(out, 1, n, stdin) == n; }

enum class ReadResult { kOk, kEnd, kBad };

// Read the next message and require a given type.  Returns kEnd at a clean end of input.
template <typename Msg>
ReadResult read_message(Msg& msg) {
    std::array<std::uint8_t, 2> id_bytes{};
    const std::size_t got = std::fread(id_bytes.data(), 1, 2, stdin);
    if (got == 0) return ReadResult::kEnd;
    if (got != 2) return ReadResult::kBad;
    // Assemble the little-endian id byte by byte: correct on any host byte order.
    // The | of two uint8_t values is an int (integer promotion), so cast back to uint16_t.
    const auto id = static_cast<std::uint16_t>(id_bytes[0] | (id_bytes[1] << 8));
    if (id != Msg::kMsgId) {
        std::fprintf(stderr, "ngc_fsw: expected message id %u, got %u\n", static_cast<unsigned>(Msg::kMsgId),
                     static_cast<unsigned>(id));
        return ReadResult::kBad;
    }
    if (!read_exact(g_buffer.data(), Msg::kWireSize)) return ReadResult::kBad;
    return ngc::unpack(g_buffer.data(), Msg::kWireSize, msg) ? ReadResult::kOk : ReadResult::kBad;
}

template <typename Msg>
void write_message(const Msg& msg) {
    const std::array<std::uint8_t, 2> id{static_cast<std::uint8_t>(Msg::kMsgId & 0xFF),
                                         static_cast<std::uint8_t>(Msg::kMsgId >> 8)};
    std::fwrite(id.data(), 1, id.size(), stdout);
    ngc::pack(msg, g_buffer.data());
    std::fwrite(g_buffer.data(), 1, Msg::kWireSize, stdout);
}

}  // namespace

int main() {
    // On Linux, stdin and stdout pass bytes unchanged.  On Windows they translate
    // line endings unless switched to binary mode (_setmode), which would corrupt
    // the messages.  This process runs on Linux (WSL or the Raspberry Pi).

    ngc::FswParams params;   // ~3.5 KB on main's stack: once, before the loop
    if (read_message(params) != ReadResult::kOk) {
        std::fprintf(stderr, "ngc_fsw: the stream must start with FswParams\n");
        return 2;
    }
    const ngc::InitStatus status = g_fsw.init(params);
    write_message(ngc::FswInitResult{status});
    // stdout to a pipe is fully buffered: bytes wait in the buffer until it fills.  The
    // simulation waits for this reply before it sends anything else, so without a flush
    // both sides would wait for each other forever.
    std::fflush(stdout);
    if (status != ngc::InitStatus::OK) {
        std::fprintf(stderr, "ngc_fsw: parameter table rejected (status %u)\n", static_cast<unsigned>(status));
        return 3;
    }

    ngc::SensorFrame frame;
    ngc::GroundCommand command;
    ngc::ActuatorCommand actuators;
    ngc::Telemetry telemetry;
    for (;;) {
        const ReadResult r = read_message(frame);
        if (r == ReadResult::kEnd) return 0;
        if (r == ReadResult::kBad || read_message(command) != ReadResult::kOk) {
            std::fprintf(stderr, "ngc_fsw: malformed input stream\n");
            return 2;
        }
        g_fsw.step(frame, command, actuators, telemetry);
        write_message(actuators);
        write_message(telemetry);
        std::fflush(stdout);
    }
}
