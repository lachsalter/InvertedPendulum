// #########################################################
// ################# ESC link (F4 <-> G4) ##################
// #########################################################
// Payloads, IDs and timing of the link between the main firmware (F4, USART1) and
// the ESC firmware (G4, USART2), see firmware/esc/spec.md "Protocol F4 <-> ESC".
// Frame layer: packet.hpp. Type IDs 0x10..0x1F so they cannot be confused with
// host frames.
#ifndef ESC_PROTOCOL_HPP
#define ESC_PROTOCOL_HPP

#ifdef __cplusplus

#include <cstdint>

namespace esc
{

constexpr uint32_t BAUD = 1000000;            // exact on both: F4 USART1 BRR 90 (90 MHz), G4 USART2 BRR 170
constexpr uint32_t COMMAND_TIMEOUT_MS = 50;   // ESC: no valid command in ALIGN/RUN -> FAULT (timeout)
constexpr uint32_t STATUS_TIMEOUT_MS = 50;    // F4: no status frame -> link down

enum class Type : uint8_t
{
    COMMAND = 0x10,   // F4 -> ESC, every millisecond
    STATUS  = 0x11,   // ESC -> F4, reply to every valid command
};

struct __attribute__((packed)) Command
{
    uint8_t flags;      // CMD_* bits
    float setpoint;     // q-axis voltage in V (voltage mode) or current in A (current mode)
};
static_assert(sizeof(Command) == 5, "Command must match the ESC protocol in spec.md");

constexpr uint8_t CMD_ENABLE      = 1u << 0;  // align if needed, then run with the setpoint
constexpr uint8_t CMD_FAULT_RESET = 1u << 1;  // FAULT -> IDLE

struct __attribute__((packed)) Status
{
    uint16_t cmd_seq;   // seq of the command this answers
    uint8_t state;      // State
    uint8_t faults;     // FAULT_* bits
    float i_q;          // A, 0 until the ESC has current sensing
    float velocity;     // rad/s, from the ESC's encoder
    uint16_t vbus_mv;
};
static_assert(sizeof(Status) == 14, "Status must match the ESC protocol in spec.md");

enum class State : uint8_t
{
    BOOT = 0,
    WAIT_HOST = 1,
    ALIGN = 2,
    IDLE = 3,
    RUN = 4,
    FAULT = 5,
};

constexpr uint8_t FAULT_TIMEOUT      = 1u << 0;
constexpr uint8_t FAULT_OVERVOLTAGE  = 1u << 1;
constexpr uint8_t FAULT_UNDERVOLTAGE = 1u << 2;
constexpr uint8_t FAULT_OVERTEMP     = 1u << 3;
constexpr uint8_t FAULT_OVERCURRENT  = 1u << 4;
constexpr uint8_t FAULT_ENCODER      = 1u << 5;
constexpr uint8_t FAULT_OVERSPEED    = 1u << 6;

// Fixed payload lengths for packet::PacketParser
inline int fixed_length(uint8_t type)
{
    switch (static_cast<Type>(type))
    {
        case Type::COMMAND: return static_cast<int>(sizeof(Command));
        case Type::STATUS:  return static_cast<int>(sizeof(Status));
    }
    return -1;
}

}  // namespace esc

#endif
#endif // ESC_PROTOCOL_HPP
