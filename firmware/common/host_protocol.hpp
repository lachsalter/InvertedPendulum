// #########################################################
// ################# Host protocol (F4 <-> PC) #############
// #########################################################
// Payloads of the frames between the main firmware and the host PC over the Nucleo's
// virtual COM port, see firmware/main/spec.md "Host protocol". Decoded on the PC by
// host/src/pendulum_telemetry/protocol.py.
#ifndef HOST_PROTOCOL_HPP
#define HOST_PROTOCOL_HPP

#ifdef __cplusplus

#include <cstdint>

namespace host
{

enum class Type : uint8_t
{
    // F4 -> PC
    // 0x01: telemetry v1, retired (no PPR fields)
    LOG = 0x02,           // ASCII text, no terminator
    // 0x03: telemetry v2, retired (replaced by v3; the host still decodes old recordings)
    ESC_STATUS = 0x04,
    TELEMETRY_V3 = 0x05,

    // PC -> F4
    SET_GAINS = 0x20,
    ARM = 0x21,
    ZERO = 0x22,
};

// Encoders and controller, one snapshot of a control step
struct __attribute__((packed)) TelemetryV3
{
    uint32_t t_us;
    int32_t pend_counts;
    int32_t fly_counts;
    uint16_t pend_ppr;
    uint16_t fly_ppr;
    float theta;        // rad, from upright (valid once FLAG_ZEROED is set)
    float theta_dot;    // rad/s
    float phi;          // rad, wheel relative to the pendulum, 0 at the last capture
    float phi_dot;      // rad/s
    float tau;          // N m, -K x
    float u_q;          // V, setpoint sent to the ESC
    uint8_t mode;       // Mode
    uint8_t flags;      // FLAG_* bits
};
static_assert(sizeof(TelemetryV3) == 42, "TelemetryV3 must match the host protocol in spec.md");

enum class Mode : uint8_t
{
    OFF = 0,        // ESC disabled
    ARMED = 1,      // ESC enabled at 0 V, waiting for the pendulum in the capture range
    BALANCING = 2,  // state feedback active
};

constexpr uint8_t FLAG_PEND_INDEX = 1u << 0;
constexpr uint8_t FLAG_FLY_INDEX  = 1u << 1;
constexpr uint8_t FLAG_ZEROED     = 1u << 2;  // pendulum angle zero set (ZERO command)
constexpr uint8_t FLAG_SATURATED  = 1u << 3;  // u_q limited to the voltage limit

struct __attribute__((packed)) SetGains
{
    float k[4];         // tau = -(k1 theta + k2 theta_dot + k3 phi + k4 phi_dot), SI units
};
static_assert(sizeof(SetGains) == 16, "SetGains must match the host protocol in spec.md");

struct __attribute__((packed)) Arm
{
    uint8_t on;         // 0 disarm, 1 arm
};
static_assert(sizeof(Arm) == 1, "Arm must match the host protocol in spec.md");

// Fixed payload lengths of the PC -> F4 frames for packet::PacketParser
inline int command_length(uint8_t type)
{
    switch (static_cast<Type>(type))
    {
        case Type::SET_GAINS: return static_cast<int>(sizeof(SetGains));
        case Type::ARM:       return static_cast<int>(sizeof(Arm));
        case Type::ZERO:      return 0;
        default:              return -1;
    }
}

// ESC state relayed from its status frames, plus the F4's view of the link
struct __attribute__((packed)) EscStatus
{
    uint8_t esc_state;      // esc::State
    uint8_t esc_faults;     // esc::FAULT_* bits
    uint8_t link;           // LINK_* bits
    uint16_t vbus_mv;
    float velocity;         // rad/s, from the ESC's encoder
    float i_q;              // A
    uint32_t status_rx;     // status frames received since power-up
    uint16_t link_errors;   // rejected frames (CRC errors + false syncs) since power-up
};
static_assert(sizeof(EscStatus) == 19, "EscStatus must match the host protocol in spec.md");

constexpr uint8_t LINK_OK     = 1u << 0;  // status frame within the last 50 ms
constexpr uint8_t LINK_ENABLE = 1u << 1;  // the F4 sends enable

}  // namespace host

#endif
#endif // HOST_PROTOCOL_HPP
