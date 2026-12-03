// #########################################################
// ################# Host protocol (F4 -> PC) ##############
// #########################################################
// Payloads of the frames the main firmware sends to the host PC over the Nucleo's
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
    // 0x01: telemetry v1, retired (no PPR fields)
    LOG = 0x02,           // ASCII text, no terminator
    TELEMETRY_V2 = 0x03,
    ESC_STATUS = 0x04,
};

struct __attribute__((packed)) TelemetryV2
{
    uint32_t t_us;
    int32_t pend_counts;
    int32_t fly_counts;
    int32_t pend_idx_counts;
    int32_t fly_idx_counts;
    uint8_t flags;
    uint16_t pend_ppr;  // encoder resolution, so the host never needs its own copy
    uint16_t fly_ppr;
};
static_assert(sizeof(TelemetryV2) == 25, "TelemetryV2 must match the host protocol in spec.md");

constexpr uint8_t FLAG_PEND_INDEX = 1u << 0;
constexpr uint8_t FLAG_FLY_INDEX  = 1u << 1;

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
