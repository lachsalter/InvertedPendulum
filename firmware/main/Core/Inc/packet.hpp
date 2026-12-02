// #########################################################
// ################# Host protocol frames ##################
// #########################################################
// Frame format and payloads: see spec.md, section "Host protocol".
#ifndef PACKET_HPP
#define PACKET_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "com.hpp"

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "payload structs are sent as-is and the protocol is little-endian");

namespace packet
{

constexpr uint8_t SYNC0 = 0xA5;
constexpr uint8_t SYNC1 = 0x5A;
constexpr size_t HEADER_SIZE = 6;   // sync(2) type(1) len(1) seq(2)
constexpr size_t CRC_SIZE = 2;
constexpr size_t MAX_PAYLOAD = 255;

enum class Type : uint8_t
{
    // 0x01: telemetry v1, retired (no PPR fields)
    LOG = 0x02,
    TELEMETRY_V2 = 0x03,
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

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR
uint16_t crc16_ccitt(const uint8_t* data, size_t length, uint16_t crc = 0xFFFF);

/*
    Wraps payloads into frames and hands them to a UARTCom.
    A frame that does not fit into the UART's TX buffer is dropped as a whole (the
    sequence number still advances, so the host sees the gap) instead of being
    sent partially.
*/
class PacketWriter
{
    public:
        explicit PacketWriter(UARTCom& com): m_com(com) {}

        bool send(Type type, const void* payload, size_t length);
        bool log(const char* text);

        template<typename T>
        bool send(Type type, const T& payload) { return send(type, &payload, sizeof(T)); }

        uint32_t dropped() const { return m_dropped; }

    private:
        UARTCom& m_com;
        uint16_t m_seq = 0;
        uint32_t m_dropped = 0;
};

}  // namespace packet

#endif
#endif // PACKET_HPP
