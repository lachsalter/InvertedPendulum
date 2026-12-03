// #########################################################
// ################# Frame layer (shared) ##################
// #########################################################
// Frame format used by both links, see firmware/main/spec.md "Host protocol":
//   sync 0xA5 0x5A | type u8 | len u8 | seq u16 | payload | CRC-16/CCITT-FALSE (u16)
// all little-endian. The payloads live in host_protocol.hpp and esc_protocol.hpp.
//
// Shared by firmware/main (STM32F4) and firmware/esc (STM32G4). Each firmware
// provides its own com.hpp with a UARTCom offering tx_data() and tx_space().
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
constexpr size_t MAX_FRAME = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE;

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR
uint16_t crc16_ccitt(const uint8_t* data, size_t length, uint16_t crc = 0xFFFF);

/*
    Wraps payloads into frames and hands them to a UARTCom.
    A frame that does not fit into the UART's TX buffer is dropped as a whole (the
    sequence number still advances, so the receiver sees the gap) instead of being
    sent partially.
*/
class PacketWriter
{
    public:
        explicit PacketWriter(UARTCom& com): m_com(com) {}

        bool send(uint8_t type, const void* payload, size_t length);
        bool send_text(uint8_t type, const char* text);

        // Typed payload with an enum type ID: send(host::Type::TELEMETRY_V2, telemetry)
        template<typename E, typename T>
        bool send(E type, const T& payload) { return send(static_cast<uint8_t>(type), &payload, sizeof(T)); }

        uint16_t last_seq() const { return static_cast<uint16_t>(m_seq - 1u); }
        uint32_t dropped() const { return m_dropped; }

    private:
        UARTCom& m_com;
        uint16_t m_seq = 0;
        uint32_t m_dropped = 0;
};


struct Frame
{
    uint8_t type;
    uint8_t length;
    uint16_t seq;
    uint8_t payload[MAX_PAYLOAD];
};

/*
    Incremental frame parser: feed() any chunk of received bytes, then call next()
    until it returns false. Same rules as the host's Python parser:
    - search for the sync word, discard everything before it
    - types with a fixed payload length (fixed_length() >= 0) and a different len are
      false syncs and are rejected right away instead of waiting for len bytes
    - on a CRC mismatch the frame is discarded and the search resumes one byte after
      its sync word
*/
class PacketParser
{
    public:
        // Fixed payload length of a type, or -1 if the type accepts any length
        using FixedLength = int (*)(uint8_t type);

        explicit PacketParser(FixedLength fixed_length = nullptr): m_fixed_length(fixed_length) {}

        void feed(const uint8_t* data, size_t length);
        bool next(Frame& frame);

        uint32_t crc_errors() const { return m_crc_errors; }
        uint32_t false_syncs() const { return m_false_syncs; }
        uint32_t overflows() const { return m_overflows; }

    private:
        FixedLength m_fixed_length;
        uint8_t m_buf[2 * MAX_FRAME];
        size_t m_len = 0;
        uint32_t m_crc_errors = 0;
        uint32_t m_false_syncs = 0;
        uint32_t m_overflows = 0;

        void drop(size_t n);
};

}  // namespace packet

#endif
#endif // PACKET_HPP
