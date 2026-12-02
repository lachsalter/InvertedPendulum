#include "packet.hpp"

#include <cstring>

namespace packet
{

uint16_t crc16_ccitt(const uint8_t* data, size_t length, uint16_t crc)
{
    for (size_t i = 0; i < length; i++)
    {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}


bool PacketWriter::send(Type type, const void* payload, size_t length)
{
    if (length > MAX_PAYLOAD)
    {
        length = MAX_PAYLOAD;
    }

    const uint16_t seq = m_seq++;
    const size_t frame_size = HEADER_SIZE + length + CRC_SIZE;
    if (m_com.tx_space() < frame_size)
    {
        m_dropped++;
        return false;
    }

    uint8_t frame[HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE];
    frame[0] = SYNC0;
    frame[1] = SYNC1;
    frame[2] = static_cast<uint8_t>(type);
    frame[3] = static_cast<uint8_t>(length);
    frame[4] = static_cast<uint8_t>(seq & 0xFFu);
    frame[5] = static_cast<uint8_t>(seq >> 8);
    memcpy(&frame[HEADER_SIZE], payload, length);

    // CRC over type, len, seq and payload (everything after the sync word)
    const uint16_t crc = crc16_ccitt(&frame[2], HEADER_SIZE - 2 + length);
    frame[HEADER_SIZE + length]     = static_cast<uint8_t>(crc & 0xFFu);
    frame[HEADER_SIZE + length + 1] = static_cast<uint8_t>(crc >> 8);

    m_com.tx_data(frame, frame_size);
    return true;
}


bool PacketWriter::log(const char* text)
{
    return send(Type::LOG, text, strlen(text));
}

}  // namespace packet
