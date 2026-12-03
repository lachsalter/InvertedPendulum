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


// ---------------------------------------------------------------- writer

bool PacketWriter::send(uint8_t type, const void* payload, size_t length)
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

    uint8_t frame[MAX_FRAME];
    frame[0] = SYNC0;
    frame[1] = SYNC1;
    frame[2] = type;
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


bool PacketWriter::send_text(uint8_t type, const char* text)
{
    return send(type, text, strlen(text));
}


// ---------------------------------------------------------------- parser

void PacketParser::drop(size_t n)
{
    if (n >= m_len)
    {
        m_len = 0;
        return;
    }
    memmove(m_buf, m_buf + n, m_len - n);
    m_len -= n;
}


void PacketParser::feed(const uint8_t* data, size_t length)
{
    if (length > sizeof(m_buf))
    {
        // more than the buffer holds: only the newest bytes can still form frames
        data += length - sizeof(m_buf);
        length = sizeof(m_buf);
        m_overflows++;
    }
    if (m_len + length > sizeof(m_buf))
    {
        drop(m_len + length - sizeof(m_buf));  // discard the oldest bytes
        m_overflows++;
    }
    memcpy(m_buf + m_len, data, length);
    m_len += length;
}


bool PacketParser::next(Frame& frame)
{
    for (;;)
    {
        // Search for the sync word; keep a trailing 0xA5, it may be the first half of the next one
        size_t start = 0;
        while (start + 1 < m_len && !(m_buf[start] == SYNC0 && m_buf[start + 1] == SYNC1))
        {
            start++;
        }
        if (start + 1 >= m_len)
        {
            const bool keep = m_len > 0 && m_buf[m_len - 1] == SYNC0;
            drop(keep ? m_len - 1 : m_len);
            return false;
        }
        drop(start);

        if (m_len < HEADER_SIZE)
        {
            return false;
        }
        const uint8_t type = m_buf[2];
        const uint8_t length = m_buf[3];
        if (m_fixed_length)
        {
            const int fixed = m_fixed_length(type);
            if (fixed >= 0 && fixed != length)
            {
                m_false_syncs++;
                drop(1);  // resume the search after this sync byte
                continue;
            }
        }

        const size_t total = HEADER_SIZE + length + CRC_SIZE;
        if (m_len < total)
        {
            return false;
        }

        const uint16_t crc = static_cast<uint16_t>(m_buf[total - 2] | (m_buf[total - 1] << 8));
        if (crc16_ccitt(&m_buf[2], HEADER_SIZE - 2 + length) != crc)
        {
            m_crc_errors++;
            drop(1);  // resume the search after this sync byte
            continue;
        }

        frame.type = type;
        frame.length = length;
        frame.seq = static_cast<uint16_t>(m_buf[4] | (m_buf[5] << 8));
        memcpy(frame.payload, &m_buf[HEADER_SIZE], length);
        drop(total);
        return true;
    }
}

}  // namespace packet
