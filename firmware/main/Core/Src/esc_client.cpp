#include "esc_client.hpp"

#include <cstring>


EscClient::EscClient(UARTCom& uart):
    m_uart(uart), m_parser(&esc::fixed_length), m_writer(uart)
{
}


void EscClient::set_command(bool enable, float setpoint)
{
    m_enable = enable;
    m_setpoint = setpoint;
}


void EscClient::request_fault_reset()
{
    m_fault_reset = true;
}


bool EscClient::link_ok(uint32_t now_ms) const
{
    return m_status_seen && now_ms - m_last_status_ms <= esc::STATUS_TIMEOUT_MS;
}


void EscClient::service(uint32_t now_ms)
{
    uint8_t buf[64];
    size_t n;
    while ((n = m_uart.rx_data(buf, sizeof(buf))) > 0)
    {
        m_parser.feed(buf, n);
    }

    packet::Frame frame;
    while (m_parser.next(frame))
    {
        if (frame.type == static_cast<uint8_t>(esc::Type::STATUS))
        {
            memcpy(&m_status, frame.payload, sizeof(m_status));  // length checked by the parser
            m_status_seen = true;
            m_last_status_ms = now_ms;
            m_status_rx++;
        }
    }

    esc::Command cmd{};
    cmd.flags = (m_enable ? esc::CMD_ENABLE : 0u) | (m_fault_reset ? esc::CMD_FAULT_RESET : 0u);
    cmd.setpoint = m_enable ? m_setpoint : 0.0f;
    if (m_writer.send(esc::Type::COMMAND, cmd))
    {
        m_fault_reset = false;
    }
}
