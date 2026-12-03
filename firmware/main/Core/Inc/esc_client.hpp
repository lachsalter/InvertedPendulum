// #########################################################
// ################# Link to the ESC (F4 side) #############
// #########################################################
#ifndef ESC_CLIENT_HPP
#define ESC_CLIENT_HPP

#ifdef __cplusplus

#include <cstdint>
#include "com.hpp"
#include "esc_protocol.hpp"
#include "packet.hpp"

/*
    Talks to the flywheel ESC over USART1 (PA9 TX -> J3-4, PA10 RX <- J3-2), see
    firmware/esc/spec.md "Protocol F4 <-> ESC".

    service() runs every millisecond: it reads the ESC's status frames and sends one
    command frame with the current enable flag and setpoint. The command goes out
    also while disabled, so the ESC sees the host and its state stays visible here.
    If the F4 stops calling service() (crash, reset), the ESC times out on its own.
*/
class EscClient
{
    public:
        explicit EscClient(UARTCom& uart);
        void service(uint32_t now_ms);

        void set_command(bool enable, float setpoint);  // setpoint in V (voltage mode)
        void request_fault_reset();                     // sent once with the next command

        bool link_ok(uint32_t now_ms) const;
        bool enabled() const { return m_enable; }
        const esc::Status& status() const { return m_status; }
        uint32_t status_rx() const { return m_status_rx; }
        uint32_t link_errors() const { return m_parser.crc_errors() + m_parser.false_syncs(); }

    private:
        UARTCom& m_uart;
        packet::PacketParser m_parser;
        packet::PacketWriter m_writer;

        bool m_enable = false;
        float m_setpoint = 0.0f;
        bool m_fault_reset = false;

        esc::Status m_status{};
        bool m_status_seen = false;
        uint32_t m_last_status_ms = 0;
        uint32_t m_status_rx = 0;
};

#endif
#endif // ESC_CLIENT_HPP
