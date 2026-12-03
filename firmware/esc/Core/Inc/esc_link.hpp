// #########################################################
// ################# Link to the F4 (ESC side) #############
// #########################################################
#ifndef ESC_LINK_HPP
#define ESC_LINK_HPP

#ifdef __cplusplus

#include <cstdint>
#include "analog_monitor.hpp"
#include "com.hpp"
#include "esc_protocol.hpp"
#include "motor_controller.hpp"
#include "packet.hpp"

/*
    Normal build: commands from the F4 over USART2 (RX on PA15 = J3-4), see spec.md
    "Protocol F4 <-> ESC" and "States". The ESC decides nothing on its own: it applies
    the setpoint while the F4 sends enable, and stops when the commands stop.

    - first valid command: WAIT_HOST -> IDLE
    - enable: IDLE -> ALIGN (once after power-up) -> IDLE -> RUN, then the setpoint
      follows every command; enable = 0 stops (also aborts the alignment)
    - fault-reset flag: FAULT -> IDLE
    - every valid command is answered with a status frame
    - no valid command for 50 ms: ALIGN/RUN -> FAULT (timeout), IDLE -> WAIT_HOST
*/
class EscLink
{
    public:
        EscLink(UARTCom& uart, MotorController& motor, AnalogMonitor& analog);
        void service(uint32_t now_ms);  // main loop, every 1 ms

        uint32_t commands_rx() const { return m_commands_rx; }

    private:
        UARTCom& m_uart;
        MotorController& m_motor;
        AnalogMonitor& m_analog;
        packet::PacketParser m_parser;
        packet::PacketWriter m_writer;

        bool m_host_seen = false;
        uint32_t m_last_command_ms = 0;
        uint32_t m_commands_rx = 0;

        void handle_command(const esc::Command& cmd, uint16_t seq, uint32_t now_ms);
        void send_status(uint16_t cmd_seq);
};

#endif
#endif // ESC_LINK_HPP
