#include "esc_link.hpp"

#include <cstring>

using State = MotorController::State;


EscLink::EscLink(UARTCom& uart, MotorController& motor, AnalogMonitor& analog):
    m_uart(uart), m_motor(motor), m_analog(analog),
    m_parser(&esc::fixed_length), m_writer(uart)
{
}


void EscLink::service(uint32_t now_ms)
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
        if (frame.type == static_cast<uint8_t>(esc::Type::COMMAND))
        {
            esc::Command cmd;
            memcpy(&cmd, frame.payload, sizeof(cmd));  // length checked by the parser
            handle_command(cmd, frame.seq, now_ms);
        }
    }

    // Commands stopped: never keep running on the last setpoint
    if (m_host_seen && now_ms - m_last_command_ms > esc::COMMAND_TIMEOUT_MS)
    {
        const State s = m_motor.state();
        if (s == State::ALIGN || s == State::RUN)
        {
            m_motor.timeout_fault();
        }
        else if (s == State::IDLE)
        {
            m_motor.host_lost();
        }
        m_host_seen = false;
    }
}


void EscLink::handle_command(const esc::Command& cmd, uint16_t seq, uint32_t now_ms)
{
    m_host_seen = true;
    m_last_command_ms = now_ms;
    m_commands_rx++;

    m_motor.host_connected();  // WAIT_HOST -> IDLE, no-op otherwise

    if (cmd.flags & esc::CMD_FAULT_RESET)
    {
        m_motor.clear_fault();
    }

    const bool enable = cmd.flags & esc::CMD_ENABLE;
    switch (m_motor.state())
    {
        case State::IDLE:
            if (enable)
            {
                if (m_motor.alignment().done)
                {
                    m_motor.run(cmd.setpoint);
                }
                else
                {
                    m_motor.start_alignment();
                }
            }
            break;

        case State::ALIGN:
            if (!enable)
            {
                m_motor.stop();  // abort, the alignment has to run again
            }
            break;

        case State::RUN:
            if (enable)
            {
                m_motor.set_setpoint(cmd.setpoint);
            }
            else
            {
                m_motor.stop();
            }
            break;

        default:
            break;  // WAIT_HOST was left above; FAULT waits for the reset flag
    }

    send_status(seq);
}


void EscLink::send_status(uint16_t cmd_seq)
{
    esc::Status st{};
    st.cmd_seq = cmd_seq;
    st.state = static_cast<uint8_t>(m_motor.state());
    st.faults = m_motor.faults();
    st.i_q = 0.0f;  // no current sensing yet
    st.velocity = m_motor.velocity_rad_s();
    const float vbus = m_analog.vbus_v();
    st.vbus_mv = static_cast<uint16_t>(vbus > 0.0f ? (vbus < 65.0f ? vbus * 1000.0f : 65000.0f) : 0.0f);
    m_writer.send(esc::Type::STATUS, st);
}
