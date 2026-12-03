#include "bench_console.hpp"

#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
constexpr uint32_t MONITOR_PERIOD_MS = 20;   // 50 Hz
constexpr uint32_t STEP_MAX_MS = 10000;
constexpr float VOLTAGE_LIMIT_CAP_V = 6.0f;  // bench hard cap, ~1.25 A phase current at standstill (4.8 Ohm per phase)
constexpr float SPEED_LIMIT_CAP = 150.0f;    // rad/s, ~1400 rpm
}  // namespace


BenchConsole::BenchConsole(UARTCom& uart, MotorController& motor, AnalogMonitor& analog):
    m_uart(uart), m_motor(motor), m_analog(analog)
{
}


void BenchConsole::initialize()
{
    print("\r\nESC bench mode (B-G431B-ESC1). H for help.\r\n");
    print_status();
}


void BenchConsole::print(const char* fmt, ...)
{
    char buf[160];
    va_list args;
    va_start(args, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0)
    {
        const size_t len = static_cast<size_t>(n) < sizeof(buf) ? static_cast<size_t>(n) : sizeof(buf) - 1;
        m_uart.tx_data(reinterpret_cast<const uint8_t*>(buf), len);
    }
}


void BenchConsole::print_help()
{
    print("  ?          status\r\n"
          "  A          alignment (wheel moves briefly)\r\n"
          "  MV / MC    torque mode voltage / current\r\n");
    print("  S<v> <ms>  step: setpoint for <ms>, then 0   e.g. S2 1500\r\n"
          "  X          stop now, clears a fault\r\n"
          "  L          limits;  LV<v> voltage, LW<rad/s> speed cutoff\r\n");
}


void BenchConsole::print_faults(uint8_t f)
{
    if (f == 0)
    {
        print("none");
        return;
    }
    if (f & MotorController::FAULT_TIMEOUT)      print("timeout ");
    if (f & MotorController::FAULT_OVERVOLTAGE)  print("overvoltage ");
    if (f & MotorController::FAULT_UNDERVOLTAGE) print("undervoltage ");
    if (f & MotorController::FAULT_OVERTEMP)     print("overtemperature ");
    if (f & MotorController::FAULT_OVERCURRENT)  print("overcurrent ");
    if (f & MotorController::FAULT_ENCODER)      print("encoder ");
    if (f & MotorController::FAULT_OVERSPEED)    print("overspeed ");
}


void BenchConsole::print_limits()
{
    const auto& l = m_motor.limits();
    print("limits: voltage %.2f V, current %.2f A, speed %.1f rad/s, vbus %.1f..%.1f V, temp %.0f C\r\n",
          l.voltage_v, l.current_a, l.speed_rad_s, l.vbus_min_v, l.vbus_max_v, l.temp_max_c);
}


void BenchConsole::print_status()
{
    const auto& a = m_motor.alignment();
    print("state %s, mode %s, vbus %.2f V, temp %.1f C, speed %.2f rad/s, angle %.3f rad\r\n",
          MotorController::state_name(m_motor.state()),
          m_motor.torque_mode() == MotorController::TorqueMode::VOLTAGE ? "voltage" : "current",
          m_analog.vbus_v(), m_analog.temperature_c(), m_motor.velocity_rad_s(), m_motor.angle_rad());
    if (a.done)
    {
        print("aligned: zero count %lu, direction %+d, sweep %ld counts\r\n",
              static_cast<unsigned long>(a.zero_count), a.direction, static_cast<long>(a.sweep_counts));
    }
    else
    {
        print("not aligned (A)\r\n");
    }
    print("faults: ");
    print_faults(m_motor.faults());
    print("\r\n");
    print_limits();
}


void BenchConsole::handle_line(char* line)
{
    while (*line == ' ') line++;
    if (*line == '\0')
    {
        return;
    }
    const char cmd = static_cast<char>(std::toupper(static_cast<unsigned char>(line[0])));
    char* arg = line + 1;

    switch (cmd)
    {
        case '?':
            print_status();
            break;

        case 'H':
            print_help();
            break;

        case 'A':
            if (m_motor.start_alignment())
            {
                print("aligning ...\r\n");
                print("M,t_ms,setpoint,u_q_V,speed_rad_s,angle_rad,vbus_V\r\n");
            }
            else
            {
                print("cannot align: needs state IDLE, no fault, vbus %.1f..%.1f V (now %.2f V)\r\n",
                      m_motor.limits().vbus_min_v, m_motor.limits().vbus_max_v, m_analog.vbus_v());
            }
            break;

        case 'M':
        {
            const char m = static_cast<char>(std::toupper(static_cast<unsigned char>(*arg)));
            if (m == 'V' && m_motor.set_torque_mode(MotorController::TorqueMode::VOLTAGE))
            {
                print("torque mode: voltage\r\n");
            }
            else if (m == 'C')
            {
                print("current mode not implemented yet (needs current sensing, development step 4)\r\n");
            }
            else
            {
                print("usage: MV or MC (only in IDLE)\r\n");
            }
            break;
        }

        case 'S':
        {
            char* end = nullptr;
            const float value = std::strtof(arg, &end);
            const long ms = (end && end != arg) ? std::strtol(end, nullptr, 10) : 0;
            if (end == arg || ms <= 0 || ms > static_cast<long>(STEP_MAX_MS))
            {
                print("usage: S<value> <ms>, ms 1..%lu\r\n", static_cast<unsigned long>(STEP_MAX_MS));
                break;
            }
            if (value > m_motor.limits().voltage_v || value < -m_motor.limits().voltage_v)
            {
                print("setpoint %.2f outside the voltage limit %.2f V (LV to change)\r\n", value, m_motor.limits().voltage_v);
                break;
            }
            if (!m_motor.run(value))
            {
                print("cannot step: needs alignment (A), no fault, voltage mode, vbus in range\r\n");
                break;
            }
            m_step_active = true;
            m_step_end_ms = m_now_ms + static_cast<uint32_t>(ms);
            print("step %.2f V for %ld ms\r\n", value, ms);
            print("M,t_ms,setpoint,u_q_V,speed_rad_s,angle_rad,vbus_V\r\n");
            break;
        }

        case 'X':
            m_motor.stop();
            m_step_active = false;
            if (m_motor.clear_fault())
            {
                print("fault cleared\r\n");
            }
            print("stopped\r\n");
            break;

        case 'L':
        {
            auto limits = m_motor.limits();
            const char which = static_cast<char>(std::toupper(static_cast<unsigned char>(*arg)));
            if (which == 'V' || which == 'W')
            {
                const float v = std::strtof(arg + 1, nullptr);
                if (which == 'V')
                {
                    limits.voltage_v = v < 0.0f ? 0.0f : (v > VOLTAGE_LIMIT_CAP_V ? VOLTAGE_LIMIT_CAP_V : v);
                }
                else
                {
                    limits.speed_rad_s = v < 0.0f ? 0.0f : (v > SPEED_LIMIT_CAP ? SPEED_LIMIT_CAP : v);
                }
                m_motor.set_limits(limits);
            }
            print_limits();
            break;
        }

        default:
            print("unknown command '%c', H for help\r\n", line[0]);
            break;
    }
}


void BenchConsole::report_changes()
{
    const MotorController::State s = m_motor.state();
    const uint8_t f = m_motor.faults();
    if (f != m_last_faults && f != 0)
    {
        print("FAULT: ");
        print_faults(f);
        print("\r\n");
        m_step_active = false;
    }
    if (s != m_last_state)
    {
        if (m_last_state == MotorController::State::ALIGN && s == MotorController::State::IDLE)
        {
            const auto& a = m_motor.alignment();
            print("aligned: zero count %lu, direction %+d, sweep %ld counts\r\n",
                  static_cast<unsigned long>(a.zero_count), a.direction, static_cast<long>(a.sweep_counts));
        }
        print("state %s\r\n", MotorController::state_name(s));
    }
    m_last_state = s;
    m_last_faults = f;
}


void BenchConsole::service(uint32_t now_ms)
{
    m_now_ms = now_ms;

    uint8_t buf[32];
    const size_t n = m_uart.rx_data(buf, sizeof(buf));
    for (size_t i = 0; i < n; i++)
    {
        const char c = static_cast<char>(buf[i]);
        if (c == '\r' || c == '\n')
        {
            m_line[m_len] = '\0';
            handle_line(m_line);
            m_len = 0;
        }
        else if (m_len < sizeof(m_line) - 1)
        {
            m_line[m_len++] = c;
        }
    }

    // Step ends on its own: nothing keeps running because a stop was forgotten
    if (m_step_active && static_cast<int32_t>(now_ms - m_step_end_ms) >= 0)
    {
        m_motor.stop();
        m_step_active = false;
        print("step done\r\n");
    }

    const MotorController::State s = m_motor.state();
    if ((s == MotorController::State::RUN || s == MotorController::State::ALIGN)
        && now_ms - m_last_monitor_ms >= MONITOR_PERIOD_MS)
    {
        m_last_monitor_ms = now_ms;
        print("M,%lu,%.3f,%.3f,%.3f,%.4f,%.2f\r\n", static_cast<unsigned long>(now_ms),
              m_motor.setpoint(), m_motor.u_q_applied(), m_motor.velocity_rad_s(),
              m_motor.angle_rad(), m_analog.vbus_v());
    }

    report_changes();
}
