// #########################################################
// ################# Bench mode console ####################
// #########################################################
#ifndef BENCH_CONSOLE_HPP
#define BENCH_CONSOLE_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "analog_monitor.hpp"
#include "com.hpp"
#include "motor_controller.hpp"

/*
    Text commands over the daughterboard's ST-LINK virtual COM port (bench build only),
    see spec.md "Bench mode". One command per line:

      ?            status
      A            run the alignment (the wheel moves briefly)
      MV / MC      torque mode voltage / current (current: not implemented yet)
      S<v> <ms>    step: setpoint <v> (V or A) for <ms> milliseconds, then back to 0
      X            stop now; also clears a fault
      L            show limits;  LV<v> voltage limit, LW<rad/s> speed cutoff
      H            help

    While a step or the alignment runs, monitor lines are streamed at 50 Hz:
      M,<t_ms>,<setpoint>,<u_q V>,<speed rad/s>,<angle rad>,<vbus V>
*/
class BenchConsole
{
    public:
        BenchConsole(UARTCom& uart, MotorController& motor, AnalogMonitor& analog);
        void initialize();
        void service(uint32_t now_ms);  // main loop, every 1 ms

    private:
        UARTCom& m_uart;
        MotorController& m_motor;
        AnalogMonitor& m_analog;

        char m_line[64];
        size_t m_len = 0;
        bool m_step_active = false;
        uint32_t m_step_end_ms = 0;
        uint32_t m_last_monitor_ms = 0;
        MotorController::State m_last_state = MotorController::State::BOOT;
        uint8_t m_last_faults = 0;
        uint32_t m_now_ms = 0;

        void handle_line(char* line);
        void print(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
        void print_status();
        void print_limits();
        void print_help();
        void print_faults(uint8_t faults);
        void report_changes();
};

#endif
#endif // BENCH_CONSOLE_HPP
