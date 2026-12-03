// #########################################################
// ################# Balance controller (LQR) ##############
// #########################################################
#ifndef BALANCE_CONTROLLER_HPP
#define BALANCE_CONTROLLER_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "esc_protocol.hpp"
#include "host_protocol.hpp"

/*
    Velocity from encoder counts: difference to the sample N steps back, divided by the
    time between the two. A moving average of the speed over the window: resolution
    one count per window, delay half a window. See simulation/README.md "Velocity window".
*/
template<size_t N>
class WindowDifferentiator
{
    public:
        float update(uint32_t t_us, int32_t counts, float rad_per_count)
        {
            if (!m_filled)
            {
                for (size_t i = 0; i <= N; ++i) { m_t[i] = t_us; m_c[i] = counts; }
                m_filled = true;
            }
            m_head = (m_head + 1u) % (N + 1u);  // overwrites the oldest sample
            m_t[m_head] = t_us;
            m_c[m_head] = counts;
            const size_t oldest = (m_head + 1u) % (N + 1u);
            const uint32_t dt_us = t_us - m_t[oldest];  // wraps correctly
            if (dt_us == 0u)
            {
                return 0.0f;
            }
            return static_cast<float>(counts - m_c[oldest]) * rad_per_count / (static_cast<float>(dt_us) * 1e-6f);
        }

    private:
        uint32_t m_t[N + 1];
        int32_t m_c[N + 1];
        size_t m_head = 0;
        bool m_filled = false;
};


/*
    State feedback for the reaction wheel pendulum, see control.md and simulation/.

    Every control step:
        x     = (theta, theta_dot, phi, phi_dot)     theta from upright, phi wheel relative to the pendulum
        tau   = -K x                                 torque on the wheel (torque-input LQR)
        v     = tau / c + k_e phi_dot + u_0 sign(phi_dot)    voltage that gives tau in voltage mode
        u_q   = -v, limited to +-voltage_limit       positive u_q turns the wheel negative

    Modes (host::Mode):
        OFF        ESC disabled.
        ARMED      ESC enabled at 0 V (aligns first if needed). Changes to BALANCING once
                   the ESC runs, |theta| < capture and the wheel turns slower than
                   capture_max_wheel_speed.
        BALANCING  State feedback. Back to ARMED when |theta| > release (fallen) or u_q
                   stayed saturated for saturation_release_steps (the wheel at its speed
                   limit has no torque left; at 0 V in ARMED it is braked).
    Arming needs the angle zero (zero(): pendulum hanging at rest, upright = +half a turn).
    A lost ESC link or an ESC fault disarms.

    Wind-up: beyond +-phi_limit the phi reference follows the wheel, so the phi term
    cannot grow without bound while the controller is saturated.
*/
class BalanceController
{
    public:
        struct Config
        {
            uint32_t pend_counts_per_rev;
            uint32_t fly_counts_per_rev;
            float c;                // N m/V, k_t / R, torque per volt at standstill
            float k_e;              // V/(rad/s), back-EMF
            float u_0;              // V, friction + dead time offset
            float voltage_limit;    // V, |u_q| limit (same as the ESC's)
            float capture_rad;      // engage below this |theta|
            float capture_max_wheel_speed;  // rad/s, engage only with the wheel slower than this
            float release_rad;      // fallen above this |theta|
            float phi_limit;        // rad, the phi reference follows the wheel beyond this
            uint32_t saturation_release_steps;  // saturated this many steps in a row -> ARMED
            float gains[4];         // default K
        };

        struct Inputs
        {
            uint32_t t_us;
            int32_t pend_counts;
            int32_t fly_counts;
            bool esc_link_ok;
            esc::State esc_state;
        };

        static constexpr size_t VELOCITY_WINDOW = 20;  // steps: 20 ms at 1 kHz

        explicit BalanceController(const Config& config);

        void step(const Inputs& in);

        // Host commands; false: rejected (reason in take_event())
        bool set_gains(const float k[4]);
        bool zero();
        bool arm();
        void disarm();

        // Outputs for the ESC
        bool esc_enable() const { return m_mode != host::Mode::OFF; }
        float u_q() const { return m_u_q; }
        bool take_fault_reset();     // true once after arming
        const char* take_event();    // message for the host log, nullptr if none

        // Telemetry
        host::Mode mode() const { return m_mode; }
        bool zeroed() const { return m_zeroed; }
        bool saturated() const { return m_saturated; }
        float theta() const { return m_x[0]; }
        float theta_dot() const { return m_x[1]; }
        float phi() const { return m_x[2]; }
        float phi_dot() const { return m_x[3]; }
        float tau() const { return m_tau; }
        const float* gains() const { return m_k; }

    private:
        static constexpr uint32_t FAULT_GRACE_STEPS = 100;  // ESC FAULT ignored this long after arming (reset in flight)

        const Config m_config;
        const float m_pend_rad_per_count;
        const float m_fly_rad_per_count;

        float m_k[4];
        host::Mode m_mode = host::Mode::OFF;
        bool m_zeroed = false;
        int32_t m_pend_zero = 0;     // counts at upright
        int32_t m_fly_ref = 0;       // counts at phi = 0 (last capture)
        int32_t m_last_pend_counts = 0;
        uint32_t m_steps_armed = 0;
        uint32_t m_saturated_steps = 0;
        bool m_fault_reset = false;
        const char* m_event = nullptr;

        WindowDifferentiator<VELOCITY_WINDOW> m_pend_vel;
        WindowDifferentiator<VELOCITY_WINDOW> m_fly_vel;
        float m_x[4] = {};
        float m_tau = 0.0f;
        float m_u_q = 0.0f;
        bool m_saturated = false;

        float control_law();
        void disarm_with(const char* reason);
};

#endif
#endif // BALANCE_CONTROLLER_HPP
