#include "balance_controller.hpp"

#include <cmath>

namespace
{
constexpr float TWO_PI = 6.2831853f;
constexpr float FF_SIGN_WIDTH = 0.5f;   // rad/s, the u_0 feed-forward ramps in over this (no chatter at 0)

float clamp(float v, float lim)
{
    return v > lim ? lim : (v < -lim ? -lim : v);
}
}  // namespace


BalanceController::BalanceController(const Config& config):
    m_config(config),
    m_pend_rad_per_count(TWO_PI / static_cast<float>(config.pend_counts_per_rev)),
    m_fly_rad_per_count(TWO_PI / static_cast<float>(config.fly_counts_per_rev))
{
    for (int i = 0; i < 4; ++i)
    {
        m_k[i] = config.gains[i];
    }
}


void BalanceController::step(const Inputs& in)
{
    m_last_pend_counts = in.pend_counts;

    // State estimate. theta wrapped to half a turn either side of upright.
    const int32_t cpr = static_cast<int32_t>(m_config.pend_counts_per_rev);
    int32_t d = (in.pend_counts - m_pend_zero) % cpr;
    if (d >= cpr / 2) d -= cpr;
    if (d < -cpr / 2) d += cpr;
    m_x[0] = static_cast<float>(d) * m_pend_rad_per_count;
    m_x[1] = m_pend_vel.update(in.t_us, in.pend_counts, m_pend_rad_per_count);
    // phi limited to +-phi_limit: beyond it the reference follows the wheel (no wind-up)
    const int32_t phi_limit_counts = static_cast<int32_t>(m_config.phi_limit / m_fly_rad_per_count);
    if (in.fly_counts - m_fly_ref > phi_limit_counts)  m_fly_ref = in.fly_counts - phi_limit_counts;
    if (in.fly_counts - m_fly_ref < -phi_limit_counts) m_fly_ref = in.fly_counts + phi_limit_counts;
    m_x[2] = static_cast<float>(in.fly_counts - m_fly_ref) * m_fly_rad_per_count;
    m_x[3] = m_fly_vel.update(in.t_us, in.fly_counts, m_fly_rad_per_count);

    // Supervision
    if (m_mode != host::Mode::OFF)
    {
        m_steps_armed++;
        if (!in.esc_link_ok)
        {
            disarm_with("disarmed: ESC link lost");
        }
        else if (in.esc_state == esc::State::FAULT && m_steps_armed > FAULT_GRACE_STEPS)
        {
            disarm_with("disarmed: ESC fault");
        }
    }

    const float abs_theta = std::fabs(m_x[0]);
    switch (m_mode)
    {
        case host::Mode::ARMED:
            if (in.esc_state == esc::State::RUN && abs_theta < m_config.capture_rad
                && std::fabs(m_x[3]) < m_config.capture_max_wheel_speed)
            {
                m_fly_ref = in.fly_counts;  // wheel position held from here on
                m_x[2] = 0.0f;
                m_saturated_steps = 0;
                m_mode = host::Mode::BALANCING;
                m_event = "balancing";
            }
            break;

        case host::Mode::BALANCING:
            if (abs_theta > m_config.release_rad)
            {
                m_mode = host::Mode::ARMED;
                m_event = "fallen, armed again";
            }
            break;

        default:
            break;
    }

    if (m_mode == host::Mode::BALANCING)
    {
        m_u_q = control_law();
        m_saturated_steps = m_saturated ? m_saturated_steps + 1u : 0u;
        if (m_saturated_steps > m_config.saturation_release_steps)
        {
            m_mode = host::Mode::ARMED;  // 0 V from the next step on: the shorted windings brake the wheel
            m_event = "saturated, released (armed again)";
        }
    }
    if (m_mode != host::Mode::BALANCING)
    {
        m_u_q = 0.0f;
        m_tau = 0.0f;
        m_saturated = false;
    }
}


float BalanceController::control_law()
{
    m_tau = -(m_k[0] * m_x[0] + m_k[1] * m_x[1] + m_k[2] * m_x[2] + m_k[3] * m_x[3]);

    const float phi_dot = m_x[3];
    const float v = m_tau / m_config.c + m_config.k_e * phi_dot
                  + m_config.u_0 * clamp(phi_dot / FF_SIGN_WIDTH, 1.0f);

    const float limited = clamp(v, m_config.voltage_limit);
    m_saturated = limited != v;
    return -limited;  // model direction -> ESC direction
}


bool BalanceController::set_gains(const float k[4])
{
    for (int i = 0; i < 4; ++i)
    {
        if (!std::isfinite(k[i]))
        {
            m_event = "gains rejected: not finite";
            return false;
        }
    }
    for (int i = 0; i < 4; ++i)
    {
        m_k[i] = k[i];
    }
    return true;
}


bool BalanceController::zero()
{
    if (m_mode != host::Mode::OFF)
    {
        m_event = "zero rejected: disarm first";
        return false;
    }
    // Pendulum hangs at rest: upright is half a turn away
    m_pend_zero = m_last_pend_counts + static_cast<int32_t>(m_config.pend_counts_per_rev / 2u);
    m_zeroed = true;
    m_event = "zeroed: hanging position = theta +-180 deg";
    return true;
}


bool BalanceController::arm()
{
    if (!m_zeroed)
    {
        m_event = "arm rejected: zero the pendulum first (hanging at rest)";
        return false;
    }
    if (m_mode == host::Mode::OFF)
    {
        m_mode = host::Mode::ARMED;
        m_steps_armed = 0;
        m_fault_reset = true;
        m_event = "armed";
    }
    return true;
}


void BalanceController::disarm()
{
    if (m_mode != host::Mode::OFF)
    {
        disarm_with("disarmed");
    }
}


void BalanceController::disarm_with(const char* reason)
{
    m_mode = host::Mode::OFF;
    m_event = reason;
}


bool BalanceController::take_fault_reset()
{
    const bool r = m_fault_reset;
    m_fault_reset = false;
    return r;
}


const char* BalanceController::take_event()
{
    const char* e = m_event;
    m_event = nullptr;
    return e;
}
