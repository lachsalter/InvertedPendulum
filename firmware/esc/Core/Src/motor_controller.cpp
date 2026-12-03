#include "motor_controller.hpp"

#include <cmath>
#include "foc.hpp"
#include "irq_dispatcher.hpp"

namespace
{
constexpr float ALIGN_VOLTAGE_V = 2.0f;   // d-axis voltage for the alignment (capped by the limit)
constexpr uint32_t PWM_IRQ_PRIORITY = 1;  // above the UART

// Alignment sequence, durations in seconds
constexpr float ALIGN_RAMP_S  = 0.3f;     // ramp the d-axis voltage up at electrical 0
constexpr float ALIGN_SWEEP_S = 1.0f;     // one electrical revolution forward, then back
constexpr float ALIGN_HOLD_S  = 0.5f;     // settle at electrical 0, then read the zero
constexpr float ALIGN_DOWN_S  = 0.1f;     // ramp down

constexpr uint32_t ANALOG_PERIOD_MS = 10; // bus voltage / temperature sampling
}  // namespace


MotorController::MotorController(Pwm3& pwm, RotorEncoder& encoder, AnalogMonitor& analog,
                                 uint32_t pole_pairs, const Limits& limits):
    m_pwm(pwm), m_encoder(encoder), m_analog(analog), m_pole_pairs(pole_pairs), m_limits(limits)
{
    register_irq_handler(TIM1_UP_TIM16_IRQn, &MotorController::pwm_update_callback, this);
}


void MotorController::initialize()
{
    m_pwm.disable();
    m_ticks_per_s = m_pwm.pwm_hz();
    m_state = State::IDLE;
    m_pwm.enable_update_interrupt(TIM1_UP_TIM16_IRQn, PWM_IRQ_PRIORITY);
}


const char* MotorController::state_name(State s)
{
    switch (s)
    {
        case State::BOOT:      return "BOOT";
        case State::WAIT_HOST: return "WAIT_HOST";
        case State::ALIGN:     return "ALIGN";
        case State::IDLE:      return "IDLE";
        case State::RUN:       return "RUN";
        case State::FAULT:     return "FAULT";
    }
    return "?";
}


// ---------------------------------------------------------------- state changes

void MotorController::set_state(State s)
{
    // Outputs only on in ALIGN and RUN; everything else switches all transistors off
    if (s == State::ALIGN || s == State::RUN)
    {
        if (!m_pwm.enabled())
        {
            m_pwm.enable();
        }
    }
    else
    {
        m_pwm.disable();
        m_u_q = 0.0f;
    }
    m_state = s;
}


void MotorController::enter_fault(uint8_t fault)
{
    m_faults = m_faults | fault;
    set_state(State::FAULT);
}


bool MotorController::start_alignment()
{
    if (m_state != State::IDLE || m_faults != 0)
    {
        return false;
    }
    const float vbus = m_analog.vbus_v();
    if (vbus < m_limits.vbus_min_v || vbus > m_limits.vbus_max_v)
    {
        return false;
    }

    __disable_irq();
    m_align.done = false;
    m_align_tick = 0;
    m_align_voltage = std::fmin(ALIGN_VOLTAGE_V, m_limits.voltage_v);
    set_state(State::ALIGN);
    __enable_irq();
    return true;
}


bool MotorController::run(float setpoint)
{
    if (!m_align.done || m_faults != 0 || m_mode != TorqueMode::VOLTAGE)
    {
        return false;
    }
    if (m_state != State::IDLE && m_state != State::RUN)
    {
        return false;
    }
    const float vbus = m_analog.vbus_v();
    if (vbus < m_limits.vbus_min_v || vbus > m_limits.vbus_max_v)
    {
        return false;
    }

    set_setpoint(setpoint);
    __disable_irq();
    set_state(State::RUN);
    __enable_irq();
    return true;
}


void MotorController::set_setpoint(float setpoint)
{
    m_setpoint = setpoint;
}


void MotorController::stop()
{
    __disable_irq();
    m_setpoint = 0.0f;
    if (m_state == State::ALIGN || m_state == State::RUN)
    {
        set_state(State::IDLE);
    }
    __enable_irq();
}


bool MotorController::clear_fault()
{
    if (m_state != State::FAULT)
    {
        return false;
    }
    __disable_irq();
    if (m_faults & FAULT_ENCODER)
    {
        m_align.done = false;  // the zero is unknown after an encoder fault
    }
    m_faults = 0;
    m_setpoint = 0.0f;
    set_state(State::IDLE);
    __enable_irq();
    return true;
}


void MotorController::wait_for_host()
{
    __disable_irq();
    set_state(State::WAIT_HOST);
    __enable_irq();
}


void MotorController::host_connected()
{
    __disable_irq();
    if (m_state == State::WAIT_HOST)
    {
        set_state(State::IDLE);
    }
    __enable_irq();
}


void MotorController::host_lost()
{
    __disable_irq();
    if (m_state == State::IDLE)
    {
        set_state(State::WAIT_HOST);
    }
    __enable_irq();
}


void MotorController::timeout_fault()
{
    __disable_irq();
    if (m_state == State::ALIGN || m_state == State::RUN)
    {
        m_setpoint = 0.0f;
        enter_fault(FAULT_TIMEOUT);
    }
    __enable_irq();
}


bool MotorController::set_torque_mode(TorqueMode mode)
{
    if (mode == TorqueMode::CURRENT)
    {
        return false;  // needs the current sensing (development step 4)
    }
    if (m_state != State::IDLE)
    {
        return false;
    }
    m_mode = mode;
    return true;
}


// ---------------------------------------------------------------- main loop

void MotorController::service(float dt_s)
{
    static uint32_t analog_ms = 0;
    if (++analog_ms >= ANALOG_PERIOD_MS)
    {
        analog_ms = 0;
        m_analog.sample();
    }

    m_encoder.update(dt_s);

    const State s = m_state;
    if (s != State::ALIGN && s != State::RUN)
    {
        return;
    }
    const float vbus = m_analog.vbus_v();
    if (vbus < m_limits.vbus_min_v)
    {
        enter_fault(FAULT_UNDERVOLTAGE);
    }
    else if (vbus > m_limits.vbus_max_v)
    {
        enter_fault(FAULT_OVERVOLTAGE);
    }
    else if (m_analog.temperature_c() > m_limits.temp_max_c)
    {
        enter_fault(FAULT_OVERTEMP);
    }
    else if (s == State::RUN && std::fabs(m_encoder.velocity_rad_s()) > m_limits.speed_rad_s)
    {
        enter_fault(FAULT_OVERSPEED);
    }
}


float MotorController::angle_rad() const
{
    return static_cast<float>(m_encoder.counts()) * foc::TWO_PI / static_cast<float>(m_encoder.counts_per_rev());
}


// ---------------------------------------------------------------- FOC loop (ISR)

void MotorController::pwm_update_callback(void* context)
{
    static_cast<MotorController*>(context)->on_pwm_update();
}


float MotorController::electrical_angle(uint32_t count) const
{
    const uint32_t cpr = m_encoder.counts_per_rev();
    const uint32_t from_zero = (count + cpr - m_align.zero_count) % cpr;
    const float mech = static_cast<float>(from_zero) / static_cast<float>(cpr);  // 0..1 revolution
    return foc::wrap_2pi(static_cast<float>(m_align.direction) * static_cast<float>(m_pole_pairs)
                         * mech * foc::TWO_PI);
}


void MotorController::on_pwm_update()
{
    TIM1->SR = ~TIM_SR_UIF;
    const uint32_t count = m_encoder.raw_count();

    switch (m_state)
    {
        case State::ALIGN:
            align_step(count);
            break;

        case State::RUN:
        {
            // VOLTAGE mode: setpoint is the q-axis voltage, d-axis voltage 0
            float u_q = m_setpoint;
            const float lim = m_limits.voltage_v;
            u_q = u_q > lim ? lim : (u_q < -lim ? -lim : u_q);
            m_u_q = u_q;
            const foc::Duty d = foc::voltage_to_duty(0.0f, u_q, electrical_angle(count), m_analog.vbus_v());
            m_pwm.set_duty(d.a, d.b, d.c);
            break;
        }

        default:
            break;  // outputs are off
    }
}


void MotorController::align_step(uint32_t count)
{
    const uint32_t t = m_align_tick++;
    const uint32_t n_ramp  = static_cast<uint32_t>(ALIGN_RAMP_S * m_ticks_per_s);
    const uint32_t n_sweep = static_cast<uint32_t>(ALIGN_SWEEP_S * m_ticks_per_s);
    const uint32_t n_hold  = static_cast<uint32_t>(ALIGN_HOLD_S * m_ticks_per_s);
    const uint32_t n_down  = static_cast<uint32_t>(ALIGN_DOWN_S * m_ticks_per_s);

    const uint32_t t_fwd  = n_ramp;
    const uint32_t t_back = t_fwd + n_sweep;
    const uint32_t t_hold = t_back + n_sweep;
    const uint32_t t_down = t_hold + n_hold;
    const uint32_t t_end  = t_down + n_down;

    float u_d = m_align_voltage;
    float theta = 0.0f;

    if (t < t_fwd)
    {
        u_d = m_align_voltage * static_cast<float>(t) / static_cast<float>(n_ramp);
    }
    else if (t < t_back)
    {
        if (t == t_fwd)
        {
            m_align_start_count = count;  // rotor sits at electrical 0 now
        }
        theta = foc::TWO_PI * static_cast<float>(t - t_fwd) / static_cast<float>(n_sweep);
    }
    else if (t < t_hold)
    {
        if (t == t_back)
        {
            m_align_mid_count = count;    // one electrical revolution later
        }
        theta = foc::TWO_PI * (1.0f - static_cast<float>(t - t_back) / static_cast<float>(n_sweep));
    }
    else if (t < t_down)
    {
        theta = 0.0f;
    }
    else if (t < t_end)
    {
        if (t == t_down)
        {
            m_align.zero_count = count;   // rotor at electrical 0 after the hold
        }
        u_d = m_align_voltage * static_cast<float>(t_end - t) / static_cast<float>(n_down);
    }
    else
    {
        // Encoder check: one electrical revolution must move the rotor by about cpr / pole pairs
        const int32_t sweep = m_encoder.wrap_diff(m_align_start_count, m_align_mid_count);
        const int32_t expected = static_cast<int32_t>(m_encoder.counts_per_rev() / m_pole_pairs);
        const int32_t magnitude = sweep < 0 ? -sweep : sweep;
        m_align.sweep_counts = sweep;
        if (magnitude < expected / 2 || magnitude > expected * 3 / 2)
        {
            enter_fault(FAULT_ENCODER);  // no or wrong encoder signals, or wrong pole pair count
            return;
        }
        m_align.direction = sweep > 0 ? 1 : -1;
        m_align.done = true;
        set_state(State::IDLE);
        return;
    }

    // Open loop: the field at angle theta pulls the rotor's d-axis there
    const foc::Duty d = foc::voltage_to_duty(u_d, 0.0f, theta, m_analog.vbus_v());
    m_pwm.set_duty(d.a, d.b, d.c);
}
