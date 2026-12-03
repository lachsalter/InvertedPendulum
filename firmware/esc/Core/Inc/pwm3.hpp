// #########################################################
// ################# Three-phase PWM (TIM1) ################
// #########################################################
#ifndef PWM3_HPP
#define PWM3_HPP

#ifdef __cplusplus

#include "hw.hpp"

struct Pwm3Config
{
    TIM_TypeDef* instance;   // advanced timer with complementary outputs (TIM1/TIM8)
    GpioPin high[3];         // CH1, CH2, CH3   -> high-side gate inputs U, V, W
    GpioPin low[3];          // CH1N, CH2N, CH3N -> low-side gate inputs U, V, W
    uint32_t pwm_hz;         // switching frequency
    uint32_t deadtime_ns;    // gap between high- and low-side switching
};

/*
    Centre-aligned complementary PWM for the three half-bridges.

    - Duty d in 0..1 is the high-side on-time fraction of a phase; the low side gets the
      complement minus the dead time. Both gate inputs are active high (L6387E).
    - Centre-aligned: all phases switch symmetrically around the middle of the period,
      and at the counter valley all low sides conduct (later: shunt sampling point).
    - Disabled (MOE = 0): both outputs of every phase forced low (OSSI = 1, OISx = 0),
      i.e. all transistors off.
    - The update interrupt fires once per PWM period (repetition counter), at the
      counter valley; the owner registers it via irq_dispatcher.
    - Duty values are preloaded and take effect at the next period boundary.
*/
class Pwm3
{
    public:
        explicit Pwm3(const Pwm3Config& config);
        void initialize();

        void set_duty(float a, float b, float c);   // ISR-safe
        void enable();                              // outputs on (MOE)
        void disable();                             // all transistors off
        bool enabled() const { return m_config.instance->BDTR & TIM_BDTR_MOE; }
        void enable_update_interrupt(IRQn_Type irqn, uint32_t priority);

        uint32_t period_ticks() const { return m_arr; }
        uint32_t pwm_hz() const { return m_config.pwm_hz; }
        uint32_t deadtime_ns_actual() const { return m_deadtime_ns; }

    private:
        const Pwm3Config m_config;
        uint32_t m_arr = 0;
        uint32_t m_deadtime_ns = 0;

        static uint32_t deadtime_dtg(uint32_t deadtime_ns, uint32_t f_tim_hz, uint32_t& actual_ns);
};

#endif
#endif // PWM3_HPP
