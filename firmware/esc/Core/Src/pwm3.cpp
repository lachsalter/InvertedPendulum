#include "pwm3.hpp"


Pwm3::Pwm3(const Pwm3Config& config):
    m_config(config)
{
}


// BDTR.DTG encoding (t_DTS = 1/f_tim with CKD = 0), smallest encodable value >= request
uint32_t Pwm3::deadtime_dtg(uint32_t deadtime_ns, uint32_t f_tim_hz, uint32_t& actual_ns)
{
    const uint64_t ticks = (static_cast<uint64_t>(deadtime_ns) * f_tim_hz + 999999999ull) / 1000000000ull;
    uint32_t dtg, eff_ticks;
    if (ticks <= 127)
    {
        dtg = static_cast<uint32_t>(ticks);                          // DT = DTG
        eff_ticks = dtg;
    }
    else if (ticks <= 2 * (64 + 63))
    {
        const uint32_t x = static_cast<uint32_t>((ticks + 1) / 2) - 64;   // DT = (64 + x) * 2
        dtg = 0x80u | x;
        eff_ticks = (64 + x) * 2;
    }
    else if (ticks <= 8 * (32 + 31))
    {
        const uint32_t x = static_cast<uint32_t>((ticks + 7) / 8) - 32;   // DT = (32 + x) * 8
        dtg = 0xC0u | x;
        eff_ticks = (32 + x) * 8;
    }
    else
    {
        const uint32_t x = static_cast<uint32_t>((ticks + 15) / 16) - 32; // DT = (32 + x) * 16
        dtg = 0xE0u | (x > 31 ? 31 : x);
        eff_ticks = (32 + (x > 31 ? 31 : x)) * 16;
    }
    actual_ns = static_cast<uint32_t>((static_cast<uint64_t>(eff_ticks) * 1000000000ull) / f_tim_hz);
    return dtg;
}


void Pwm3::initialize()
{
    TIM_TypeDef* tim = m_config.instance;
    hw::enable_clock(tim);

    // Outputs off before the pins switch to the timer
    tim->BDTR = 0; 
    tim->CR1 = 0;

    const uint32_t f_tim = hw::bus_clock_hz(tim);
    // Centre-aligned: the counter runs up and down, one period = 2 * ARR ticks
    m_arr = f_tim / (2u * m_config.pwm_hz);

    tim->PSC = 0;
    tim->ARR = m_arr;
    tim->RCR = 1;  // update event every 2nd under/overflow = once per PWM period
    tim->CCR1 = tim->CCR2 = tim->CCR3 = m_arr / 2;

    // CH1..CH3: PWM mode 1 (active while CNT < CCR), preload on
    tim->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE
               | (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    tim->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
    // Main and complementary outputs enabled, both active high
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE
              | TIM_CCER_CC3E | TIM_CCER_CC3NE;
    tim->CR2 = 0;  // OISx = OISxN = 0: idle level low on all outputs

    // Dead time; OSSR/OSSI: outputs driven to their inactive/idle level instead of floating
    const uint32_t dtg = deadtime_dtg(m_config.deadtime_ns, f_tim, m_deadtime_ns);
    tim->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI | (dtg << TIM_BDTR_DTG_Pos);

    tim->EGR = TIM_EGR_UG;  // load PSC, ARR, RCR and the preloaded CCRs
    tim->SR = 0;
    tim->CR1 = (1u << TIM_CR1_CMS_Pos) | TIM_CR1_ARPE | TIM_CR1_CEN;  // centre-aligned mode 1

    for (const GpioPin& p : m_config.high) { hw::configure_af(p, false, true); }
    for (const GpioPin& p : m_config.low)  { hw::configure_af(p, false, true); }
}


void Pwm3::set_duty(float a, float b, float c)
{
    auto ticks = [this](float d) -> uint32_t
    {
        d = d < 0.0f ? 0.0f : (d > 1.0f ? 1.0f : d);
        return static_cast<uint32_t>(d * static_cast<float>(m_arr) + 0.5f);
    };
    m_config.instance->CCR1 = ticks(a);
    m_config.instance->CCR2 = ticks(b);
    m_config.instance->CCR3 = ticks(c);
}


void Pwm3::enable()
{
    set_duty(0.5f, 0.5f, 0.5f);  // equal phases: zero voltage across the motor
    m_config.instance->BDTR |= TIM_BDTR_MOE;
}


void Pwm3::disable()
{
    m_config.instance->BDTR &= ~TIM_BDTR_MOE;
}


void Pwm3::enable_update_interrupt(IRQn_Type irqn, uint32_t priority)
{
    m_config.instance->SR = ~TIM_SR_UIF;
    m_config.instance->DIER |= TIM_DIER_UIE;
    NVIC_SetPriority(irqn, priority);
    NVIC_EnableIRQ(irqn);
}
