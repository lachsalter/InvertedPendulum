#include "rotor_encoder.hpp"

namespace
{
constexpr float TWO_PI = 6.283185307f;
}


RotorEncoder::RotorEncoder(const RotorEncoderConfig& config):
    m_config(config)
{
}


void RotorEncoder::initialize()
{
    TIM_TypeDef* tim = m_config.instance;

    hw::enable_clock(tim);
    hw::configure_af(m_config.a);
    hw::configure_af(m_config.b);
    if (has_index())
    {
        hw::configure_af(m_config.index);
    }

    // Stop and drop whatever CubeMX's MX_TIMx_Init configured
    tim->CR1  = 0;
    tim->DIER = 0;
    tim->CCER = 0;  // channels off while their mode changes

    const uint32_t f = m_config.filter & 0xFu;
    // CH1/CH2 as inputs on their own pins (CCxS = 01), with digital filter
    tim->CCMR1 = (1u << TIM_CCMR1_CC1S_Pos) | (f << TIM_CCMR1_IC1F_Pos)
               | (1u << TIM_CCMR1_CC2S_Pos) | (f << TIM_CCMR1_IC2F_Pos);
    // CH3: input capture of CNT on the rising edge of the index pulse
    tim->CCMR2 = has_index() ? ((1u << TIM_CCMR2_CC3S_Pos) | (f << TIM_CCMR2_IC3F_Pos)) : 0u;
    tim->CCER = has_index() ? TIM_CCER_CC3E : 0u;

    tim->SMCR = 3u << TIM_SMCR_SMS_Pos;     // encoder mode 3: count on TI1FP1 and TI2FP2 edges
    tim->PSC  = 0;
    tim->ARR  = m_config.counts_per_rev - 1u;  // wrap at exactly one revolution
    tim->EGR  = TIM_EGR_UG;                 // load PSC/ARR
    tim->CNT  = 0;
    tim->SR   = 0;
    tim->CR1  = TIM_CR1_CEN;

    m_last_raw = 0;
    m_counts = 0;
    m_velocity = 0.0f;
    m_index_seen = false;
}


int32_t RotorEncoder::wrap_diff(uint32_t a, uint32_t b) const
{
    const int32_t cpr = static_cast<int32_t>(m_config.counts_per_rev);
    int32_t d = static_cast<int32_t>(b) - static_cast<int32_t>(a);
    if (d > cpr / 2)  d -= cpr;
    if (d < -cpr / 2) d += cpr;
    return d;
}


void RotorEncoder::update(float dt_s)
{
    TIM_TypeDef* tim = m_config.instance;

    if (has_index() && (tim->SR & TIM_SR_CC3IF))
    {
        m_index_raw = tim->CCR3;  // reading CCR3 clears CC3IF
        m_index_seen = true;
    }

    const uint32_t raw = tim->CNT;
    const int32_t delta = wrap_diff(m_last_raw, raw);  // < half a revolution between calls
    m_last_raw = raw;
    m_counts += delta;

    if (dt_s > 0.0f)
    {
        m_velocity = static_cast<float>(delta) * TWO_PI / (static_cast<float>(m_config.counts_per_rev) * dt_s);
    }
}
