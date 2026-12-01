#include "encoder.hpp"

namespace
{
constexpr float TWO_PI = 6.283185307f;
}


Encoder::Encoder(const EncoderConfig& config):
    m_config(config)
{
}


void Encoder::initialize()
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
    // CC1P inverts A and thereby the counting direction; CCxNP must stay 0 in encoder mode
    tim->CCER = (m_config.invert ? TIM_CCER_CC1P : 0u) | (has_index() ? TIM_CCER_CC3E : 0u);

    tim->SMCR = 3u << TIM_SMCR_SMS_Pos;  // encoder mode 3: count on TI1FP1 and TI2FP2 edges
    tim->PSC  = 0;
    tim->ARR  = 0xFFFFu;                 // 16 bit on every timer, see update()
    tim->EGR  = TIM_EGR_UG;              // load PSC/ARR
    tim->CNT  = 0;
    tim->SR   = 0;
    tim->CR1  = TIM_CR1_CEN;

    m_last_cnt = 0;
    m_counts = 0;
    m_velocity = 0.0f;
    m_index_seen = false;
    m_index_counts = 0;
}


void Encoder::update(float dt_s)
{
    TIM_TypeDef* tim = m_config.instance;

    // Read the index capture before CNT so it can be placed relative to the last position
    const bool index_pending = has_index() && (tim->SR & TIM_SR_CC3IF);
    const uint16_t index_cnt = index_pending ? static_cast<uint16_t>(tim->CCR3) : 0u;  // reading CCR3 clears CC3IF
    const uint16_t cnt = static_cast<uint16_t>(tim->CNT);

    if (index_pending)
    {
        m_index_counts = m_counts + static_cast<int16_t>(index_cnt - m_last_cnt);
        m_index_seen = true;
    }

    // Signed 16-bit difference: correct across counter wrap-around in both directions
    const int16_t delta = static_cast<int16_t>(cnt - m_last_cnt);
    m_last_cnt = cnt;
    m_counts += delta;

    if (dt_s > 0.0f)
    {
        m_velocity = static_cast<float>(delta) * TWO_PI / (static_cast<float>(m_config.counts_per_rev) * dt_s);
    }
}


float Encoder::angle_rad() const
{
    return static_cast<float>(m_counts) * TWO_PI / static_cast<float>(m_config.counts_per_rev);
}
