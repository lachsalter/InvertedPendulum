#include "analog_monitor.hpp"

namespace
{
constexpr uint32_t CH_VBUS = 1;   // PA0
constexpr uint32_t CH_NTC  = 5;   // PB14
constexpr float VREF = 3.3f;
constexpr float VBUS_DIVIDER = 10.389f;
constexpr float NTC_V0 = 1.4f;     // V at T0
constexpr float NTC_T0 = 25.0f;    // degC
constexpr float NTC_GAIN = 0.019f; // V/degC

void delay_cycles(uint32_t n)
{
    while (n--) { __NOP(); }
}
}  // namespace


void AnalogMonitor::initialize()
{
    hw::configure_analog(GPIOA, 0);
    hw::configure_analog(GPIOB, 14);

    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    (void)RCC->AHB2ENR;
    // Synchronous clock HCLK/4 = 42.5 MHz (ADC max 60 MHz), independent of the PLL setup
    ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | (3u << ADC_CCR_CKMODE_Pos);

    // From whatever state MX_ADC1_Init left: disable, exit deep power-down, regulator on
    if (ADC1->CR & ADC_CR_ADEN)
    {
        ADC1->CR |= ADC_CR_ADDIS;
        while (ADC1->CR & ADC_CR_ADEN) { __NOP(); }
    }
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |= ADC_CR_ADVREGEN;
    delay_cycles(SystemCoreClock / 50000u);  // t_ADCVREG_STUP = 20 us

    // Single-ended calibration
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) { __NOP(); }
    delay_cycles(64);  // a few ADC clocks before ADEN

    ADC1->CFGR = 0;  // 12 bit, right-aligned, single conversion, software trigger
    // Long sampling for the high-impedance dividers (VBUS ~16 kOhm): 640.5 ADC cycles
    ADC1->SMPR1 = (7u << ADC_SMPR1_SMP1_Pos) | (7u << ADC_SMPR1_SMP5_Pos);

    ADC1->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) { __NOP(); }

    sample();
}


uint32_t AnalogMonitor::convert(uint32_t channel)
{
    ADC1->SQR1 = (channel << ADC_SQR1_SQ1_Pos);  // L = 0: one conversion
    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;
    while (!(ADC1->ISR & ADC_ISR_EOC)) { __NOP(); }
    return ADC1->DR;  // reading DR clears EOC
}


void AnalogMonitor::sample()
{
    const float v_bus_pin = static_cast<float>(convert(CH_VBUS)) * VREF / 4095.0f;
    const float v_ntc = static_cast<float>(convert(CH_NTC)) * VREF / 4095.0f;
    m_vbus = v_bus_pin * VBUS_DIVIDER;
    m_temp = NTC_T0 + (v_ntc - NTC_V0) / NTC_GAIN;
}
