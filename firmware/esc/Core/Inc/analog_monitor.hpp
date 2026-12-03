// #########################################################
// ################# Bus voltage and temperature ###########
// #########################################################
#ifndef ANALOG_MONITOR_HPP
#define ANALOG_MONITOR_HPP

#ifdef __cplusplus

#include "hw.hpp"

/*
    Slow measurements on ADC1, software-triggered single conversions from the main loop:
    - bus voltage on PA0 (ADC1_IN1), divider 169k/18k = 10.389
    - board temperature on PB14 (ADC1_IN5), NTC network: 1.4 V at 25 degC, 19 mV/degC
    (values from ST's B-G431B-ESC1 board description for the Motor Control SDK)

    ADC1's injected group stays free for the phase-current sampling triggered by TIM1.
*/
class AnalogMonitor
{
    public:
        void initialize();
        void sample();  // one conversion of each channel, blocking (~10 us)

        float vbus_v() const { return m_vbus; }  // ISR-safe read (aligned 32-bit)
        float temperature_c() const { return m_temp; }

    private:
        volatile float m_vbus = 0.0f;
        volatile float m_temp = 0.0f;

        static uint32_t convert(uint32_t channel);
};

#endif
#endif // ANALOG_MONITOR_HPP
