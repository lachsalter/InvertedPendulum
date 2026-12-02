// #########################################################
// ################# Microsecond timebase ##################
// #########################################################
#ifndef TIMEBASE_HPP
#define TIMEBASE_HPP

#ifdef __cplusplus

#include "hw.hpp"

/*
    Free-running 32-bit microsecond counter on TIM5 (internal only, no pins).
    Wraps after 2^32 us (~71.6 min); differences of uint32_t timestamps stay correct
    across the wrap.
*/
namespace timebase
{

inline void initialize()
{
    hw::enable_clock(TIM5);
    TIM5->CR1  = 0;
    TIM5->SMCR = 0;
    TIM5->DIER = 0;
    TIM5->PSC  = hw::bus_clock_hz(TIM5) / 1000000u - 1u;  // 1 MHz tick
    TIM5->ARR  = 0xFFFFFFFFu;
    TIM5->EGR  = TIM_EGR_UG;  // load PSC
    TIM5->CNT  = 0;
    TIM5->SR   = 0;
    TIM5->CR1  = TIM_CR1_CEN;
}

inline uint32_t now_us()
{
    return TIM5->CNT;
}

}  // namespace timebase

#endif
#endif // TIMEBASE_HPP
