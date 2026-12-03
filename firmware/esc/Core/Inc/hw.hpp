// #########################################################
// ################# STM32G4 pin/clock helpers ##############
// #########################################################
// Chip-specific layer for the register-level classes: everything that differs
// between STM32 families (RCC enable bits, bus clocks, GPIO AF layout) lives here.
// Same interface as firmware/main's hw.hpp (STM32F4).
#ifndef HW_HPP
#define HW_HPP

#include <cstdint>
#include "stm32g4xx.h"

// One MCU pin in alternate-function mode
struct GpioPin
{
    GPIO_TypeDef* port;   // nullptr: pin not used
    uint8_t pin;          // 0..15
    uint8_t af;           // alternate function number, AF0..AF15
};

namespace hw
{

inline void enable_gpio_clock(GPIO_TypeDef* port)
{
    // GPIOA, GPIOB, ... are 0x400 apart, in the same order as their AHB2ENR bits
    const uint32_t index = (reinterpret_cast<uintptr_t>(port) - GPIOA_BASE) / 0x400u;
    RCC->AHB2ENR |= 1u << index;
    (void)RCC->AHB2ENR;  // read back: let the clock enable take effect
}

inline void configure_af(const GpioPin& p, bool pull_up = false, bool fast = false)
{
    enable_gpio_clock(p.port);
    const uint32_t shift2 = 2u * p.pin;
    p.port->PUPDR = (p.port->PUPDR & ~(3u << shift2)) | ((pull_up ? 1u : 0u) << shift2);
    p.port->OSPEEDR = (p.port->OSPEEDR & ~(3u << shift2)) | ((fast ? 2u : 0u) << shift2);
    const uint32_t shift4 = 4u * (p.pin % 8u);
    p.port->AFR[p.pin / 8u] = (p.port->AFR[p.pin / 8u] & ~(0xFu << shift4))
                            | (static_cast<uint32_t>(p.af) << shift4);
    p.port->MODER = (p.port->MODER & ~(3u << shift2)) | (2u << shift2);
}

inline void configure_output(GPIO_TypeDef* port, uint8_t pin)
{
    enable_gpio_clock(port);
    const uint32_t shift2 = 2u * pin;
    port->MODER = (port->MODER & ~(3u << shift2)) | (1u << shift2);
}

inline void configure_analog(GPIO_TypeDef* port, uint8_t pin)
{
    enable_gpio_clock(port);
    const uint32_t shift2 = 2u * pin;
    port->PUPDR &= ~(3u << shift2);
    port->MODER |= 3u << shift2;
}

inline uint32_t pclk1_hz()
{
    const uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    return SystemCoreClock >> APBPrescTable[ppre1];
}

inline uint32_t pclk2_hz()
{
    const uint32_t ppre2 = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    return SystemCoreClock >> APBPrescTable[ppre2];
}

inline bool on_apb2(const void* periph)
{
    return reinterpret_cast<uintptr_t>(periph) >= APB2PERIPH_BASE
        && reinterpret_cast<uintptr_t>(periph) < AHB1PERIPH_BASE;
}

// Clock of a USART: its APB bus clock (CCIPR USARTxSEL left at the reset value PCLK)
inline uint32_t bus_clock_hz(const USART_TypeDef* uart)
{
    return on_apb2(uart) ? pclk2_hz() : pclk1_hz();
}

// Clock of a timer: its APB bus clock, doubled if that APB prescaler is not 1
inline uint32_t bus_clock_hz(const TIM_TypeDef* tim)
{
    const bool apb2 = on_apb2(tim);
    const uint32_t ppre = apb2 ? (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos
                               : (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    const uint32_t pclk = apb2 ? pclk2_hz() : pclk1_hz();
    return (ppre < 4u) ? pclk : 2u * pclk;  // PPREx < 0b100: not divided
}

inline void enable_clock(const TIM_TypeDef* tim)
{
    if      (tim == TIM1) RCC->APB2ENR  |= RCC_APB2ENR_TIM1EN;
    else if (tim == TIM2) RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    else if (tim == TIM3) RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;
    else if (tim == TIM4) RCC->APB1ENR1 |= RCC_APB1ENR1_TIM4EN;
    else if (tim == TIM8) RCC->APB2ENR  |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB1ENR1;
    (void)RCC->APB2ENR;
}

inline void enable_clock(const USART_TypeDef* uart)
{
    if      (uart == USART1) RCC->APB2ENR  |= RCC_APB2ENR_USART1EN;
    else if (uart == USART2) RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    else if (uart == USART3) RCC->APB1ENR1 |= RCC_APB1ENR1_USART3EN;
    (void)RCC->APB1ENR1;
    (void)RCC->APB2ENR;
}

}  // namespace hw

#endif // HW_HPP
