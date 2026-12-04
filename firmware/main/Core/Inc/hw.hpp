// #########################################################
// ################# STM32F4 pin/clock helpers ##############
// #########################################################
// Chip-specific layer for the register-level classes: everything that differs
// between STM32 families (RCC enable bits, bus clocks, GPIO AF layout) lives here.
#ifndef HW_HPP
#define HW_HPP

#include <cstdint>
#include "stm32f4xx.h"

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
    // GPIOA, GPIOB, ... are 0x400 apart, in the same order as their AHB1ENR bits
    const uint32_t index = (reinterpret_cast<uintptr_t>(port) - GPIOA_BASE) / 0x400u;
    RCC->AHB1ENR |= 1u << index;
    (void)RCC->AHB1ENR;  // read back: let the clock enable take effect
}

// open_drain: output stage only pulls low (I2C); otherwise push-pull
inline void configure_af(const GpioPin& p, bool pull_up = false, bool open_drain = false)
{
    enable_gpio_clock(p.port);
    const uint32_t shift2 = 2u * p.pin;
    p.port->PUPDR = (p.port->PUPDR & ~(3u << shift2)) | ((pull_up ? 1u : 0u) << shift2);
    if (open_drain) p.port->OTYPER |= 1u << p.pin;
    else            p.port->OTYPER &= ~(1u << p.pin);
    const uint32_t shift4 = 4u * (p.pin % 8u);
    p.port->AFR[p.pin / 8u] = (p.port->AFR[p.pin / 8u] & ~(0xFu << shift4))
                            | (static_cast<uint32_t>(p.af) << shift4);
    p.port->MODER = (p.port->MODER & ~(3u << shift2)) | (2u << shift2);
}

// Plain open-drain GPIO output (bit-banged I2C bus recovery), released (high) first
inline void configure_output_od(const GpioPin& p, bool pull_up = false)
{
    enable_gpio_clock(p.port);
    const uint32_t shift2 = 2u * p.pin;
    p.port->BSRR = 1u << p.pin;  // released before the pin becomes an output
    p.port->PUPDR = (p.port->PUPDR & ~(3u << shift2)) | ((pull_up ? 1u : 0u) << shift2);
    p.port->OTYPER |= 1u << p.pin;
    p.port->MODER = (p.port->MODER & ~(3u << shift2)) | (1u << shift2);
}

inline void gpio_write(const GpioPin& p, bool high) { p.port->BSRR = high ? (1u << p.pin) : (1u << (p.pin + 16u)); }
inline bool gpio_read(const GpioPin& p) { return p.port->IDR & (1u << p.pin); }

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

// Clock of a USART: its APB bus clock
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
    if      (tim == TIM1) RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    else if (tim == TIM2) RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    else if (tim == TIM3) RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    else if (tim == TIM4) RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;
    else if (tim == TIM5) RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    else if (tim == TIM8) RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB1ENR;
    (void)RCC->APB2ENR;
}

// Clock of an I2C: APB1 on the F4
inline uint32_t bus_clock_hz(const I2C_TypeDef*)
{
    return pclk1_hz();
}

inline uint32_t apb1_bit(const I2C_TypeDef* i2c)
{
    if (i2c == I2C1) return RCC_APB1ENR_I2C1EN;
    if (i2c == I2C2) return RCC_APB1ENR_I2C2EN;
    if (i2c == I2C3) return RCC_APB1ENR_I2C3EN;
    return 0u;
}

inline void enable_clock(const I2C_TypeDef* i2c)
{
    RCC->APB1ENR |= apb1_bit(i2c);
    (void)RCC->APB1ENR;
}

// Pulse the peripheral reset: all I2C registers back to their reset values
// (APB1RSTR and APB1ENR share the bit layout)
inline void reset(const I2C_TypeDef* i2c)
{
    RCC->APB1RSTR |= apb1_bit(i2c);
    (void)RCC->APB1RSTR;
    RCC->APB1RSTR &= ~apb1_bit(i2c);
}

inline void enable_clock(const USART_TypeDef* uart)
{
    if      (uart == USART1) RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    else if (uart == USART2) RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    else if (uart == USART3) RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    else if (uart == UART4)  RCC->APB1ENR |= RCC_APB1ENR_UART4EN;
    else if (uart == UART5)  RCC->APB1ENR |= RCC_APB1ENR_UART5EN;
    else if (uart == USART6) RCC->APB2ENR |= RCC_APB2ENR_USART6EN;
    (void)RCC->APB1ENR;
    (void)RCC->APB2ENR;
}

// ---------------------------------------------------------------- UART register access
// Chip-specific part of the shared UARTCom (firmware/common/com.cpp). STM32F4: SR/DR.

// 8N1, transmitter and receiver on, RX interrupt on (RXNEIE also covers an overrun)
inline void uart_start(USART_TypeDef* uart, uint32_t brr)
{
    uart->CR1 = 0;  // UE = 0 while the frame format changes
    uart->CR2 = 0;  // 1 stop bit
    uart->CR3 = 0;  // no flow control
    uart->BRR = brr;
    uart->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
}

inline void uart_stop(USART_TypeDef* uart)
{
    uart->CR1 &= ~(USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE | USART_CR1_TXEIE | USART_CR1_TCIE);
}

// A received byte is waiting. An overrun (ORE) is cleared by this SR read followed by
// the DR read in uart_read(); the byte in DR is still valid.
inline bool uart_rx_pending(USART_TypeDef* uart) { return uart->SR & (USART_SR_RXNE | USART_SR_ORE); }
inline uint8_t uart_read(USART_TypeDef* uart) { return static_cast<uint8_t>(uart->DR); }
inline bool uart_tx_empty(USART_TypeDef* uart) { return uart->SR & USART_SR_TXE; }
inline bool uart_tx_complete(USART_TypeDef* uart) { return uart->SR & USART_SR_TC; }
inline void uart_write(USART_TypeDef* uart, uint8_t byte) { uart->DR = byte; }

inline void uart_tx_irq(USART_TypeDef* uart, bool on)
{
    if (on) uart->CR1 |= USART_CR1_TXEIE;
    else    uart->CR1 &= ~USART_CR1_TXEIE;
}
inline bool uart_tx_irq_enabled(USART_TypeDef* uart) { return uart->CR1 & USART_CR1_TXEIE; }

// All UART interrupts off; returns the previous state for uart_irqs_restore()
inline uint32_t uart_irqs_off(USART_TypeDef* uart)
{
    const uint32_t cr1 = uart->CR1;
    uart->CR1 = cr1 & ~(USART_CR1_RXNEIE | USART_CR1_TXEIE | USART_CR1_TCIE);
    return cr1;
}
inline void uart_irqs_restore(USART_TypeDef* uart, uint32_t state) { uart->CR1 = state; }

}  // namespace hw

#endif // HW_HPP
