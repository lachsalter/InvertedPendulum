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

// ---------------------------------------------------------------- UART register access
// Chip-specific part of the shared UARTCom (firmware/common/com.cpp).
// STM32G4: ISR/RDR/TDR/ICR, FIFO mode on.
//
// FIFO mode: 8 bytes deep in each direction. At 1 Mbaud a byte arrives every 10 us,
// and the RX interrupt (priority 3) waits while the 25 kHz FOC interrupt (priority 1)
// runs. Without the FIFO, a FOC interrupt longer than one byte time lost bytes (in
// ALIGN/RUN about 3 of 4 commands); with it, the RX interrupt may be delayed up to 80 us.

// 8N1, transmitter and receiver on, FIFOs on, RX interrupt on (RX FIFO not empty; also covers an overrun)
inline void uart_start(USART_TypeDef* uart, uint32_t brr)
{
    uart->CR1 = 0;  // UE = 0: BRR, the frame format and FIFOEN may only change while disabled
    uart->CR2 = 0;  // 1 stop bit
    uart->CR3 = 0;  // no flow control, no FIFO threshold interrupts
    uart->BRR = brr;
    uart->ICR = 0xFFFFFFFFu;  // clear stale error flags
    uart->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    uart->CR1 |= USART_CR1_UE;
    while (!(uart->ISR & USART_ISR_TEACK)) { __NOP(); }
    while (!(uart->ISR & USART_ISR_REACK)) { __NOP(); }
}

inline void uart_stop(USART_TypeDef* uart)
{
    uart->CR1 &= ~(USART_CR1_RE | USART_CR1_TE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE);
}

// A received byte is waiting. An overrun (ORE) is cleared here through ICR; the byte
// in RDR is still valid and is read by uart_read().
inline bool uart_rx_pending(USART_TypeDef* uart)
{
    if (uart->ISR & USART_ISR_ORE)
    {
        uart->ICR = USART_ICR_ORECF;
    }
    return uart->ISR & USART_ISR_RXNE_RXFNE;
}
inline uint8_t uart_read(USART_TypeDef* uart) { return static_cast<uint8_t>(uart->RDR); }
inline bool uart_tx_empty(USART_TypeDef* uart) { return uart->ISR & USART_ISR_TXE_TXFNF; }
inline bool uart_tx_complete(USART_TypeDef* uart) { return uart->ISR & USART_ISR_TC; }
inline void uart_write(USART_TypeDef* uart, uint8_t byte) { uart->TDR = byte; }

inline void uart_tx_irq(USART_TypeDef* uart, bool on)
{
    if (on) uart->CR1 |= USART_CR1_TXEIE_TXFNFIE;
    else    uart->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
}
inline bool uart_tx_irq_enabled(USART_TypeDef* uart) { return uart->CR1 & USART_CR1_TXEIE_TXFNFIE; }

// All UART interrupts off; returns the previous state for uart_irqs_restore()
inline uint32_t uart_irqs_off(USART_TypeDef* uart)
{
    const uint32_t cr1 = uart->CR1;
    uart->CR1 = cr1 & ~(USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE);
    return cr1;
}
inline void uart_irqs_restore(USART_TypeDef* uart, uint32_t state) { uart->CR1 = state; }

}  // namespace hw

#endif // HW_HPP
