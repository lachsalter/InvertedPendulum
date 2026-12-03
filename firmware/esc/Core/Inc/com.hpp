#ifndef COM_HPP
#define COM_HPP

extern "C"
{
    #include "main.h"
}

#ifdef __cplusplus

#include <cstddef>
#include "hw.hpp"
#include "ring_buffer.hpp"

#define UART_BUFFER_SIZE 512


struct UARTConfig
{
    USART_TypeDef* instance;
    IRQn_Type irqn;
    uint32_t baudrate;
    GpioPin tx;  // configured here, overrides CubeMX's MX_USARTx_UART_Init
    GpioPin rx;
};


/*
    STM32G4 port of ring_box's UARTCom (STM32L4). The G4 USART has the same register
    layout as the L4 (ISR/RDR/TDR/ICR), with the FIFO-aware flag names. Differences to
    ring_box: pins and clock configured here, bus clock read from RCC, interrupt-driven
    transmission always re-arms TXEIE (fixes a race with an ISR that just drained the
    buffer), no IDLE framing and no error events (no event_queue in this project).
*/
class UARTCom
{
    public:
        static void uart_callback(void* context);

        UARTCom(const UARTConfig& config);
        void initialize();
        void tx_data_blocking(const uint8_t* data, size_t length);
        size_t rx_data(uint8_t* buffer, size_t length);
        void tx_data(const uint8_t* data, size_t length);
        size_t tx_space() { return UART_BUFFER_SIZE - 1 - m_tx_buffer.available(); }  // ring buffer keeps one slot free
        void close();

    private:
        const UARTConfig m_config;
        RingBuffer<uint8_t, UART_BUFFER_SIZE> m_rx_buffer;
        RingBuffer<uint8_t, UART_BUFFER_SIZE> m_tx_buffer;

        void handle_rx_byte();
        void send_tx_byte();
};


#endif
#endif
