#ifndef COM_HPP
#define COM_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "hw.hpp"
#include "ring_buffer.hpp"

#define UART_BUFFER_SIZE 512


struct UARTConfig
{
    USART_TypeDef* instance;
    IRQn_Type irqn;
    uint32_t baudrate;
    GpioPin tx;  // configured here, so the USART does not have to be set up in CubeMX
    GpioPin rx;
    uint32_t irq_priority = 2;
};


/*
    Interrupt-driven UART with RX and TX ring buffers, shared by both firmwares.

    Based on ring_box's UARTCom (STM32L4). The chip-specific register access (F4: SR/DR,
    G4: ISR/RDR/TDR/ICR) lives in each firmware's hw.hpp as hw::uart_* functions; this
    class only holds the logic. Differences to ring_box: pins and clock configured here,
    bus clock read from RCC, tx_data() always re-arms the TX interrupt (fixes a race with
    an ISR that just drained the buffer), no IDLE framing and no error events (no
    event_queue in this project).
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
