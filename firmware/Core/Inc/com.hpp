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
    GpioPin tx;  // configured here, so the USART does not have to be set up in CubeMX
    GpioPin rx;
};


/*
    STM32F4 port of ring_box's UARTCom (STM32L4): same interface, F4 USART registers
    (SR/DR instead of ISR/RDR/TDR/ICR). The bus clock is read from RCC instead of being
    passed in, so a clock change in CubeMX keeps the baud rate right.
    Not ported yet: the IDLE-line message framing and the error events, which depend on
    ring_box's event_queue.
*/
class UARTCom
{
    public:
        static void uart_callback(void* context);

        UARTCom(const UARTConfig& config);
        void initialize();
        void tx_data_blocking(const uint8_t* data, size_t length);
        void rx_data(uint8_t* buffer, size_t length);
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
