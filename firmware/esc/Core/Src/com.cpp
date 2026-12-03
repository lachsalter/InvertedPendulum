#include "com.hpp"
#include "irq_dispatcher.hpp"


// #########################################################
// ################# UART Device ###########################
// #########################################################

UARTCom::UARTCom(const UARTConfig& config):
    m_config(config)
{
    register_irq_handler(m_config.irqn, &UARTCom::uart_callback, this);
}


void UARTCom::initialize()
{
    USART_TypeDef* uart = m_config.instance;

    hw::enable_clock(uart);
    hw::configure_af(m_config.tx);
    hw::configure_af(m_config.rx, true);  // pull-up keeps RX idle-high when nothing is connected

    uart->CR1 = 0;  // UE = 0: BRR and the frame format may only change while disabled
    uart->CR2 = 0;  // 1 stop bit
    uart->CR3 = 0;  // no flow control, FIFO mode off
    // 16x oversampling: BRR = f_ck / baud, rounded
    const uint32_t f_ck = hw::bus_clock_hz(uart);
    uart->BRR = (f_ck + m_config.baudrate / 2u) / m_config.baudrate;
    uart->ICR = 0xFFFFFFFFu;  // clear stale error flags
    // 8 data bits, no parity; RXNEIE also enables the overrun interrupt
    uart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE;
    uart->CR1 |= USART_CR1_UE;
    while (!(uart->ISR & USART_ISR_TEACK)) { __NOP(); }
    while (!(uart->ISR & USART_ISR_REACK)) { __NOP(); }

    NVIC_SetPriority(m_config.irqn, 3);  // below the FOC loop (TIM1 update)
    NVIC_EnableIRQ(m_config.irqn);
}


void UARTCom::close()
{
    m_config.instance->CR1 &= ~(USART_CR1_RE | USART_CR1_TE);  // Disable receiver and transmitter
    m_config.instance->CR1 &= ~(USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE); // Disable all interrupts
    NVIC_DisableIRQ(m_config.irqn);
}


// ##### Read #####
void UARTCom::uart_callback(void* context)
{
    // Note: uart has only one interrupt line for all events
    UARTCom* self = static_cast<UARTCom*>(context);
    auto* uart = self->m_config.instance;

    uint32_t isr = uart->ISR;
    uint32_t cr1 = uart->CR1;

    if (isr & USART_ISR_ORE)
    {
        uart->ICR = USART_ICR_ORECF;  // the byte in RDR is still valid, read below
    }

    if (isr & USART_ISR_RXNE_RXFNE)
    {
        self->handle_rx_byte();
    }

    if ((isr & USART_ISR_TXE_TXFNF) && (cr1 & USART_CR1_TXEIE_TXFNFIE))   // Check if TXE flag is set and interrupt enabled
    {
        self->send_tx_byte();
    }
}


void UARTCom::handle_rx_byte()
{
    uint8_t byte = static_cast<uint8_t>(m_config.instance->RDR); // Read received byte, clears RXNE flag
    m_rx_buffer.write(byte);  // dropped if the buffer is full
}


void UARTCom::send_tx_byte()
{
    // Send a single byte from the tx buffer
    uint8_t byte = 0;
    if (m_tx_buffer.pop(byte))
    {
        m_config.instance->TDR = byte;
    }
    else
    {
        m_config.instance->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
    }
}


size_t UARTCom::rx_data(uint8_t* buffer, size_t length)
{
    // Read up to 'length' received bytes from rx buffer
    return m_rx_buffer.read_n(buffer, length);
}


// ##### Write #####
void UARTCom::tx_data_blocking(const uint8_t* data, size_t length)
{
    uint32_t cr1_state = m_config.instance->CR1;
    m_config.instance->CR1 &= ~(USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE); // Disable all interrupts during blocking tx

    for (size_t n = 0; n < length; n++)
    {
        while (!(m_config.instance->ISR & USART_ISR_TXE_TXFNF)) { __NOP(); } // Wait until transmit data register empty
        m_config.instance->TDR = data[n];
    }
    while (!(m_config.instance->ISR & USART_ISR_TC)) { __NOP(); } // Wait until transmission complete

    m_config.instance->CR1 = cr1_state; // Restore interrupt state
}


void UARTCom::tx_data(const uint8_t* data, size_t length)
{
    /* send data interrupt-driven by filling the tx buffer and
    then kicking off the tx via the TXE interrupt. */
    for (size_t n = 0; n < length; n++)
    {
        if (!m_tx_buffer.write(data[n]))
        {
            break;  // buffer full: drop the rest
        }
    }

    // Always (re-)enable TXEIE: the ISR may have drained the buffer and disabled it
    // between an "is it idle?" check and the writes above. Setting it while a
    // transmission is running is harmless.
    m_config.instance->CR1 |= USART_CR1_TXEIE_TXFNFIE;
}
