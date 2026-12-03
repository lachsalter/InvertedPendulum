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

    // 16x oversampling: BRR = f_ck / baud, rounded; 8 data bits, no parity, 1 stop bit
    const uint32_t f_ck = hw::bus_clock_hz(uart);
    hw::uart_start(uart, (f_ck + m_config.baudrate / 2u) / m_config.baudrate);

    NVIC_SetPriority(m_config.irqn, m_config.irq_priority);
    NVIC_EnableIRQ(m_config.irqn);
}


void UARTCom::close()
{
    hw::uart_stop(m_config.instance);
    NVIC_DisableIRQ(m_config.irqn);
}


// ##### Read #####
void UARTCom::uart_callback(void* context)
{
    // Note: uart has only one interrupt line for all events
    UARTCom* self = static_cast<UARTCom*>(context);
    auto* uart = self->m_config.instance;

    // Drain everything received: one byte on the F4, up to the whole RX FIFO on the G4
    while (hw::uart_rx_pending(uart))  // also clears an overrun; the byte is still valid
    {
        self->handle_rx_byte();
    }

    if (hw::uart_tx_empty(uart) && hw::uart_tx_irq_enabled(uart))
    {
        self->send_tx_byte();
    }
}


void UARTCom::handle_rx_byte()
{
    m_rx_buffer.write(hw::uart_read(m_config.instance));  // dropped if the buffer is full
}


void UARTCom::send_tx_byte()
{
    // Send a single byte from the tx buffer
    uint8_t byte = 0;
    if (m_tx_buffer.pop(byte))
    {
        hw::uart_write(m_config.instance, byte);
    }
    else
    {
        hw::uart_tx_irq(m_config.instance, false);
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
    const uint32_t irq_state = hw::uart_irqs_off(m_config.instance);  // no interrupts during blocking tx

    for (size_t n = 0; n < length; n++)
    {
        while (!hw::uart_tx_empty(m_config.instance)) { __NOP(); }  // transmit data register empty
        hw::uart_write(m_config.instance, data[n]);
    }
    while (!hw::uart_tx_complete(m_config.instance)) { __NOP(); }   // last byte shifted out

    hw::uart_irqs_restore(m_config.instance, irq_state);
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

    // Always (re-)enable the TX interrupt: the ISR may have drained the buffer and
    // disabled it between an "is it idle?" check and the writes above. Setting it
    // while a transmission is running is harmless.
    hw::uart_tx_irq(m_config.instance, true);
}
