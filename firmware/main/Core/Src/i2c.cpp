#include "i2c.hpp"

#include <atomic>
#include <cstring>

#include "irq_dispatcher.hpp"
#include "timebase.hpp"

namespace
{
constexpr uint32_t IT_ALL = I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN;
constexpr uint32_t SR1_ERRORS = I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR
                              | I2C_SR1_PECERR | I2C_SR1_TIMEOUT | I2C_SR1_SMBALERT;
constexpr uint32_t BUS_FREE_WAIT_US = 100;  // a STOP of the previous transfer takes a few us
constexpr uint32_t RECOVERY_HALF_PERIOD_US = 5;  // bit-banged SCL: 100 kHz

void delay_us(uint32_t us)
{
    const uint32_t t0 = timebase::now_us();
    while (timebase::now_us() - t0 < us) {}
}
}  // namespace


const char* to_string(I2CResult result)
{
    switch (result)
    {
        case I2CResult::IDLE:             return "idle";
        case I2CResult::BUSY:             return "busy";
        case I2CResult::OK:               return "ok";
        case I2CResult::NACK:             return "NACK";
        case I2CResult::BUS_ERROR:        return "bus error";
        case I2CResult::ARBITRATION_LOST: return "arbitration lost";
        case I2CResult::TIMEOUT:          return "timeout";
    }
    return "?";
}


I2CBus::I2CBus(const I2CConfig& config):
    m_config(config)
{
    register_irq_handler(m_config.ev_irqn, &I2CBus::event_callback, this);
    register_irq_handler(m_config.er_irqn, &I2CBus::error_callback, this);
}


void I2CBus::initialize()
{
    NVIC_DisableIRQ(m_config.ev_irqn);
    NVIC_DisableIRQ(m_config.er_irqn);

    recover_bus();
    configure_peripheral();

    NVIC_SetPriority(m_config.ev_irqn, m_config.irq_priority);
    NVIC_SetPriority(m_config.er_irqn, m_config.irq_priority);
    NVIC_ClearPendingIRQ(m_config.ev_irqn);
    NVIC_ClearPendingIRQ(m_config.er_irqn);
    NVIC_EnableIRQ(m_config.ev_irqn);
    NVIC_EnableIRQ(m_config.er_irqn);
}


// ---------------------------------------------------------------- setup

void I2CBus::recover_bus()
{
    const bool pull = m_config.internal_pull_ups;
    hw::configure_output_od(m_config.scl, pull);
    hw::configure_output_od(m_config.sda, pull);
    delay_us(RECOVERY_HALF_PERIOD_US);

    // A slave holding SDA low is in the middle of sending a byte: clock it out
    for (int i = 0; i < 9 && !hw::gpio_read(m_config.sda); i++)
    {
        hw::gpio_write(m_config.scl, false);
        delay_us(RECOVERY_HALF_PERIOD_US);
        hw::gpio_write(m_config.scl, true);
        delay_us(RECOVERY_HALF_PERIOD_US);
    }

    // STOP: SDA rises while SCL is high
    hw::gpio_write(m_config.scl, false);
    delay_us(RECOVERY_HALF_PERIOD_US);
    hw::gpio_write(m_config.sda, false);
    delay_us(RECOVERY_HALF_PERIOD_US);
    hw::gpio_write(m_config.scl, true);
    delay_us(RECOVERY_HALF_PERIOD_US);
    hw::gpio_write(m_config.sda, true);
    delay_us(RECOVERY_HALF_PERIOD_US);

    hw::configure_af(m_config.scl, pull, true);
    hw::configure_af(m_config.sda, pull, true);
}


void I2CBus::configure_peripheral()
{
    I2C_TypeDef* i2c = m_config.instance;

    // The reset drops whatever MX_I2Cx_Init configured and clears a BUSY flag that
    // got stuck while the pins were toggled (F4 errata, analog filter)
    hw::enable_clock(i2c);
    hw::reset(i2c);

    const uint32_t pclk = hw::bus_clock_hz(i2c);
    const uint32_t freq_mhz = pclk / 1000000u;  // FREQ: 2..50 MHz
    const uint32_t speed = m_config.bus_speed_hz;

    uint32_t ccr;
    uint32_t trise;
    if (speed <= 100000u)
    {
        // Standard mode: t_high = t_low = CCR / pclk; max rise time 1000 ns
        ccr = (pclk + 2u * speed - 1u) / (2u * speed);
        ccr = ccr < 4u ? 4u : ccr;
        trise = freq_mhz + 1u;
    }
    else
    {
        // Fast mode, DUTY = 0: t_high = CCR / pclk, t_low = 2 t_high; max rise time 300 ns.
        // 45 MHz, 400 kHz: CCR 38 -> 395 kHz, t_high 0.84 us (min 0.6), t_low 1.69 us (min 1.3)
        ccr = (pclk + 3u * speed - 1u) / (3u * speed);
        ccr = ccr < 1u ? 1u : ccr;
        ccr |= I2C_CCR_FS;
        trise = freq_mhz * 300u / 1000u + 1u;
    }

    i2c->CR1 = 0;  // PE = 0 while the timing changes
    i2c->CR2 = freq_mhz << I2C_CR2_FREQ_Pos;
    i2c->CCR = ccr;
    i2c->TRISE = trise;
    i2c->CR1 = I2C_CR1_PE;
}


// ---------------------------------------------------------------- transfers

bool I2CBus::start_write(uint8_t address, uint8_t reg, const uint8_t* data, size_t length)
{
    if (length > MAX_WRITE || m_result == I2CResult::BUSY)
    {
        return false;
    }
    m_tx[0] = reg;
    if (length > 0)
    {
        memcpy(&m_tx[1], data, length);
    }
    m_tx_length = 1u + length;
    m_rx = nullptr;
    return start(address, 0);
}


bool I2CBus::start_read(uint8_t address, uint8_t reg, uint8_t* data, size_t length)
{
    if (length == 0 || data == nullptr || m_result == I2CResult::BUSY)
    {
        return false;
    }
    m_tx[0] = reg;
    m_tx_length = 1u;
    m_rx = data;
    return start(address, length);
}


bool I2CBus::start(uint8_t address, size_t rx_length)
{
    I2C_TypeDef* i2c = m_config.instance;

    // The STOP of the previous transfer may still be on its way (CR1.STOP clears once
    // it is on the bus). A bus that stays busy is stuck: recover it once.
    const uint32_t t0 = timebase::now_us();
    while ((i2c->CR1 & (I2C_CR1_START | I2C_CR1_STOP)) || (i2c->SR2 & I2C_SR2_BUSY))
    {
        if (timebase::now_us() - t0 > BUS_FREE_WAIT_US)
        {
            initialize();
            m_recoveries++;
            if (i2c->SR2 & I2C_SR2_BUSY)
            {
                m_errors++;
                return false;
            }
            break;
        }
    }

    m_address = address;
    m_phase = Phase::WRITE;
    m_tx_index = 0;
    m_rx_length = rx_length;
    m_rx_index = 0;
    m_start_us = timebase::now_us();
    m_result = I2CResult::BUSY;

    i2c->SR1 = ~SR1_ERRORS;  // rc_w0: clear stale error flags, the others are read-only
    i2c->CR1 = (i2c->CR1 & ~I2C_CR1_POS) | I2C_CR1_ACK;
    i2c->CR2 |= IT_ALL;  // ITBUFEN: TXE requests the bytes of the write phase
    i2c->CR1 |= I2C_CR1_START;
    return true;
}


void I2CBus::finish(I2CResult result)
{
    I2C_TypeDef* i2c = m_config.instance;
    i2c->CR2 &= ~IT_ALL;
    i2c->CR1 &= ~I2C_CR1_POS;
    if (result != I2CResult::OK)
    {
        m_errors++;
    }
    // The received bytes must be in the buffer before the caller sees the result
    std::atomic_signal_fence(std::memory_order_release);
    m_result = result;
}


I2CResult I2CBus::poll(uint32_t now_us)
{
    if (m_result == I2CResult::BUSY && now_us - m_start_us > m_config.timeout_us)
    {
        NVIC_DisableIRQ(m_config.ev_irqn);
        NVIC_DisableIRQ(m_config.er_irqn);
        if (m_result == I2CResult::BUSY)  // it may have finished just before the interrupts went off
        {
            finish(I2CResult::TIMEOUT);
            initialize();  // peripheral reset and bus recovery, enables the interrupts again
            m_recoveries++;
        }
        else
        {
            NVIC_EnableIRQ(m_config.ev_irqn);
            NVIC_EnableIRQ(m_config.er_irqn);
        }
    }
    const I2CResult result = m_result;
    std::atomic_signal_fence(std::memory_order_acquire);
    return result;
}


I2CResult I2CBus::wait()
{
    I2CResult result;
    while ((result = poll(timebase::now_us())) == I2CResult::BUSY) {}
    return result;
}


I2CResult I2CBus::write_blocking(uint8_t address, uint8_t reg, const uint8_t* data, size_t length)
{
    wait();  // a transfer started before
    if (!start_write(address, reg, data, length))
    {
        return I2CResult::BUS_ERROR;
    }
    return wait();
}


I2CResult I2CBus::read_blocking(uint8_t address, uint8_t reg, uint8_t* data, size_t length)
{
    wait();
    if (!start_read(address, reg, data, length))
    {
        return I2CResult::BUS_ERROR;
    }
    return wait();
}


// ---------------------------------------------------------------- interrupts

void I2CBus::event_callback(void* context)
{
    static_cast<I2CBus*>(context)->on_event();
}


void I2CBus::error_callback(void* context)
{
    static_cast<I2CBus*>(context)->on_error();
}


/*
    Event sequence (RM0390 27.3.3), each step one interrupt:
      SB    start sent          -> address + direction into DR
      ADDR  address ACKed       -> cleared by reading SR1 then SR2; read phase: set up the end
      TXE   DR empty            -> next byte of the write phase
      BTF   last byte sent      -> repeated start (read follows) or STOP
      RXNE  byte received       -> into the buffer, until three are left
      BTF   with 3 / 2 left     -> NACK and STOP placed exactly, see on_receive_event()
*/
void I2CBus::on_event()
{
    I2C_TypeDef* i2c = m_config.instance;
    const uint32_t sr1 = i2c->SR1;

    if (m_result != I2CResult::BUSY)
    {
        i2c->CR2 &= ~IT_ALL;  // stray event, keep it from firing again
        return;
    }

    if (sr1 & I2C_SR1_SB)
    {
        const bool read = (m_phase != Phase::WRITE);
        i2c->DR = static_cast<uint32_t>(m_address << 1) | (read ? 1u : 0u);
        return;
    }

    if (sr1 & I2C_SR1_ADDR)
    {
        if (m_phase == Phase::WRITE)
        {
            (void)i2c->SR2;  // clears ADDR; TXE follows
            return;
        }

        m_phase = Phase::READ;
        if (m_rx_length == 1)
        {
            // NACK must be set before ADDR is cleared, STOP right after
            i2c->CR1 &= ~I2C_CR1_ACK;
            (void)i2c->SR2;
            i2c->CR1 |= I2C_CR1_STOP;
            i2c->CR2 |= I2C_CR2_ITBUFEN;  // RXNE delivers the byte
        }
        else if (m_rx_length == 2)
        {
            // POS: the NACK applies to the next byte, i.e. the second one; both end at BTF
            i2c->CR1 = (i2c->CR1 & ~I2C_CR1_ACK) | I2C_CR1_POS;
            (void)i2c->SR2;
            i2c->CR2 &= ~I2C_CR2_ITBUFEN;
        }
        else
        {
            (void)i2c->SR2;
            if (m_rx_length == 3) i2c->CR2 &= ~I2C_CR2_ITBUFEN;  // all three at BTF
            else                  i2c->CR2 |= I2C_CR2_ITBUFEN;
        }
        return;
    }

    switch (m_phase)
    {
        case Phase::WRITE:
            if ((sr1 & I2C_SR1_TXE) && m_tx_index < m_tx_length)
            {
                i2c->DR = m_tx[m_tx_index++];
                if (m_tx_index == m_tx_length)
                {
                    i2c->CR2 &= ~I2C_CR2_ITBUFEN;  // the last byte ends at BTF
                }
            }
            else if (sr1 & I2C_SR1_BTF)
            {
                if (m_rx_length > 0)
                {
                    // BTF stays set until the repeated start is on the bus: RESTART
                    // ignores it until SB arrives
                    m_phase = Phase::RESTART;
                    i2c->CR1 |= I2C_CR1_START;
                }
                else
                {
                    i2c->CR1 |= I2C_CR1_STOP;
                    finish(I2CResult::OK);
                }
            }
            break;

        case Phase::RESTART:
            break;  // only SB and ADDR (handled above) move on from here

        case Phase::READ:
            on_receive_event(sr1);
            break;
    }
}


void I2CBus::on_receive_event(uint32_t sr1)
{
    I2C_TypeDef* i2c = m_config.instance;
    const size_t remaining = m_rx_length - m_rx_index;

    if ((sr1 & I2C_SR1_RXNE) && (i2c->CR2 & I2C_CR2_ITBUFEN))
    {
        m_rx[m_rx_index++] = static_cast<uint8_t>(i2c->DR);
        if (remaining == 1)
        {
            finish(I2CResult::OK);  // single byte: NACK and STOP were set at ADDR
        }
        else if (remaining - 1u == 3u)
        {
            i2c->CR2 &= ~I2C_CR2_ITBUFEN;  // the last three at BTF
        }
        return;
    }

    if (sr1 & I2C_SR1_BTF)
    {
        if (remaining == 3)
        {
            // DR: byte N-2, shift register: byte N-1 (ACKed), SCL stretched. Clear ACK,
            // then reading N-2 releases the bus for byte N, which gets the NACK.
            i2c->CR1 &= ~I2C_CR1_ACK;
            m_rx[m_rx_index++] = static_cast<uint8_t>(i2c->DR);
        }
        else if (remaining == 2)
        {
            // DR: byte N-1, shift register: byte N (NACKed). STOP before reading.
            i2c->CR1 |= I2C_CR1_STOP;
            m_rx[m_rx_index++] = static_cast<uint8_t>(i2c->DR);
            m_rx[m_rx_index++] = static_cast<uint8_t>(i2c->DR);
            finish(I2CResult::OK);
        }
    }
}


void I2CBus::on_error()
{
    I2C_TypeDef* i2c = m_config.instance;
    const uint32_t sr1 = i2c->SR1;
    i2c->SR1 = ~SR1_ERRORS;  // rc_w0: clear the error flags

    if (m_result != I2CResult::BUSY)
    {
        i2c->CR2 &= ~IT_ALL;
        return;
    }

    if (sr1 & I2C_SR1_AF)
    {
        i2c->CR1 |= I2C_CR1_STOP;  // the slave did not answer: release the bus
        finish(I2CResult::NACK);
    }
    else if (sr1 & I2C_SR1_ARLO)
    {
        finish(I2CResult::ARBITRATION_LOST);  // the peripheral has left master mode by itself
    }
    else if (sr1 & I2C_SR1_BERR)
    {
        i2c->CR1 |= I2C_CR1_STOP;
        finish(I2CResult::BUS_ERROR);  // the next start() recovers the bus if it stays busy
    }
    // OVR, PECERR, TIMEOUT, SMBALERT: not used in master mode without SMBus
}
