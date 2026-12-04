// #########################################################
// ################# I2C master (STM32F4) ##################
// #########################################################
#ifndef I2C_HPP
#define I2C_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "hw.hpp"

struct I2CConfig
{
    I2C_TypeDef* instance;      // I2C1..I2C3
    IRQn_Type ev_irqn;          // event interrupt, e.g. I2C3_EV_IRQn
    IRQn_Type er_irqn;          // error interrupt, e.g. I2C3_ER_IRQn
    GpioPin scl;                // configured here, open drain
    GpioPin sda;
    uint32_t bus_speed_hz;      // SCL frequency: <= 100 kHz standard mode, above fast mode (max 400 kHz)
    uint32_t timeout_us;        // a transfer still running after this is aborted
    bool internal_pull_ups;     // ~40 kOhm on SCL/SDA, in addition to the external pull-ups
    uint32_t irq_priority = 3;  // the event handling below tolerates any latency
};

enum class I2CResult : uint8_t
{
    IDLE,           // no transfer started yet
    BUSY,           // transfer running
    OK,
    NACK,           // address or data byte not acknowledged
    BUS_ERROR,      // misplaced start/stop on the bus
    ARBITRATION_LOST,
    TIMEOUT,        // no completion within timeout_us; the peripheral was reset
};

const char* to_string(I2CResult result);

/*
    Interrupt-driven I2C master on the STM32F4 I2C peripheral (the older "v1" block
    with SR1/SR2/CCR, not the TIMINGR block of the L4/G4), register-level, no HAL.

    Transfers are register accesses of the common sensor form, 7-bit addresses:
        write: S addr+W reg data... P
        read:  S addr+W reg Sr addr+R data... (last byte NACKed) P
    start_write()/start_read() return immediately; the interrupts move the transfer
    on, and poll() reports its state (BUSY until it is done). One transfer at a time:
    the bus belongs to whoever started the running one. write_blocking() and
    read_blocking() wrap the same for initialization code outside interrupts.

    Reception follows RM0390 27.3.3 "method 1": the last three bytes are handled at
    BTF (byte transfer finished, SCL stretched), so late interrupts only slow the bus
    down and never cost the NACK of the last byte. Hence the low default priority.

    Bus recovery (initialize() and after a timeout): a slave that was interrupted in
    the middle of a read (MCU reset, debugger halt) may still hold SDA low. Up to nine
    SCL pulses by hand finish its byte, then a STOP releases the bus.

    The CubeMX-generated I2Cx_EV/ER_IRQHandler forward to irq_dispatch() (see
    stm32f4xx_it.c), which calls the callbacks registered here.
*/
class I2CBus
{
    public:
        static constexpr size_t MAX_WRITE = 16;  // data bytes per write transfer (after the register)

        static void event_callback(void* context);
        static void error_callback(void* context);

        explicit I2CBus(const I2CConfig& config);
        void initialize();

        // Start a transfer; false if the bus is still busy or the length is invalid.
        // The read buffer must stay valid until poll() no longer returns BUSY.
        bool start_write(uint8_t address, uint8_t reg, const uint8_t* data, size_t length);
        bool start_read(uint8_t address, uint8_t reg, uint8_t* data, size_t length);

        // State of the last transfer; aborts it (TIMEOUT) once it runs longer than timeout_us
        I2CResult poll(uint32_t now_us);

        I2CResult write_blocking(uint8_t address, uint8_t reg, const uint8_t* data, size_t length);
        I2CResult read_blocking(uint8_t address, uint8_t reg, uint8_t* data, size_t length);

        uint32_t errors() const { return m_errors; }    // failed transfers since power-up
        uint32_t recoveries() const { return m_recoveries; }

    private:
        enum class Phase : uint8_t
        {
            WRITE,      // address+W, register, data
            RESTART,    // repeated start requested, waiting for SB and the address+R ACK
            READ,       // receiving
        };

        const I2CConfig m_config;

        // Transfer state, shared with the interrupt handlers
        volatile I2CResult m_result = I2CResult::IDLE;
        Phase m_phase = Phase::WRITE;
        uint8_t m_address = 0;
        uint8_t m_tx[1 + MAX_WRITE] = {};
        size_t m_tx_length = 0;
        size_t m_tx_index = 0;
        uint8_t* m_rx = nullptr;
        size_t m_rx_length = 0;
        size_t m_rx_index = 0;
        uint32_t m_start_us = 0;

        uint32_t m_errors = 0;
        uint32_t m_recoveries = 0;

        void configure_peripheral();
        void recover_bus();
        bool start(uint8_t address, size_t rx_length);
        void finish(I2CResult result);
        I2CResult wait();

        void on_event();
        void on_error();
        void on_receive_event(uint32_t sr1);
};

#endif
#endif // I2C_HPP
