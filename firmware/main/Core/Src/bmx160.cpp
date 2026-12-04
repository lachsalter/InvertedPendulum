#include "bmx160.hpp"

#include <cstdio>
#include <cstring>

namespace
{
// Registers, datasheet Rev. 1.2, Figure 21
constexpr uint8_t REG_CHIP_ID    = 0x00;
constexpr uint8_t REG_ERR        = 0x02;
constexpr uint8_t REG_PMU_STATUS = 0x03;
constexpr uint8_t REG_DATA_GYR   = 0x0C;  // burst start: gyro x .. temperature (0x21)
constexpr uint8_t REG_ACC_CONF   = 0x40;
constexpr uint8_t REG_ACC_RANGE  = 0x41;
constexpr uint8_t REG_GYR_CONF   = 0x42;
constexpr uint8_t REG_GYR_RANGE  = 0x43;
constexpr uint8_t REG_CMD        = 0x7E;

// Commands to REG_CMD (section 2.11.38) and their execution times (Table 29, max)
constexpr uint8_t CMD_SOFT_RESET  = 0xB6;
constexpr uint8_t CMD_ACC_NORMAL  = 0x11;
constexpr uint8_t CMD_GYR_NORMAL  = 0x15;
constexpr uint32_t SOFT_RESET_US  = 15000;  // reboot; Bosch's driver waits 15 ms
constexpr uint32_t ACC_NORMAL_US  = 4000;   // max 3.8 ms
constexpr uint32_t GYR_NORMAL_US  = 81000;  // max 80 ms from suspend
constexpr uint32_t POWER_UP_US    = 10000;  // after power-on, before the first access

// PMU_STATUS: acc_pmu_status (5:4) = 01 and gyr_pmu_status (3:2) = 01, normal mode
constexpr uint8_t PMU_NORMAL      = 0x14;
constexpr uint8_t PMU_MASK        = 0x3C;
// ERR_REG: drop_cmd_err (6), error_code (4:1), fatal_err (0); cleared by reading
constexpr uint8_t ERR_MASK        = 0x5F;

constexpr float G = 9.80665f;
constexpr float DEG_TO_RAD = 0.017453292f;

int16_t le16(const uint8_t* p)
{
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

bool reached(uint32_t now_us, uint32_t t_us)
{
    return static_cast<int32_t>(now_us - t_us) >= 0;  // correct across the 32-bit wrap
}
}  // namespace


namespace bmx160
{

uint8_t full_scale_g(AccRange range)
{
    switch (range)
    {
        case AccRange::G2:  return 2;
        case AccRange::G4:  return 4;
        case AccRange::G8:  return 8;
        case AccRange::G16: return 16;
    }
    return 2;  // the sensor treats unknown codes as +-2 g
}

uint16_t full_scale_dps(GyrRange range)
{
    switch (range)
    {
        case GyrRange::DPS2000: return 2000;
        case GyrRange::DPS1000: return 1000;
        case GyrRange::DPS500:  return 500;
        case GyrRange::DPS250:  return 250;
        case GyrRange::DPS125:  return 125;
    }
    return 2000;
}

}  // namespace bmx160


/*
    Sensitivities (Tables 2 and 3): accel 32768 LSB per full scale (16384 LSB/g at +-2 g),
    gyro 32800 LSB per full scale (16.4 LSB/(deg/s) at +-2000 deg/s, 262.4 at +-125).
*/
Bmx160::Bmx160(const Bmx160Config& config):
    m_config(config),
    m_acc_scale(bmx160::full_scale_g(config.acc_range) * G / 32768.0f),
    m_gyr_scale(bmx160::full_scale_dps(config.gyr_range) * DEG_TO_RAD / 32800.0f)
{
    const uint8_t acc_conf = static_cast<uint8_t>((static_cast<uint8_t>(config.acc_filter) << 4)
                                                  | static_cast<uint8_t>(config.acc_odr));  // acc_us = 0
    const uint8_t gyr_conf = static_cast<uint8_t>((static_cast<uint8_t>(config.gyr_filter) << 4)
                                                  | static_cast<uint8_t>(config.gyr_odr));
    const uint8_t acc_range = static_cast<uint8_t>(config.acc_range);
    const uint8_t gyr_range = static_cast<uint8_t>(config.gyr_range);

    // Writes in suspend mode need 450 us before the next access, in normal mode 2 us
    // (section 3.4): service() runs one step per call, i.e. one per millisecond.
    add_step("soft reset",       true,  REG_CMD,        CMD_SOFT_RESET, 0xFF, SOFT_RESET_US, true);  // chip id checks the answer
    add_step("chip id",          false, REG_CHIP_ID,    CHIP_ID,        0xFF, 0);
    add_step("accel on",         true,  REG_CMD,        CMD_ACC_NORMAL, 0xFF, ACC_NORMAL_US);
    add_step("gyro on",          true,  REG_CMD,        CMD_GYR_NORMAL, 0xFF, GYR_NORMAL_US);
    add_step("ACC_CONF",         true,  REG_ACC_CONF,   acc_conf,       0xFF, 0);
    add_step("ACC_RANGE",        true,  REG_ACC_RANGE,  acc_range,      0xFF, 0);
    add_step("GYR_CONF",         true,  REG_GYR_CONF,   gyr_conf,       0xFF, 0);
    add_step("GYR_RANGE",        true,  REG_GYR_RANGE,  gyr_range,      0xFF, 0);
    add_step("power mode",       false, REG_PMU_STATUS, PMU_NORMAL,     PMU_MASK, 0);
    add_step("ACC_CONF check",   false, REG_ACC_CONF,   acc_conf,       0xFF, 0);
    add_step("ACC_RANGE check",  false, REG_ACC_RANGE,  acc_range,      0x0F, 0);
    add_step("GYR_CONF check",   false, REG_GYR_CONF,   gyr_conf,       0x3F, 0);  // 7:6 reserved
    add_step("GYR_RANGE check",  false, REG_GYR_RANGE,  gyr_range,      0x07, 0);
    add_step("error register",   false, REG_ERR,        0x00,           ERR_MASK, 0);  // e.g. ODR/filter not allowed
}


void Bmx160::add_step(const char* name, bool write, uint8_t reg, uint8_t value, uint8_t mask, uint32_t wait_us,
                      bool may_fail)
{
    if (m_step_count < MAX_STEPS)
    {
        m_steps[m_step_count++] = {name, write, reg, value, mask, wait_us, may_fail};
    }
}


void Bmx160::service(uint32_t now_us)
{
    if (!m_started)
    {
        m_started = true;
        m_next_us = now_us + POWER_UP_US;
    }

    switch (m_state)
    {
        case State::INIT:
            service_init(now_us);
            break;
        case State::RUNNING:
            service_running(now_us);
            break;
        case State::FAILED:
            if (reached(now_us, m_next_us))
            {
                m_state = State::INIT;
                m_step = 0;
            }
            break;
    }
}


void Bmx160::service_init(uint32_t now_us)
{
    I2CBus& bus = *m_config.bus;

    if (m_pending)
    {
        const I2CResult result = bus.poll(now_us);
        if (result == I2CResult::BUSY)
        {
            return;
        }
        m_pending = false;

        const Step& step = m_steps[m_step];
        char text[sizeof(m_event_text)];
        if (result != I2CResult::OK && !step.may_fail)
        {
            snprintf(text, sizeof(text), "BMX160 init failed at %s: I2C %s", step.name, to_string(result));
            fail(now_us, text);
            return;
        }
        if (!step.write && (m_buf[0] & step.mask) != (step.value & step.mask))
        {
            snprintf(text, sizeof(text), "BMX160 init failed at %s: reg 0x%02X reads 0x%02X, expected 0x%02X",
                     step.name, step.reg, m_buf[0], step.value);
            fail(now_us, text);
            return;
        }
        m_next_us = now_us + step.wait_us;
        m_step++;
        return;  // the next step in the next call: at least one step period between accesses
    }

    if (!reached(now_us, m_next_us))
    {
        return;
    }

    if (m_step >= m_step_count)
    {
        m_state = State::RUNNING;
        m_errors_in_row = 0;
        m_next_us = now_us;
        m_last_failure[0] = '\0';
        snprintf(m_event_text, sizeof(m_event_text), "BMX160 running: +-%u g, +-%u deg/s",
                 static_cast<unsigned>(acc_full_scale_g()), static_cast<unsigned>(gyr_full_scale_dps()));
        m_event = m_event_text;
        return;
    }

    const Step& step = m_steps[m_step];
    m_pending = step.write ? bus.start_write(m_config.address, step.reg, &step.value, 1)
                           : bus.start_read(m_config.address, step.reg, m_buf, 1);
    // Not started (bus busy with another device): try again in the next call
}


void Bmx160::service_running(uint32_t now_us)
{
    I2CBus& bus = *m_config.bus;

    if (m_pending)
    {
        const I2CResult result = bus.poll(now_us);
        if (result == I2CResult::BUSY)
        {
            return;
        }
        m_pending = false;

        if (result == I2CResult::OK)
        {
            decode(m_read_start_us);
            m_errors_in_row = 0;
        }
        else
        {
            m_read_errors++;
            if (++m_errors_in_row >= m_config.max_read_errors)
            {
                char text[sizeof(m_event_text)];
                snprintf(text, sizeof(text), "BMX160 lost: %lu reads failed in a row, last I2C %s",
                         static_cast<unsigned long>(m_errors_in_row), to_string(result));
                fail(now_us, text);
                return;
            }
        }
    }

    if (reached(now_us, m_next_us))
    {
        m_next_us += m_config.read_period_us;  // fixed schedule
        if (reached(now_us, m_next_us))
        {
            m_next_us = now_us + m_config.read_period_us;  // fell behind: no catch-up burst
        }
        m_read_start_us = now_us;
        m_pending = bus.start_read(m_config.address, REG_DATA_GYR, m_buf, BURST_LENGTH);
    }
}


void Bmx160::fail(uint32_t now_us, const char* text)
{
    m_state = State::FAILED;
    m_pending = false;
    m_next_us = now_us + m_config.retry_period_us;
    // Report each kind of failure once, not on every retry of an unplugged sensor
    if (strcmp(text, m_last_failure) != 0)
    {
        strncpy(m_last_failure, text, sizeof(m_last_failure) - 1);
        strncpy(m_event_text, text, sizeof(m_event_text) - 1);
        m_event = m_event_text;
    }
}


void Bmx160::decode(uint32_t t_us)
{
    // Burst from 0x0C: gyro x/y/z (0..5), accel x/y/z (6..11), sensor time (12..14),
    // STATUS (15), INT_STATUS (16..19), TEMPERATURE (20..21); little-endian
    m_sample.t_us = t_us;
    for (int i = 0; i < 3; i++)
    {
        m_sample.gyr[i] = le16(&m_buf[2 * i]);
        m_sample.acc[i] = le16(&m_buf[6 + 2 * i]);
    }
    m_sample.sensor_time = static_cast<uint32_t>(m_buf[12]) | (static_cast<uint32_t>(m_buf[13]) << 8)
                         | (static_cast<uint32_t>(m_buf[14]) << 16);
    m_sample.temperature = le16(&m_buf[20]);
    m_new_sample = true;
}


bool Bmx160::take_sample(Bmx160Sample& sample)
{
    if (!m_new_sample)
    {
        return false;
    }
    m_new_sample = false;
    sample = m_sample;
    return true;
}


const char* Bmx160::take_event()
{
    const char* event = m_event;
    m_event = nullptr;
    return event;
}
