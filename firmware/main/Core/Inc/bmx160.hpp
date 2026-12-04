// #########################################################
// ################# BMX160 IMU (accel + gyro) #############
// #########################################################
#ifndef BMX160_HPP
#define BMX160_HPP

#ifdef __cplusplus

#include <cstddef>
#include <cstdint>
#include "i2c.hpp"

namespace bmx160
{

// Register codes, datasheet Rev. 1.2, section 2.11 (hardware/datasheets/BMX160_datasheet.pdf)
enum class AccRange : uint8_t { G2 = 0x03, G4 = 0x05, G8 = 0x08, G16 = 0x0C };
enum class GyrRange : uint8_t { DPS2000 = 0x00, DPS1000 = 0x01, DPS500 = 0x02, DPS250 = 0x03, DPS125 = 0x04 };

// Output data rate 100 / 2^(8 - code) Hz: accel 25..1600 Hz, gyro 25..3200 Hz
enum class Odr : uint8_t { HZ25 = 6, HZ50 = 7, HZ100 = 8, HZ200 = 9, HZ400 = 10, HZ800 = 11, HZ1600 = 12, HZ3200 = 13 };

// Digital low-pass (acc_bwp / gyr_bwp). NORMAL: -3 dB at about 0.4 x ODR (100 Hz: accel
// 40.5 Hz, gyro 39.9 Hz); OSR2 halves and OSR4 quarters that bandwidth at the same ODR.
enum class Filter : uint8_t { OSR4 = 0, OSR2 = 1, NORMAL = 2 };

uint8_t full_scale_g(AccRange range);      // 2, 4, 8, 16
uint16_t full_scale_dps(GyrRange range);   // 125 .. 2000

}  // namespace bmx160


struct Bmx160Config
{
    I2CBus* bus;                // the bus the sensor sits on, initialized by its owner
    uint8_t address;            // 7-bit: 0x68 with SDO low (SEN0373 module), 0x69 with SDO high
    bmx160::AccRange acc_range;
    bmx160::Odr acc_odr;        // HZ25..HZ1600
    bmx160::Filter acc_filter;
    bmx160::GyrRange gyr_range;
    bmx160::Odr gyr_odr;        // HZ25..HZ3200
    bmx160::Filter gyr_filter;
    uint32_t read_period_us;    // burst read interval (e.g. 10000 for 100 Hz)
    uint32_t retry_period_us;   // after a failed initialization, start over after this time
    uint32_t max_read_errors;   // this many failed reads in a row -> initialize again
};

// One burst read: raw register values, conversions in Bmx160
struct Bmx160Sample
{
    uint32_t t_us;          // TIM5 time at the start of the read
    int16_t acc[3];         // x, y, z in LSB: acc_ms2()
    int16_t gyr[3];         // x, y, z in LSB: gyr_rad_s()
    int16_t temperature;    // temperature_c(); TEMPERATURE_INVALID while the gyro is off
    uint32_t sensor_time;   // 24-bit free-running sensor clock, SENSOR_TIME_US per LSB
};

/*
    Bosch BMX160 accelerometer and gyroscope over I2C, register-level, without the vendor
    driver (the magnetometer, which would need it, stays off).

    service() runs every control step and never blocks: the initialization is a
    sequence of single register accesses with waits in between (soft reset, chip ID,
    accel and gyro to normal mode, ranges and filters, read-back of everything), and
    in operation a 22-byte burst read from 0x0C (gyro, accel, sensor time, status,
    temperature) is started every read_period_us. take_sample() returns each completed
    read once.

    A failed initialization (no answer, wrong chip ID, a register that does not read
    back) is reported through take_event() and retried after retry_period_us; after
    max_read_errors failed reads in a row the sensor is initialized again.

    Units: the accelerometer measures specific force f = a - g in its body axes (at
    rest and flat: z = +1 g = +9.81 m/s^2), the gyroscope the body angular rate
    (right-hand rule around each axis, datasheet section 5.2).

    Sample age: the sensor samples at its ODR, independent of the reads. At ODR =
    read rate a sample is 0..1 period old when read; a higher ODR shortens that.
*/
class Bmx160
{
    public:
        enum class State : uint8_t { INIT, RUNNING, FAILED };

        static constexpr uint8_t CHIP_ID = 0xD8;
        static constexpr int16_t TEMPERATURE_INVALID = INT16_MIN;
        static constexpr float SENSOR_TIME_US = 39.0625f;

        explicit Bmx160(const Bmx160Config& config);

        void service(uint32_t now_us);
        bool take_sample(Bmx160Sample& sample);  // true once per completed read
        const char* take_event();                // message for the host log, nullptr if none

        State state() const { return m_state; }
        uint32_t read_errors() const { return m_read_errors; }  // failed reads since power-up

        // Conversions of the raw sample values
        float acc_ms2(int16_t raw) const { return raw * m_acc_scale; }
        float gyr_rad_s(int16_t raw) const { return raw * m_gyr_scale; }
        static float temperature_c(int16_t raw) { return 23.0f + raw / 512.0f; }
        uint8_t acc_full_scale_g() const { return bmx160::full_scale_g(m_config.acc_range); }
        uint16_t gyr_full_scale_dps() const { return bmx160::full_scale_dps(m_config.gyr_range); }

    private:
        // One access of the initialization sequence
        struct Step
        {
            const char* name;
            bool write;         // write value, else read and compare (masked) with value
            uint8_t reg;
            uint8_t value;
            uint8_t mask;
            uint32_t wait_us;   // before the next step
            bool may_fail;      // the I2C result does not count (the soft reset reboots mid-transfer)
        };

        static constexpr size_t MAX_STEPS = 16;
        static constexpr size_t BURST_LENGTH = 22;  // 0x0C .. 0x21

        const Bmx160Config m_config;
        const float m_acc_scale;  // m/s^2 per LSB
        const float m_gyr_scale;  // rad/s per LSB

        Step m_steps[MAX_STEPS];
        size_t m_step_count = 0;

        State m_state = State::INIT;
        bool m_started = false;
        size_t m_step = 0;
        bool m_pending = false;     // a transfer of this driver is running on the bus
        uint32_t m_next_us = 0;     // next step / next read / next retry
        uint8_t m_buf[BURST_LENGTH] = {};

        uint32_t m_read_start_us = 0;
        uint32_t m_errors_in_row = 0;
        uint32_t m_read_errors = 0;
        Bmx160Sample m_sample{};
        bool m_new_sample = false;

        char m_event_text[96] = {};
        char m_last_failure[96] = {};
        const char* m_event = nullptr;

        void add_step(const char* name, bool write, uint8_t reg, uint8_t value, uint8_t mask, uint32_t wait_us,
                      bool may_fail = false);
        void service_init(uint32_t now_us);
        void service_running(uint32_t now_us);
        void fail(uint32_t now_us, const char* text);
        void decode(uint32_t t_us);
};

#endif
#endif // BMX160_HPP
