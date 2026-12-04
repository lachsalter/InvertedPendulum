// #########################################################
// ################# Host protocol (F4 <-> PC) #############
// #########################################################
// Payloads of the frames between the main firmware and the host PC over the Nucleo's
// virtual COM port, see firmware/main/spec.md "Host protocol". Decoded on the PC by
// host/src/pendulum_telemetry/protocol.py.
#ifndef HOST_PROTOCOL_HPP
#define HOST_PROTOCOL_HPP

#ifdef __cplusplus

#include <cstdint>

namespace host
{

enum class Type : uint8_t
{
    // F4 -> PC
    // 0x01: telemetry v1, retired (no PPR fields)
    LOG = 0x02,           // ASCII text, no terminator
    // 0x03: telemetry v2, retired (replaced by v3; the host still decodes old recordings)
    ESC_STATUS = 0x04,
    TELEMETRY_V3 = 0x05,
    IMU = 0x06,
    IMU_ANGLE = 0x07,

    // PC -> F4
    SET_GAINS = 0x20,
    ARM = 0x21,
    ZERO = 0x22,
};

// Encoders and controller, one snapshot of a control step
struct __attribute__((packed)) TelemetryV3
{
    uint32_t t_us;
    int32_t pend_counts;
    int32_t fly_counts;
    uint16_t pend_ppr;
    uint16_t fly_ppr;
    float theta;        // rad, from upright (valid once FLAG_ZEROED is set)
    float theta_dot;    // rad/s
    float phi;          // rad, wheel relative to the pendulum, 0 at the last capture
    float phi_dot;      // rad/s
    float tau;          // N m, -K x
    float u_q;          // V, setpoint sent to the ESC
    uint8_t mode;       // Mode
    uint8_t flags;      // FLAG_* bits
};
static_assert(sizeof(TelemetryV3) == 42, "TelemetryV3 must match the host protocol in spec.md");

// BMX160 accelerometer and gyroscope, raw register values of one burst read
struct __attribute__((packed)) Imu
{
    uint32_t t_us;          // TIM5 time at the start of the I2C read
    int16_t acc[3];         // x, y, z in LSB, 32768 LSB = acc_fs_g (specific force)
    int16_t gyr[3];         // x, y, z in LSB, 32800 LSB = gyr_fs_dps (16.4 LSB/(deg/s) at 2000)
    int16_t temperature;    // 23 degC + raw / 512; INT16_MIN: invalid
    uint32_t sensor_time;   // 24-bit sensor clock, 39.0625 us per LSB
    uint16_t gyr_fs_dps;    // gyro full scale: 125 .. 2000 deg/s
    uint8_t acc_fs_g;       // accel full scale: 2, 4, 8, 16 g
    uint16_t read_errors;   // failed I2C reads since power-up (saturates)
};
static_assert(sizeof(Imu) == 27, "Imu must match the host protocol in spec.md");

// Pendulum angle estimated on the F4 from the IMU (ImuTheta), one per IMU sample
struct __attribute__((packed)) ImuAngle
{
    uint32_t t_us;          // same stamp as the IMU frame it was computed from
    float theta;            // rad, fused (complementary filter), 0 upright, wrapped to +-pi
    float theta_dot;        // rad/s, gyro about the pivot axis, bias-corrected by the calibration
    float theta_acc;        // rad, motion-compensated accelerometer angle (filter input)
    float bias;             // rad/s, remaining gyro bias estimated by the filter
};
static_assert(sizeof(ImuAngle) == 20, "ImuAngle must match the host protocol in spec.md");

enum class Mode : uint8_t
{
    OFF = 0,        // ESC disabled
    ARMED = 1,      // ESC enabled at 0 V, waiting for the pendulum in the capture range
    BALANCING = 2,  // state feedback active
};

constexpr uint8_t FLAG_PEND_INDEX = 1u << 0;
constexpr uint8_t FLAG_FLY_INDEX  = 1u << 1;
constexpr uint8_t FLAG_ZEROED     = 1u << 2;  // pendulum angle zero set (ZERO command)
constexpr uint8_t FLAG_SATURATED  = 1u << 3;  // u_q limited to the voltage limit

struct __attribute__((packed)) SetGains
{
    float k[4];         // tau = -(k1 theta + k2 theta_dot + k3 phi + k4 phi_dot), SI units
};
static_assert(sizeof(SetGains) == 16, "SetGains must match the host protocol in spec.md");

struct __attribute__((packed)) Arm
{
    uint8_t on;         // 0 disarm, 1 arm
};
static_assert(sizeof(Arm) == 1, "Arm must match the host protocol in spec.md");

// Fixed payload lengths of the PC -> F4 frames for packet::PacketParser
inline int command_length(uint8_t type)
{
    switch (static_cast<Type>(type))
    {
        case Type::SET_GAINS: return static_cast<int>(sizeof(SetGains));
        case Type::ARM:       return static_cast<int>(sizeof(Arm));
        case Type::ZERO:      return 0;
        default:              return -1;
    }
}

// ESC state relayed from its status frames, plus the F4's view of the link
struct __attribute__((packed)) EscStatus
{
    uint8_t esc_state;      // esc::State
    uint8_t esc_faults;     // esc::FAULT_* bits
    uint8_t link;           // LINK_* bits
    uint16_t vbus_mv;
    float velocity;         // rad/s, from the ESC's encoder
    float i_q;              // A
    uint32_t status_rx;     // status frames received since power-up
    uint16_t link_errors;   // rejected frames (CRC errors + false syncs) since power-up
};
static_assert(sizeof(EscStatus) == 19, "EscStatus must match the host protocol in spec.md");

constexpr uint8_t LINK_OK     = 1u << 0;  // status frame within the last 50 ms
constexpr uint8_t LINK_ENABLE = 1u << 1;  // the F4 sends enable

}  // namespace host

#endif
#endif // HOST_PROTOCOL_HPP
