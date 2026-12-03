// #########################################################
// ################# Motor controller ######################
// #########################################################
#ifndef MOTOR_CONTROLLER_HPP
#define MOTOR_CONTROLLER_HPP

#ifdef __cplusplus

#include <cstdint>
#include "analog_monitor.hpp"
#include "esc_protocol.hpp"
#include "pwm3.hpp"
#include "rotor_encoder.hpp"

/*
    FOC torque control of the flywheel motor, see spec.md.

    The FOC loop runs in the TIM1 update interrupt, once per PWM period: rotor angle from
    the encoder -> electrical angle -> voltage vector -> duty cycles. The main loop calls
    service() at 1 kHz for speed, limits and supervision, and requests state changes
    through the public methods.

    Torque modes: VOLTAGE (setpoint = q-axis voltage in V) is implemented; CURRENT
    (setpoint = q-axis current in A) needs the current sensing (development step 4).
*/
class MotorController
{
    public:
        enum class State : uint8_t { BOOT, WAIT_HOST, ALIGN, IDLE, RUN, FAULT };
        enum class TorqueMode : uint8_t { VOLTAGE, CURRENT };

        // Fault bits, as in the status frame (firmware/common/esc_protocol.hpp)
        static constexpr uint8_t FAULT_TIMEOUT      = esc::FAULT_TIMEOUT;
        static constexpr uint8_t FAULT_OVERVOLTAGE  = esc::FAULT_OVERVOLTAGE;
        static constexpr uint8_t FAULT_UNDERVOLTAGE = esc::FAULT_UNDERVOLTAGE;
        static constexpr uint8_t FAULT_OVERTEMP     = esc::FAULT_OVERTEMP;
        static constexpr uint8_t FAULT_OVERCURRENT  = esc::FAULT_OVERCURRENT;
        static constexpr uint8_t FAULT_ENCODER      = esc::FAULT_ENCODER;
        static constexpr uint8_t FAULT_OVERSPEED    = esc::FAULT_OVERSPEED;

        struct Limits
        {
            float voltage_v;       // |u_q| limit in VOLTAGE mode
            float current_a;       // |i_q| limit in CURRENT mode
            float speed_rad_s;     // speed cutoff (safety limit, not a controller)
            float vbus_min_v;
            float vbus_max_v;
            float temp_max_c;
        };

        struct Alignment
        {
            bool done;
            int8_t direction;      // +1: encoder counts up with the electrical angle, -1: down
            uint32_t zero_count;   // encoder count at electrical 0 deg
            int32_t sweep_counts;  // encoder movement over one electrical revolution
        };

        MotorController(Pwm3& pwm, RotorEncoder& encoder, AnalogMonitor& analog,
                        uint32_t pole_pairs, const Limits& limits);
        void initialize();

        // Main loop
        void service(float dt_s);
        bool start_alignment();               // IDLE (or WAIT_HOST after host contact) -> ALIGN
        bool run(float setpoint);             // IDLE/RUN -> RUN with this setpoint
        void set_setpoint(float setpoint);    // update while running
        void stop();                          // -> IDLE, outputs off (keeps the alignment)
        bool clear_fault();                   // FAULT -> IDLE
        void wait_for_host();                 // -> WAIT_HOST (normal build)
        void host_connected();                // WAIT_HOST -> IDLE, on the first valid command
        void host_lost();                     // IDLE -> WAIT_HOST, commands stopped while the motor is off
        void timeout_fault();                 // ALIGN/RUN -> FAULT (timeout), commands stopped
        bool set_torque_mode(TorqueMode mode);
        void set_limits(const Limits& limits) { m_limits = limits; }

        State state() const { return m_state; }
        TorqueMode torque_mode() const { return m_mode; }
        uint8_t faults() const { return m_faults; }
        float setpoint() const { return m_setpoint; }
        float u_q_applied() const { return m_u_q; }
        float velocity_rad_s() const { return m_encoder.velocity_rad_s(); }
        float angle_rad() const;
        const Limits& limits() const { return m_limits; }
        const Alignment& alignment() const { return m_align; }

        static const char* state_name(State s);

    private:
        Pwm3& m_pwm;
        RotorEncoder& m_encoder;
        AnalogMonitor& m_analog;
        const uint32_t m_pole_pairs;
        Limits m_limits;

        volatile State m_state = State::BOOT;
        TorqueMode m_mode = TorqueMode::VOLTAGE;
        volatile uint8_t m_faults = 0;
        volatile float m_setpoint = 0.0f;
        volatile float m_u_q = 0.0f;
        Alignment m_align{false, 1, 0, 0};

        // Alignment sequence, advanced in the ISR
        uint32_t m_align_tick = 0;
        uint32_t m_align_start_count = 0;
        uint32_t m_align_mid_count = 0;
        float m_align_voltage = 0.0f;
        uint32_t m_ticks_per_s = 0;

        static void pwm_update_callback(void* context);
        void on_pwm_update();
        void align_step(uint32_t count);
        float electrical_angle(uint32_t count) const;
        void enter_fault(uint8_t fault);
        void set_state(State s);
};

// The status frame sends State as its numeric value
static_assert(static_cast<uint8_t>(MotorController::State::BOOT)      == static_cast<uint8_t>(esc::State::BOOT), "state codes");
static_assert(static_cast<uint8_t>(MotorController::State::WAIT_HOST) == static_cast<uint8_t>(esc::State::WAIT_HOST), "state codes");
static_assert(static_cast<uint8_t>(MotorController::State::ALIGN)     == static_cast<uint8_t>(esc::State::ALIGN), "state codes");
static_assert(static_cast<uint8_t>(MotorController::State::IDLE)      == static_cast<uint8_t>(esc::State::IDLE), "state codes");
static_assert(static_cast<uint8_t>(MotorController::State::RUN)       == static_cast<uint8_t>(esc::State::RUN), "state codes");
static_assert(static_cast<uint8_t>(MotorController::State::FAULT)     == static_cast<uint8_t>(esc::State::FAULT), "state codes");

#endif
#endif // MOTOR_CONTROLLER_HPP
