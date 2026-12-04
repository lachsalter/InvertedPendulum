/**
 ******************************************************************************
 * @file    app.cpp
 * @brief   Application entry: heartbeat LED, encoders, balance controller, ESC link, IMU, host link
 ******************************************************************************
 * - Heartbeat: TIM2 channel 1 in output-compare toggle mode drives PA0 (AF1)
 *   directly; the interrupt moves the compare value half a period ahead -> 1 Hz.
 * - Encoders: pendulum on TIM3 (PA6/PA7, index PB0), flywheel on TIM4
 *   (PB6/PB7, index PB8), see spec.md.
 * - Control loop: 1 kHz on the SysTick, BalanceController (LQR state feedback, see
 *   balance_controller.hpp) -> voltage setpoint for the ESC.
 * - Host link: USART2 (PA2/PA3) = Nucleo ST-LINK virtual COM port, 230400 8N1.
 *   Binary frames per spec.md "Host protocol": telemetry v3 at 100 Hz, ESC status
 *   at 50 Hz, log text; commands from the PC: gains, arm/disarm, zero.
 * - ESC link: USART1 (PA9 TX -> J3-4, PA10 RX <- J3-2), 1 Mbaud, one command per
 *   millisecond, see firmware/esc/spec.md.
 * - IMU: BMX160 (DFRobot SEN0373) on I2C3 (PA8 SCL, PC9 SDA), 400 kHz, interrupt-driven;
 *   accel and gyro sampled at 400 Hz, read at 100 Hz and sent raw to the host (IMU frame). ImuTheta
 *   estimates the pendulum angle from each sample (IMU angle frame, see imu_theta.md); not used by
 *   the controller yet.
 * - Timestamps: TIM5 as free-running microsecond counter.
 *
 * CubeMX only provides HAL_Init, the clock setup and its peripheral init; the
 * peripherals used here are configured completely by register and override
 * whatever the MX_*_Init functions set.
 ******************************************************************************
 */

#include "app.hpp"

#include <cstdio>
#include <cstring>

#include "balance_controller.hpp"
#include "bmx160.hpp"
#include "com.hpp"
#include "encoder.hpp"
#include "hw.hpp"
#include "esc_client.hpp"
#include "esc_protocol.hpp"
#include "host_protocol.hpp"
#include "i2c.hpp"
#include "imu_theta.hpp"
#include "packet.hpp"
#include "timebase.hpp"

namespace
{
constexpr uint32_t HEARTBEAT_TICK_HZ   = 10000u; // TIM2 tick after the 16-bit prescaler (90 MHz / 9000)
constexpr uint32_t HEARTBEAT_TOGGLE    = 5000u;  // ticks, half of the 1 Hz period
constexpr uint32_t TELEMETRY_PERIOD_MS = 10u;    // 100 Hz
constexpr uint32_t ESC_STATUS_PERIOD_MS = 20u;   // 50 Hz
constexpr uint32_t PENDULUM_PPR        = 2048u;  // AMT103 DIP switch 0000 (factory default)
constexpr uint32_t FLYWHEEL_PPR        = 2048u;   // AMT103 DIP switch 0000 (factory default)
constexpr uint8_t  ENCODER_FILTER      = 8u;     // ICxF 1000: 6 samples at f_DTS/8 = ~530 ns at 90 MHz

// 230400 Bd: telemetry, ESC status, IMU and IMU angle frames need 12.7 kB/s, 55 % of the link
UARTCom host_uart({USART2, USART2_IRQn, 230400u, {GPIOA, 2, 7}, {GPIOA, 3, 7}});
packet::PacketWriter frames(host_uart);
packet::PacketParser host_commands(&host::command_length);

UARTCom esc_uart({USART1, USART1_IRQn, esc::BAUD, {GPIOA, 9, 7}, {GPIOA, 10, 7}});
EscClient esc_link(esc_uart);

Encoder pendulum({TIM3, {GPIOA, 6, 2}, {GPIOA, 7, 2}, {GPIOB, 0, 2},
                  4u * PENDULUM_PPR, false, ENCODER_FILTER});
Encoder flywheel({TIM4, {GPIOB, 6, 2}, {GPIOB, 7, 2}, {GPIOB, 8, 2},
                  4u * FLYWHEEL_PPR, false, ENCODER_FILTER});

// Measured values: measurements/README.md. Gains: `pendulum-lqr --w-theta-deg 1 --w-phi 50`
// in simulation/ (1 kHz; stiffer angle, weaker wheel-position term than the default
// weights, against the limit cycle from pivot friction), changeable with SET_GAINS.
constexpr BalanceController::Config CONTROLLER_CONFIG{
    4u * PENDULUM_PPR,
    4u * FLYWHEEL_PPR,
    0.033f,     // c = k_t / R, N m/V
    0.138f,     // k_e, V/(rad/s)
    0.12f,      // u_0, V
    6.0f,       // voltage limit, V: same as the ESC's DEFAULT_LIMITS
    0.1396f,    // capture: 8 deg (let go before it engages: a hand holding it uses up the wheel's speed range)
    5.0f,       // capture only with the wheel slower than 5 rad/s
    0.4363f,    // release (fallen): 25 deg
    10.0f,      // phi limit, rad
    500u,       // saturated 0.5 s in a row -> released
    {-5.8832f, -0.30644f, -0.0018831f, -0.0072725f},
};
BalanceController controller(CONTROLLER_CONFIG);

// BMX160 on the SEN0373 module: SDO pulled low on the module -> address 0x68. The module
// has 10 kOhm pull-ups on both sides of its level shifters; the internal ones only keep
// the lines defined while it is unplugged.
I2CBus imu_bus({I2C3, I2C3_EV_IRQn, I2C3_ER_IRQn, {GPIOA, 8, 4}, {GPIOC, 9, 4},
                400000u, 2000u, true});
// Ranges: a fall from upright reaches ~1080 deg/s and, at the bottom, |f| ~ 5.9 g with the
// sensor 135 mm from the pivot (imu_theta.md). ODR 400 Hz with OSR4 keeps the bandwidth of 100 Hz/normal
// (-3 dB at ~40 Hz accel, ~34 Hz gyro) and filters ahead of the 100 Hz reads, but a sample
// is only 0..2.5 ms old when read instead of 0..10 ms.
Bmx160 imu({&imu_bus, 0x68,
            bmx160::AccRange::G8, bmx160::Odr::HZ400, bmx160::Filter::OSR4,
            bmx160::GyrRange::DPS2000, bmx160::Odr::HZ400, bmx160::Filter::OSR4,
            10000u,      // read every 10 ms (100 Hz)
            1000000u,    // retry a failed initialization after 1 s
            10u});       // 10 failed reads in a row -> initialize again

// From calib.json (host/scripts/imu_theta.py --cpp): fitted against the encoder,
// lever arm 135.2 mm, IMU lag 11.0 ms, accel residual 0.241 m/s^2
constexpr ImuThetaConfig IMU_THETA_CONFIG{
    {0.012857f, 0.181919f, 0.980359f},  // n
    0.005116f,  // b_g, rad/s
    {0.999917f, -0.002352f, -0.012677f},  // u
    {0.000000f, 0.983215f, -0.182449f},  // v
    1.569354f,  // delta, rad
    0.988782f,  // k
    0.135183f,  // p_r, m
    -0.001839f,  // p_t, m
    0.057839f,  // b_u, m/s^2
    0.090090f,  // b_v, m/s^2
    0.5f,  // tau, s
    15.0f,  // theta_ddot low-pass, Hz
    100000u,  // max gap, us: longer restarts the filter
};
ImuTheta imu_theta(IMU_THETA_CONFIG);


void heartbeat_init()
{
    hw::configure_af({GPIOA, 0, 1});  // PA0 = TIM2_CH1
    hw::enable_clock(TIM2);

    TIM2->CR1  = 0;  // stop, and drop any mode left behind by MX_TIM2_Init
    TIM2->SMCR = 0;  // no slave/encoder mode: count the internal clock
    TIM2->DIER = 0;
    TIM2->CCER = 0;

    TIM2->PSC  = hw::bus_clock_hz(TIM2) / HEARTBEAT_TICK_HZ - 1u;
    TIM2->ARR  = 0xFFFFFFFFu;  // free-running 32-bit counter
    TIM2->CNT  = 0;
    TIM2->CCR1 = HEARTBEAT_TOGGLE;

    // CH1 output, OC1M = 011: toggle on match
    TIM2->CCMR1 = 3u << TIM_CCMR1_OC1M_Pos;
    TIM2->CCMR2 = 0;
    TIM2->CCER  = TIM_CCER_CC1E;

    // Load PSC (buffered until the next update event), then clear all flags
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR  = 0;

    TIM2->DIER = TIM_DIER_CC1IE;
    NVIC_SetPriority(TIM2_IRQn, 1);
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 = TIM_CR1_CEN;
}


void log(const char* text)
{
    frames.send_text(static_cast<uint8_t>(host::Type::LOG), text);
}


void log_gains(const char* prefix)
{
    char line[96];
    const float* k = controller.gains();
    snprintf(line, sizeof(line), "%s k1 %.5g k2 %.5g k3 %.5g k4 %.5g", prefix, k[0], k[1], k[2], k[3]);
    log(line);
}


// Commands from the PC, see spec.md "Commands (PC -> F4)"
void service_host_commands()
{
    uint8_t buf[64];
    size_t n;
    while ((n = host_uart.rx_data(buf, sizeof(buf))) > 0)
    {
        host_commands.feed(buf, n);
    }

    packet::Frame frame;
    while (host_commands.next(frame))
    {
        switch (static_cast<host::Type>(frame.type))
        {
            case host::Type::SET_GAINS:
            {
                float k[4];  // host::SetGains, copied out of the packed layout
                static_assert(sizeof(k) == sizeof(host::SetGains), "SetGains is k1..k4");
                memcpy(k, frame.payload, sizeof(k));  // length checked by the parser
                if (controller.set_gains(k))
                {
                    log_gains("gains");
                }
                break;
            }
            case host::Type::ARM:
            {
                host::Arm a;
                memcpy(&a, frame.payload, sizeof(a));
                if (a.on) controller.arm();
                else      controller.disarm();
                break;
            }
            case host::Type::ZERO:
                controller.zero();
                break;
            default:
                break;  // unknown type
        }
    }
}


void send_telemetry(uint32_t t_us)
{
    host::TelemetryV3 t{};
    t.t_us = t_us;
    t.pend_counts = pendulum.counts();
    t.fly_counts = flywheel.counts();
    t.pend_ppr = PENDULUM_PPR;
    t.fly_ppr = FLYWHEEL_PPR;
    t.theta = controller.theta();
    t.theta_dot = controller.theta_dot();
    t.phi = controller.phi();
    t.phi_dot = controller.phi_dot();
    t.tau = controller.tau();
    t.u_q = controller.u_q();
    t.mode = static_cast<uint8_t>(controller.mode());
    t.flags = (pendulum.index_seen() ? host::FLAG_PEND_INDEX : 0u)
            | (flywheel.index_seen() ? host::FLAG_FLY_INDEX : 0u)
            | (controller.zeroed() ? host::FLAG_ZEROED : 0u)
            | (controller.saturated() ? host::FLAG_SATURATED : 0u);
    frames.send(host::Type::TELEMETRY_V3, t);
}


void send_imu(const Bmx160Sample& s)
{
    host::Imu m{};
    m.t_us = s.t_us;
    for (int i = 0; i < 3; i++)
    {
        m.acc[i] = s.acc[i];
        m.gyr[i] = s.gyr[i];
    }
    m.temperature = s.temperature;
    m.sensor_time = s.sensor_time;
    m.gyr_fs_dps = imu.gyr_full_scale_dps();
    m.acc_fs_g = imu.acc_full_scale_g();
    const uint32_t errors = imu.read_errors();
    m.read_errors = static_cast<uint16_t>(errors > 0xFFFFu ? 0xFFFFu : errors);
    frames.send(host::Type::IMU, m);
}


// Pendulum angle from the IMU sample, sent right after its IMU frame
void update_imu_theta(const Bmx160Sample& s)
{
    float f[3];
    float w[3];
    bool saturated = false;
    for (int i = 0; i < 3; i++)
    {
        f[i] = imu.acc_ms2(s.acc[i]);
        w[i] = imu.gyr_rad_s(s.gyr[i]);
        saturated = saturated || s.acc[i] <= -32767 || s.acc[i] >= 32767 || s.gyr[i] <= -32767 || s.gyr[i] >= 32767;
    }
    imu_theta.update(s.t_us, f, w, saturated);

    host::ImuAngle a{};
    a.t_us = s.t_us;
    a.theta = imu_theta.theta();
    a.theta_dot = imu_theta.theta_dot();
    a.theta_acc = imu_theta.theta_acc();
    a.bias = imu_theta.bias();
    frames.send(host::Type::IMU_ANGLE, a);
}


void send_esc_status(uint32_t now_ms)
{
    const esc::Status& st = esc_link.status();
    host::EscStatus e{};
    e.esc_state = st.state;
    e.esc_faults = st.faults;
    e.link = (esc_link.link_ok(now_ms) ? host::LINK_OK : 0u) | (esc_link.enabled() ? host::LINK_ENABLE : 0u);
    e.vbus_mv = st.vbus_mv;
    e.velocity = st.velocity;
    e.i_q = st.i_q;
    e.status_rx = esc_link.status_rx();
    const uint32_t errors = esc_link.link_errors();
    e.link_errors = static_cast<uint16_t>(errors > 0xFFFFu ? 0xFFFFu : errors);
    frames.send(host::Type::ESC_STATUS, e);
}
}  // namespace


extern "C" void app_tim2_irq(void)
{
    if (TIM2->SR & TIM_SR_CC1IF)
    {
        // rc_w0: writing 0 clears the flag, writing 1 leaves the others unchanged
        TIM2->SR = ~TIM_SR_CC1IF;
        // Schedule the next toggle; 32-bit wrap-around of CCR1/CNT is harmless
        TIM2->CCR1 += HEARTBEAT_TOGGLE;
    }
}


extern "C" void run_app(void)
{
    // Keep the debug clock running during WFI sleep, otherwise the debugger
    // cannot attach to the running target (flashing then needs connect-under-reset)
    DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;

    timebase::initialize();
    heartbeat_init();
    host_uart.initialize();
    esc_uart.initialize();
    pendulum.initialize();
    flywheel.initialize();
    imu_bus.initialize();  // after timebase: the bus recovery times its SCL pulses with it

    log("InvertedPendulum firmware: NUCLEO-F446RE, 1 kHz LQR, telemetry v3 at 100 Hz, ESC link, BMX160 + IMU angle at 100 Hz");
    log_gains("default gains");

    uint32_t last_ms = HAL_GetTick();
    uint32_t last_telemetry_ms = last_ms;
    uint32_t last_esc_status_ms = last_ms;
    uint32_t last_us = timebase::now_us();
    for (;;)
    {
        __WFI();  // woken at least every 1 ms by the HAL SysTick

        const uint32_t now_ms = HAL_GetTick();
        if (now_ms == last_ms)
        {
            continue;
        }
        last_ms = now_ms;

        const uint32_t now_us = timebase::now_us();
        const float dt_s = static_cast<float>(now_us - last_us) * 1e-6f;
        last_us = now_us;
        pendulum.update(dt_s);
        flywheel.update(dt_s);

        service_host_commands();

        // Control step on the ESC status of the previous millisecond, then one command to the ESC
        controller.step({now_us, pendulum.counts(), flywheel.counts(),
                         esc_link.link_ok(now_ms), static_cast<esc::State>(esc_link.status().state)});
        if (controller.take_fault_reset())
        {
            esc_link.request_fault_reset();
        }
        esc_link.set_command(controller.esc_enable(), controller.u_q());
        esc_link.service(now_ms);

        if (const char* event = controller.take_event())
        {
            log(event);
        }

        // IMU: never blocks; a read started here completes within about 0.6 ms
        imu.service(now_us);
        Bmx160Sample imu_sample;
        if (imu.take_sample(imu_sample))
        {
            send_imu(imu_sample);
            update_imu_theta(imu_sample);
        }
        if (const char* event = imu.take_event())
        {
            log(event);
        }

        if (now_ms - last_telemetry_ms >= TELEMETRY_PERIOD_MS)
        {
            last_telemetry_ms += TELEMETRY_PERIOD_MS;  // fixed schedule, no drift from late wake-ups
            send_telemetry(now_us);
        }

        if (now_ms - last_esc_status_ms >= ESC_STATUS_PERIOD_MS)
        {
            last_esc_status_ms += ESC_STATUS_PERIOD_MS;
            send_esc_status(now_ms);
        }
    }
}
