/**
 ******************************************************************************
 * @file    app.cpp
 * @brief   ESC firmware entry (B-G431B-ESC1), see spec.md
 ******************************************************************************
 * - TIM1: centre-aligned complementary PWM to the L6387E gate drivers, 25 kHz;
 *   its update interrupt runs the FOC loop once per period.
 * - TIM4: flywheel encoder on J8 (A/B/Z = PB6/PB7/PB8), Y-cable shared with the
 *   Nucleo, which also powers the encoder.
 * - ADC1: bus voltage (PA0) and board temperature (PB14).
 * - USART2 (PB3/PB4): J3 to the F4 and the daughterboard's ST-LINK virtual COM port.
 *   Bench build (BENCH_MODE): text console at 115200 Bd over the virtual COM port.
 *   Normal build: WAIT_HOST, outputs off (F4 protocol not implemented yet).
 * - PC6: status LED.
 *
 * CubeMX only provides HAL_Init, the clock setup (170 MHz from the 8 MHz crystal)
 * and its peripheral init; everything used here is configured by register.
 ******************************************************************************
 */

#include "app.hpp"
#include "analog_monitor.hpp"
#include "com.hpp"
#include "hw.hpp"
#include "motor_controller.hpp"
#include "pwm3.hpp"
#include "rotor_encoder.hpp"
#ifdef BENCH_MODE
#include "bench_console.hpp"
#endif

namespace
{
// Motor and encoder
constexpr uint32_t POLE_PAIRS   = 11;     // GM4108H-120T, 24N22P
constexpr uint32_t FLYWHEEL_PPR = 2048;   // AMT103 DIP switch 0000; same encoder as the main firmware's FLYWHEEL_PPR
constexpr uint8_t  ENCODER_FILTER = 3;    // 8 samples at f_CK_INT

// Power stage (ST's B-G431B-ESC1 board description: dead time 800 ns, minimum 700 ns)
constexpr uint32_t PWM_HZ      = 25000;
constexpr uint32_t DEADTIME_NS = 800;

#ifdef BENCH_MODE
constexpr uint32_t UART_BAUD = 115200;    // ST-LINK virtual COM port
#else
constexpr uint32_t UART_BAUD = 1000000;   // link to the F4, see spec.md
#endif

constexpr MotorController::Limits DEFAULT_LIMITS{
    3.0f,    // voltage_v: ~0.6 A phase current at standstill (4.8 Ohm per phase, 9.6 Ohm between two terminals)
    1.0f,    // current_a (current mode, not implemented yet)
    100.0f,  // speed_rad_s cutoff, ~950 rpm
    8.0f,    // vbus_min_v (board minimum 8 V)
    28.0f,   // vbus_max_v (board maximum 6S, 28 V)
    70.0f,   // temp_max_c (ST: max sensor temperature 70 degC)
};

UARTCom uart({USART2, USART2_IRQn, UART_BAUD, {GPIOB, 3, 7}, {GPIOB, 4, 7}});

Pwm3 pwm({TIM1,
          {{GPIOA, 8, 6}, {GPIOA, 9, 6}, {GPIOA, 10, 6}},    // UH, VH, WH
          {{GPIOC, 13, 4}, {GPIOA, 12, 6}, {GPIOB, 15, 4}},  // UL, VL, WL
          PWM_HZ, DEADTIME_NS});

RotorEncoder encoder({TIM4, {GPIOB, 6, 2}, {GPIOB, 7, 2}, {GPIOB, 8, 2},
                      4u * FLYWHEEL_PPR, ENCODER_FILTER});

AnalogMonitor analog;

MotorController motor(pwm, encoder, analog, POLE_PAIRS, DEFAULT_LIMITS);

#ifdef BENCH_MODE
BenchConsole bench(uart, motor, analog);
#endif


// Status LED on PC6: on = outputs active, 1 Hz = idle, 5 Hz = fault, short flash = waiting for the host
void led_service(uint32_t now_ms)
{
    bool on = false;
    switch (motor.state())
    {
        case MotorController::State::ALIGN:
        case MotorController::State::RUN:       on = true; break;
        case MotorController::State::IDLE:      on = (now_ms % 1000u) < 500u; break;
        case MotorController::State::FAULT:     on = (now_ms % 200u) < 100u; break;
        case MotorController::State::WAIT_HOST: on = (now_ms % 2000u) < 50u; break;
        default:                                on = false; break;
    }
    GPIOC->BSRR = on ? GPIO_BSRR_BS6 : GPIO_BSRR_BR6;
}
}  // namespace


extern "C" void run_app(void)
{
    // Keep the debug clock running during WFI sleep, otherwise the debugger
    // cannot attach to the running target (flashing then needs connect-under-reset)
    DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;

    hw::configure_output(GPIOC, 6);
    analog.initialize();
    encoder.initialize();
    pwm.initialize();
    motor.initialize();
    uart.initialize();

#ifdef BENCH_MODE
    bench.initialize();
#else
    motor.wait_for_host();
#endif

    uint32_t last_ms = HAL_GetTick();
    for (;;)
    {
        __WFI();  // woken by the 25 kHz PWM interrupt and the 1 kHz SysTick

        const uint32_t now_ms = HAL_GetTick();
        if (now_ms == last_ms)
        {
            continue;
        }
        const float dt_s = static_cast<float>(now_ms - last_ms) * 1e-3f;
        last_ms = now_ms;

        motor.service(dt_s);
#ifdef BENCH_MODE
        bench.service(now_ms);
#endif
        led_service(now_ms);
    }
}
