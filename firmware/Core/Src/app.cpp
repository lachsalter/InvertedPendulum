/**
 ******************************************************************************
 * @file    app.cpp
 * @brief   Application entry: heartbeat LED, both encoders, status to the PC
 ******************************************************************************
 * - Heartbeat: TIM2 channel 1 in output-compare toggle mode drives PA0 (AF1)
 *   directly; the interrupt moves the compare value half a period ahead -> 1 Hz.
 * - Encoders: pendulum on TIM3 (PA6/PA7, index PB0), flywheel on TIM4
 *   (PB6/PB7, index PB8), see spec.md.
 * - Host link: USART2 (PA2/PA3) = Nucleo ST-LINK virtual COM port, 115200 8N1.
 *   A status line with both encoders is sent every 100 ms.
 *
 * CubeMX only provides HAL_Init, the clock setup and its peripheral init; the
 * peripherals used here are configured completely by register and override
 * whatever the MX_*_Init functions set.
 ******************************************************************************
 */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "app.hpp"
#include "com.hpp"
#include "encoder.hpp"
#include "hw.hpp"

namespace
{
constexpr uint32_t HEARTBEAT_TICK_HZ = 1000u;  // TIM2 tick after the prescaler
constexpr uint32_t HEARTBEAT_TOGGLE  = 500u;   // ticks, half of the 1 Hz period
constexpr uint32_t STATUS_PERIOD_MS  = 100u;
constexpr uint32_t ENCODER_PPR       = 2048u;  // AMT103 DIP switch setting
constexpr uint8_t  ENCODER_FILTER    = 3u;     // 8 samples at f_CK_INT

constexpr float RAD_TO_DEG = 57.29577951f;

UARTCom host({USART2, USART2_IRQn, 115200u, {GPIOA, 2, 7}, {GPIOA, 3, 7}});

Encoder pendulum({TIM3, {GPIOA, 6, 2}, {GPIOA, 7, 2}, {GPIOB, 0, 2},
                  4u * ENCODER_PPR, false, ENCODER_FILTER});
Encoder flywheel({TIM4, {GPIOB, 6, 2}, {GPIOB, 7, 2}, {GPIOB, 8, 2},
                  4u * ENCODER_PPR, false, ENCODER_FILTER});


void print(const char* text)
{
    host.tx_data(reinterpret_cast<const uint8_t*>(text), strlen(text));
}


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


// Integer formatting only: newlib-nano's printf has no float support
long tenth_deg(float rad)  { return std::lround(rad * RAD_TO_DEG * 10.0f); }
long deg_per_s(float rad_s) { return std::lround(rad_s * RAD_TO_DEG); }


void send_status(uint32_t now_ms)
{
    // Sign printed separately, otherwise -0.5 deg would come out as "0.5"
    const long angle = tenth_deg(pendulum.angle_rad());
    char line[160];
    snprintf(line, sizeof(line),
             "t=%lu ms | pend: cnt=%ld ang=%s%ld.%ld deg vel=%ld deg/s idx=%s | "
             "fly: cnt=%ld vel=%ld deg/s idx=%s\r\n",
             static_cast<unsigned long>(now_ms),
             static_cast<long>(pendulum.counts()),
             angle < 0 ? "-" : "", std::labs(angle) / 10, std::labs(angle) % 10,
             deg_per_s(pendulum.velocity_rad_s()),
             pendulum.index_seen() ? "yes" : "no",
             static_cast<long>(flywheel.counts()),
             deg_per_s(flywheel.velocity_rad_s()),
             flywheel.index_seen() ? "yes" : "no");
    print(line);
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

    heartbeat_init();
    host.initialize();
    pendulum.initialize();
    flywheel.initialize();

    print("\r\nInvertedPendulum firmware: NUCLEO-F446RE\r\n");

    uint32_t last_ms = HAL_GetTick();
    for (;;)
    {
        __WFI();  // woken at least every 1 ms by the HAL SysTick

        const uint32_t now_ms = HAL_GetTick();
        if (now_ms - last_ms >= STATUS_PERIOD_MS)
        {
            const float dt_s = static_cast<float>(now_ms - last_ms) * 1e-3f;
            last_ms = now_ms;

            pendulum.update(dt_s);
            flywheel.update(dt_s);
            send_status(now_ms);
        }
    }
}
