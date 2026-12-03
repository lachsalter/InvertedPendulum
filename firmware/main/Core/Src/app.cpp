/**
 ******************************************************************************
 * @file    app.cpp
 * @brief   Application entry: heartbeat LED, both encoders, ESC link, telemetry to the PC
 ******************************************************************************
 * - Heartbeat: TIM2 channel 1 in output-compare toggle mode drives PA0 (AF1)
 *   directly; the interrupt moves the compare value half a period ahead -> 1 Hz.
 * - Encoders: pendulum on TIM3 (PA6/PA7, index PB0), flywheel on TIM4
 *   (PB6/PB7, index PB8), see spec.md.
 * - Host link: USART2 (PA2/PA3) = Nucleo ST-LINK virtual COM port, 115200 8N1.
 *   Binary frames per spec.md "Host protocol": telemetry at 200 Hz, ESC status
 *   at 50 Hz, log text.
 * - ESC link: USART1 (PA9 TX -> J3-4, PA10 RX <- J3-2), 1 Mbaud, one command per
 *   millisecond, see firmware/esc/spec.md. No controller yet: enable = 0.
 * - Timestamps: TIM5 as free-running microsecond counter.
 *
 * CubeMX only provides HAL_Init, the clock setup and its peripheral init; the
 * peripherals used here are configured completely by register and override
 * whatever the MX_*_Init functions set.
 ******************************************************************************
 */

#include "app.hpp"
#include "com.hpp"
#include "encoder.hpp"
#include "hw.hpp"
#include "esc_client.hpp"
#include "esc_protocol.hpp"
#include "host_protocol.hpp"
#include "packet.hpp"
#include "timebase.hpp"

namespace
{
constexpr uint32_t HEARTBEAT_TICK_HZ   = 10000u; // TIM2 tick after the 16-bit prescaler (90 MHz / 9000)
constexpr uint32_t HEARTBEAT_TOGGLE    = 5000u;  // ticks, half of the 1 Hz period
constexpr uint32_t TELEMETRY_PERIOD_MS = 5u;     // 200 Hz
constexpr uint32_t ESC_STATUS_PERIOD_MS = 20u;   // 50 Hz
constexpr uint32_t PENDULUM_PPR        = 2048u;  // AMT103 DIP switch 0000 (factory default)
constexpr uint32_t FLYWHEEL_PPR        = 2048u;   // AMT103 DIP switch 0000 (factory default)
constexpr uint8_t  ENCODER_FILTER      = 8u;     // ICxF 1000: 6 samples at f_DTS/8 = ~530 ns at 90 MHz

UARTCom host_uart({USART2, USART2_IRQn, 115200u, {GPIOA, 2, 7}, {GPIOA, 3, 7}});
packet::PacketWriter frames(host_uart);

UARTCom esc_uart({USART1, USART1_IRQn, esc::BAUD, {GPIOA, 9, 7}, {GPIOA, 10, 7}});
EscClient esc_link(esc_uart);

Encoder pendulum({TIM3, {GPIOA, 6, 2}, {GPIOA, 7, 2}, {GPIOB, 0, 2},
                  4u * PENDULUM_PPR, false, ENCODER_FILTER});
Encoder flywheel({TIM4, {GPIOB, 6, 2}, {GPIOB, 7, 2}, {GPIOB, 8, 2},
                  4u * FLYWHEEL_PPR, false, ENCODER_FILTER});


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


void send_telemetry(uint32_t t_us)
{
    host::TelemetryV2 t{};
    t.t_us = t_us;
    t.pend_counts = pendulum.counts();
    t.fly_counts = flywheel.counts();
    t.pend_idx_counts = pendulum.index_counts();
    t.fly_idx_counts = flywheel.index_counts();
    t.flags = (pendulum.index_seen() ? host::FLAG_PEND_INDEX : 0u)
            | (flywheel.index_seen() ? host::FLAG_FLY_INDEX : 0u);
    t.pend_ppr = PENDULUM_PPR;
    t.fly_ppr = FLYWHEEL_PPR;
    frames.send(host::Type::TELEMETRY_V2, t);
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

    frames.send_text(static_cast<uint8_t>(host::Type::LOG),
                     "InvertedPendulum firmware: NUCLEO-F446RE, telemetry v2 at 200 Hz, ESC link");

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

        // ESC: read its status, send one command (enable = 0 until there is a controller)
        esc_link.set_command(false, 0.0f);
        esc_link.service(now_ms);

        if (now_ms - last_telemetry_ms >= TELEMETRY_PERIOD_MS)
        {
            last_telemetry_ms += TELEMETRY_PERIOD_MS;  // fixed schedule, no drift from late wake-ups

            const uint32_t now_us = timebase::now_us();
            const float dt_s = static_cast<float>(now_us - last_us) * 1e-6f;
            last_us = now_us;

            pendulum.update(dt_s);
            flywheel.update(dt_s);
            send_telemetry(now_us);
        }

        if (now_ms - last_esc_status_ms >= ESC_STATUS_PERIOD_MS)
        {
            last_esc_status_ms += ESC_STATUS_PERIOD_MS;
            send_esc_status(now_ms);
        }
    }
}
