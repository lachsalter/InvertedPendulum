/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Blink LED on PA0 at 1 Hz with TIM2 output compare (register level)
 ******************************************************************************
 * TIM2 runs from the 16 MHz HSI (reset clock, APB1 prescaler 1) with a 1 kHz
 * tick. Channel 1 is in toggle mode and drives PA0 (AF1) directly: on every
 * compare match the hardware toggles the pin and the interrupt moves the compare
 * value 500 ticks ahead. Toggle every 500 ms -> 1 Hz blink.
 ******************************************************************************
 */

#include <stdint.h>
#include "stm32f4xx.h"

#define TIM2_CLK_HZ      16000000u  /* HSI, APB1 prescaler 1 -> timer clock = HCLK */
#define TICK_HZ          1000u      /* timer tick after prescaler */
#define TOGGLE_TICKS     500u       /* half of the 1 Hz period */

/* Called from the startup code before main() */
void SystemInit(void)
{
    /* Enable full access to the FPU (CP10/CP11); the build uses -mfloat-abi=hard */
    SCB->CPACR |= (3u << 20) | (3u << 22);
}

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_CC1IF)
    {
        /* rc_w0: writing 0 clears the flag, writing 1 leaves the others unchanged */
        TIM2->SR = ~TIM_SR_CC1IF;
        /* Schedule the next toggle; 32-bit wrap-around of CCR1/CNT is harmless */
        TIM2->CCR1 += TOGGLE_TICKS;
    }
}

static void gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;  /* read back: let the clock enable take effect */

    /* PA0: alternate function 1 = TIM2_CH1 */
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~GPIO_AFRL_AFSEL0) | (1u << GPIO_AFRL_AFSEL0_Pos);
    GPIOA->MODER  = (GPIOA->MODER & ~GPIO_MODER_MODER0) | (2u << GPIO_MODER_MODER0_Pos);
}

static void tim2_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;

    TIM2->PSC  = TIM2_CLK_HZ / TICK_HZ - 1u;  /* 16 MHz / 16000 = 1 kHz */
    TIM2->ARR  = 0xFFFFFFFFu;                 /* free-running 32-bit counter */
    TIM2->CCR1 = TOGGLE_TICKS;

    /* CH1 output, OC1M = 011: toggle on match */
    TIM2->CCMR1 = (TIM2->CCMR1 & ~(TIM_CCMR1_CC1S | TIM_CCMR1_OC1M))
                | (3u << TIM_CCMR1_OC1M_Pos);
    TIM2->CCER |= TIM_CCER_CC1E;

    /* Load PSC (it is buffered until the next update event), then clear the
       update flag this sets so no stale flag is pending */
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR  = 0;

    TIM2->DIER |= TIM_DIER_CC1IE;
    NVIC_SetPriority(TIM2_IRQn, 1);
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 |= TIM_CR1_CEN;
}

int main(void)
{
    /* Keep the debug clock running during WFI sleep, otherwise the debugger
       cannot attach to the running target (flashing then needs connect-under-reset) */
    DBGMCU->CR |= DBGMCU_CR_DBG_SLEEP;

    gpio_init();
    tim2_init();

    for (;;)
    {
        __WFI();  /* sleep, everything happens in hardware and the interrupt */
    }
}
