#include "irq_dispatcher.hpp"

// ##################################################################
// ################### Delegated IRQ Handlers #######################
// ##################################################################
// Interrupt handlers of the ESC firmware (STM32G431) that CubeMX does not generate,
// forwarded to the classes registered in the shared irq_dispatcher. Keep these
// peripherals' interrupts disabled in esc.ioc, otherwise CubeMX generates the same
// handlers in stm32g4xx_it.c.
extern "C"
{
    // USART2: J3 (link to the F4) and the daughterboard's ST-LINK virtual COM port
    void USART2_IRQHandler(void)
    {
        irq_dispatch(USART2_IRQn);
    }

    // TIM1 update: once per PWM period, runs the FOC loop
    void TIM1_UP_TIM16_IRQHandler(void)
    {
        irq_dispatch(TIM1_UP_TIM16_IRQn);
    }
}
