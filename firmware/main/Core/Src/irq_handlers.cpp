#include "irq_dispatcher.hpp"

// ##################################################################
// ################### Delegated IRQ Handlers #######################
// ##################################################################
// Interrupt handlers of the main firmware (STM32F446) that CubeMX does not generate,
// forwarded to the classes registered in the shared irq_dispatcher. Handlers generated
// in stm32f4xx_it.c (system exceptions, TIM2..TIM4 enabled in the .ioc) must not be
// defined here again.
extern "C"
{
    // USART2: Nucleo ST-LINK virtual COM port, not configured in the .ioc
    void USART2_IRQHandler(void)
    {
        irq_dispatch(USART2_IRQn);
    }

    // USART1: link to the flywheel ESC (J3), interrupt disabled in the .ioc
    void USART1_IRQHandler(void)
    {
        irq_dispatch(USART1_IRQn);
    }
}
