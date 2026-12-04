#include "app.hpp"
#include "irq_dispatcher.hpp"

// ##################################################################
// ################### Delegated IRQ Handlers #######################
// ##################################################################
// Interrupt handlers of the main firmware (STM32F446) that CubeMX does not generate,
// forwarded to the classes registered in the shared irq_dispatcher. Handlers generated
// in stm32f4xx_it.c (system exceptions, TIM2..TIM4 and I2C3 enabled in the .ioc) must
// not be defined here again; those that are handled by a class call app_irq_dispatch()
// from their USER CODE section and return before the HAL handler.
extern "C"
{
    void app_irq_dispatch(int irqn)
    {
        irq_dispatch(static_cast<IRQn_Type>(irqn));
    }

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
