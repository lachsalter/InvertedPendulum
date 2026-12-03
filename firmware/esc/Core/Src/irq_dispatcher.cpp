#include "irq_dispatcher.hpp"

struct IrqContext
{
    void (*callback)(void*);
    void* context;
};


static IrqContext irq_context_registry[IRQ_CONTEXT_REGISTRY_SIZE];


void register_irq_handler(IRQn_Type irqn, void (*callback)(void*), void* context)
{
    uint32_t irqn_ = static_cast<uint32_t>(irqn);  // system exceptions are negative and end up out of range
    if (irqn_ >= IRQ_CONTEXT_REGISTRY_SIZE)
    {
        return; // invalid IRQn
    }

    irq_context_registry[irqn_] = {callback, context};
}


static inline void irq_dispatcher(IRQn_Type irqn)
{
    IrqContext& c = irq_context_registry[irqn];
    if (c.callback)
        c.callback(c.context);
}

// ##################################################################
// ################### Delegated IRQ Handlers #######################
// ##################################################################
// Only interrupts that CubeMX does not generate a handler for (see irq_dispatcher.hpp).
extern "C"
{
    // USART2: J3 (link to the F4) and the daughterboard's ST-LINK virtual COM port
    void USART2_IRQHandler(void)
    {
        irq_dispatcher(USART2_IRQn);
    }

    // TIM1 update: once per PWM period, runs the FOC loop
    void TIM1_UP_TIM16_IRQHandler(void)
    {
        irq_dispatcher(TIM1_UP_TIM16_IRQn);
    }
}
