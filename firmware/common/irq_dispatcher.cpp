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


void irq_dispatch(IRQn_Type irqn)
{
    IrqContext& c = irq_context_registry[irqn];
    if (c.callback)
        c.callback(c.context);
}
