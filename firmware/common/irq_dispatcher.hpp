#ifndef IRQ_DISPATCHER_H
#define IRQ_DISPATCHER_H

#include "hw.hpp"

/*
    Dispatcher functionality that bridges class context/scope with global interrupt handlers
    defined by the STM32 source. Keeps functionality together in one place but allows for interrupt handling.

    Classes that want to handle interrupts must:
    1) Include "irq_dispatcher.h" in their header file
    2) Contain a static method with signature: static void callback(void* context);
    3) Register the callback and context (usually "this") in their constructor:
        register_irq_handler(IRQn, &Class::callback, this);
    4) Implement the callback to cast the context back to the class and call a member function.
       Example:
           void Class::callback(void* context)
           {
               Class* self = static_cast<Class*>(context);
               self->member_function();
           }
    5) Add the IRQ handler to the firmware's Core/Src/irq_handlers.cpp if not already defined;
       it calls irq_dispatch(IRQn)

    Shared by both firmwares. The interrupt handlers themselves stay in each firmware's
    irq_handlers.cpp: handlers that CubeMX generates in stm32xxxx_it.c (system exceptions
    and every interrupt enabled in the .ioc) must not be defined there again.
*/

// Highest IRQn of the chip
#if defined(STM32F446xx)
#define IRQ_CONTEXT_REGISTRY_SIZE  (static_cast<uint32_t>(FMPI2C1_ER_IRQn) + 1)
#elif defined(STM32G431xx)
#define IRQ_CONTEXT_REGISTRY_SIZE  (static_cast<uint32_t>(FMAC_IRQn) + 1)
#else
#error "irq_dispatcher: add the highest IRQn of this chip"
#endif

void register_irq_handler(IRQn_Type irqn, void (*callback)(void*), void* context);
void irq_dispatch(IRQn_Type irqn);  // call from the interrupt handler

#endif
