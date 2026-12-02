#ifndef IRQ_DISPATCHER_H
#define IRQ_DISPATCHER_H

extern "C" {
    #include "main.h"
}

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
    5) Add the weakly defined IRQ handler under "Delegated IRQ Handlers" in irq_displatcher.cpp if not already defined

    STM32F446: handlers that CubeMX generates in stm32f4xx_it.c (system exceptions and every
    interrupt enabled in the .ioc) must not be defined again in irq_dispatcher.cpp. Either keep
    the peripheral's interrupt disabled in CubeMX, or call irq_dispatcher from its USER CODE block.
*/

#define IRQ_CONTEXT_REGISTRY_SIZE  (static_cast<uint32_t>(FMPI2C1_ER_IRQn) + 1)  // highest IRQn of the F446

void register_irq_handler(IRQn_Type irqn, void (*callback)(void*), void* context);

#endif
