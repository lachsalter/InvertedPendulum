#ifndef APP_HPP
#define APP_HPP

#ifdef __cplusplus
extern "C" {
#endif

/* Application entry, called from main.c after the CubeMX init. Does not return. */
void run_app(void);

/* Register-level TIM2 interrupt, called from TIM2_IRQHandler in stm32f4xx_it.c */
void app_tim2_irq(void);

/* Forwards an interrupt whose handler CubeMX generates (I2C3 event and error) to the
   class registered for it in the irq_dispatcher, instead of the HAL handler.
   irqn: an IRQn_Type value. Called from stm32f4xx_it.c. */
void app_irq_dispatch(int irqn);

#ifdef __cplusplus
}
#endif

#endif
