#ifndef APP_HPP
#define APP_HPP

#ifdef __cplusplus
extern "C" {
#endif

/* Application entry, called from main.c after the CubeMX init. Does not return. */
void run_app(void);

/* Register-level TIM2 interrupt, called from TIM2_IRQHandler in stm32f4xx_it.c */
void app_tim2_irq(void);

#ifdef __cplusplus
}
#endif

#endif
