/*
 * visualizer.h - logica del visualizzatore musicale (Cortex-M7)
 */
#ifndef VISUALIZER_H
#define VISUALIZER_H

#include "main.h"

/* htim_a: TIM1 (CH1..CH4 -> file LED 1..4)
 * htim_b: TIM4 (CH3, CH4 -> file LED 5, 6) */
void vis_init(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c,
              TIM_HandleTypeDef *htim_a, TIM_HandleTypeDef *htim_b);

/* da chiamare continuamente nel while(1) del main */
void vis_task(void);

#endif
