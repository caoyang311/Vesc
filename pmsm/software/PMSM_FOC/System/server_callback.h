/**
 * @file server_callback.h
 * @brief HAL 中断回调统一入口，业务处理由各模块完成。
 */
#ifndef SERVER_CALLBACK_H
#define SERVER_CALLBACK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* SERVER_CALLBACK_H */
