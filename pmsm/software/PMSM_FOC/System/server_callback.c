/**
 * @file server_callback.c
 * @brief 统一定义 HAL 中断回调，按外设转发到业务处理模块。
 */
#include "server_callback.h"
#include "Board_Adc.h"
#include "Board_485.h"
#include "Com.h"
#include "SystemTime.h"
#include "Sensor_Tamagawa.h"

/** @brief 转发 ADC 规则组 DMA 完成事件。 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if ((hadc->Instance == ADC2))    
    {
        Adc_ConvCpltHandler();
    }
}

/** @brief 转发定时器周期事件。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        SystemTime_Notification1ms();
        Sensor_Tamagawa_RequestAngle();/*请求角度*/
        Sensor_Tamagawa_ProcessAngle();/*处理角度*/
    }
}

/** @brief 转发串口发送完成事件。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        Rs485_TxCpltHandler();
    }
}

/** @brief 转发串口空闲及 DMA 接收事件。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance == USART1)
    {
        Com_RxEventHandler(size);
    }
    else if (huart->Instance == USART3)
    {
        Rs485_RxEventHandler(size);
    }
}
