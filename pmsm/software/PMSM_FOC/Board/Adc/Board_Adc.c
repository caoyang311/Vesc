#include "Board_Adc.h"
#include "Adc_Config.h"
#include "Motor.h"
#include "Motor_VF.h"
#include "Motor_IF.h"
#include "Motor_Speed.h"
#include "Motor_Identification.h"
#include "Dio.h"
#include "adc.h"
#include "tim.h"
#include <stddef.h>


static  Adc_ValueType Adc1_DmaBuffer[ADC1_CHANNEL_COUNT] = {0};
static  Adc_ValueType Adc2_DmaBuffer[ADC2_CHANNEL_COUNT] = {0};

void Adc_Init(void)
{
    uint32_t index = 0U;

    for (index = 0U; index < ADC1_CHANNEL_COUNT; index++)
    {
        Adc1_DmaBuffer[index] = 0U;
    }
    for (index = 0U; index < ADC2_CHANNEL_COUNT; index++)
    {
        Adc2_DmaBuffer[index] = 0U;
    }
}

void Adc1_Start(void)
{

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)Adc1_DmaBuffer, ADC1_CHANNEL_COUNT) != HAL_OK)
    {
        (void)HAL_ADC_Stop_DMA(&hadc1);
    }
    else
    {
        __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_HT);
    }
    HAL_ADC_Start(&hadc1);
}

void Adc1_Stop(void)
{
    (void)HAL_ADC_Stop_DMA(&hadc1);
}

void Adc2_Start(void)
{

        if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)Adc2_DmaBuffer, ADC2_CHANNEL_COUNT) != HAL_OK)
        {
            (void)HAL_ADC_Stop_DMA(&hadc2);
        }
        else
        {
            __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT);
            (void)HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

        }
}

void Adc2_Stop(void)
{
    (void)HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
    (void)HAL_ADC_Stop_DMA(&hadc2);
}

void Adc_Start(void)
{
    Adc1_Start();
    Adc2_Start();

}

void Adc_Stop(void)
{
    Adc2_Stop();
    Adc1_Stop();
}

void Adc_ReadChannel(Adc_ChannelType ChannelId, float *Value)
{
    switch (ChannelId)
    {
    case ADC_CH_ID_PHASE_U_CURRENT:
        *Value = (float)Adc2_DmaBuffer[ADC2_PHASE_U_CURRENT_INDEX];
        break;
    case ADC_CH_ID_PHASE_V_CURRENT:
        *Value = (float)Adc2_DmaBuffer[ADC2_PHASE_V_CURRENT_INDEX];
        break;
    case ADC_CH_ID_PHASE_W_CURRENT:
        *Value = (float)Adc2_DmaBuffer[ADC2_PHASE_W_CURRENT_INDEX];
        break;
    case ADC_CH_ID_DC_BUS_VOLTAGE:
        *Value = (float)Adc1_DmaBuffer[ADC1_DC_BUS_VOLTAGE_INDEX];
        break;
    case ADC_CH_ID_POWER_STAGE_TEMP:
        *Value = (float)Adc1_DmaBuffer[ADC1_POWER_STAGE_TEMP_INDEX];
        break;
    default:
        break;
    }
}

/** @brief 按 ADC 实例分别处理 DMA 完成，电流控制仅由 ADC2 调度。 */
void Adc_ConvCpltHandler(void)
{

        Dio_WriteChannel(DIO_CHANNEL_TEST, STD_HIGH);

        if (Motor_GetMode() == MOTOR_MODE_VF)
        {
            Motor_VF_ControlFunction();
        }
        else if (Motor_GetMode() == MOTOR_MODE_IF)
        {
            Motor_IF_ControlFunction();
        }
        else if (Motor_GetMode() == MOTOR_MODE_SPEED)
        {
            Motor_Speed_ControlFunction();
        }
        else if (Motor_GetMode() == MOTOR_MODE_IDENTIFICATION)
        {
            Motor_Identification_ControlFunction();
        }
        else
        {
        }
        Dio_WriteChannel(DIO_CHANNEL_TEST, STD_LOW);
}

