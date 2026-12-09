#ifndef BOARD_ADC_H
#define BOARD_ADC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f4xx_hal.h"

/** @brief ADC 原始采样值（12 位，0..4095）。 */
typedef uint16_t Adc_ValueType;

/** @brief 每个逻辑通道对应一路采样信号。 */
typedef enum
{
    ADC_CH_ID_PHASE_U_CURRENT = 0,
    ADC_CH_ID_PHASE_V_CURRENT,
    ADC_CH_ID_PHASE_W_CURRENT,
    ADC_CH_ID_DC_BUS_VOLTAGE,
    ADC_CH_ID_POWER_STAGE_TEMP,
    ADC_CH_ID_COUNT
} Adc_ChannelType;

/** @brief 初始化两个 ADC 的软件状态，硬件由 CubeMX 初始化。 */
void Adc_Init(void);

/** @brief 启动 ADC1 电压、温度采样和 ADC2 电流采样。 */
void Adc_Start(void);

/** @brief 停止两个 ADC 的采样。 */
void Adc_Stop(void);

/** @brief 独立启动 ADC1 的循环 DMA，首次转换由软件触发。 */
void Adc1_Start(void);

/** @brief 独立停止 ADC1，不影响 ADC2。 */
void Adc1_Stop(void);

/** @brief 独立启动 ADC2 的循环 DMA 及 TIM2_CH2 触发。 */
void Adc2_Start(void);

/** @brief 独立停止 ADC2 及其触发，不影响 ADC1。 */
void Adc2_Stop(void);

/**
 * @brief 读取信号对应的最新 DMA 采样值。
 * @param[in] ChannelId 逻辑信号 ID。
 * @param[out] Value 原始采样值，读取失败时保持不变。
 * @return 成功、未初始化、参数无效、尚无采样或对应 ADC 故障。
 */
void Adc_ReadChannel(Adc_ChannelType ChannelId, Adc_ValueType *Value);

/** @brief 由统一回调模块转发的 ADC DMA 完成事件。 */
void Adc_ConvCpltHandler(ADC_HandleTypeDef *hadc);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_ADC_H */
