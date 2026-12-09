#ifndef ADC_CONFIG_H
#define ADC_CONFIG_H

/* DMA 索引必须与 CubeMX 配置的规则序列 Rank - 1 一致。 */
#define ADC1_CHANNEL_COUNT                  (2U)
#define ADC1_POWER_STAGE_TEMP_INDEX         (0U) /* IN0，Rank 1 */
#define ADC1_DC_BUS_VOLTAGE_INDEX           (1U) /* IN9，Rank 2 */

#define ADC2_CHANNEL_COUNT                  (3U)
#define ADC2_PHASE_W_CURRENT_INDEX          (0U) /* IN3，Rank 1 */
#define ADC2_PHASE_V_CURRENT_INDEX          (1U) /* IN6，Rank 2 */
#define ADC2_PHASE_U_CURRENT_INDEX          (2U) /* IN8，Rank 3 */

#endif /* ADC_CONFIG_H */
