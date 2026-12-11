#ifndef FOC_CURRENT_H
#define FOC_CURRENT_H

#include <stdbool.h>
#include <stdint.h>


#define HW_HAS_3_SHUNTS    /* 三电阻采样*/

typedef enum
{
    FOC_CURRENT_SAMPLE_MODE_HIGH_CURRENT = 0, /* 大电流采样模式 */
    FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO = 1 /* 下管导通最长采样模式 */
} FocCurrentSampleModeType;


typedef struct
{
    float adc_raw[3];
    float adc_offset[3];
    int adc_offset_raw[3];
    float amp_gain[3];
    float phase_current[3];
    float current_unbalance;
    bool full_clarke;
    FocCurrentSampleModeType sample_mode;
} FocCurrentSampleType;


extern FocCurrentSampleType foc_current;


void foc_current_init(void);
void foc_current_sample(bool is_v7);
#endif /* FOC_CURRENT_H */
