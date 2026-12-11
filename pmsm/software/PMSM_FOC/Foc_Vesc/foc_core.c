#include "foc_core.h"
#include "tim.h"

void foc_adc_isr(void)
{
    bool is_v7 = !(TIM1->CR1 & TIM_CR1_DIR);
    (void)is_v7;
}