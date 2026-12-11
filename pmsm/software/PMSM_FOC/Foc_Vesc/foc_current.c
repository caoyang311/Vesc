#include "foc_current.h"
#include "Board_ADC.h"
#include <math.h>
#include <stddef.h>
#include "tim.h"

#define SHUNT_PICK_THR 900 /* 下管导通最小计数阈值 */

FocCurrentSampleType foc_current;

void foc_current_init(void)
{
    foc_current.sample_mode = FOC_CURRENT_SAMPLE_MODE_HIGH_CURRENT;
    foc_current.adc_offset[0] = 0.0f;
    foc_current.adc_offset[1] = 0.0f;
    foc_current.adc_offset[2] = 0.0f;
    foc_current.amp_gain[0] = 0.0f;
    foc_current.amp_gain[1] = 0.0f;
    foc_current.amp_gain[2] = 0.0f;
}


void foc_current_sample(bool is_v7)
{
    float curr0 = 0;
    float curr1 = 0;
    float curr2 = 0;

    /*读取原始ADC采样值*/
    Adc_ReadChannel(ADC_CH_ID_PHASE_U_CURRENT, &curr0);
    Adc_ReadChannel(ADC_CH_ID_PHASE_V_CURRENT, &curr1);
    Adc_ReadChannel(ADC_CH_ID_PHASE_W_CURRENT, &curr2);

    /*保存原始ADC采样值到foc_current结构体*/
    foc_current.adc_raw[0] = curr0;
    foc_current.adc_raw[1] = curr1;
    foc_current.adc_raw[2] = curr2;

    /*减去ADC偏移量*/
    curr0 -= foc_current.adc_offset[0];
    curr1 -= foc_current.adc_offset[1];
    curr2 -= foc_current.adc_offset[2];
    
    /*保存去偏移量后的ADC采样值到foc_current结构体*/
    foc_current.adc_offset_raw[0] = curr0;
    foc_current.adc_offset_raw[1] = curr1;
    foc_current.adc_offset_raw[2] = curr2;

#ifdef HW_HAS_3_SHUNTS	
	// 计算电流不平衡值
		foc_current.current_unbalance = curr0 + curr1 + curr2;
#endif	    
    
    /*计算相电流: 电流 = 采样值 * 电流增益*/
    curr0 = curr0 * foc_current.amp_gain[0]; 
    curr1 = curr1 * foc_current.amp_gain[1];
    curr2 = curr2 * foc_current.amp_gain[2];
    
#ifndef HW_HAS_3_SHUNTS	
	// 计算第三相电流: 电流 = -(第一相电流 + 第二相电流)
	curr2 = -(curr0 + curr1);
#endif

#ifdef HW_HAS_3_SHUNTS
	foc_current.full_clarke = true;
#else
	foc_current.full_clarke = false;
#endif

	// Use the best current samples depending on the modulation state.
#ifdef HW_HAS_3_SHUNTS
	if (foc_current.sample_mode == FOC_CURRENT_SAMPLE_MODE_HIGH_CURRENT) {
		foc_current.full_clarke = false;

		// High current sampling mode. Choose the lower currents to derive the highest one
		// in order to be able to measure higher currents.
		const float i0_abs = fabsf(curr0);
		const float i1_abs = fabsf(curr1);
		const float i2_abs = fabsf(curr2);

		if (i0_abs > i1_abs && i0_abs > i2_abs) {
			curr0 = -(curr1 + curr2);
		} else if (i1_abs > i0_abs && i1_abs > i2_abs) {
			curr1 = -(curr0 + curr2);
		} else if (i2_abs > i0_abs && i2_abs > i1_abs) {
			curr2 = -(curr0 + curr1);
		}
	} else if (foc_current.sample_mode == FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO) {
#ifdef HW_HAS_PHASE_SHUNTS
		if (is_v7) {
			if (TIM1->CCR1 < SHUNT_PICK_THR ||
					TIM1->CCR2 < SHUNT_PICK_THR ||
					TIM1->CCR3 < SHUNT_PICK_THR) {
				foc_current.full_clarke = false;

				if (TIM1->CCR1 < TIM1->CCR2 && TIM1->CCR1 < TIM1->CCR3) {
					curr0 = -(curr1 + curr2);
				} else if (TIM1->CCR2 < TIM1->CCR1 && TIM1->CCR2 < TIM1->CCR3) {
					curr1 = -(curr0 + curr2);
				} else if (TIM1->CCR3 < TIM1->CCR1 && TIM1->CCR3 < TIM1->CCR2) {
					curr2 = -(curr0 + curr1);
				}
			}
		} else {
			if (TIM1->CCR1 > (TIM1->ARR - SHUNT_PICK_THR) ||
					TIM1->CCR2 > (TIM1->ARR - SHUNT_PICK_THR) ||
					TIM1->CCR3 > (TIM1->ARR - SHUNT_PICK_THR)) {
				foc_current.full_clarke = false;

				if (TIM1->CCR1 > TIM1->CCR2 && TIM1->CCR1 > TIM1->CCR3) {
					curr0 = -(curr1 + curr2);
				} else if (TIM1->CCR2 > TIM1->CCR1 && TIM1->CCR2 > TIM1->CCR3) {
					curr1 = -(curr0 + curr2);
				} else if (TIM1->CCR3 > TIM1->CCR1 && TIM1->CCR3 > TIM1->CCR2) {
					curr2 = -(curr0 + curr1);
				}
			}
		}
#else
		if (TIM1->CCR1 > (TIM1->ARR - SHUNT_PICK_THR) ||TIM1->CCR2 > (TIM1->ARR - SHUNT_PICK_THR) || TIM1->CCR3 > (TIM1->ARR - SHUNT_PICK_THR)) 
        {
				foc_current.full_clarke = false;

			if (TIM1->CCR1 > TIM1->CCR2 && TIM1->CCR1 > TIM1->CCR3) {
				curr0 = -(curr1 + curr2);
			} else if (TIM1->CCR2 > TIM1->CCR1 && TIM1->CCR2 > TIM1->CCR3) {
				curr1 = -(curr0 + curr2);
			} else if (TIM1->CCR3 > TIM1->CCR1 && TIM1->CCR3 > TIM1->CCR2) {
				curr2 = -(curr0 + curr1);
			}
		}
#endif
	} 
#endif

    foc_current.phase_current[0] = curr0;
    foc_current.phase_current[1] = curr1;
    foc_current.phase_current[2] = curr2;

}
