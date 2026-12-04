#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <stdbool.h>
#include <stdint.h>

void foc_svm(float alpha, float beta, float max_mod, uint32_t PWMFullDutyCycle,
				uint32_t* tAout, uint32_t* tBout, uint32_t* tCout, uint32_t *svm_sector);

#endif /* FOC_MATH_H */
