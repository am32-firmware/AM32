/* SPDX-License-Identifier: GPL-3.0-only */
#include "main.h"
#include "targets.h"

#ifndef ADC_H_
#define ADC_H_

void ADC_DMA_Callback(void);
void ADCInit(void);
void startADCConversion(void);
int16_t getConvertedDegrees(uint16_t adcrawtemp);

#endif /* ADC_H_ */
