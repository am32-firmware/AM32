/* SPDX-License-Identifier: GPL-3.0-only */
/* ADC set-up and 1 kHz measurements. The sampler in comparator.c starts every conversion. */
#include "ADC.h"

#include "board.h"
#include "common.h"
#include "functions.h"

extern uint16_t ADC_raw_temp;
extern uint16_t ADC_raw_volts;
extern uint16_t ADC_raw_current;

uint16_t shunt_zero = BOARD_SHUNT_ZERO_NOMINAL;

static const uint16_t ntc_table[BOARD_NTC_POINTS] = BOARD_NTC_TABLE;

static void setSampleTime(uint32_t ch, uint32_t mode)
{
    ADC1->SAMPTR2 = (ADC1->SAMPTR2 & ~(7UL << (3u * ch))) | (mode << (3u * ch));
}

static uint16_t convertInjected(uint32_t ch)
{
    uint32_t guard = 2000;

    ADC1->ISQR = (uint32_t)ch << 15;
    ADC1->STATR = (uint32_t)~(ADC_JEOC | ADC_JSTRT);
    ADC1->CTLR2 |= ADC_JEXTTRIG | ADC_JSWSTART;
    while ((ADC1->STATR & ADC_JEOC) == 0 && --guard) {
    }
    ADC1->STATR = (uint32_t)~(ADC_JEOC | ADC_JSTRT);
    return (uint16_t)ADC1->IDATAR1;
}

void ADCInit(void)
{
    ADC_InitTypeDef a = { 0 };
    uint32_t sum = 0;
    uint16_t zero;
    int i;

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div2); // 24 MHz, 1 us per conversion

    a.ADC_Mode = ADC_Mode_Independent;
    a.ADC_ScanConvMode = ENABLE;
    a.ADC_ContinuousConvMode = DISABLE;
    a.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    a.ADC_DataAlign = ADC_DataAlign_Right;
    a.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &a);

    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_None);
    ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);

    setSampleTime(BOARD_BEMF_A_CH, ADC_SampleTime_CyclesMode2);
    setSampleTime(BOARD_BEMF_B_CH, ADC_SampleTime_CyclesMode2);
    setSampleTime(BOARD_BEMF_C_CH, ADC_SampleTime_CyclesMode2);
    setSampleTime(BOARD_VBAT_CH, ADC_SampleTime_CyclesMode2);
    setSampleTime(BOARD_SHUNT_CH, ADC_SampleTime_CyclesMode2);
    setSampleTime(BOARD_NTC_CH, ADC_SampleTime_CyclesMode5);

    ADC1->CTLR3 &= ~ADC_LP;
    ADC_Cmd(ADC1, ENABLE);
    delayMicros(100);

    // zero of the shunt amplifier, bridge off
    for (i = 0; i < 64; i++) {
        sum += convertInjected(BOARD_SHUNT_CH);
    }
    zero = (uint16_t)(sum >> 6);
    if (zero > BOARD_SHUNT_ZERO_NOMINAL - BOARD_SHUNT_ZERO_WINDOW
        && zero < BOARD_SHUNT_ZERO_NOMINAL + BOARD_SHUNT_ZERO_WINDOW) {
        shunt_zero = zero;
    }
    bemf_vbus_raw = convertInjected(BOARD_VBAT_CH);
    ntc_raw = convertInjected(BOARD_NTC_CH);

    bemfSamplingStart();
}

/* called every millisecond: one NTC sample every 64 ms */
void startADCConversion(void)
{
    static uint8_t div;

    if ((++div & 0x3F) == 0) {
        ntc_request = 1;
    }
}

/* 1 kHz, main loop */
void ADC_DMA_Callback(void)
{
    uint32_t sum, current = 0;
    uint32_t arr1, on_len;
    uint16_t n;
    uint32_t s = irq_lock();

    sum = shunt_sum;
    n = shunt_n;
    shunt_sum = 0;
    shunt_n = 0;
    irq_unlock(s);

    if (n) {
        // ON-time samples scaled by the duty cycle: battery current
        current = sum / n;
        current = (current > shunt_zero) ? (current - shunt_zero) : 0;
        arr1 = (uint32_t)TIM1->ATRLR + 1u;
        on_len = TIM1->CH1CVR;
        if (on_len > arr1) {
            on_len = arr1;
        }
        current = current * on_len / arr1;
    }
    ADC_raw_current = (uint16_t)(current * BOARD_CURRENT_SCALE_NUM / BOARD_CURRENT_SCALE_DEN);
    ADC_raw_volts = (uint16_t)(((uint32_t)bemf_vbus_raw * BOARD_VOLT_SCALE_Q10) >> 10);
    ADC_raw_temp = ntc_raw;

    m007_housekeeping();
}

int16_t getConvertedDegrees(uint16_t adcrawtemp)
{
    int i;

    if (adcrawtemp <= ntc_table[0]) {
        return BOARD_NTC_T_MIN_C;
    }
    for (i = 1; i < BOARD_NTC_POINTS; i++) {
        if (adcrawtemp < ntc_table[i]) {
            int span = ntc_table[i] - ntc_table[i - 1];
            int frac = adcrawtemp - ntc_table[i - 1];

            return (int16_t)(BOARD_NTC_T_MIN_C + (i - 1) * BOARD_NTC_STEP_C
                + (frac * BOARD_NTC_STEP_C) / span);
        }
    }
    return BOARD_NTC_T_MIN_C + (BOARD_NTC_POINTS - 1) * BOARD_NTC_STEP_C;
}
