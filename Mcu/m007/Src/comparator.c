/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * Back-EMF "comparator" on the ADC. The floating phase is sampled at the
 * TIM1 channel 4 compare point:
 *   OFF time: zero cross at 0 V
 *   ON time:  zero cross at Vbus / 2
 */
#include "comparator.h"

#include "board.h"
#include "common.h"
#include "peripherals.h"
#include "targets.h"

extern void interruptRoutine(void);

/* ticks are TIM1 counts at 48 MHz */
#define BEMF_LEAD_TICKS 110u /* compare match to end of the first sample */
#define BEMF_LEAD_AUX_TICKS 210u /* same, shunt as third conversion */
#define BEMF_ON_MIN_TICKS 240u /* shortest ON time that is sampled */
#define BEMF_ON_AUX_MIN_TICKS 400u
#define BEMF_OFF_MIN_TICKS 260u /* shortest OFF time that is sampled */
#define BEMF_DUAL_MIN_PERIOD 1400u /* both windows below about 34 kHz */
#define BEMF_AUX_EVERY 7u /* odd: alternates between ON and OFF slots */
#define BEMF_OFF_THRESHOLD 7u /* LSB above 0 V, 6.1 mV per LSB at the phase */
#define BEMF_BACKDATE_MAX 240u /* 0.5 us ticks */
#define BEMF_WAIT_LOOPS 120u

enum {
    SLOT_OFF = 0,
    SLOT_ON,
    SLOT_OFF_AUX, /* phase + bus voltage */
    SLOT_ON_AUX, /* phase + bus voltage + shunt */
    SLOT_ON_SHUNT, /* shunt only, ON time too short for three conversions */
    SLOT_NTC, /* temperature, replaces one phase sample */
    SLOT_NONE /* resynchronisation, nothing converted */
};

#define ISQR_ONE(ch) ((uint32_t)(ch) << 15)
#define ISQR_TWO(c1, c2) ((1UL << 20) | ((uint32_t)(c1) << 10) | ((uint32_t)(c2) << 15))
#define ISQR_THREE(c1, c2, c3) \
    ((2UL << 20) | ((uint32_t)(c1) << 5) | ((uint32_t)(c2) << 10) | ((uint32_t)(c3) << 15))

volatile uint16_t bemf_vbus_raw;
volatile uint32_t shunt_sum;
volatile uint16_t shunt_n;
volatile uint16_t ntc_raw;
volatile uint8_t ntc_request;

static volatile uint8_t comp_out = 1; /* 1 = phase below the reference */
static volatile uint8_t comp_irq_enabled;
static volatile uint8_t bemf_alive;
static volatile uint8_t prev_crossed = 1;
static uint32_t bemf_isqr[3] = {
    ISQR_ONE(BOARD_BEMF_C_CH),
    ISQR_TWO(BOARD_BEMF_C_CH, BOARD_VBAT_CH),
    ISQR_THREE(BOARD_BEMF_C_CH, BOARD_VBAT_CH, BOARD_SHUNT_CH)
};
static uint8_t slot_kind = SLOT_NONE;
static uint8_t last_window;
static uint8_t aux_div;
static uint16_t prev_sample_time;

void TIM1_CC_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

uint8_t getCompOutputLevel(void)
{
    return comp_out;
}

void maskPhaseInterrupts(void)
{
    comp_irq_enabled = 0;
}

void enableCompInterrupts(void)
{
    comp_irq_enabled = 1;
}

void changeCompInput(void)
{
    uint32_t ch;
    uint32_t s;

    if (step == 1 || step == 4) {
        ch = BOARD_BEMF_C_CH;
    } else if (step == 2 || step == 5) {
        ch = BOARD_BEMF_A_CH;
    } else {
        ch = BOARD_BEMF_B_CH;
    }
    s = irq_lock();
    bemf_isqr[0] = ISQR_ONE(ch);
    bemf_isqr[1] = ISQR_TWO(ch, BOARD_VBAT_CH);
    bemf_isqr[2] = ISQR_THREE(ch, BOARD_VBAT_CH, BOARD_SHUNT_CH);
    comp_out = rising ? 1 : 0; /* "not crossed" until the new phase is sampled */
    prev_crossed = 1;
    irq_unlock(s);
}

/* 20 kHz: restart the sampler when its compare point is lost */
void bemfSamplingWatch(void)
{
    static uint8_t missed;

    if (bemf_alive) {
        bemf_alive = 0;
        missed = 0;
    } else if (++missed >= 3) {
        missed = 0;
        slot_kind = SLOT_NONE;
        NVIC_SetPendingIRQ(TIM1_CC_IRQn);
    }
}

void bemfSamplingStart(void)
{
    slot_kind = SLOT_NONE;
    TIM1->CH4CVR = TIM1->ATRLR >> 1;
    TIM1->INTFR = (uint16_t)~TIM_CC4IF;
    TIM1->DMAINTENR |= TIM_CC4IE;
    NVIC_SetPriority(TIM1_CC_IRQn, 0x00);
    NVIC_EnableIRQ(TIM1_CC_IRQn);
}

RAMFUNC void TIM1_CC_IRQHandler(void)
{
    uint8_t kind = slot_kind;
    uint8_t crossed = 0;
    uint8_t valid = 0;
    uint16_t sample_time = 0;
    uint32_t guard = BEMF_WAIT_LOOPS;
    uint32_t arr1, on_len, off_len, point;
    uint8_t window, aux;

    TIM1->INTFR = (uint16_t)~TIM_CC4IF;
    bemf_alive = 1;

    if (kind != SLOT_NONE) {
        if (kind == SLOT_ON_SHUNT) {
            ADC1->ISQR = ISQR_ONE(BOARD_SHUNT_CH);
        } else if (kind == SLOT_NTC) {
            ADC1->ISQR = ISQR_ONE(BOARD_NTC_CH);
        } else if (kind == SLOT_ON_AUX) {
            ADC1->ISQR = bemf_isqr[2];
        } else if (kind == SLOT_OFF_AUX) {
            ADC1->ISQR = bemf_isqr[1];
        } else {
            ADC1->ISQR = bemf_isqr[0];
        }
        ADC1->STATR = (uint32_t)~(ADC_JEOC | ADC_JSTRT);
        ADC1->CTLR2 |= ADC_JEXTTRIG | ADC_JSWSTART;
        sample_time = TIM2->CNT;
        while ((ADC1->STATR & ADC_JEOC) == 0 && --guard) {
        }
        ADC1->STATR = (uint32_t)~(ADC_JEOC | ADC_JSTRT);
    }

    if (kind != SLOT_NONE && guard) {
        uint16_t v = (uint16_t)ADC1->IDATAR1;

        if (kind == SLOT_ON_SHUNT) {
            shunt_sum += v;
            shunt_n++;
        } else if (kind == SLOT_NTC) {
            ntc_raw = v;
            ntc_request = 0;
        } else {
            uint16_t threshold = BEMF_OFF_THRESHOLD;

            if (kind == SLOT_ON_AUX) {
                bemf_vbus_raw = (uint16_t)ADC1->IDATAR2;
                shunt_sum += (uint16_t)ADC1->IDATAR3;
                shunt_n++;
            } else if (kind == SLOT_OFF_AUX) {
                bemf_vbus_raw = (uint16_t)ADC1->IDATAR2;
            }
            if (kind == SLOT_ON || kind == SLOT_ON_AUX) {
                threshold = bemf_vbus_raw >> 1;
            }
            comp_out = (v < threshold) ? 1 : 0;
            crossed = (comp_out != (rising ? 1 : 0));
            valid = 1;
        }
    }

    /* next sampling point */
    arr1 = (uint32_t)TIM1->ATRLR + 1u;
    on_len = TIM1->CH1CVR;
    if (on_len > arr1) {
        on_len = arr1;
    }
    if (!bridge_six_step || TIM1->PSC != 0) {
        on_len = 0;
    }
    off_len = arr1 - on_len;
    if (on_len >= BEMF_ON_MIN_TICKS && off_len >= BEMF_OFF_MIN_TICKS) {
        if (arr1 >= BEMF_DUAL_MIN_PERIOD) {
            window = !last_window;
        } else {
            window = (on_len > off_len);
        }
    } else {
        window = (on_len >= BEMF_ON_MIN_TICKS);
    }
    last_window = window;
    aux = 0;
    if (++aux_div >= BEMF_AUX_EVERY) {
        aux_div = 0;
        aux = 1;
    }
    if (window) {
        point = on_len - BEMF_LEAD_TICKS;
        kind = SLOT_ON;
        if (aux) {
            if (on_len >= BEMF_ON_AUX_MIN_TICKS) {
                kind = SLOT_ON_AUX;
                point = on_len - BEMF_LEAD_AUX_TICKS;
            } else {
                kind = SLOT_ON_SHUNT;
            }
        }
    } else {
        point = (arr1 > BEMF_LEAD_TICKS) ? (arr1 - BEMF_LEAD_TICKS) : 0;
        kind = aux ? SLOT_OFF_AUX : SLOT_OFF;
    }
    if (aux && ntc_request) {
        kind = SLOT_NTC;
    }
    slot_kind = kind;
    TIM1->CH4CVR = (uint16_t)point;

    if (valid) {
        uint16_t since = INTERVAL_TIMER_COUNT;

        if (crossed && comp_irq_enabled && since > (average_interval >> 1)) {
            if (!prev_crossed) {
                /* crossed between the last two samples: date it half way */
                uint16_t dt = (uint16_t)(sample_time - prev_sample_time);

                if (dt > BEMF_BACKDATE_MAX) {
                    dt = BEMF_BACKDATE_MAX;
                }
                dt >>= 1;
                if (dt < since) {
                    zc_backdate = dt;
                }
            }
            interruptRoutine();
            zc_backdate = 0;
        }
        prev_crossed = crossed;
        prev_sample_time = sample_time;
    }
}
