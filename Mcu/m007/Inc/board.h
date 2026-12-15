/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * Cogless ESC (CH32M007G8R6, SSOP-28), target COGLESS_M007.
 * Open hardware, schematic in https://github.com/rmingon/Cogless
 *
 * The gate driver is inside the package: its six inputs are bonded to the
 * pads below, which TIM1 reaches with the partial remap 4.
 *
 *  AM32 phase   Board phase   High side (TIM1)   Low side (TIM1)   BEMF divider
 *  A            U             PA3  CH1           PA0  CH1N         PD2  ADC_IN3
 *  B            V             PB0  CH2           PA2  CH2N         PD3  ADC_IN4
 *  C            W             PB1  CH3           PD0  CH3N         PD4  ADC_IN7
 *
 *  PD7 / PA4   shunt + / shunt - (differential PGA x16, output on ADC_IN9 and CMP2)
 *  PD5         battery divider 33k / 8.2k (ADC_IN5)
 *  PD6         NTC 10k B3500 to +5V, 10k to GND (ADC_IN6)
 *  PA1         control input, J2.3 (EXTI line 1)
 *  PC4         status LED, active high
 */
#ifndef BOARD_H_
#define BOARD_H_

#include "ch32v00X.h"

/* ------------------------------------------------------------ gate driver */
#define BOARD_AH_PORT            GPIOA
#define BOARD_AH_POS             3
#define BOARD_AL_PORT            GPIOA
#define BOARD_AL_POS             0
#define BOARD_BH_PORT            GPIOB
#define BOARD_BH_POS             0
#define BOARD_BL_PORT            GPIOA
#define BOARD_BL_POS             2
#define BOARD_CH_PORT            GPIOB
#define BOARD_CH_POS             1
#define BOARD_CL_PORT            GPIOD
#define BOARD_CL_POS             0

/* GPIO configuration nibbles (CFGLR) */
#define BOARD_MODE_ANALOG        0x0u
#define BOARD_MODE_OUT           0x1u   /* push-pull output */
#define BOARD_MODE_FLOAT_IN      0x4u
#define BOARD_MODE_PULL_IN       0x8u   /* pull direction from OUTDR */
#define BOARD_MODE_AF            0x9u   /* alternate function push-pull */

/* ---------------------------------------------------------------- analog */
#define BOARD_BEMF_A_CH          3u     /* PD2 */
#define BOARD_BEMF_B_CH          4u     /* PD3 */
#define BOARD_BEMF_C_CH          7u     /* PD4 */
#define BOARD_VBAT_CH            5u     /* PD5 */
#define BOARD_NTC_CH             6u     /* PD6 */
#define BOARD_SHUNT_CH           9u     /* PGA output, internal */

/* ADC reference is VDD = 5 V. AM32 computes with a 3.3 V reference, so the
 * raw values handed to it are rescaled:
 *   current: x 5000 / 3300, with MILLIVOLT_PER_AMP 31 (2 mOhm x 15.5)
 *   voltage: x 1.5225 = 5000 / 3300 x 5.0244 / 5.0, with TARGET_VOLTAGE_DIVIDER 50
 */
#define BOARD_CURRENT_SCALE_NUM  50u
#define BOARD_CURRENT_SCALE_DEN  33u
#define BOARD_VOLT_SCALE_Q10     1559u
#define BOARD_SHUNT_ZERO_NOMINAL 2048u
#define BOARD_SHUNT_ZERO_WINDOW  200u

/* NTC table: ADC counts from -20 C to 140 C in 10 C steps */
#define BOARD_NTC_T_MIN_C        (-20)
#define BOARD_NTC_STEP_C         10
#define BOARD_NTC_POINTS         17
#define BOARD_NTC_TABLE                                                          \
    { 452, 710, 1043, 1431, 1844, 2246, 2609, 2919, 3172, 3373, 3529, 3650,  \
      3742, 3814, 3869, 3912, 3946 }

/* ----------------------------------------------------------------- misc */
#define BOARD_INPUT_EXTI_LINE    EXTI_Line1
#define BOARD_LED_PORT           GPIOC
#define BOARD_LED_PIN            GPIO_Pin_4

/* code that runs from RAM: flash needs 2 wait states at 48 MHz */
#define RAMFUNC __attribute__((section(".ramfunc"), noinline))

/* --------------------------------------------------------- critical section */
static inline uint32_t irq_lock(void)
{
    uint32_t state;
    __asm volatile("csrrci %0, mstatus, 8" : "=r"(state));
    return state;
}

static inline void irq_unlock(uint32_t state)
{
    if (state & 8u) {
        __asm volatile("csrsi mstatus, 8");
    }
}

/* ------------------------------------------------- shared with the port */
extern volatile uint8_t hw_fault;          /* CMP2 over-current break latched */
extern volatile uint8_t bridge_six_step;   /* one phase on PWM, one phase low */
extern volatile uint16_t bemf_vbus_raw;    /* last bus voltage sample */
extern volatile uint32_t shunt_sum;        /* shunt samples taken in the ON time */
extern volatile uint16_t shunt_n;
extern uint16_t shunt_zero;
extern volatile uint16_t ntc_raw;           /* last NTC sample */
extern volatile uint8_t ntc_request;

void m007_input_tick(void);
void m007_housekeeping(void);
void bemfSamplingStart(void);
void bemfSamplingWatch(void);
uint16_t timeMicros16(void);

#endif /* BOARD_H_ */
