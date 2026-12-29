/* SPDX-License-Identifier: GPL-3.0-only */
/* Bridge states. A driver input is a plain output or a TIM1 output, always driven. */
#include "phaseouts.h"

#include "board.h"
#include "common.h"
#include "targets.h"

volatile uint8_t bridge_six_step;

static inline void pinMode(GPIO_TypeDef* port, uint32_t pos, uint32_t mode)
{
    port->CFGLR = (port->CFGLR & ~(0xFu << (pos * 4u))) | (mode << (pos * 4u));
}

static void phaseFloat(GPIO_TypeDef* hp, uint32_t hpos, GPIO_TypeDef* lp, uint32_t lpos)
{
    uint32_t s = irq_lock();

    hp->BCR = 1u << hpos;
    pinMode(hp, hpos, BOARD_MODE_OUT);
    lp->BCR = 1u << lpos;
    pinMode(lp, lpos, BOARD_MODE_OUT);
    irq_unlock(s);
}

static void phaseLow(GPIO_TypeDef* hp, uint32_t hpos, GPIO_TypeDef* lp, uint32_t lpos)
{
    uint32_t s = irq_lock();

    hp->BCR = 1u << hpos;
    pinMode(hp, hpos, BOARD_MODE_OUT);
    lp->BSHR = 1u << lpos;
    pinMode(lp, lpos, BOARD_MODE_OUT);
    irq_unlock(s);
}

static void phasePwm(GPIO_TypeDef* hp, uint32_t hpos, GPIO_TypeDef* lp, uint32_t lpos)
{
    uint32_t s = irq_lock();

    if (temp_comp_pwm) {
        pinMode(lp, lpos, BOARD_MODE_AF);
    } else {
        lp->BCR = 1u << lpos;
        pinMode(lp, lpos, BOARD_MODE_OUT);
    }
    pinMode(hp, hpos, BOARD_MODE_AF);
    irq_unlock(s);
}

/* high side off, low side follows the complementary PWM output */
static void phaseBrakePwm(GPIO_TypeDef* hp, uint32_t hpos, GPIO_TypeDef* lp, uint32_t lpos)
{
    uint32_t s = irq_lock();

    hp->BCR = 1u << hpos;
    pinMode(hp, hpos, BOARD_MODE_OUT);
    pinMode(lp, lpos, BOARD_MODE_AF);
    irq_unlock(s);
}

#define PHASE_A BOARD_AH_PORT, BOARD_AH_POS, BOARD_AL_PORT, BOARD_AL_POS
#define PHASE_B BOARD_BH_PORT, BOARD_BH_POS, BOARD_BL_PORT, BOARD_BL_POS
#define PHASE_C BOARD_CH_PORT, BOARD_CH_POS, BOARD_CL_PORT, BOARD_CL_POS

void allOff(void)
{
    bridge_six_step = 0;
    phaseFloat(PHASE_A);
    phaseFloat(PHASE_B);
    phaseFloat(PHASE_C);
}

void comStep(int newStep)
{
    if (hw_fault) {
        allOff();
        return;
    }
    switch (newStep) {
    case 1: // A-B
        phaseFloat(PHASE_C);
        phaseLow(PHASE_B);
        phasePwm(PHASE_A);
        break;
    case 2: // C-B
        phaseFloat(PHASE_A);
        phaseLow(PHASE_B);
        phasePwm(PHASE_C);
        break;
    case 3: // C-A
        phaseFloat(PHASE_B);
        phaseLow(PHASE_A);
        phasePwm(PHASE_C);
        break;
    case 4: // B-A
        phaseFloat(PHASE_C);
        phaseLow(PHASE_A);
        phasePwm(PHASE_B);
        break;
    case 5: // B-C
        phaseFloat(PHASE_A);
        phaseLow(PHASE_C);
        phasePwm(PHASE_B);
        break;
    case 6: // A-C
        phaseFloat(PHASE_B);
        phaseLow(PHASE_C);
        phasePwm(PHASE_A);
        break;
    default:
        return;
    }
    bridge_six_step = 1;
}

void fullBrake(void)
{
    bridge_six_step = 0;
    if (hw_fault) {
        allOff();
        return;
    }
    phaseLow(PHASE_A);
    phaseLow(PHASE_B);
    phaseLow(PHASE_C);
}

void allpwm(void)
{
    bridge_six_step = 0;
    if (hw_fault) {
        allOff();
        return;
    }
    phasePwm(PHASE_A);
    phasePwm(PHASE_B);
    phasePwm(PHASE_C);
}

void proportionalBrake(void)
{
    bridge_six_step = 0;
    if (hw_fault) {
        allOff();
        return;
    }
    phaseBrakePwm(PHASE_A);
    phaseBrakePwm(PHASE_B);
    phaseBrakePwm(PHASE_C);
}

void twoChannelForward(void)
{
    bridge_six_step = 0;
    if (hw_fault) {
        allOff();
        return;
    }
    phasePwm(PHASE_A);
    phaseLow(PHASE_B);
    phasePwm(PHASE_C);
}

void twoChannelReverse(void)
{
    bridge_six_step = 0;
    if (hw_fault) {
        allOff();
        return;
    }
    phaseLow(PHASE_A);
    phasePwm(PHASE_B);
    phaseLow(PHASE_C);
}
