/* SPDX-License-Identifier: GPL-3.0-only */
/* High level: sampler, commutation, break, input edges. Low level: 20 kHz routine. */
#include "board.h"
#include "common.h"
#include "peripherals.h"
#include "phaseouts.h"
#include "targets.h"

extern void PeriodElapsedCallback(void);
extern void tenKhzRoutine(void);

void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void SysTick_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM1_BRK_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void NMI_Handler(void)
{
    while (1) {
    }
}

/* bridge off, then the watchdog resets the chip */
void HardFault_Handler(void)
{
    __disable_irq();
    allOff();
    while (1) {
    }
}

void SysTick_Handler(void)
{
    SysTick->SR = 0;
    bemfSamplingWatch();
    m007_input_tick();
    tenKhzRoutine();
}

/* commutation timer: TIM2 compare 1 */
void TIM2_IRQHandler(void)
{
    uint16_t match;

    if (!(TIM2->DMAINTENR & TIM_CC1IE)) {
        com_timer_forced = 0;
        return;
    }
    if (!(TIM2->INTFR & TIM_CC1IF) && !com_timer_forced) {
        return;
    }
    match = com_timer_forced ? TIM2->CNT : TIM2->CH1CVR;
    com_timer_forced = 0;
    TIM2->INTFR = (uint16_t)~TIM_CC1IF;

    PeriodElapsedCallback();

    if (com_timer_periodic) {
        // sine start: next step one reload after this one
        TIM2->CH1CVR = (uint16_t)(match + com_timer_reload);
        if ((uint16_t)(TIM2->CNT - match) >= com_timer_reload) {
            com_timer_forced = 1;
            NVIC_SetPendingIRQ(TIM2_IRQn);
        }
    }
}

/* CMP2 over-current: the hardware has already cleared MOE */
void TIM1_BRK_IRQHandler(void)
{
    TIM1->INTFR = (uint16_t)~TIM_BIF;
    hw_fault = 1;
    allOff();
}
