/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * TIM2 runs free at 0.5 us per tick and is never written:
 * interval timer = count minus an offset, commutation timer = compare 1.
 */
#ifndef PERIPHERALS_H_
#define PERIPHERALS_H_

#include "main.h"

extern volatile uint16_t interval_timer_offset;
extern volatile uint16_t zc_backdate;
extern volatile uint16_t com_timer_reload;
extern volatile uint8_t com_timer_periodic;
extern volatile uint8_t com_timer_forced;

/* zc_backdate is set while a zero cross between two samples is reported */
static inline uint16_t timeBaseNow(void)
{
    return (uint16_t)(TIM2->CNT - zc_backdate);
}

static inline void comTimerDisable(void)
{
    TIM2->DMAINTENR = 0;
    com_timer_forced = 0;
}

static inline void comTimerArm(uint16_t time)
{
    uint16_t start = TIM2->CNT;
    uint16_t back = zc_backdate;
    uint16_t delay = (time > back) ? (uint16_t)(time - back) : 1;

    TIM2->CH1CVR = (uint16_t)(start + delay);
    TIM2->INTFR = (uint16_t)~TIM_CC1IF;
    TIM2->DMAINTENR = TIM_CC1IE;
    if ((uint16_t)(TIM2->CNT - start) >= delay) {
        /* the compare value is already behind the counter */
        com_timer_forced = 1;
        NVIC_SetPendingIRQ(TIM2_IRQn);
    }
}

static inline void comTimerStartPeriodic(uint16_t time)
{
    comTimerDisable();
    com_timer_reload = time;
    com_timer_periodic = 1;
    comTimerArm(time);
}

static inline void comTimerStopPeriodic(void)
{
    comTimerDisable();
    com_timer_periodic = 0;
    TIM2->INTFR = (uint16_t)~TIM_CC1IF;
    NVIC_ClearPendingIRQ(TIM2_IRQn);
}

#define INTERVAL_TIMER_COUNT ((uint16_t)(timeBaseNow() - interval_timer_offset))
#define SET_INTERVAL_TIMER_COUNT(intertime) \
    (interval_timer_offset = (uint16_t)(timeBaseNow() - (uint16_t)(intertime)))

#define RELOAD_WATCHDOG_COUNTER() (IWDG->CTLR = 0xAAAA)

#define DISABLE_COM_TIMER_INT() comTimerDisable()
#define ENABLE_COM_TIMER_INT() (TIM2->DMAINTENR = TIM_CC1IE)
#define SET_AND_ENABLE_COM_INT(time) comTimerArm(time)
#define COM_TIMER_RELOAD_VALUE com_timer_reload
#define START_COM_TIMER_PERIODIC(time) comTimerStartPeriodic(time)
#define STOP_COM_TIMER_PERIODIC(time) comTimerStopPeriodic()

#define SET_PRESCALER_PWM(presc) (TIM1->PSC = presc)
#define SET_AUTO_RELOAD_PWM(relval) (TIM1->ATRLR = relval)
#define SET_DUTY_CYCLE_ALL(newdc) \
    (TIM1->CH1CVR = newdc, TIM1->CH2CVR = newdc, TIM1->CH3CVR = newdc)

void initAfterJump(void);
void initCorePeripherals(void);
void enableCorePeripherals(void);
void MX_IWDG_Init(void);
void resetInputCaptureTimer(void);
void setPWMCompare1(uint16_t compareone);
void setPWMCompare2(uint16_t comparetwo);
void setPWMCompare3(uint16_t comparethree);
void generatePwmTimerEvent(void);

#endif /* PERIPHERALS_H_ */
