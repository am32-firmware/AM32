/* SPDX-License-Identifier: GPL-3.0-only */
/* Clocks, GPIO, timers, shunt amplifier and watchdog. */
#include "peripherals.h"

#include "ADC.h"
#include "board.h"
#include "common.h"
#include "functions.h"
#include "phaseouts.h"
#include "targets.h"

extern volatile char armed;

volatile uint16_t interval_timer_offset;
volatile uint16_t zc_backdate;
volatile uint16_t com_timer_reload;
volatile uint8_t com_timer_periodic;
volatile uint8_t com_timer_forced;
volatile uint8_t hw_fault;

static void gpioInit(void)
{
    GPIO_InitTypeDef g = { 0 };

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_AFIO | RCC_PB2Periph_GPIOA | RCC_PB2Periph_GPIOB
            | RCC_PB2Periph_GPIOC | RCC_PB2Periph_GPIOD,
        ENABLE);

    // TIM1 remap 0100b: CH1..3 and CH1N..3N on the internal gate driver inputs
    GPIO_PinRemapConfig(GPIO_PartialRemap4_TIM1, ENABLE);
    allOff();

    // break pin PB3 is not connected, the break source is CMP2
    g.GPIO_Speed = GPIO_Speed_30MHz;
    g.GPIO_Mode = GPIO_Mode_IPD;
    g.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOB, &g);

    g.GPIO_Mode = GPIO_Mode_AIN;
    g.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOD, &g);
    g.GPIO_Pin = GPIO_Pin_4;
    GPIO_Init(GPIOA, &g);

    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    g.GPIO_Pin = INPUT_PIN;
    GPIO_Init(INPUT_PIN_PORT, &g);

    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin = BOARD_LED_PIN;
    GPIO_Init(BOARD_LED_PORT, &g);
}

/* 0.5 us time base, free running */
static void timeBaseInit(void)
{
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_TIM2, ENABLE);
    TIM2->PSC = (CPU_FREQUENCY_MHZ / 2) - 1;
    TIM2->ATRLR = 0xFFFF;
    TIM2->CHCTLR1 = 0;
    TIM2->CCER = 0;
    TIM2->DMAINTENR = 0;
    TIM2->SWEVGR = TIM_UG;
    TIM2->INTFR = 0;
    TIM2->CTLR1 = TIM_CEN;
    NVIC_SetPriority(TIM2_IRQn, 0x00);
    NVIC_EnableIRQ(TIM2_IRQn);
}

/* differential PGA x16 biased at VDD / 2, CMP2 trips the TIM1 break at about 66 A */
static void shuntAmplifierInit(void)
{
    OPA_InitTypeDef o;

    OPA_StructInit(&o);
    o.Mode = OUT_CMP2_ONLY;
    o.PSEL = CHP1;
    o.NSEL = CHN_PGA_16xIN;
    o.FB = FB_ON;
    o.PGADIF = PGADIF_ON;
    o.PGA_VBEN = PGA_VBEN_ON;
    o.PGA_VBSEL = PGA_VBSEL_VDD_DIV2;
    o.VBCMPSEL = VBCMPSEL_Mode_0;
    o.OPA_HS = HS_ON;

    OPA_Unlock();
    OPA_Init(&o);
    OPA_Cmd(ENABLE);

    OPA_CMP_Unlock();
    OPA_CMP_FILT_LEN_Config(CMP_FILT_Len_1);
    OPA_CMP_FILT_Cmd(ENABLE);
    OPA_CMP_TIM1_BKINConfig(TIM1_Brake_Source_CMP2);
    OPA_CMP_Cmd(CMP2, ENABLE);
}

static void pwmTimerInit(void)
{
    TIM_TimeBaseInitTypeDef tb = { 0 };
    TIM_OCInitTypeDef oc = { 0 };
    TIM_BDTRInitTypeDef bd = { 0 };

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_TIM1, ENABLE);

    tb.TIM_Prescaler = 0;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = TIM1_AUTORELOAD;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &tb);
    TIM_ARRPreloadConfig(TIM1, ENABLE);

    // CH1..3 stay enabled: a pad is taken from the timer by its GPIO mode
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OutputNState = TIM_OutputNState_Enable;
    oc.TIM_Pulse = 0;
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    oc.TIM_OCNPolarity = TIM_OCNPolarity_High;
    oc.TIM_OCIdleState = TIM_OCIdleState_Reset;
    oc.TIM_OCNIdleState = TIM_OCNIdleState_Reset;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC2Init(TIM1, &oc);
    TIM_OC3Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);

    // CH4 marks the ADC sampling point. No pin: PD1 is SWIO with this remap.
    oc.TIM_OCMode = TIM_OCMode_Timing;
    oc.TIM_OutputState = TIM_OutputState_Disable;
    oc.TIM_OutputNState = TIM_OutputNState_Disable;
    oc.TIM_Pulse = TIM1_AUTORELOAD / 2;
    TIM_OC4Init(TIM1, &oc);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Disable);

    // a break parks the timer outputs low (OSSI), never high impedance
    bd.TIM_OSSRState = TIM_OSSRState_Enable;
    bd.TIM_OSSIState = TIM_OSSIState_Enable;
    bd.TIM_LOCKLevel = TIM_LOCKLevel_OFF;
    bd.TIM_DeadTime = DEAD_TIME;
    bd.TIM_Break = TIM_Break_Enable;
    bd.TIM_BreakPolarity = TIM_BreakPolarity_High;
    bd.TIM_AutomaticOutput = TIM_AutomaticOutput_Disable;
    TIM_BDTRConfig(TIM1, &bd);
}

static void loopTimerInit(void)
{
    SysTick->CTLR = 0;
    SysTick->SR = 0;
    SysTick->CNT = 0;
    SysTick->CMP = (SystemCoreClock / LOOP_FREQUENCY_HZ) - 1;
    SysTick->CTLR = 0xF;
    NVIC_SetPriority(SysTick_IRQn, 0x80);
    NVIC_EnableIRQ(SysTick_IRQn);
}

static void inputInit(void)
{
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource1);
    EXTI->INTENR = 0;
    EXTI->RTENR = BOARD_INPUT_EXTI_LINE;
    EXTI->FTENR = BOARD_INPUT_EXTI_LINE;
    EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
    NVIC_SetPriority(EXTI7_0_IRQn, 0x00);
    NVIC_EnableIRQ(EXTI7_0_IRQn);
}

void initAfterJump(void)
{
}

void initCorePeripherals(void)
{
    SystemCoreClockUpdate();
    gpioInit();
    timeBaseInit();
    shuntAmplifierInit();
    pwmTimerInit();
    inputInit();
    loopTimerInit();
}

void enableCorePeripherals(void)
{
    TIM_Cmd(TIM1, ENABLE);
    TIM_GenerateEvent(TIM1, TIM_EventSource_Update);

    ADCInit();

    // the amplifier has settled by now: arm the over-current break
    TIM1->INTFR = (uint16_t)~TIM_BIF;
    TIM1->DMAINTENR |= TIM_BIE;
    NVIC_SetPriority(TIM1_BRK_IRQn, 0x00);
    NVIC_EnableIRQ(TIM1_BRK_IRQn);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

void MX_IWDG_Init(void)
{
    IWDG->CTLR = 0x5555;
    IWDG->PSCR = IWDG_Prescaler_128; // 128 kHz LSI: 1 ms per count
    IWDG->RLDR = 2000;
    IWDG->CTLR = 0xAAAA;
    IWDG->CTLR = 0xCCCC;
}

/* 1 kHz: status LED, recovery from a break */
void m007_housekeeping(void)
{
    static uint16_t ms;
    static uint16_t idle_ms;

    ms++;
    if (hw_fault) {
        // re-arm after half a second at zero throttle
        if (adjusted_input == 0 && !running) {
            if (++idle_ms >= 500) {
                uint32_t s = irq_lock();

                allOff();
                TIM1->INTFR = (uint16_t)~TIM_BIF;
                TIM1->BDTR |= TIM_MOE;
                hw_fault = 0;
                irq_unlock(s);
                idle_ms = 0;
            }
        } else {
            idle_ms = 0;
        }
        // fast blink
        if (ms & 0x40) {
            BOARD_LED_PORT->BSHR = BOARD_LED_PIN;
        } else {
            BOARD_LED_PORT->BCR = BOARD_LED_PIN;
        }
    } else if (armed) {
        BOARD_LED_PORT->BSHR = BOARD_LED_PIN;
    } else {
        // slow blink while waiting for a signal at zero throttle
        if (ms & 0x200) {
            BOARD_LED_PORT->BSHR = BOARD_LED_PIN;
        } else {
            BOARD_LED_PORT->BCR = BOARD_LED_PIN;
        }
    }
}

/* microsecond count for delayMicros(), the time base wraps at 32.768 ms */
uint16_t timeMicros16(void)
{
    static uint16_t last;
    static uint32_t half_us;
    uint32_t s = irq_lock();
    uint16_t now = TIM2->CNT;
    uint16_t us;

    half_us += (uint16_t)(now - last);
    last = now;
    us = (uint16_t)(half_us >> 1);
    irq_unlock(s);
    return us;
}

void resetInputCaptureTimer(void)
{
}

void setPWMCompare1(uint16_t compareone)
{
    TIM1->CH1CVR = compareone;
}

void setPWMCompare2(uint16_t comparetwo)
{
    TIM1->CH2CVR = comparetwo;
}

void setPWMCompare3(uint16_t comparethree)
{
    TIM1->CH3CVR = comparethree;
}

void generatePwmTimerEvent(void)
{
    TIM1->SWEVGR |= TIM_EventSource_Update;
}
