/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * Control input on PA1, no timer capture on this pin.
 *   Servo PWM: both edges time-stamped by EXTI.
 *   DShot300:  line sampled by DMA at 2 MHz into a ring, paced by TIM3. The
 *              first edge starts a countdown that stops the ring once the
 *              frame is in.
 * The port chooses between the two, then hands AM32 edge times in dma_buffer[].
 */
#include "IO.h"

#include "board.h"
#include "common.h"
#include "dshot.h"
#include "dshot_decode.h"
#include "functions.h"
#include "signal.h"
#include "targets.h"

#define TIM3_CC3DE 0x0800u
#define RING_CFG (DMA_CFGR1_PSIZE_1 | DMA_CFGR1_MINC | DMA_CFGR1_CIRC)
#define PASS_CFG (DMA_CFGR1_PSIZE_1 | DMA_CFGR1_CIRC) /* one byte, for ever */
#define COUNT_CFG (DMA_CFGR1_PSIZE_1) /* stops at the end */

#define DETECT_VOTES 3u
#define SERVO_MIN_HIGH_TICKS 8u /* 20 kHz ticks seen high inside a pulse */
#define SERVO_BAD_MAX 50u

enum { IN_DETECT = 0, IN_SERVO, IN_DSHOT };
enum { CAP_OFF = 0, CAP_PRIME, CAP_WAIT, CAP_RUN };

char ic_timer_prescaler = CPU_FREQUENCY_MHZ - 1;
uint32_t dma_buffer[64] = { 0 };
volatile char out_put = 0;
uint8_t buffer_padding = 7;

/* TIM3 compare 3 requests DMA channels 1, 2 and 3 in turn at each match and
 * waits for each of them: the three must be enabled for the sampling to run.
 * Channel 1 fills the ring, channels 2 and 3 copy one byte to sink. At the
 * edge interrupt channel 2 becomes a countdown of DSHOT_POST transfers: once
 * it is over the chain stalls and the ring holds the frame. */
static uint8_t samples[DSHOT_RING];
static uint8_t sink;
static uint8_t prime_pos;
static volatile uint8_t in_mode;
static volatile uint8_t cap_state;
static uint8_t dshot_votes;
static uint8_t servo_votes;

static volatile uint8_t ic_index;
static volatile uint8_t ic_armed;
static volatile uint16_t ic_time[2];
static uint8_t pulse_high_ticks;
static uint8_t pulse_low_ticks;
static uint8_t servo_bad;
static uint16_t servo_hist[2];
static uint8_t servo_hist_n;

extern void transfercomplete(void);

void EXTI7_0_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void changeToOutput(void)
{
}

void changeToInput(void)
{
}

/* ------------------------------------------------------------------ DShot */

static uint8_t ringPos(void)
{
    return (uint8_t)(DSHOT_RING - DMA1_Channel1->CNTR);
}

static void capturePrime(void)
{
    prime_pos = ringPos();
    DMA1_Channel2->CFGR = 0;
    DMA1_Channel2->CNTR = 1;
    DMA1_Channel2->CFGR = PASS_CFG | DMA_CFGR1_EN; // sampling runs
    cap_state = CAP_PRIME;
}

static void enterDetect(void)
{
    EXTI->INTENR = 0;
    ic_armed = 0;
    in_mode = IN_DETECT;
    dshot_votes = 0;
    servo_votes = 0;

    RCC_HBPeriphClockCmd(RCC_HBPeriph_DMA1, ENABLE);
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_TIM3, ENABLE);
    DMA1_Channel1->CFGR = 0;
    DMA1_Channel2->CFGR = 0;
    DMA1_Channel3->CFGR = 0;
    DMA1_Channel1->PADDR = (uint32_t)&INPUT_PIN_PORT->INDR;
    DMA1_Channel1->MADDR = (uint32_t)samples;
    DMA1_Channel1->CNTR = DSHOT_RING;
    DMA1_Channel2->PADDR = (uint32_t)&INPUT_PIN_PORT->INDR;
    DMA1_Channel2->MADDR = (uint32_t)&sink;
    DMA1_Channel3->PADDR = (uint32_t)&INPUT_PIN_PORT->INDR;
    DMA1_Channel3->MADDR = (uint32_t)&sink;
    DMA1_Channel3->CNTR = 1;
    TIM3->TIM3_CTLR = 0;
    TIM3->TIM3_ATRLR = DSHOT_SAMPLE_TICKS - 1u;
    TIM3->TIM3_CH3CVR = DSHOT_SAMPLE_TICKS / 2u;
    TIM3->TIM3_DMAINTENR = TIM3_CC3DE;
    TIM3->TIM3_CTLR = TIM_CEN;

    EXTI->FTENR = 0;
    EXTI->RTENR = BOARD_INPUT_EXTI_LINE;
    DMA1_Channel1->CFGR = RING_CFG | DMA_CFGR1_EN;
    DMA1_Channel3->CFGR = PASS_CFG | DMA_CFGR1_EN;
    capturePrime();
}

static void servoArm(void)
{
    EXTI->INTENR = 0;
    ic_index = 0;
    pulse_high_ticks = 0;
    pulse_low_ticks = 0;
    ic_armed = 1;
    EXTI->FTENR = 0; // a capture starts on a rising edge
    EXTI->RTENR = BOARD_INPUT_EXTI_LINE;
    EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
    EXTI->INTENR = BOARD_INPUT_EXTI_LINE;
}

static void enterServo(void)
{
    EXTI->INTENR = 0;
    TIM3->TIM3_CTLR = 0;
    DMA1_Channel1->CFGR = 0;
    DMA1_Channel2->CFGR = 0;
    DMA1_Channel3->CFGR = 0;
    cap_state = CAP_OFF;
    in_mode = IN_SERVO;
    servo_bad = 0;
    servo_hist_n = 0;
    servoArm();
}

/* edge times AM32 reads as a DShot300 frame: 16 counts per bit */
static void dshotFrame(uint16_t frame)
{
    uint8_t i;

    if (in_mode == IN_DETECT) {
        servo_votes = 0;
        if (servoPwm || ++dshot_votes < DETECT_VOTES) {
            return;
        }
        in_mode = IN_DSHOT;
    }
    for (i = 0; i < 16; i++) {
        dma_buffer[2u * i] = 16u * i;
        dma_buffer[2u * i + 1u] = 16u * i + ((frame & (0x8000u >> i)) ? 12u : 6u);
    }
    transfercomplete();
    input_ready = 1;
}

static void sampledTick(void)
{
    uint16_t frame;

    if (cap_state == CAP_PRIME) {
        uint8_t pos = ringPos();

        // new samples and line idle: wait for the first edge of a frame
        if ((uint8_t)(pos - prime_pos) >= 2u * DSHOT_IDLE && dshotRingIdle(samples, pos)) {
            EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
            cap_state = CAP_WAIT;
            EXTI->INTENR = BOARD_INPUT_EXTI_LINE;
        }
        return;
    }
    if (cap_state != CAP_RUN || DMA1_Channel2->CNTR != 0) {
        return;
    }
    if (dshotDecode(samples, ringPos(), &frame) && dshotCrcOk(frame)) {
        dshotFrame(frame);
    } else if (in_mode == IN_DETECT) {
        dshot_votes = 0;
        if (!dshot && dshotHeldHigh(samples, ringPos())) {
            if (++servo_votes >= DETECT_VOTES) {
                enterServo();
                return;
            }
        } else {
            servo_votes = 0;
        }
    }
    capturePrime();
}

/* ------------------------------------------------------------------ servo */

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
    if (a > b) {
        uint16_t t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        b = c;
    }
    return (a > b) ? a : b;
}

static void servoPulse(void)
{
    uint16_t width = (uint16_t)(ic_time[1] - ic_time[0]) >> 1; // microseconds
    uint8_t i;

    // a servo pulse stays high between its two edges, a DShot frame does not
    if (getInputPinState() || pulse_low_ticks > 1 || pulse_high_ticks < SERVO_MIN_HIGH_TICKS) {
        if (++servo_bad > SERVO_BAD_MAX) {
            enterDetect();
            return;
        }
        width = 0;
    } else {
        servo_bad = 0;
        // median of three: another interrupt can delay an edge
        if (servo_hist_n >= 2) {
            uint16_t raw = width;

            width = median3(raw, servo_hist[0], servo_hist[1]);
            servo_hist[1] = servo_hist[0];
            servo_hist[0] = raw;
        } else {
            servo_hist[servo_hist_n++] = width;
        }
    }
    if (inputSet) {
        dma_buffer[0] = 0;
        dma_buffer[1] = width;
    } else if (width >= 800 && width <= 2200) {
        // AM32 detects the protocol from 32 edges
        for (i = 0; i < 16; i++) {
            dma_buffer[2u * i] = 5000u * i;
            dma_buffer[2u * i + 1u] = 5000u * i + width;
        }
    } else {
        servoArm();
        return;
    }
    transfercomplete();
    input_ready = 1;
}

static void servoTick(void)
{
    uint8_t high = getInputPinState();

    if (!ic_armed) {
        if (ic_index >= 2) {
            ic_index = 0;
            servoPulse();
        }
        return;
    }
    if (ic_index == 1) {
        if (high) {
            if (pulse_high_ticks < 255) {
                pulse_high_ticks++;
            }
        } else if (pulse_low_ticks < 255) {
            pulse_low_ticks++;
        }
    }
    if (EXTI->INTENR == 0) {
        // edges seen while the line was masked are dropped
        EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
        EXTI->INTENR = BOARD_INPUT_EXTI_LINE;
    }
}

/* ------------------------------------------------------------ AM32 hooks */

void receiveDshotDma(void)
{
    out_put = 0;
    if (in_mode == IN_SERVO) {
        servoArm();
    } else if (cap_state == CAP_OFF) {
        enterDetect();
    }
}

void sendDshotDma(void)
{
    // no bidirectional DShot on this pin: keep listening
    receiveDshotDma();
}

/* The line stays masked until a 20 kHz tick enables it again: at most one
 * edge interrupt per tick, whatever is connected to the pin. */
void EXTI7_0_IRQHandler(void)
{
    uint16_t now;

    if (in_mode != IN_SERVO) {
        // the ring stops DSHOT_POST samples from now
        DMA1_Channel2->CFGR = 0;
        DMA1_Channel2->CNTR = DSHOT_POST;
        DMA1_Channel2->CFGR = COUNT_CFG | DMA_CFGR1_EN;
        EXTI->INTENR = 0;
        EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
        cap_state = CAP_RUN;
        return;
    }
    now = TIM2->CNT;
    EXTI->INTENR = 0;
    EXTI->INTFR = BOARD_INPUT_EXTI_LINE;
    if (!ic_armed) {
        return;
    }
    ic_time[ic_index++] = now;
    if (ic_index >= 2) {
        ic_armed = 0;
    } else {
        EXTI->FTENR = BOARD_INPUT_EXTI_LINE;
    }
}

/* 20 kHz */
void m007_input_tick(void)
{
    if (in_mode == IN_SERVO) {
        servoTick();
    } else {
        sampledTick();
    }
}

uint8_t getInputPinState(void)
{
    if (in_mode == IN_DSHOT) {
        return 0; // AM32 reads a high idle line as bidirectional DShot
    }
    return (INPUT_PIN_PORT->INDR & INPUT_PIN) != 0;
}

static void setInputMode(uint32_t mode, uint8_t level)
{
    uint32_t s = irq_lock();

    if (level) {
        INPUT_PIN_PORT->BSHR = INPUT_PIN;
    } else {
        INPUT_PIN_PORT->BCR = INPUT_PIN;
    }
    INPUT_PIN_PORT->CFGLR = (INPUT_PIN_PORT->CFGLR & ~(0xFu << 4)) | (mode << 4);
    irq_unlock(s);
}

void setInputPullDown(void)
{
    setInputMode(BOARD_MODE_PULL_IN, 0);
}

void setInputPullUp(void)
{
    setInputMode(BOARD_MODE_PULL_IN, 1);
}

void setInputPullNone(void)
{
    setInputMode(BOARD_MODE_FLOAT_IN, 0);
}

void setInputPolarityRising(void)
{
}

void enableHalfTransferInt(void)
{
}
