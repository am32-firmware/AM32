/*
 * IO.c
 *
 *  Created on: Sep. 26, 2020
 *      Author: Alka
 */

#include "signal.h"
#include "IO.h"
#include "common.h"
#include "dshot.h"
#include "functions.h"
#include "serial_telemetry.h"
#include "sounds.h"
#include "targets.h"
int max_servo_deviation = 250;
int servorawinput;
uint16_t smallestnumber = 20000;
uint8_t enter_calibration_count = 0;
uint8_t calibration_required = 0;
uint8_t high_calibration_counts = 0;
uint8_t high_calibration_set = 0;
uint16_t last_high_threshold = 0;
uint8_t low_calibration_counts = 0;
uint16_t last_input = 0;
char output_timer_prescaler;
union signal_capture_buffer signal_capture;
uint16_t buffersize = 32;
volatile uint8_t crsf_input_channel;
#ifdef WCH
uint16_t input_dma_config = 0x98f; // also interrupt at half transfer
#else
uint16_t input_dma_config = 0x98b; // DShot and PWM, 32-bit destination
#endif
uint32_t average_signal_pulse;
uint8_t average_count;
uint32_t average_packet_length;
uint16_t dshot_frametime_high = 50000;
uint16_t dshot_frametime_low = 0;

void startSignalInput(uint8_t crsf_channel)
{
    if (crsf_channel) {
        ic_timer_prescaler = CPU_FREQUENCY_MHZ / 8 - 1;
        buffersize = CRSF_EDGES;
        input_dma_config = 0x5a1; // circular, 16-bit timestamps, no DMA interrupts
    }
    receiveDshotDma();
    // Start polling only after the timer and DMA are ready.
    crsf_input_channel = crsf_channel;
}

#ifndef MCU_SITL
static void decodeCrsfFrame(const uint8_t *frame)
{
    // Packed RC channels sent to the flight controller, broadcast, or an ESC.
    if (frame[2] != 0x16 || frame[1] < 24) {
        return;
    }
    if (frame[0] != 0xc8 && frame[0] != 0 && (frame[0] & 0xf8) != 0x90) {
        return;
    }
    unsigned bit = (crsf_input_channel - 1) * 11;
    const uint8_t *channel = &frame[3 + bit / 8];
    unsigned packed = channel[0] | (channel[1] << 8) | (channel[2] << 16);
    unsigned raw = (packed >> (bit % 8)) & 0x7ff;

    // CRSF 192, 992 and 1792 correspond to 1000, 1500 and 2000 us.
    if (eepromBuffer.bi_direction) {
        newinput = map(raw, 192, 1792, 0, 2000);
    } else {
        newinput = map(raw, 192, 1792, 0, 2047);
        if (newinput < 48) {
            newinput = 0;
        }
    }
    inputSet = 1;
    signaltimeout = 0;
    setInput();
    if (!armed) {
        if (adjusted_input == 0) {
            zero_input_count++;
        } else {
            zero_input_count = 0;
        }
    }
}

void pollCrsf(void)
{
    static uint8_t edge, used, crc, frame[64];
    static uint16_t last_start;
    // The 8-bit indices wrap with the 256-entry DMA buffer.
    uint8_t end = -CRSF_DMA_REMAINING;
    uint32_t now = CRSF_TIMER_COUNT;
#ifdef NXP
    // eDMA has one completion flag. Its free-running 32-bit timer also
    // tells us when polling stopped long enough to fill half the buffer.
    static uint32_t last_poll;
    uint8_t overrun = (now - last_poll) > 2400;
    last_poll = now;
#else
    uint32_t flags = CRSF_DMA_FLAGS & CRSF_DMA_MASK;
    CRSF_DMA_CLEAR = flags;
    uint8_t overrun = flags == CRSF_DMA_MASK;
#endif
    if (overrun) {
        edge = end;
        used = 0;
        return;
    }
    if (end != (uint8_t)-CRSF_DMA_REMAINING) {
        return;
    }

    while (edge != end) {
        uint16_t start = signal_capture.crsf[edge];
        if ((uint16_t)(now - start) < 182) {
            return; // wait for the middle of the stop bit
        }
        if ((uint16_t)(start - last_start) > 382) {
            used = 0;
        }
        last_start = start;

        // Idle high. Each edge toggles the rest of this 8N1 word.
        // At 8 MHz, 107/2048 bits per tick covers 416666 and 420000 baud.
        unsigned word = 0x3ff;
        while (edge != end) {
            uint16_t ticks = signal_capture.crsf[edge] - start;
            unsigned bit = (ticks * 107u + 1024) >> 11;
            if (bit >= 10) {
                break;
            }
            word ^= 0x3ffu << bit;
            edge++;
        }
        if ((word & 0x201) != 0x200) {
            used = 0;
            continue;
        }
        frame[used++] = word >> 1;
        if (used <= 2) {
            crc = 0;
            if (used == 2 && (frame[1] < 2 || frame[1] > sizeof(frame) - 2)) {
                used = 0;
            }
            continue;
        }
        crc ^= frame[used - 1];
        for (int i = 0; i < 8; i++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0xd5;
            } else {
                crc <<= 1;
            }
        }
        if (used == frame[1] + 2) {
            if (crc == 0) {
                decodeCrsfFrame(frame);
            }
            used = 0;
        }
    }
    if ((uint16_t)(now - last_start) > 382) {
        used = 0;
    }
}
#endif

void computeMSInput()
{

    int lastnumber = dma_buffer[0];
    for (int j = 1; j < 2; j++) {

        if (((dma_buffer[j] - lastnumber) < 1500) && ((dma_buffer[j] - lastnumber) > 0)) { // blank space

            newinput = map((dma_buffer[j] - lastnumber), 243, 1200, 0, 2000);
            break;
        }
        lastnumber = dma_buffer[j];
    }
}

void computeServoInput()
{
    if (((dma_buffer[1] - dma_buffer[0]) > 800) && ((dma_buffer[1] - dma_buffer[0]) < 2200)) {
				signaltimeout = 0;
        if (calibration_required) {
            if (!high_calibration_set) {
                if (high_calibration_counts == 0) {
                    last_high_threshold = dma_buffer[1] - dma_buffer[0];
                }
                high_calibration_counts++;
                if (getAbsDif(last_high_threshold, servo_high_threshold) > 50) {
                    calibration_required = 0;
                } else {
                    servo_high_threshold = ((7 * servo_high_threshold + (dma_buffer[1] - dma_buffer[0])) >> 3);
                    if (high_calibration_counts > 50) {
                        servo_high_threshold = servo_high_threshold - 25;
                        eepromBuffer.servo.high_threshold = (servo_high_threshold - 1750) / 2;
                        high_calibration_set = 1;
                        playDefaultTone();
                    }
                }
                last_high_threshold = servo_high_threshold;
            }
            if (high_calibration_set) {
                if (dma_buffer[1] - dma_buffer[0] < 1250) {
                    low_calibration_counts++;
                    servo_low_threshold = ((7 * servo_low_threshold + (dma_buffer[1] - dma_buffer[0])) >> 3);
                }
                if (low_calibration_counts > 75) {
                    servo_low_threshold = servo_low_threshold + 25;
                    eepromBuffer.servo.low_threshold = (servo_low_threshold - 750) / 2;
                    calibration_required = 0;
                    saveEEpromSettings();
                    low_calibration_counts = 0;
                    playChangedTone();
                }
            }
            signaltimeout = 0;
        } else {
            if (eepromBuffer.bi_direction) {
                if (dma_buffer[1] - dma_buffer[0] <= servo_neutral) {
                    servorawinput = map((dma_buffer[1] - dma_buffer[0]),
                        servo_low_threshold, servo_neutral, 0, 1000);
                } else {
                    servorawinput = map((dma_buffer[1] - dma_buffer[0]), servo_neutral + 1,
                        servo_high_threshold, 1001, 2000);
                }
            } else {
                servorawinput = map((dma_buffer[1] - dma_buffer[0]), servo_low_threshold,
                    servo_high_threshold, 47, 2047);
                if (servorawinput <= 48) {
                    servorawinput = 0;
                }
            }
            signaltimeout = 0;
        }
    } else {
        zero_input_count = 0; // reset if out of range
    }

    if (servorawinput - newinput > max_servo_deviation) {
        newinput += max_servo_deviation;
    } else if (newinput - servorawinput > max_servo_deviation) {
        newinput -= max_servo_deviation;
    } else {
        newinput = servorawinput;
    }
}

void transfercomplete()
{
#ifndef MCU_F031   // f031 does not use software EXTI event to process dshot
    if (armed && dshot_telemetry) {
        if (out_put) {
            receiveDshotDma();
            compute_dshot_flag = 2;
            return;
        } else {
            sendDshotDma();
            compute_dshot_flag = 1;
            return;
        }
    }
#endif
    if (inputSet == 0) {
        detectInput();
        receiveDshotDma();
        return;
    }
    if (inputSet == 1) {

        if (dshot_telemetry) {
            if (out_put) {
                make_dshot_package(e_com_time);
                computeDshotDMA();
                receiveDshotDma();
                return;
            } else {
                sendDshotDma();
                return;
            }
        } else {

            if (dshot == 1) {
                computeDshotDMA();
                receiveDshotDma();
            }
            if (servoPwm == 1) {
                if (getInputPinState()) {
                    buffersize = 3;
                } else {
                    buffersize = 2;
                    computeServoInput();
                }
                receiveDshotDma();
            }
        }
        if (!armed) {
            if (dshot && (average_count < 8) && (zero_input_count > 5)) {
                average_count++;
                average_packet_length = average_packet_length + (uint16_t)(dma_buffer[31] - dma_buffer[0]);
                if (average_count == 8) {
                    dshot_frametime_high = (average_packet_length >> 3) + (average_packet_length >> 7);
                    dshot_frametime_low = (average_packet_length >> 3) - (average_packet_length >> 7);
                }
            }
            if (adjusted_input == 0 && calibration_required == 0) { // note this in input..not newinput so it
                                                                    // will be adjusted be main loop
                zero_input_count++;
            } else {
              if(!eepromBuffer.disable_stick_calibration){
                zero_input_count = 0;
                if (adjusted_input > 1500) {
                    if (getAbsDif(adjusted_input, last_input) > 50) {
                        enter_calibration_count = 0;
                    } else {
                        enter_calibration_count++;
                    }

                    if (enter_calibration_count > 50 && (!high_calibration_set)) {
                        playBeaconTune3();
                        calibration_required = 1;
                        enter_calibration_count = 0;
                    }
                    last_input = adjusted_input;
                }
              }
            }
        }
    }
}

void checkDshot()
{
    if ((smallestnumber >= 1) && (smallestnumber < 4) && (average_signal_pulse < 60)) {
        ic_timer_prescaler = 0;
        if (CPU_FREQUENCY_MHZ > 100) {
            output_timer_prescaler = 1;
        } else {
            output_timer_prescaler = 0;
        }
        //	dshot_runout_timer = 1000;
        dshot = 1;
        buffer_padding = 14;
        buffersize = 32;
        inputSet = 1;
    }
    if ((smallestnumber >= 4) && (smallestnumber <= 8) && (average_signal_pulse < 100)) {
        dshot = 1;
        ic_timer_prescaler = 1;
        if (CPU_FREQUENCY_MHZ > 100) {
            output_timer_prescaler = 3;
        } else {
            output_timer_prescaler = 1;
        }
        buffer_padding = 7;
        buffersize = 32;
        inputSet = 1;
    }
}
void checkServo()
{
    if (smallestnumber > 200 && smallestnumber < 20000) {
        servoPwm = 1;
        ic_timer_prescaler = CPU_FREQUENCY_MHZ - 1;
        buffersize = 2;
        inputSet = 1;
    }
}

void detectInput()
{
    smallestnumber = 20000;
    average_signal_pulse = 0;
    int lastnumber = dma_buffer[0];
    for (int j = 1; j < 31; j++) {
        if (dma_buffer[j] - lastnumber > 0) {
            if ((dma_buffer[j] - lastnumber) < smallestnumber) {
                smallestnumber = dma_buffer[j] - lastnumber;
            }
            average_signal_pulse += (dma_buffer[j] - lastnumber);
        }
        lastnumber = dma_buffer[j];
    }
    average_signal_pulse = average_signal_pulse / 32;

    if (dshot == 1) {
        checkDshot();
    }
    if (servoPwm == 1) {
        checkServo();
    }

    if (!dshot && !servoPwm) {
        checkDshot();
        checkServo();
    }
}
