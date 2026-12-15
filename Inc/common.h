#include <stdint.h>
#include "eeprom.h"
#include "targets.h"

#pragma once

#if defined(MCU_F031) || defined(MCU_G031)
#define phase_lines ((1u << PHASE_A_EXTI_LINE) | (1u << PHASE_B_EXTI_LINE) | (1u << PHASE_C_EXTI_LINE))
#endif

extern EEprom_t eepromBuffer;
extern uint32_t eeprom_address;
extern uint16_t TIMER1_MAX_ARR;
extern uint16_t dshot_frametime_high;
extern uint16_t dshot_frametime_low;
extern uint8_t buffer_padding;
extern uint16_t adjusted_input;
#define CRSF_EDGES 256
// The CRSF ring shares RAM with the three buffers used together by DShot.
extern union signal_capture_buffer {
    struct {
        uint32_t input[64];
        uint32_t reply[37];
        int pulses[16];
    } dshot;
#ifdef NXP
    volatile uint32_t crsf[CRSF_EDGES];
#else
    volatile uint16_t crsf[CRSF_EDGES];
#endif
} signal_capture;
#define dma_buffer signal_capture.dshot.input
#define gcr signal_capture.dshot.reply
extern volatile uint8_t crsf_input_channel;
extern uint16_t input_dma_config;
extern uint8_t dshotcommand;
extern uint16_t armed_count_threshold;
extern char forward;
extern uint8_t running;
extern uint16_t zero_input_count;
extern uint16_t signaltimeout;
extern uint16_t input;
extern volatile uint16_t newinput;
extern char play_tone_flag;
extern uint32_t current_GPIO_PIN;
extern char ic_timer_prescaler;
extern uint16_t buffersize;
extern char output_timer_prescaler;
extern volatile uint8_t compute_dshot_flag;
extern uint16_t battery_voltage;
extern int16_t actual_current;
extern uint16_t e_rpm;
extern volatile uint32_t average_interval;
extern volatile int16_t degrees_celsius;
extern volatile uint8_t temp_comp_pwm;

#ifdef STMICRO
extern GPIO_TypeDef* current_GPIO_PORT;
#if !defined(MCU_F031) && !defined(MCU_G031)
extern COMP_TypeDef* active_COMP;
#endif
#endif
#ifdef GIGADEVICES
extern uint32_t current_GPIO_PORT;
#endif
#ifdef ARTERY
extern uint32_t current_GPIO_PORT;
#endif
extern uint32_t current_EXTI_LINE;
extern int e_com_time;
extern char EDT_ARM_ENABLE;
extern char EDT_ARMED;
extern uint16_t send_extended_dshot;
#if defined(NEED_INPUT_READY) || defined(NXP)
extern volatile char input_ready;
#endif
// typedef struct PID{
//	float error;
//	float Kp;
//	float Ki;
//	float Kd;
//	float integral;
//	float derivative;
//	float last_error;
//	float pid_output;
//	int16_t integral_limit;
//	int16_t output_limit;
// }PID;

typedef struct fastPID {
    int32_t error;
    uint32_t Kp;
    uint32_t Ki;
    uint32_t Kd;
    int32_t integral;
    int32_t derivative;
    int32_t last_error;
    int32_t pid_output;
    int32_t integral_limit;
    int32_t output_limit;
} fastPID;

/*
  input signal types
 */
enum inputType {
    AUTO_IN = 0,
    DSHOT_IN = 1,
    SERVO_IN = 2,
    SERIAL_IN = 3,
    EDTARM_IN = 4,
    DRONECAN_IN = 5,
    CRSF_CH1_IN = 11,
    CRSF_CH8_IN = 18,
};
