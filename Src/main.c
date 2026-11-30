
/* AM32- multi-purpose brushless controller firmware for the stm32f051 */

//===========================================================================
//=============================== Changelog =================================
//===========================================================================
/*
 * 1.54 Changelog;
 * --Added firmware name to targets and firmware version to main
 * --added two more dshot to beacons 1-3 currently working
 * --added KV option to firmware, low rpm power protection is based on KV
 * --start power now controls minimum idle power as well as startup strength.
 * --change default timing to 22.5
 * --Lowered default minimum idle setting to 1.5 percent duty cycle, slider
range from 1-2.
 * --Added dshot commands to save settings and reset ESC.
 *
 *1.56 Changelog.
 * -- added check to stall protection to wait until after 40 zero crosses to fix
high startup throttle hiccup.
 * -- added TIMER 1 update interrupt and PWM changes are done once per pwm
period
 * -- reduce commutation interval averaging length
 * -- reduce false positive filter level to 2 and eliminate threshold where
filter is stopped.
 * -- disable interrupt before sounds
 * -- disable TIM1 interrupt during stepper sinusoidal mode
 * -- add 28us delay for dshot300
 * -- report 0 rpm until the first 10 successful steps.
 * -- move serial ADC telemetry calculations and desync check to 10Khz
interrupt.
 *
 * 1.57
 * -- remove spurious commutations and rpm data at startup by polling for longer
interval on startup
 *
 * 1.58
 * -- move signal timeout to 10khz routine and set armed timeout to one quarter
second 2500 / 10000
 * 1.59
 * -- moved comp order definitions to target.h
 * -- fixed update version number if older than new version
 * -- cleanup, moved all input and output to IO.c
 * -- moved comparator functions to comparator.c
 * -- removed ALOT of useless variables
 * -- added siskin target
 * -- moved pwm changes to 10khz routine
 * -- moved basic functions to functions.c
 * -- moved peripherals setup to periherals.c
 * -- added crawler mode settings
 *
 * 1.60
 * -- added sine mode hysteresis
 * -- increased power in stall protection and lowered start rpm for crawlers
 * -- removed onehot125 from crawler mode
 * -- reduced maximum startup power from 400 to 350
 * -- change minimum duty cycle to DEAD_TIME
 * -- version and name moved to permanent spot in FLASH memory, thanks mikeller
 *
 * 1.61
 * -- moved duty cycle calculation to 10khz and added max change option.
 * -- decreased maximum interval change to 25%
 * -- reduce wait time on fast acceleration (fast_accel)
 * -- added check in interrupt for early zero cross
 *
 * 1.62
 * --moved control to 10khz loop
 * --changed condition for low rpm filter for duty cycle from || to &&
 * --introduced max deceleration and set it to 20ms to go from 100 to 0
 * --added configurable servo throttle ranges
 *
 *
 *1.63
 *-- increase time for zero cross error detection below 250us commutation
interval
 *-- increase max change a low rpm x10
 *-- set low limit of throttle ramp to a lower point and increase upper range
 *-- change desync event from full restart to just lower throttle.

 *1.64
 * --added startup check for continuous high signal, reboot to enter bootloader.
 *-- added brake on stop from eeprom
 *-- added stall protection from eeprom
 *-- added motor pole divider for sinusoidal and low rpm power protection
 *-- fixed dshot commands, added confirmation beeps and removed blocking
behavior
 *--
 *1.65
 *-- Added 32 millisecond telemetry output
 *-- added low voltage cutoff , divider value and cutoff voltage needs to be
added to eeprom
 *-- added beep to indicate cell count if low voltage active
 *-- added current reading on pa3 , conversion factor needs to be added to
eeprom
 *-- fixed servo input capture to only read positive pulse to handle higher
refresh rates.
 *-- disabled oneshot 125.
 *-- extended servo range to match full output range of receivers
 *-- added RC CAR style reverse, proportional brake on first reverse , double
tap to change direction
 *-- added brushed motor control mode
 *-- added settings to EEPROM version 1
 *-- add gimbal control option.
 *--
 *1.66
 *-- move idwg init to after input tune
 *-- remove reset after save command -- dshot
 *-- added wraith32 target
 *-- added average pulse check for signal detection
 *--
 *1.67
 *-- Rework file structure for multiple MCU support
 *-- Add g071 mcu
 *--
 *1.68
 *--increased allowed average pulse length to avoid double startup
 *1.69
 *--removed line re-enabling comparator after disabling.
 *1.70 fix dshot for Kiss FC
 *1.71 fix dshot for Ardupilot / Px4 FC
 *1.72 Fix telemetry output and add 1 second arming.
 *1.73 Fix false arming if no signal. Remove low rpm throttle protection below
300kv *1.74 Add Sine Mode range and drake brake strength adjustment *1.75
Disable brake on stop for PWM_ENABLE_BRIDGE Removed automatic brake on stop on
neutral for RC car proportional brake. Adjust sine speed and stall protection
speed to more closely match makefile fixes from Cruwaller Removed gd32 build,
until firmware is functional *1.76 Adjust g071 PWM frequency, and startup power
to be same frequency as f051. Reduce number of polling back emf checks for g071
 *1.77 increase PWM frequency range to 8-48khz
 *1.78 Fix bluejay tunes frequency and speed.
           Fix g071 Dead time
           Increment eeprom version
 *1.79 Add stick throttle calibration routine
           Add variable for telemetry interval
 *1.80 -Enable Comparator blanking for g071 on timer 1 channel 4
           -add hardware group F for Iflight Blitz
           -adjust parameters for pwm frequency
           -add sine mode power variable and eeprom setting
           -fix telemetry rpm during sine mode
           -fix sounds for extended pwm range
           -Add adjustable braking strength when driving
 *1.81 -Add current limiting PID loop
           -fix current sense scale
           -Increase brake power on maximum reverse ( car mode only)
           -Add HK and Blpwr targets
           -Change low kv motor throttle limit
           -add reverse speed threshold changeover based on motor kv
           -doubled filter length for motors under 900kv
*1.82  -Add speed control pid loop.
*1.83  -Add stall protection pid loop.
           -Improve sine mode transition.
           -decrease speed step re-entering sine mode
           -added fixed duty cycle and speed mode build option
           -added rpm_controlled by input signal ( to be added to config tool )
*1.84  -Change PID value to int for faster calculations
           -Enable two channel brushed motor control for dual motors
           -Add current limit max duty cycle
*1.85  -fix current limit not allowing full rpm on g071 or low pwm frequency
                -remove unused brake on stop conditional
*1.86  - create do-once in sine mode instead of setting pwm mode each time.
*1.87  - fix fixed mode max rpm limits
*1.88  - Fix stutter on sine mode re-entry due to position reset
*1.89  - Fix drive by rpm mode scaling.
           - Fix dshot px4 timings
*1.90  - Disable comp interrupts for brushed mode
           - Re-enter polling mode after prop strike or desync
           - add G071 "N" variant
           - add preliminary Extended Dshot
*1.91  - Reset average interval time on desync only after 100 zero crosses
*1.92  - Move g071 comparator blanking to TIM1 OC5
           - Increase ADC read frequency and current sense filtering
           - Add addressable LED strip for G071 targets
*1.93  - Optimization for build process
       - Add firmware file name to each target hex file
       -fix extended telemetry not activating dshot600
       -fix low voltage cuttoff timeout
*1.94  - Add selectable input types
*1.95  - reduce timeout to 0.5 seconds when armed
*1.96  - Improved erpm accuracy dshot and serial telemetry, thanks Dj-Uran
             - Fix PID loop integral.
                 - add overcurrent low voltage cuttoff to brushed mode.
*1.97    - enable input pullup
*1.98    - Dshot erpm rounding compensation.
*1.99    - Add max duty cycle change to individual targets ( will later become
an settings option)
                 - Fix dshot telemetry delay f4 and e230 mcu
*2.00    - Cleanup of target structure
*2.01    - Increase 10khztimer to 20khz, increase max duty cycle change.
*2.02	 - Increase startup power for inverted output targets.
*2.03    - Move chime from dshot direction change commands to save command.
*2.04    - Fix current protection, max duty cycle not increasing
                 - Fix double startup chime
                 - Change current averaging method for more precision
                 - Fix startup ramp speed adjustment
*2.05		 - Fix ramp tied to input frequency
*2.06    - fix input pullups
         - Remove half xfer insterrupt from servo routine
                                 - update running brake and brake on stop
*2.07    - Dead time change f4a
*2.08		 - Move zero crosss timing
*2.09    - filter out short zero crosses
*2.10    - Polling only below commutation intverval of 1500-2000us
				 - fix tune frequency again
*2.11    - RC-Car mode fix
*2.12    - Reduce Advance on hard braking
*2.13    - Remove Input capture filter for dshot2400
         - Change dshot 300 speed detection threshold 
*2.14    - Reduce G071 zero cross checks
         - Assign all mcu's duty cycle resolution 2000 steps
*2.15    - Enforce 1/2 commutation interval as minimum for g071
         - Revert timing change on braking
				 - Add per target over-ride option to max duty cycle change.
				 - todo fix signal detection
*2.16    - add L431 
				 - add variable auto timing
				 - add droneCAN
*/
#include "main.h"
#include "ADC.h"
#include "IO.h"
#include "common.h"
#include "comparator.h"
#include "dshot.h"
#include "eeprom.h"
#include "functions.h"
#include "peripherals.h"
#include "phaseouts.h"
#include "serial_telemetry.h"
#include "kiss_telemetry.h"
#include "signal.h"
#include "sounds.h"
#include "targets.h"
#include <stdint.h>
#include <string.h>
#include <assert.h>

#ifndef NXP
#ifdef USE_LED_STRIP
#include "WS2812.h"
#endif
#endif

#ifdef USE_CRSF_INPUT
#include "crsf.h"
#endif

#if DRONECAN_SUPPORT
#include "DroneCAN/DroneCAN.h"
#endif

#include "version.h"

void zcfoundroutine(void);

// firmware build options !! fixed speed and duty cycle modes are not to be used
// with sinusoidal startup !!

//#define FIXED_DUTY_MODE  // bypasses signal input and arming, uses a set duty
// cycle. For pumps, slot cars etc 
//#define FIXED_DUTY_MODE_POWER 100     //
// 0-100 percent not used in fixed speed mode

// #define FIXED_SPEED_MODE  // bypasses input signal and runs at a fixed rpm
// using the speed control loop PID 
//#define FIXED_SPEED_MODE_RPM  1000  //
// intended final rpm , ensure pole pair numbers are entered correctly in config
// tool.

// #define BRUSHED_MODE         // overrides all brushless config settings,
// enables two channels for brushed control 
//#define GIMBAL_MODE     // also
// sinusoidal_startup needs to be on, maps input to sinusoidal angle.

//===========================================================================
//=============================  Defaults =============================
//===========================================================================

uint8_t drive_by_rpm = 0;
uint32_t MAXIMUM_RPM_SPEED_CONTROL = 10000;
uint32_t MINIMUM_RPM_SPEED_CONTROL = 1000;

// assign speed control PID values values are x10000
fastPID speedPid = { // commutation speed loop time
    .Kp = 10,
    .Ki = 0,
    .Kd = 100,
    .integral_limit = 10000,
    .output_limit = 50000
};

fastPID currentPid = { // 1khz loop time
    .Kp = 400,
    .Ki = 0,
    .Kd = 1000,
    .integral_limit = 20000,
    .output_limit = 100000
};

fastPID stallPid = { // 1khz loop time
    .Kp = 1,
    .Ki = 0,
    .Kd = 50,
    .integral_limit = 10000,
    .output_limit = 50000
};

EEprom_t eepromBuffer;
static uint8_t eeprom_settings_dirty = 0;
volatile uint32_t polling_mode_changeover;
volatile uint8_t ramp_divider;
volatile uint8_t max_ramp_startup = RAMP_SPEED_STARTUP;
volatile uint8_t max_ramp_low_rpm = RAMP_SPEED_LOW_RPM;
volatile uint8_t max_ramp_high_rpm = RAMP_SPEED_HIGH_RPM;
char send_esc_info_flag;
uint32_t eeprom_address = EEPROM_START_ADD; 
uint16_t prop_brake_duty_cycle = 0;
uint16_t ledcounter = 0;
uint16_t ramp_count;
uint32_t process_time = 0;
uint32_t start_process = 0;
uint16_t one_khz_loop_counter = 0;
uint16_t target_e_com_time_high;
uint16_t target_e_com_time_low;
volatile uint8_t compute_dshot_flag = 0;
uint8_t crsf_input_channel = 1;
uint8_t crsf_output_PWM_channel = 2;
uint8_t telemetry_interval_ms = 30;
uint8_t temp_advance;
uint16_t motor_kv = 2000;
uint8_t dead_time_override = DEAD_TIME;
uint16_t stall_protect_target_interval = TARGET_STALL_PROTECTION_INTERVAL;
uint16_t enter_sine_angle = 180;
char do_once_sinemode = 0;
uint8_t auto_advance_level;
volatile uint8_t zero_throttle_brake_active;
volatile uint8_t temp_comp_pwm;
uint8_t brake_countdown;

//============================= Servo Settings ==============================
uint16_t servo_low_threshold = 1100; // anything below this point considered 0
uint16_t servo_high_threshold = 1900; // anything above this point considered 2000 (max)
uint16_t servo_neutral = 1500;
uint8_t servo_dead_band = 100;

//========================= Battery Cuttoff Settings ========================
char LOW_VOLTAGE_CUTOFF = 0; // Turn Low Voltage CUTOFF on or off
uint16_t low_cell_volt_cutoff = 330; // 3.3volts per cell

//=========================== END EEPROM Defaults ===========================

const char filename[30] AM32_FLASH_SECTION(".file_name") = FILE_NAME;
_Static_assert(sizeof(FIRMWARE_NAME) <=13,"Firmware name too long");   // max 12 character firmware name plus NULL 

// move these to targets folder or peripherals for each mcu
uint16_t ADC_CCR = 30;
uint16_t current_angle = 90;
uint16_t desired_angle = 90;
char return_to_center = 0;
uint16_t target_e_com_time = 0;
int16_t Speed_pid_output;
char use_speed_control_loop = 0;
int32_t input_override = 0;
int16_t use_current_limit_adjust = 2000;
char use_current_limit = 0;
int32_t stall_protection_adjust = 0;
uint32_t MCU_Id = 0;
uint32_t REV_Id = 0;

uint16_t armed_timeout_count;
uint16_t reverse_speed_threshold = 1500;
#if DRONECAN_SUPPORT
uint32_t desync_happened = 0;
#else
uint8_t desync_happened = 0;
#endif
char maximum_throttle_change_ramp = 1;

char crawler_mode = 0; // no longer used //
uint16_t velocity_count = 0;
uint16_t velocity_count_threshold = 75;

char low_rpm_throttle_limit = 1;

uint16_t low_voltage_count = 0;
uint16_t telem_ms_count;

uint16_t VOLTAGE_DIVIDER = TARGET_VOLTAGE_DIVIDER; // 100k upper and 10k lower resistor in divider
uint16_t
    battery_voltage; // scale in volts * 10.  1260 is a battery voltage of 12.60
char cell_count = 0;
char brushed_direction_set = 0;

uint16_t tenkhzcounter = 0;
int32_t consumed_current = 0;
int32_t smoothed_raw_current = 0;
int16_t actual_current = 0;

char lowkv = 0;

uint16_t min_startup_duty = 120;
uint16_t sin_mode_min_s_d = 120;
char bemf_timeout = 10;

// Sensorless locked/slow-rotor protection.
// The board-level current shunt provides useful total-current telemetry, but
// it cannot identify which of the four channels is stalled or heavily loaded.
// Per-motor protection therefore cannot depend on that shared reading. A
// stalled rotor is instead inferred from commutation timing: if the motor is
// commutation_interval is used by the back-EMF current limiter to estimate the
// motor's speed fraction relative to theoretical free-spin and cap duty so that
// estimated motor current never exceeds the ESC's rated limit, regardless of BMS.
// stall_ci_threshold is recomputed every main-loop tick as STALL_SPEED_FRACTION
// times the theoretical free-spin commutation interval at current throttle,
// voltage, Kv and pole count. ci_free = stall_ci_threshold/STALL_SPEED_FRACTION
// is the free-spin CI; the limiter scales duty between throttle_max_at_low_rpm
// (at stall) and unlimited (at free-spin). commutation_interval is in 0.5µs units.
#define STALL_SPEED_FRACTION  4   // shut down if speed < (1/STALL_SPEED_FRACTION) of free-spin RPM
#define STALL_RECOVERY_TICKS  (LOOP_FREQUENCY_HZ * 1000 / 1000) // 1s forced-off before retry
// Number of consecutive zero-crossings that must accumulate before the RPM
// estimate is trusted to raise the duty-cycle cap above the low-RPM limit. A
// stall/desync resets zero_crosses, so this blocks a false-high RPM reading from
// opening the cap and dumping a high-duty current spike into a stalled motor.
#define RPM_CONFIRM_ZERO_CROSSES 100
// Pre-sync (< RPM_CONFIRM_ZERO_CROSSES) nominal duty ceiling. During the unsynced
// startup window the back-EMF cap is not yet active, so this is the sole current bound;
// 300/2000 = 15% => worst-case stall current 0.15*20/0.05 = 60A. Kept as its own constant
// rather than reusing throttle_max_at_low_rpm, because the stock firmware inflates that by
// dead_time_override (up to +200 counts) for the low-RPM-limit feature, which would push
// the pre-sync ceiling to ~25% nominal. Capping NOMINAL duty here guarantees effective
// duty <= 15% (dead-time only ever reduces effective on-time), so current <= 60A
// regardless of the dead-time setting.
#define STARTUP_DUTY_CAP 300
// A synced motor should see a new zero-crossing roughly every commutation_interval.
// If one is overdue by this factor, the rotor decelerated abruptly (jammed at
// speed) - cut immediately instead of waiting for the ~22ms absolute timeout.
#define STALL_OVERDUE_FACTOR 3
uint32_t stall_cooldown = 0;
// Dynamic slow-spin threshold in commutation_interval units (0.5µs each).
// Recomputed every main-loop tick; initialized to 45000 (firmware stuck ceiling).
uint32_t stall_ci_threshold = 45000;

// --- Acceleration boost / deceleration handling for the back-EMF duty cap ---
// Commands are slew-limited and the motor speed lags the throttle, so the
// instantaneous back-EMF cap is too tight during hard acceleration (it holds current
// at the steady 40A line before the motor has sped up, starving accel torque) and it
// falsely flags hard *deceleration* as an impossible overspeed (the motor is still
// fast while the commanded free-spin has just dropped). We keep an EMA of the
// commanded duty; the gap between the instantaneous and filtered command tells us
// whether we are accelerating (gap > 0) or decelerating (gap < 0).
//   - Accel: raise the cap's current limit by the gap, bounded to a burst ceiling.
//     The gap (and thus the boost) decays as the EMA catches up, so a motor that does
//     NOT actually speed up (jammed) drops back to the 40A floor within ~tens of ms -
//     transient overcurrent is allowed, sustained overcurrent is not.
//   - Decel: the motor being faster than the freshly-lowered commanded free-spin is
//     expected, not a spurious-ZC fault, so the implausible-CI cutoff is suppressed.
#define CMD_DUTY_EMA_SHIFT      9   // EMA time constant ~= (1<<9)/20kHz ~= 26 ms
#define CMD_DUTY_FRAC_BITS      8   // fixed-point fraction bits (no EMA residual error)
// bemf_cap_floor (200 = 10% duty) bounds steady stall current to ~40A. During accel
// the floor is raised by up to MAX_ACCEL_BOOST: 200+300 = 500 = 25% duty => worst-case
// stall current 0.25*20/0.05 = 100A, and only for the ~26ms EMA decay before falling
// back to 40A. Lower this for a tighter burst ceiling.
#define MAX_ACCEL_BOOST         300 // burst ceiling: floor 200 + 300 = 500 (25% duty, 100A)
#define DECEL_SUPPRESS_DEADBAND 60  // command-gap (~3% duty) past which decel suppression engages
// RAW commanded duty, captured in setInput BEFORE duty_cycle_setpoint is clamped to
// duty_cycle_maximum. The boost must key off what the pilot asks for, not the already-
// capped value - otherwise the cap clamps the setpoint down during a slow/stuck accel,
// the gap collapses, and the boost never fires (and the "sustained command -> boost
// decays" safety property breaks).
volatile uint16_t commanded_duty_raw = 0;
volatile int32_t commanded_duty_filtered_scaled = 0; // EMA of commanded_duty_raw, << CMD_DUTY_FRAC_BITS

// --- Back-EMF cap opening smoothing (anti-oscillation) ---
// The cap current limit opens as the motor speeds up (D_max = floor*ci/(ci-ci_free)),
// which is positive feedback: a small speed-up opens the cap, adds duty/torque, speeds
// up more, until the load can't sustain it and it collapses back - an RPM limit cycle
// when the motor is loaded past the limit. Rate-limit the cap's OPENING (slow release,
// ~0.4s) to damp this, while keeping instant tightening (fast attack) so current
// protection is never delayed. Bypassed during a real commanded acceleration so the
// accel boost still opens the cap promptly. The filter runs at the fixed 20kHz tenKhz
// rate (defined time constant); setInput applies the result as a duty ceiling.
#define BEMF_CAP_RELEASE_SHIFT   13   // ~0.4s opening smoothing at 20kHz ((1<<13)/20kHz ~= 0.41s)
#define BEMF_CAP_FRAC_BITS       10   // fixed-point fraction bits (sub-count EMA residual)
#define BEMF_CAP_ACCEL_BYPASS    100  // command-gap (~5% duty) above which smoothing is bypassed
volatile uint16_t bemf_cap_raw = 2000;                  // raw back-EMF ceiling from main loop (2000 = no limit)
volatile uint16_t bemf_cap_applied = 2000;              // smoothed ceiling, updated in tenKhzRoutine
int32_t bemf_cap_filtered_scaled = (int32_t)2000 << 10; // filtered ceiling, << BEMF_CAP_FRAC_BITS

// --- Thermal lockout ---
// Hard cutoff on top of the existing soft duty-derating temperature limiter: if the
// AVERAGED temperature climbs more than THERMAL_LOCKOUT_MARGIN above the configured
// limit, refuse to run/start any motor until it has cooled back below the limit
// (THERMAL_LOCKOUT_MARGIN of hysteresis). Averaging avoids tripping on a single noisy
// ADC sample. The temperature is sampled at ~1kHz (PROCESS_ADC_FLAG), so a shift of 11
// gives ~2s of averaging. Fixed-point with FRAC=SHIFT keeps the EMA residual sub-degree.
#define THERMAL_LOCKOUT_MARGIN  10  // °C above limits.temperature that trips the lockout
#define TEMP_EMA_SHIFT          11  // ~2s averaging at the 1kHz ADC update rate
#define TEMP_FRAC_BITS          12  // fixed-point fraction bits (sub-degree EMA residual)
volatile int32_t degrees_celsius_smoothed_scaled = 0; // EMA of degrees_celsius, << TEMP_FRAC_BITS
volatile uint8_t thermal_lockout = 0;                 // 1 = too hot, hold motor off until cooled

char startup_boost = 50;
char reversing_dead_band = 1;

uint16_t low_pin_count = 0;

uint8_t max_duty_cycle_change = 2;
char fast_accel = 1;
char fast_deccel = 0;
uint16_t last_duty_cycle = 0;
uint16_t duty_cycle_setpoint = 0;
char play_tone_flag = 0;

typedef enum { GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET } GPIO_PinState;

uint16_t startup_max_duty_cycle = 200;
uint16_t minimum_duty_cycle = DEAD_TIME;
uint16_t stall_protect_minimum_duty = DEAD_TIME;
char desync_check = 0;
char low_kv_filter_level = 20;

uint16_t tim1_arr = TIM1_AUTORELOAD; // current auto reset value
uint16_t TIMER1_MAX_ARR = TIM1_AUTORELOAD; // maximum auto reset register value
uint16_t duty_cycle_maximum = 2000; // restricted by temperature or low rpm throttle protect
uint16_t low_rpm_level = 20; // thousand erpm used to set range for throttle resrictions
uint16_t high_rpm_level = 70; //
uint16_t throttle_max_at_low_rpm = 300; // 15% duty: stock low-RPM/pre-sync duty floor, needed for reliable startup torque
uint16_t throttle_max_at_high_rpm = 2000;
uint16_t bemf_cap_floor = 200; // 10% duty: back-EMF dynamic cap's stall-current floor (~40A at 0.05ohm/20V), since there is no usable current sensor

uint16_t commutation_intervals[6] = { 0 };
volatile uint32_t average_interval = 0;
uint32_t last_average_interval;
int e_com_time;

uint16_t ADC_smoothed_input = 0;
volatile int16_t degrees_celsius;
int16_t converted_degrees;
uint8_t temperature_offset;
#ifdef NXP	// raw temperature uses two 16-bit values
uint16_t ADC_raw_temp[2] = {0};
#else
uint16_t ADC_raw_temp;
#endif
uint16_t ADC_raw_volts;
uint16_t ADC_raw_current;
uint16_t ADC_raw_input;
uint16_t ADC_raw_ntc;
uint8_t PROCESS_ADC_FLAG = 0;
volatile char send_telemetry = 0;
char telemetry_done = 0;
char prop_brake_active = 0;

volatile char dshot_telemetry = 0;

uint8_t last_dshot_command = 0;
char old_routine = 1;
uint16_t adjusted_input = 0;

#define TEMP30_CAL_VALUE ((uint16_t*)((uint32_t)0x1FFFF7B8))
#define TEMP110_CAL_VALUE ((uint16_t*)((uint32_t)0x1FFFF7C2))

uint16_t smoothedcurrent = 0;
const uint8_t numReadings = 50; // the readings from the analog input
uint8_t readIndex = 0; // the index of the current reading
uint32_t total = 0;
uint16_t readings[50];

uint8_t bemf_timeout_happened = 0;
uint8_t changeover_step = 5;
uint8_t filter_level = 5;
uint8_t running = 0;
uint16_t advance = 0;
uint8_t advancedivisor = 6;
volatile char rising = 1;

////Space Vector PWM ////////////////
// const int pwmSin[] ={128, 132, 136, 140, 143, 147, 151, 155, 159, 162, 166,
// 170, 174, 178, 181, 185, 189, 192, 196, 200, 203, 207, 211, 214, 218, 221,
// 225, 228, 232, 235, 238, 239, 240, 241, 242, 243, 244, 245, 246, 247, 248,
// 248, 249, 250, 250, 251, 252, 252, 253, 253, 253, 254, 254, 254, 255, 255,
// 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 254, 254, 254, 253,
// 253, 253, 252, 252, 251, 250, 250, 249, 248, 248, 247, 246, 245, 244, 243,
// 242, 241, 240, 239, 238, 239, 240, 241, 242, 243, 244, 245, 246, 247, 248,
// 248, 249, 250, 250, 251, 252, 252, 253, 253, 253, 254, 254, 254, 255, 255,
// 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 254, 254, 254, 253,
// 253, 253, 252, 252, 251, 250, 250, 249, 248, 248, 247, 246, 245, 244, 243,
// 242, 241, 240, 239, 238, 235, 232, 228, 225, 221, 218, 214, 211, 207, 203,
// 200, 196, 192, 189, 185, 181, 178, 174, 170, 166, 162, 159, 155, 151, 147,
// 143, 140, 136, 132, 128, 124, 120, 116, 113, 109, 105, 101, 97, 94, 90, 86,
// 82, 78, 75, 71, 67, 64, 60, 56, 53, 49, 45, 42, 38, 35, 31, 28, 24, 21, 18,
// 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 8, 7, 6, 6, 5, 4, 4, 3, 3, 3, 2, 2, 2,
// 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 5, 6, 6, 7, 8,
// 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9,
// 8, 8, 7, 6, 6, 5, 4, 4, 3, 3, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
// 1, 2, 2, 2, 3, 3, 3, 4, 4, 5, 6, 6, 7, 8, 8, 9, 10, 11, 12, 13, 14, 15, 16,
// 17, 18, 21, 24, 28, 31, 35, 38, 42, 45, 49, 53, 56, 60, 64, 67, 71, 75, 78,
// 82, 86, 90, 94, 97, 101, 105, 109, 113, 116, 120, 124};

////Sine Wave PWM ///////////////////
int16_t pwmSin[] = {
    180, 183, 186, 189, 193, 196, 199, 202, 205, 208, 211, 214, 217, 220, 224,
    227, 230, 233, 236, 239, 242, 245, 247, 250, 253, 256, 259, 262, 265, 267,
    270, 273, 275, 278, 281, 283, 286, 288, 291, 293, 296, 298, 300, 303, 305,
    307, 309, 312, 314, 316, 318, 320, 322, 324, 326, 327, 329, 331, 333, 334,
    336, 337, 339, 340, 342, 343, 344, 346, 347, 348, 349, 350, 351, 352, 353,
    354, 355, 355, 356, 357, 357, 358, 358, 359, 359, 359, 360, 360, 360, 360,
    360, 360, 360, 360, 360, 359, 359, 359, 358, 358, 357, 357, 356, 355, 355,
    354, 353, 352, 351, 350, 349, 348, 347, 346, 344, 343, 342, 340, 339, 337,
    336, 334, 333, 331, 329, 327, 326, 324, 322, 320, 318, 316, 314, 312, 309,
    307, 305, 303, 300, 298, 296, 293, 291, 288, 286, 283, 281, 278, 275, 273,
    270, 267, 265, 262, 259, 256, 253, 250, 247, 245, 242, 239, 236, 233, 230,
    227, 224, 220, 217, 214, 211, 208, 205, 202, 199, 196, 193, 189, 186, 183,
    180, 177, 174, 171, 167, 164, 161, 158, 155, 152, 149, 146, 143, 140, 136,
    133, 130, 127, 124, 121, 118, 115, 113, 110, 107, 104, 101, 98, 95, 93,
    90, 87, 85, 82, 79, 77, 74, 72, 69, 67, 64, 62, 60, 57, 55,
    53, 51, 48, 46, 44, 42, 40, 38, 36, 34, 33, 31, 29, 27, 26,
    24, 23, 21, 20, 18, 17, 16, 14, 13, 12, 11, 10, 9, 8, 7,
    6, 5, 5, 4, 3, 3, 2, 2, 1, 1, 1, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 1, 1, 1, 2, 2, 3, 3, 4, 5, 5,
    6, 7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 18, 20, 21, 23,
    24, 26, 27, 29, 31, 33, 34, 36, 38, 40, 42, 44, 46, 48, 51,
    53, 55, 57, 60, 62, 64, 67, 69, 72, 74, 77, 79, 82, 85, 87,
    90, 93, 95, 98, 101, 104, 107, 110, 113, 115, 118, 121, 124, 127, 130,
    133, 136, 140, 143, 146, 149, 152, 155, 158, 161, 164, 167, 171, 174, 177
};

// int sin_divider = 2;
int16_t phase_A_position;
int16_t phase_B_position;
int16_t phase_C_position;
uint16_t step_delay = 100;
char stepper_sine = 0;
char forward = 1;
uint16_t gate_drive_offset = DEAD_TIME;

uint8_t stuckcounter = 0;
uint16_t k_erpm;
uint16_t e_rpm; // electrical revolution /100 so,  123 is 12300 erpm

uint16_t adjusted_duty_cycle;

uint8_t bad_count = 0;
uint8_t bad_count_threshold = CPU_FREQUENCY_MHZ / 24;
uint8_t dshotcommand;
uint16_t armed_count_threshold = 1000;

volatile char armed = 0;
uint16_t zero_input_count = 0;

uint16_t input = 0;
volatile uint16_t newinput = 0;
volatile char inputSet = 0;
char dshot = 0;
volatile char servoPwm = 0;
volatile uint32_t zero_crosses;

volatile uint8_t zcfound = 0;

volatile uint8_t bemfcounter;
uint8_t min_bemf_counts_up = TARGET_MIN_BEMF_COUNTS;
uint8_t min_bemf_counts_down = TARGET_MIN_BEMF_COUNTS;

volatile uint16_t lastzctime;
volatile uint16_t thiszctime;

volatile uint16_t duty_cycle = 0;
char step = 1;
volatile uint32_t commutation_interval = 12500;
volatile uint16_t waitTime = 0;

// demag protection: COM_TIMER is armed as a zero cross watchdog after each commutation
#define DEMAG_NONE 0
#define DEMAG_COASTING 1      // one blind step taken, all phases off while waiting for zero cross
#define DEMAG_RECOVERY_START 2 // zero cross found while coasting, commutating at 30 degrees
#define DEMAG_RECOVERY_STEP 3  // first step after recovery, reduced power and 30 degree timing
volatile uint8_t demag_watch = 0; // set when the pending COM_TIMER interrupt is the watchdog
volatile uint8_t demag_state = DEMAG_NONE;
uint8_t demag_cut_shift = 16; // power cut is duty >> shift, set from eepromBuffer.demag_comp
uint16_t signaltimeout = 0;

volatile char play_dshot_startup_flag = 0;
static char prev_inputSet = 0;
static char play_tune_on_first_dshot = 0;
uint8_t ubAnalogWatchdogStatus = RESET;

#if defined(NEED_INPUT_READY) || defined(NXP)
volatile char input_ready = 0;
#endif

int32_t doPidCalculations(struct fastPID* pidnow, int actual, int target)
{

    pidnow->error = actual - target;
    pidnow->integral = pidnow->integral + pidnow->error * pidnow->Ki;
    if (pidnow->integral > pidnow->integral_limit) {
        pidnow->integral = pidnow->integral_limit;
    }
    if (pidnow->integral < -pidnow->integral_limit) {
        pidnow->integral = -pidnow->integral_limit;
    }

    pidnow->derivative = pidnow->Kd * (pidnow->error - pidnow->last_error);
    pidnow->last_error = pidnow->error;

    pidnow->pid_output = pidnow->error * pidnow->Kp + pidnow->integral + pidnow->derivative;

    if (pidnow->pid_output > pidnow->output_limit) {
        pidnow->pid_output = pidnow->output_limit;
    }
    if (pidnow->pid_output < -pidnow->output_limit) {
        pidnow->pid_output = -pidnow->output_limit;
    }
    return pidnow->pid_output;
}

#ifdef SKYSTARS_AM60_V2_F421
static void require_input_setting(uint8_t* setting, uint8_t value)
{
    if (*setting != value) {
        *setting = value;
        eeprom_settings_dirty = 1;
    }
}
#endif

static void apply_product_input_settings(void)
{
#ifdef SKYSTARS_AM60_V2_F421
    // The Pico sends 1000..2000 us with 1500 us neutral. Keep this contract
    // independent of EEPROM history and DShot setup commands from the host.
    require_input_setting(&eepromBuffer.input_type, AUTO_IN);
    require_input_setting(&eepromBuffer.bi_direction, 1);
    require_input_setting(&eepromBuffer.servo.low_threshold, 125);
    require_input_setting(&eepromBuffer.servo.high_threshold, 125);
    require_input_setting(&eepromBuffer.servo.neutral, 126);
    // +/-35 us of neutral. The F421 runs from its uncalibrated internal
    // oscillator (about +/-1%, ~15 us at 1500 us), so a narrower window can
    // keep a 1500 us neutral pulse from ever reading as zero, and the ESC
    // then never arms on PWM.
    require_input_setting(&eepromBuffer.servo.dead_band, 35);
    require_input_setting(&eepromBuffer.disable_stick_calibration, 1);
#endif
}

void loadEEpromSettings()
{
    read_flash_bin(eepromBuffer.buffer, eeprom_address, sizeof(eepromBuffer.buffer));
    if(eepromBuffer.eeprom_version < EEPROM_VERSION){
      eepromBuffer.max_ramp = 100;              // 10.0% per ms (stored as value * 10)
      eepromBuffer.minimum_duty_cycle = 12;     // 6% (internal = stored*10, display = internal/2000*100)
      eepromBuffer.disable_stick_calibration = 0;
      eepromBuffer.absolute_voltage_cutoff = 10;
      eepromBuffer.current_P = 100;
      eepromBuffer.current_I = 0;
      eepromBuffer.current_D = 100;
      eepromBuffer.active_brake_power = 0;
      eepromBuffer.brake_on_zero_throttle = 0;
      eepromBuffer.demag_comp = 0;             // demag protection off
      eepromBuffer.reserved_eeprom_3[0] = 0;
      eepromBuffer.reserved_eeprom_3[1] = 0;
      eepromBuffer.dir_reversed = 0;
      eepromBuffer.bi_direction = 1;            // 3D mode enabled
      eepromBuffer.use_sine_start = 0;
      eepromBuffer.comp_pwm = 1;               // Complementary PWM
      eepromBuffer.variable_pwm = 1;           // Variable PWM type
      eepromBuffer.stuck_rotor_protection = 1;
      eepromBuffer.advance_level = 26;         // 15 degrees (temp_advance=16, display=16*0.9375=15.0°)
      eepromBuffer.pwm_frequency = 24;         // 24kHz-48kHz variable (UI shows base and base*2)
      eepromBuffer.startup_power = 100;        // 100% of minimum_duty_cycle
      eepromBuffer.motor_kv = 23;              // 940 KV ((940-20)/40)
      eepromBuffer.motor_poles = 14;
      eepromBuffer.brake_on_stop = 0;          // Off
      eepromBuffer.stall_protection = 0;
      eepromBuffer.beep_volume = 7;            // medium-high volume (0-11 scale)
      eepromBuffer.telemetry_on_interval = 0;
      eepromBuffer.servo.low_threshold = 125;  // 1000 ms ((1000-750)/2)
      eepromBuffer.servo.high_threshold = 125; // 2000 ms ((2000-1750)/2)
      eepromBuffer.servo.neutral = 126;        // 1500 ms (1500-1374)
      eepromBuffer.servo.dead_band = 35;
      eepromBuffer.low_voltage_cut_off = 0;    // Off
      eepromBuffer.low_cell_volt_cutoff = 50;  // 300 threshold (300-250)
      eepromBuffer.rc_car_reverse = 0;
      eepromBuffer.use_hall_sensors = 0;
      eepromBuffer.sine_mode_changeover_thottle_level = 5;
      eepromBuffer.drag_brake_strength = 10;   // Brake strength
      eepromBuffer.driving_brake_strength = 1; // Running brake level
      eepromBuffer.limits.temperature = 100;
      eepromBuffer.limits.current = 255;        // Disabled (values >= 100 not active, 255 = UI "DISABLED")
      eepromBuffer.auto_advance = 0;
      eepromBuffer.input_type = 0;             // Auto protocol
      memset(eepromBuffer.tune, 0xFF, sizeof(eepromBuffer.tune)); // empty → use firmware fallback melody
    }
    if (eepromBuffer.demag_comp > 4) { // blank or out of range, demag protection off
      eepromBuffer.demag_comp = 0;
    }
    if (eepromBuffer.demag_comp > 1) {
      demag_cut_shift = 7 - eepromBuffer.demag_comp; // 2 = 1/32, 3 = 1/16, 4 = 1/8
    } else {
      demag_cut_shift = 16; // 1 = coast only, duty >> 16 is no power cut
    }
    if(eepromBuffer.brake_on_zero_throttle > 9){ // byte 13 held a firmware name character (0x30 or similar) before eeprom version 4
      eepromBuffer.brake_on_zero_throttle = 0;
    }

    apply_product_input_settings();
    
    // eepromBuffer.advance_level can either be set to 0-3 with config tools less than 1.90 or 10-42 with 1.90 or above 
    if (eepromBuffer.advance_level > 42 || (eepromBuffer.advance_level < 10 && eepromBuffer.advance_level > 3)){
        temp_advance = 16;
    }
    if (eepromBuffer.advance_level < 4) {         // old format needs to be converted to 0-32 range
        temp_advance = (eepromBuffer.advance_level<<3);
        eepromBuffer.advance_level = temp_advance + 10;
    }
    if (eepromBuffer.advance_level < 43 && eepromBuffer.advance_level > 9 ) { // new format subtract 10 from advance
        temp_advance = eepromBuffer.advance_level - 10;
    }

    if (eepromBuffer.pwm_frequency < 145 && eepromBuffer.pwm_frequency > 7) {
      int divider = eepromBuffer.pwm_frequency * 100 / 6;
      TIMER1_MAX_ARR =   TIM1_AUTORELOAD * 400 / divider;
      SET_AUTO_RELOAD_PWM(TIMER1_MAX_ARR);
    } else {
      tim1_arr = TIM1_AUTORELOAD;
      SET_AUTO_RELOAD_PWM(tim1_arr);
    }
    if(eepromBuffer.minimum_duty_cycle < 51 && eepromBuffer.minimum_duty_cycle > 0){
    minimum_duty_cycle = eepromBuffer.minimum_duty_cycle * 10;
    }else{
    minimum_duty_cycle = 0;
    }
    if (eepromBuffer.startup_power < 151 && eepromBuffer.startup_power > 49) {
            min_startup_duty = (minimum_duty_cycle * eepromBuffer.startup_power) / 100;
    } else {
        min_startup_duty = minimum_duty_cycle;
    }
    startup_max_duty_cycle = minimum_duty_cycle + 400;  

    motor_kv = (eepromBuffer.motor_kv * 40) + 20;
#ifdef THREE_CELL_MAX
		motor_kv =  motor_kv / 2;
#endif
#ifdef ONE_TWO_CELL_MAX
		motor_kv =  motor_kv / 16;
#endif
    setVolume(2);
    if (eepromBuffer.eeprom_version > 0) { // these commands weren't introduced until eeprom version 1.
#ifdef CUSTOM_RAMP

#else
        if (eepromBuffer.beep_volume > 11) {
            setVolume(5);
        } else {
            setVolume(eepromBuffer.beep_volume);
        }
#endif
        servo_low_threshold = (eepromBuffer.servo.low_threshold * 2) + 750; // anything below this point considered 0
        servo_high_threshold = (eepromBuffer.servo.high_threshold * 2) + 1750; // anything above this point considered 2000 (max)
        servo_neutral = (eepromBuffer.servo.neutral) + 1374;
        servo_dead_band = eepromBuffer.servo.dead_band;

        low_cell_volt_cutoff = eepromBuffer.low_cell_volt_cutoff + 250; // 2.5 to 3.5 volts per cell range
        
        
#ifndef HAS_HALL_SENSORS
        eepromBuffer.use_hall_sensors = 0;
#endif

        if (eepromBuffer.sine_mode_changeover_thottle_level < 5 || eepromBuffer.sine_mode_changeover_thottle_level > 25) { // sine mode changeover 5-25 percent throttle
            eepromBuffer.sine_mode_changeover_thottle_level = 5;
        }
        if (eepromBuffer.drag_brake_strength == 0 || eepromBuffer.drag_brake_strength > 10) { // drag brake 1-10
            eepromBuffer.drag_brake_strength = 10;
        }

        if (eepromBuffer.driving_brake_strength == 0 || eepromBuffer.driving_brake_strength > 9) { // motor brake 1-9
            eepromBuffer.driving_brake_strength = 10;
        }

        if(eepromBuffer.driving_brake_strength < 10){
            dead_time_override = DEAD_TIME + (150 - (eepromBuffer.driving_brake_strength * 10));
            if (dead_time_override > 200) {
                dead_time_override = 200;
            }
        throttle_max_at_low_rpm = throttle_max_at_low_rpm + dead_time_override;
        startup_max_duty_cycle = startup_max_duty_cycle + dead_time_override;
#ifdef STMICRO
        TIM1->BDTR |= dead_time_override;
#endif
#ifdef ARTERY
        TMR1->brk |= dead_time_override;
#endif
#ifdef GIGADEVICES
        TIMER_CCHP(TIMER0) |= dead_time_override;
#endif
#ifdef NXP
    	for (int submodule = 0; submodule <= 2; submodule++) {
    		FLEXPWM0->SM[submodule].DTCNT0 = PWM_DTCNT0_DTCNT0(dead_time_override);	//PWMA deadtime
    		FLEXPWM0->SM[submodule].DTCNT1 = PWM_DTCNT1_DTCNT1(dead_time_override);	//PWMB deadtime
    	}
#endif
#ifdef WCH
            TIM1->BDTR |= dead_time_override;
#endif
        }
        if (eepromBuffer.limits.temperature < 70 || eepromBuffer.limits.temperature > 140) {
            eepromBuffer.limits.temperature = 255;
        }

        if (eepromBuffer.limits.current > 0 && eepromBuffer.limits.current <= 100) {
            use_current_limit = 1;
        }
        
        currentPid.Kp = eepromBuffer.current_P*2;
        currentPid.Ki = eepromBuffer.current_I;
        currentPid.Kd = eepromBuffer.current_D*2;
        
        if (eepromBuffer.sine_mode_power == 0 || eepromBuffer.sine_mode_power > 10) {
            eepromBuffer.sine_mode_power = 5;
        }

        // unsinged int cant be less than 0
        if (eepromBuffer.input_type < 10) {
            switch (eepromBuffer.input_type) {
            case AUTO_IN:
                dshot = 0;
                servoPwm = 0;
                EDT_ARMED = 1;
                break;
            case DSHOT_IN:
                dshot = 1;
                EDT_ARMED = 1;
                break;
            case SERVO_IN:
                servoPwm = 1;
                break;
            case SERIAL_IN:
                break;
            case EDTARM_IN:
                EDT_ARM_ENABLE = 1;
                EDT_ARMED = 0;
                dshot = 1;
                break;
            };
        } else {
            dshot = 0;
            servoPwm = 0;
            EDT_ARMED = 1;
        }
        
        if(eepromBuffer.max_ramp < 10){
          ramp_divider = 9;
          max_ramp_startup = eepromBuffer.max_ramp;
          max_ramp_low_rpm = eepromBuffer.max_ramp;
          max_ramp_high_rpm = eepromBuffer.max_ramp;
        }else{
          ramp_divider = 0;
          if((eepromBuffer.max_ramp / 10) < max_ramp_startup){
            max_ramp_startup = eepromBuffer.max_ramp / 10;
          }
          if((eepromBuffer.max_ramp / 10) < max_ramp_low_rpm){
            max_ramp_low_rpm = eepromBuffer.max_ramp / 10;
          }
          if((eepromBuffer.max_ramp / 10) < max_ramp_high_rpm){
            max_ramp_high_rpm = eepromBuffer.max_ramp / 10;
          }
        }
        
        if (motor_kv <= 20 && !eepromBuffer.stuck_rotor_protection) {
            // The low-RPM duty cap is the only current proxy on hardware without a
            // current sensor, so keep it active whenever stuck-rotor protection is
            // on - it bounds locked-rotor current during the stall detection window.
            low_rpm_throttle_limit = 0;
        }
        // guard divisions for an erased eeprom (motor_poles 0 or 0xff),
        // ARM hardware division returns 0 but it is UB in C
        uint8_t rpm_level_div = 0;
        if (eepromBuffer.motor_poles != 0) {
            rpm_level_div = 32 / eepromBuffer.motor_poles;
        }
        if (rpm_level_div != 0) {
            low_rpm_level = motor_kv / 100 / rpm_level_div;
            high_rpm_level = motor_kv / 12 / rpm_level_div;
        } else {
            low_rpm_level = 0;
            high_rpm_level = 0;
        }
    }
    if (eepromBuffer.bi_direction){
      polling_mode_changeover = POLLING_MODE_THRESHOLD / 2;
    }else{
      polling_mode_changeover = POLLING_MODE_THRESHOLD;
    }
    temp_comp_pwm = eepromBuffer.comp_pwm;
}

void saveEEpromSettings()
{
    // Keep later settings writes consistent with the product's input contract.
    apply_product_input_settings();
    save_flash_nolib(eepromBuffer.buffer, sizeof(eepromBuffer.buffer), eeprom_address);
    eeprom_settings_dirty = 0;
}

uint16_t getSmoothedCurrent()
{
    total = total - readings[readIndex];
    readings[readIndex] = ADC_raw_current;
    total = total + readings[readIndex];
    readIndex = readIndex + 1;
    if (readIndex >= numReadings) {
        readIndex = 0;
    }
    smoothedcurrent = total / numReadings;
    return smoothedcurrent;
}

void getBemfState()
{
    uint8_t current_state = 0;
#if defined(MCU_F031) || defined(MCU_G031)
    if (step == 1 || step == 4) {
        current_state = PHASE_C_EXTI_PORT->IDR & PHASE_C_EXTI_PIN;
    }
    if (step == 2 || step == 5) { //        in phase two or 5 read from phase A Pf1
        current_state = PHASE_A_EXTI_PORT->IDR & PHASE_A_EXTI_PIN;
    }
    if (step == 3 || step == 6) { // phase B pf0
        current_state = PHASE_B_EXTI_PORT->IDR & PHASE_B_EXTI_PIN;
    }
#else
    //Get current comparator output level
    current_state = !getCompOutputLevel(); // polarity reversed
#endif
    if (rising) {
        if (current_state) {
            bemfcounter++;
        } else {
            bad_count++;
            if (bad_count > bad_count_threshold) {
                bemfcounter = 0;
            }
        }
    } else {
        if (!current_state) {
            bemfcounter++;
        } else {
            bad_count++;
            if (bad_count > bad_count_threshold) {
                bemfcounter = 0;
            }
        }
    }
}

void commutate()
{
    if (forward == 1) {
        step++;
        if (step > 6) {
            step = 1;
            desync_check = 1;
        }
        rising = step % 2;
    } else {
        step--;
        if (step < 1) {
            step = 6;
            desync_check = 1;
        }
        rising = !(step % 2);
    }
#ifdef INVERTED_EXTI
    rising = !rising;
#endif
    __disable_irq(); // don't let dshot interrupt
    if (!prop_brake_active && demag_state != DEMAG_COASTING) {
        comStep(step);
    }
    __enable_irq();
    changeCompInput();
#ifndef NO_POLLING_START
	if (average_interval > polling_mode_changeover + 500) {
      old_routine = 1;
   }
#endif
    bemfcounter = 0;
    zcfound = 0;
    commutation_intervals[step - 1] = commutation_interval; // just used to calulate average
    
#ifdef USE_PULSE_OUT
	if(step == 1 || step == 4  ){
    WRITE_REG(RPM_PULSE_PORT->ODR, READ_REG(RPM_PULSE_PORT->ODR) ^ RPM_PULSE_PIN);
	}
#endif
}

// move the sine table positions one electrical degree in the current direction
static void sineStepPosition(void)
{
    if (!forward) {
        phase_A_position++;
        if (phase_A_position > 359) {
            phase_A_position = 0;
        }
        phase_B_position++;
        if (phase_B_position > 359) {
            phase_B_position = 0;
        }
        phase_C_position++;
        if (phase_C_position > 359) {
            phase_C_position = 0;
        }
    } else {
        phase_A_position--;
        if (phase_A_position < 0) {
            phase_A_position = 359;
        }
        phase_B_position--;
        if (phase_B_position < 0) {
            phase_B_position = 359;
        }
        phase_C_position--;
        if (phase_C_position < 0) {
            phase_C_position = 359;
        }
    }
}

#ifndef GIMBAL_MODE // gimbal mode positions the motor from the main loop
#define USE_TIMER_SINE
#endif

#ifdef USE_TIMER_SINE
/*
 * Sine startup driven by the COM_TIMER interrupt (unused while in sine mode).
 * The timer period is the step delay and each interrupt moves the sine angle
 * one degree with advanceincrement(), so the electrical speed no longer
 * depends on how long the main loop takes. COM_TIMER has no reload preload,
 * so its period is only written right after an update: in the interrupt, or
 * together with the forced update in START_COM_TIMER_PERIODIC.
 */
#define COM_TIMER_TICKS_PER_US 2 // COM_TIMER runs at 2mhz on all mcus

void advanceincrement(void);

volatile uint16_t sine_step_ticks = 100 * COM_TIMER_TICKS_PER_US; // COM_TIMER period of one degree, step_delay default
volatile uint8_t sine_timer_active = 0;
volatile uint8_t sine_changeover_request = 0; // stop the timer when phase A reaches 0
uint32_t sine_ccr_scale; // pwmSin to compare value, 16.16 fixed point
uint16_t sine_ccr_offset; // gate drive offset as compare value

static void __attribute__((noinline)) stopSineTimer(void)
{
    if (sine_timer_active) {
        sine_timer_active = 0;
        // longest period, SET_AND_ENABLE_COM_INT() sets the next commutation period
        STOP_COM_TIMER_PERIODIC(0xFFFF);
    }
}

static void __attribute__((noinline)) sineTimerRoutine(void)
{
    // the counter has just restarted, so the next period can be written without reload preload
    COM_TIMER_RELOAD_VALUE = sine_step_ticks;
    if (armed && input > 48) {
        advanceincrement();
        if (!sine_changeover_request || phase_A_position != 0) {
            return;
        }
    }
    // throttle off, disarmed, or phase A reached 0 for the main loop changeover to bemf commutation
    stopSineTimer();
}

static void startSineTimer(void)
{
    // the advanceincrement() compare formula with its divides done once here
    sine_ccr_offset = (uint32_t)gate_drive_offset * TIMER1_MAX_ARR * eepromBuffer.sine_mode_power / 20000;
    // (2 * arr * power << 16) / (divider * 20000), reduced by 8 to stay inside 32 bits
    sine_ccr_scale = ((uint32_t)2 * TIMER1_MAX_ARR * eepromBuffer.sine_mode_power * 8192) / (SINE_DIVIDER * 2500);

    DISABLE_COM_TIMER_INT();
    sine_timer_active = 1;
    sineTimerRoutine(); // first step now, as the blocking loop did
    if (sine_timer_active) {
        START_COM_TIMER_PERIODIC(sine_step_ticks);
    }
}
#endif

/*
 * @brief 	Called by the COM_TIMER interrupt handler after the set wait time
 * 			This computes how much to advance in a commutation step.
 * 			This disables the COM_TIMER interrupt.
 * 			Then it enables the comparator to generate its interrupt.
 */
void PeriodElapsedCallback()
{
#ifdef USE_TIMER_SINE
    if (stepper_sine) {
        if (sine_timer_active) {
            sineTimerRoutine();
        } else {
            DISABLE_COM_TIMER_INT(); // stale interrupt, never commutate while in sine mode
        }
        return;
    }
#endif
    DISABLE_COM_TIMER_INT(); // disable interrupt
    if (demag_watch) { // watchdog expired, no zero cross by the expected commutation time
        demag_watch = 0;
        if (running && !old_routine) {
            maskPhaseInterrupts();
            allOff();
            demag_state = DEMAG_COASTING;
            commutate(); // advance once without power and watch the next phase
            enableCompInterrupts();
        } else {
            demag_state = DEMAG_NONE;
        }
        return; // stay coasting until a zero cross; do not arm another blind step
    }
    if (demag_state == DEMAG_RECOVERY_START) { // set reduced power before the next step is energized
        demag_state = DEMAG_RECOVERY_STEP;
        SET_DUTY_CYCLE_ALL(adjusted_duty_cycle - (adjusted_duty_cycle >> demag_cut_shift));
    } else if (demag_state == DEMAG_RECOVERY_STEP) {
        demag_state = DEMAG_NONE;
        SET_DUTY_CYCLE_ALL(adjusted_duty_cycle);
    }
    commutate();
    commutation_interval = ((commutation_interval)+((lastzctime + thiszctime) >> 1))>>1;
    if (demag_state == DEMAG_RECOVERY_STEP) {
      advance = commutation_interval >> 1; // 30 degrees
    } else if (!eepromBuffer.auto_advance) {
	  advance = (commutation_interval * temp_advance) >> 6; // 60 divde 64 0.9375 degree increments
	} else {
	  advance = (commutation_interval * auto_advance_level) >> 6; // 60 divde 64 0.9375 degree increments
    }
    waitTime = (commutation_interval >> 1) - advance;
    if (!old_routine) {
        if (eepromBuffer.demag_comp) {
            // Allow 2 intervals during recovery, otherwise 1.25; a zero cross re-arms COM_TIMER first.
            uint32_t timeout;
            if (demag_state == DEMAG_RECOVERY_STEP) {
                timeout = commutation_interval * 2;
            } else {
                timeout = commutation_interval + (commutation_interval >> 2);
            }
            demag_watch = 1;
            if (timeout > 0xFFFF) {
                SET_AND_ENABLE_COM_INT(0xFFFF);
            } else {
                SET_AND_ENABLE_COM_INT(timeout);
            }
        }
        enableCompInterrupts(); // enable comp interrupt
    }
    if (zero_crosses < 10000) {
        zero_crosses++;
    }
}

/*
 * @brief 	Called by the comparator interrupt handler.
 * 			Disables the comparator interrupt.
 * 			Enables the COM_TIMER and sets it to generate an interrupt after the wait time.
 */
void interruptRoutine()
{
//   if (average_interval > 125) {
//        if ((INTERVAL_TIMER_COUNT < 125) && (duty_cycle < 600) && (zero_crosses < 500)) { // should be impossible, desync?exit anyway
//           return;
//        }
//        stuckcounter++; // stuck at 100 interrupts before the main loop happens
//                        // again.
//        if (stuckcounter > 100) {
//            maskPhaseInterrupts();
//            zero_crosses = 0;
//            return;
//        }
//    }
        for (int i = 0; i < filter_level; i++) {
#if defined(MCU_F031) || defined(MCU_G031)
            if (((current_GPIO_PORT->IDR & current_GPIO_PIN) == !(rising))) {
#else
            if (getCompOutputLevel() == rising) {
#endif
                return;
            }
        }
    __disable_irq();
    maskPhaseInterrupts();
    lastzctime = thiszctime;
    thiszctime = INTERVAL_TIMER_COUNT;
    SET_INTERVAL_TIMER_COUNT(0);
    demag_watch = 0;
    if (demag_state == DEMAG_COASTING) { // zero cross found while coasting, commutate now at 30 degrees
        thiszctime >>= 1; // one missed crossing: measured span covers two sectors
        demag_state = DEMAG_RECOVERY_START;
        SET_AND_ENABLE_COM_INT(1);
    } else {
        SET_AND_ENABLE_COM_INT(waitTime+1); // enable COM_TIMER interrupt
    }
    __enable_irq();
}

void startMotor()
{
    demag_watch = 0;
    demag_state = DEMAG_NONE;
    if (running == 0) {
        commutate();
        commutation_interval = 10000;
        SET_INTERVAL_TIMER_COUNT(5000);
        running = 1;
    }
    enableCompInterrupts();
}

void setInput()
{
    if (eepromBuffer.bi_direction) {
        if (dshot == 0) {
            if (eepromBuffer.rc_car_reverse) {
                if (newinput > (1000 + (servo_dead_band << 1))) {
                    if (forward == eepromBuffer.dir_reversed) {
                        adjusted_input = 0;
                        //               if (running) {
                        prop_brake_active = 1;
                        if (return_to_center) {
                            forward = 1 - eepromBuffer.dir_reversed;
                            prop_brake_active = 0;
                            return_to_center = 0;
                        }
                    }
                    if (prop_brake_active == 0) {
                        return_to_center = 0;
                        adjusted_input = map(newinput, 1000 + (servo_dead_band << 1), 2000, 47, 2047);
                    }
                }
                if (newinput < (1000 - (servo_dead_band << 1))) {
                    if (forward == (1 - eepromBuffer.dir_reversed)) {
                        adjusted_input = 0;
                        prop_brake_active = 1;
                        if (return_to_center) {
                            forward = eepromBuffer.dir_reversed;
                            prop_brake_active = 0;
                            return_to_center = 0;
                        }
                    }
                    if (prop_brake_active == 0) {
                        return_to_center = 0;
                        adjusted_input = map(newinput, 0, 1000 - (servo_dead_band << 1), 2047, 47);
                    }
                }
                if (newinput >= (1000 - (servo_dead_band << 1)) && newinput <= (1000 + (servo_dead_band << 1))) {
                    adjusted_input = 0;
                    if (prop_brake_active) {
                        prop_brake_active = 0;
                        return_to_center = 1;
                    }
                }
            } else {
                if (newinput > (1000 + (servo_dead_band << 1))) {
                    if (forward == eepromBuffer.dir_reversed) {
                        if (((commutation_interval > reverse_speed_threshold) && (duty_cycle < 200)) || stepper_sine) {
                            forward = 1 - eepromBuffer.dir_reversed;
                            zero_crosses = 0;
                            old_routine = 1;
                            maskPhaseInterrupts();
                            brushed_direction_set = 0;
                        } else {
                            newinput = 1000;
                        }
                    }
                    adjusted_input = map(newinput, 1000 + (servo_dead_band << 1), 2000, 47, 2047);
                }
                if (newinput < (1000 - (servo_dead_band << 1))) {
                    if (forward == (1 - eepromBuffer.dir_reversed)) {
                        if (((commutation_interval > reverse_speed_threshold) && (duty_cycle < 200)) || stepper_sine) {
                            zero_crosses = 0;
                            old_routine = 1;
                            forward = eepromBuffer.dir_reversed;
                            maskPhaseInterrupts();
                            brushed_direction_set = 0;
                        } else {
                            newinput = 1000;
                        }
                    }
                    adjusted_input = map(newinput, 0, 1000 - (servo_dead_band << 1), 2047, 47);
                }

                if (newinput >= (1000 - (servo_dead_band << 1)) && newinput <= (1000 + (servo_dead_band << 1))) {
                    adjusted_input = 0;
                    brushed_direction_set = 0;
                }
            }
        }
        if (dshot) {
                     if (eepromBuffer.rc_car_reverse) {
                         if (newinput > 1047) {
                         if (forward == eepromBuffer.dir_reversed) {
                         adjusted_input = 0;
                         prop_brake_active = 1;
                         if (return_to_center) {
                             forward = 1 - eepromBuffer.dir_reversed;
                             prop_brake_active = 0;
                             return_to_center = 0;
                         }
                     }
                     if (prop_brake_active == 0) {
                         return_to_center = 0;
                         adjusted_input = ((newinput - 1048) * 2 + 47) - reversing_dead_band;
                     }
                     }
                     if (newinput <= 1047 && newinput > 47) {
                     if (forward == (1 - eepromBuffer.dir_reversed)) {
                         adjusted_input = 0;
                         prop_brake_active = 1;
                         if (return_to_center) {
                             forward = eepromBuffer.dir_reversed;
                             prop_brake_active = 0;
                             return_to_center = 0;
                         }
                     }
                     if (prop_brake_active == 0) {
                         return_to_center = 0;
                         adjusted_input = ((newinput - 48) * 2 + 47) - reversing_dead_band;
                     }
                     }
                     if (newinput < 48) {
                     adjusted_input = 0;
                     if (prop_brake_active) {
                         prop_brake_active = 0;
                         return_to_center = 1;
                     }
                 }
                         } else {
            if (newinput > 1047) {

                if (forward == eepromBuffer.dir_reversed) {
                    if (((commutation_interval > reverse_speed_threshold) && (duty_cycle < 200)) || stepper_sine) {
                        forward = 1 - eepromBuffer.dir_reversed;
                        zero_crosses = 0;
                        old_routine = 1;
                        maskPhaseInterrupts();
                        brushed_direction_set = 0;
                     } else {
                        newinput = 0;
                    }
                }
                adjusted_input = ((newinput - 1048) * 2 + 47) - reversing_dead_band;
            }
            if (newinput <= 1047 && newinput > 47) {
                if (forward == (1 - eepromBuffer.dir_reversed)) {
                    if (((commutation_interval > reverse_speed_threshold) && (duty_cycle < 200)) || stepper_sine) {
                        zero_crosses = 0;
                        old_routine = 1;
                        forward = eepromBuffer.dir_reversed;
                        maskPhaseInterrupts();
                        brushed_direction_set = 0;
                     } else {
                        newinput = 0;
                    }
                }
                adjusted_input = ((newinput - 48) * 2 + 47) - reversing_dead_band;
            }
            if (newinput < 48) {
                adjusted_input = 0;
                brushed_direction_set = 0;
                }
            }
        }
    } else {
        adjusted_input = newinput;
    }
#ifndef BRUSHED_MODE
    if (eepromBuffer.stuck_rotor_protection &&
        (stall_cooldown > 0 || bemf_timeout_happened > bemf_timeout)) {
        // Locked/slow-rotor cutoff. The no-commutation backup (bemf_timeout) and
        // the slow-rotation detector both route into the same timed cooldown so
        // the motor stays off for STALL_RECOVERY_TICKS, then retries on its own
        // (no power cycle needed).
        if (stall_cooldown == 0) {
            stall_cooldown = STALL_RECOVERY_TICKS;
        }
        allOff();
        maskPhaseInterrupts();
        input = 0;
        running = 0;
        bemf_timeout_happened = 0;
#ifdef USE_RGB_LED
        setIndividualRGBLed(1, 0, 0);
#endif
    } else {
#ifdef FIXED_DUTY_MODE
        input = FIXED_DUTY_MODE_POWER * 20 + 47;
#else
        if (eepromBuffer.use_sine_start) {
            if (adjusted_input < 30) { // dead band ?
                input = 0;
            }
            if (adjusted_input > 30 && adjusted_input < (eepromBuffer.sine_mode_changeover_thottle_level * 20)) {
                input = map(adjusted_input, 30,
                    (eepromBuffer.sine_mode_changeover_thottle_level * 20), 47, 160);
            }
            if (adjusted_input >= (eepromBuffer.sine_mode_changeover_thottle_level * 20)) {
                input = map(adjusted_input, (eepromBuffer.sine_mode_changeover_thottle_level * 20),
                    2047, 160, 2047);
            }
        } else {
            if (use_speed_control_loop) {
                if (drive_by_rpm) {
                    target_e_com_time = 60000000 / map(adjusted_input, 47, 2047, MINIMUM_RPM_SPEED_CONTROL, MAXIMUM_RPM_SPEED_CONTROL) / (eepromBuffer.motor_poles / 2);
                    if (adjusted_input < 47) { // dead band ?
                        input = 0;
                        speedPid.error = 0;
                        input_override = 0;
                    } else {
                        input = (uint16_t)(input_override / 10000); // speed control pid override
                        if (input > 2047) {
                            input = 2047;
                        }
                        if (input < 48) {
                            input = 48;
                        }
                    }
                } else {

                    input = (uint16_t)(input_override / 10000); // speed control pid override
                    if (input > 2047) {
                        input = 2047;
                    }
                    if (input < 48) {
                        input = 48;
                    }
                }
            } else {

                input = adjusted_input;
            }
        }
#endif
    }
#endif
#ifndef BRUSHED_MODE
if (!stepper_sine && armed) {
        if (input >= 47 + (80 * eepromBuffer.use_sine_start)
            && !(eepromBuffer.stuck_rotor_protection && stall_cooldown > 0)
            && !thermal_lockout) {
            if (running == 0) {
                allOff();
                if (!old_routine) {
                    startMotor();
                }
                running = 1;
                last_duty_cycle = min_startup_duty;
            }

            if (eepromBuffer.use_sine_start) {
                duty_cycle_setpoint = map(input, 137, 2047, minimum_duty_cycle+40, 2000);
            } else {
                duty_cycle_setpoint = map(input, 47, 2047, minimum_duty_cycle, 2000);
            }
            // Capture the raw commanded duty before it is clamped to the cap (line ~1396)
            // so the back-EMF cap's accel boost / decel suppression sees the true demand.
            commanded_duty_raw = duty_cycle_setpoint;

            if (!eepromBuffer.rc_car_reverse) {
                prop_brake_active = 0;
            }
        }

        if (input < 47 + (80 * eepromBuffer.use_sine_start)) {
            commanded_duty_raw = 0; // throttle below idle: no commanded duty (keeps the accel-boost EMA honest)
            if (!eepromBuffer.comp_pwm) {
                duty_cycle_setpoint = 0;
                if (!running) {
                    old_routine = 1;
                    zero_crosses = 0;
                    if (eepromBuffer.brake_on_stop) {
                        fullBrake();
                    } else {
                        if (!prop_brake_active) {
                            allOff();
                        }
                    }
                }
                if (eepromBuffer.rc_car_reverse && prop_brake_active) {
#ifndef PWM_ENABLE_BRIDGE

                  if (dshot == 0) prop_brake_duty_cycle = (getAbsDif(1000, newinput) + 1000);
                    if (dshot)  {
                        if (newinput <= 1047 && newinput > 47) prop_brake_duty_cycle = ((newinput - 48) * 2 + 47) - reversing_dead_band;
                        if (newinput > 1047) prop_brake_duty_cycle = ((newinput - 1048) * 2 + 47) - reversing_dead_band;
                    }
                    if (prop_brake_duty_cycle >= (1999)) {

                        fullBrake();
                    } else {
                        proportionalBrake();
                    }
#endif
                }
            } else {
                if (!running) {

                    old_routine = 1;
                    zero_crosses = 0;
                    bad_count = 0;
                    if (eepromBuffer.brake_on_stop > 0) {
                        if (!eepromBuffer.use_sine_start) {
#ifndef PWM_ENABLE_BRIDGE
                          if(eepromBuffer.brake_on_stop == 1){
                             prop_brake_duty_cycle =  eepromBuffer.drag_brake_strength * 200;
                              if (prop_brake_duty_cycle >= (1999)) {
                                fullBrake();
                              } else {
                                proportionalBrake();
                                prop_brake_active = 1;
                              }
                           }
#else
                            // todo add proportional braking for pwm/enable style bridge.
#endif
                        }
                    } else {
                        allOff();
                    }
                    duty_cycle_setpoint = 0;
                }

                phase_A_position = ((step - 1) * 60) + enter_sine_angle;
                if (phase_A_position > 359) {
                    phase_A_position -= 360;
                }
                phase_B_position = phase_A_position + 119;
                if (phase_B_position > 359) {
                    phase_B_position -= 360;
                }
                phase_C_position = phase_A_position + 239;
                if (phase_C_position > 359) {
                    phase_C_position -= 360;
                }

                if (eepromBuffer.use_sine_start == 1) {
                    stepper_sine = 1;
                }
                duty_cycle_setpoint = 0;
            }
        }
        if (!prop_brake_active) {
            if (input >= 47 && (zero_crosses < (uint32_t)(30 >> eepromBuffer.stall_protection))) {
                if (duty_cycle_setpoint < min_startup_duty) {
                    duty_cycle_setpoint = min_startup_duty;
                }
                if (duty_cycle_setpoint > startup_max_duty_cycle) {
                    duty_cycle_setpoint = startup_max_duty_cycle;
                }
            }

            if (duty_cycle_setpoint > duty_cycle_maximum) {
                duty_cycle_setpoint = duty_cycle_maximum;
            }
            // Smoothed back-EMF cap (fast-attack/slow-release, maintained at 20kHz in
            // tenKhzRoutine). Always <= the raw cap already folded into duty_cycle_maximum,
            // so it only ever tightens further - never relaxes protection.
            if (duty_cycle_setpoint > bemf_cap_applied) {
                duty_cycle_setpoint = bemf_cap_applied;
            }
            if (use_current_limit) {
                if (duty_cycle_setpoint > use_current_limit_adjust) {
                    duty_cycle_setpoint = use_current_limit_adjust;
                }
            }

            if (stall_protection_adjust > 0 && input > 47) {

                duty_cycle_setpoint = duty_cycle_setpoint + (uint16_t)(stall_protection_adjust/10000);
            }
        }
    }
#endif
}

void tenKhzRoutine()
{ // 20khz as of 2.00 to be renamed
    duty_cycle = duty_cycle_setpoint;
    tenkhzcounter++;
    ledcounter++;
    ramp_count++;
    one_khz_loop_counter++;

    // EMA of the commanded duty, used by the back-EMF cap's acceleration boost and
    // deceleration suppression (see main loop). Fixed-point so there is no residual
    // tracking error that would leave a phantom accel boost at steady throttle.
    //
    // Frozen during the pre-sync spin-up (running but < 100 zero-crosses): reaching
    // 100 crosses from a standstill takes longer than the EMA time constant, so if the
    // EMA tracked freely it would catch up to the (high) command during pre-sync - where
    // the boost is gated off anyway - and the gap would already be ~0 by the time the
    // boost is allowed post-sync. The motor would then be hard-limited to 40A exactly
    // when it needs burst torque to climb out of the low-RPM/high-drag region, trapping
    // it in an oscillating equilibrium. Freezing holds the boost armed so it fires in
    // full the instant sync completes. At idle the motor is not running, so the EMA
    // still decays to zero there, ready to arm the next launch.
    if (!(running && zero_crosses < RPM_CONFIRM_ZERO_CROSSES)) {
        commanded_duty_filtered_scaled += (((int32_t)commanded_duty_raw << CMD_DUTY_FRAC_BITS)
            - commanded_duty_filtered_scaled) >> CMD_DUTY_EMA_SHIFT;
    }

    // Back-EMF cap opening smoothing (see bemf_cap_raw). Fast-attack (tighten instantly,
    // so current protection is never delayed) / slow-release (open over ~0.1s, to damp
    // the cap-opens-as-motor-speeds-up limit cycle). Bypassed during a real commanded
    // acceleration so the accel boost still opens the cap promptly. Fixed 20kHz rate.
    {
        int32_t bemf_gap = (int32_t)commanded_duty_raw
            - (commanded_duty_filtered_scaled >> CMD_DUTY_FRAC_BITS);
        int32_t bemf_raw_scaled = (int32_t)bemf_cap_raw << BEMF_CAP_FRAC_BITS;
        if (bemf_raw_scaled <= bemf_cap_filtered_scaled || bemf_gap > BEMF_CAP_ACCEL_BYPASS) {
            bemf_cap_filtered_scaled = bemf_raw_scaled; // fast attack / accel bypass
        } else {
            bemf_cap_filtered_scaled += (bemf_raw_scaled - bemf_cap_filtered_scaled)
                >> BEMF_CAP_RELEASE_SHIFT; // slow release
        }
        bemf_cap_applied = (uint16_t)(bemf_cap_filtered_scaled >> BEMF_CAP_FRAC_BITS);
    }

#ifndef BRUSHED_MODE
    // Stall cooldown enforcement: when stall_cooldown > 0 (set by the fast
    // abrupt-stall detector or bemf_timeout), hold the motor hard off and count
    // down. Motor can restart once cooldown expires and throttle is reapplied.
    if (eepromBuffer.stuck_rotor_protection) {
        if (stall_cooldown > 0) {
            stall_cooldown--;
            running = 0;
            input = 0;
            duty_cycle = 0;
            duty_cycle_setpoint = 0;
            // Motor is held fully off, so report a "stopped" (large) commutation
            // interval. Otherwise commutation_interval keeps its small last-spinning
            // value, and the bidirectional reverse guard in setInput
            // (commutation_interval > reverse_speed_threshold) wrongly thinks the
            // motor is still spinning fast and refuses to flip direction - so after a
            // stall cutoff the motor would only restart in its previous direction,
            // never the opposite one.
            commutation_interval = 65500;
            allOff();
            maskPhaseInterrupts();
#ifdef USE_RGB_LED
            setIndividualRGBLed(1, 0, 0);
#endif
        }
    }

    // Thermal lockout enforcement: while the averaged temperature is above the limit by
    // THERMAL_LOCKOUT_MARGIN, hold the motor hard off (independent of stuck-rotor
    // protection). Set/cleared with hysteresis in the ~1kHz ADC block; the soft duty-
    // derating limiter has already cut thrust to near zero by this temperature, so this
    // just formalizes the stop and blocks restart until cooled (see setInput gate).
    if (thermal_lockout) {
        running = 0;
        input = 0;
        duty_cycle = 0;
        duty_cycle_setpoint = 0;
        commutation_interval = 65500; // report "stopped" so reverse works on restart (see stall cooldown)
        allOff();
        maskPhaseInterrupts();
#ifdef USE_RGB_LED
        setIndividualRGBLed(1, 0, 0);
#endif
    }
#endif

    if (!prev_inputSet && inputSet && play_tune_on_first_dshot && !running) {
        play_tune_on_first_dshot = 0;
        play_dshot_startup_flag = 1;
    }
    prev_inputSet = inputSet;
    if (!armed) {
        if (cell_count == 0) {
            if (inputSet) {
                if (adjusted_input == 0) {
                    armed_timeout_count++;
                    if (armed_timeout_count > LOOP_FREQUENCY_HZ) { // one second
                        if (zero_input_count > 30) {
                            armed = 1;
#ifdef USE_LED_STRIP
                            //	send_LED_RGB(0,0,0);
                            delayMicros(1000);
                            send_LED_RGB(0, 255, 0);
#endif
#ifdef USE_RGB_LED
                            setIndividualRGBLed(0,1,0);
#endif
                            if ((cell_count == 0) && eepromBuffer.low_voltage_cut_off == 1) {
                                cell_count = battery_voltage / 370;
                            }
                            if (!servoPwm && !dshot) {
                                eepromBuffer.rc_car_reverse = 0;
                            }
                        } else {
                            inputSet = 0;
                            armed_timeout_count = 0;
                        }
                    }
                } else {
                    armed_timeout_count = 0;
                }
            }
        }
    }

    if (eepromBuffer.telemetry_on_interval) {
        telem_ms_count++;
        if (telem_ms_count > ((telemetry_interval_ms - 1 + eepromBuffer.telemetry_on_interval) * 20)) {
            // telemetry_on_interval = 1 is a boolean, but it can also be 2 or more to indicate an identifier
            // by making the interval just slightly different with an unique identifier, we can guarantee that many ESCs can communicate on just one signal
            // there will be some collisions but not as many as if two ESCs always tried to talk at once.
            send_telemetry = 1;
            telem_ms_count = 0;
        }
    }

#ifndef BRUSHED_MODE

    if (!stepper_sine) {
#ifndef CUSTOM_RAMP
        if (old_routine && running) {
	//				send_LED_RGB(255, 0, 0);
            maskPhaseInterrupts();
            getBemfState();
            if (!zcfound) {
                if (rising) {
                    if (bemfcounter > min_bemf_counts_up) {
                        zcfound = 1;
                        zcfoundroutine();
                    }
                } else {
                    if (bemfcounter > min_bemf_counts_down) {
                        zcfound = 1;
                        zcfoundroutine();
                    }
                }
            }
        }
#endif
        if (one_khz_loop_counter > PID_LOOP_DIVIDER) { // 1khz PID loop
            PROCESS_ADC_FLAG = 1; // set flag to do new adc read at lower priority
            one_khz_loop_counter = 0;
            if (use_current_limit && running) {
                use_current_limit_adjust -= (int16_t)(doPidCalculations(&currentPid, actual_current,
                                                          eepromBuffer.limits.current * 2 * 100)
                    / 10000);
                if (use_current_limit_adjust < minimum_duty_cycle) {
                    use_current_limit_adjust = minimum_duty_cycle;
                }
                if (use_current_limit_adjust > 2000) {
                    use_current_limit_adjust = 2000;
                }
            }
            if (eepromBuffer.stall_protection && running) { // this boosts throttle as the rpm gets lower, for crawlers
                                               // and rc cars only, do not use for multirotors.
                stall_protection_adjust += (doPidCalculations(&stallPid, commutation_interval,
                                               stall_protect_target_interval));
                if (stall_protection_adjust > 150 * 10000) {
                    stall_protection_adjust = 150 * 10000;
                }
                if (stall_protection_adjust <= 0) {
                    stall_protection_adjust = 0;
                }
            }
            if (use_speed_control_loop && running) {
                input_override += doPidCalculations(&speedPid, e_com_time, target_e_com_time);
                if (input_override > 2047 * 10000) {
                    input_override = 2047 * 10000;
                }
                if (input_override < 0) {
                    input_override = 0;
                }
                if (zero_crosses < 100) {
                    speedPid.integral = 0;
                }
            }
        }
        if (ramp_count > ramp_divider) {
          ramp_count = 0;
#ifdef VOLTAGE_BASED_RAMP
            uint16_t voltage_based_max_change = map(battery_voltage, 800, 2200, 10, 1);
            if (average_interval > 200) {
                max_duty_cycle_change = voltage_based_max_change;
            } else {
                max_duty_cycle_change = voltage_based_max_change * 3;
            }
#else
            if (zero_crosses < 150 || last_duty_cycle < 150) {   
                max_duty_cycle_change = max_ramp_startup;
            } else {
                if (average_interval > 500) {
                    max_duty_cycle_change = max_ramp_low_rpm;
                } else {
                    max_duty_cycle_change = max_ramp_high_rpm;
                }
            }
          
#endif
#ifdef CUSTOM_RAMP
   //         max_duty_cycle_change = eepromBuffer[30];
#endif
            if ((duty_cycle - last_duty_cycle) > max_duty_cycle_change) {
                duty_cycle = last_duty_cycle + max_duty_cycle_change;

            }
            if ((last_duty_cycle - duty_cycle) > max_duty_cycle_change) {
                duty_cycle = last_duty_cycle - max_duty_cycle_change;
            }
            }else{
             duty_cycle = last_duty_cycle;
            }

        if ((armed && running) && input >= 47) {
          if(zero_throttle_brake_active){
            zero_throttle_brake_active = 0;
            temp_comp_pwm = eepromBuffer.comp_pwm;
          }else{
            adjusted_duty_cycle = ((duty_cycle * tim1_arr) / 2000) + 1;
        }
        } else {
          if(running && input < 47){ // brake on zero throttle behavior while motor is still rotating
            if(eepromBuffer.brake_on_zero_throttle == 1){   // coast on 0 throttle
              temp_comp_pwm = 0;                            // tracks rpm until stopped
              zero_throttle_brake_active = 1;
            }
              if(eepromBuffer.brake_on_zero_throttle == 2){   // motor brake on 0 throttle
              temp_comp_pwm = 1;                             // tracks rpm until stopped
              zero_throttle_brake_active = 1;
            }
              if((eepromBuffer.brake_on_zero_throttle > 2) && (eepromBuffer.brake_on_zero_throttle < 10)){   // brake on 0 throttle after 2 + x seconds
              if(zero_throttle_brake_active == 0){
                brake_countdown = eepromBuffer.brake_on_zero_throttle - 2;  // brake countdown decremented in 10khz routine
                tenkhzcounter = 0;
              }
              if((brake_countdown == 0) && (zero_throttle_brake_active == 1)){
                zero_crosses = 0;                          // after countdown forces the brake on stop behavior
                running = 0;                               // stops tracking rpm
              }
              zero_throttle_brake_active = 1;
              }
              adjusted_duty_cycle = ((duty_cycle * tim1_arr) / 2000);
          } else{  // input less than 47 and not running, normal brake on stop behavior
            if (prop_brake_active) {
              adjusted_duty_cycle =  tim1_arr - ((prop_brake_duty_cycle * tim1_arr) / 2000);
            } else {
              if((eepromBuffer.brake_on_stop == 2) && armed){  // require arming for active brake
                comStep(2);
                adjusted_duty_cycle = DEAD_TIME + ((eepromBuffer.active_brake_power * tim1_arr) / 2000)* 10;
            }else{
                adjusted_duty_cycle = ((duty_cycle * tim1_arr) / 2000);
            }
            }
          }
        }
        last_duty_cycle = duty_cycle;
        SET_AUTO_RELOAD_PWM(tim1_arr);
        if (demag_state == DEMAG_RECOVERY_STEP) { // hold reduced power for the step after demag recovery
            SET_DUTY_CYCLE_ALL(adjusted_duty_cycle - (adjusted_duty_cycle >> demag_cut_shift));
        } else {
            SET_DUTY_CYCLE_ALL(adjusted_duty_cycle);
        }
    }
#endif // ndef brushed_mode
#if defined(FIXED_DUTY_MODE) || defined(FIXED_SPEED_MODE)
    if (getInputPinState()) {
        signaltimeout++;
        if (signaltimeout > LOOP_FREQUENCY_HZ) {
            NVIC_SystemReset();
        }
    } else {
        signaltimeout = 0;
    }
#else
    signaltimeout++;

#endif
}

void processDshot()
{
    if (compute_dshot_flag == 1) {
        computeDshotDMA();
        compute_dshot_flag = 0;
    }
    if (compute_dshot_flag == 2) {
      if(e_com_time > 65535){    // beyond dshot range
        make_dshot_package(65535);
      }else{
        make_dshot_package(e_com_time);
      }
        compute_dshot_flag = 0;
        return;
    }
    setInput();
}

void advanceincrement()
{
    sineStepPosition();
#ifdef GIMBAL_MODE
    setPWMCompare1(((2 * pwmSin[phase_A_position]) + gate_drive_offset) * TIMER1_MAX_ARR / 2000);
    setPWMCompare2(((2 * pwmSin[phase_B_position]) + gate_drive_offset) * TIMER1_MAX_ARR / 2000);
    setPWMCompare3(((2 * pwmSin[phase_C_position]) + gate_drive_offset) * TIMER1_MAX_ARR / 2000);
#else
    // scale and offset are set in startSineTimer()
    setPWMCompare1(sine_ccr_offset + ((pwmSin[phase_A_position] * sine_ccr_scale) >> 16));
    setPWMCompare2(sine_ccr_offset + ((pwmSin[phase_B_position] * sine_ccr_scale) >> 16));
    setPWMCompare3(sine_ccr_offset + ((pwmSin[phase_C_position] * sine_ccr_scale) >> 16));
#endif
}

void zcfoundroutine()
{ // only used in polling mode, blocking routine.
    DISABLE_COM_TIMER_INT(); // cancel any pending demag watchdog, polling commutates directly
    demag_watch = 0;
    demag_state = DEMAG_NONE;
    thiszctime = INTERVAL_TIMER_COUNT;
    SET_INTERVAL_TIMER_COUNT(0);
    commutation_interval = (thiszctime + (3 * commutation_interval)) / 4;
    advance = (temp_advance * commutation_interval) >> 6; //   7.5 degree increments
    waitTime = commutation_interval / 2 - advance;
    while ((INTERVAL_TIMER_COUNT) < (waitTime)) {
        if (zero_crosses < 5) {
            break;
        }
    }
#ifdef MCU_GDE23
    TIMER_CAR(COM_TIMER) = waitTime;
#endif
#ifdef STMICRO
    COM_TIMER->ARR = waitTime;
#endif
#ifdef MCU_AT32
		COM_TIMER->pr = waitTime;
#endif
#ifdef NXP
//	COM_TIMER->MSR[0] = waitTime;
	COM_TIMER->MR[0] = waitTime;
#endif

    commutate();
    bemfcounter = 0;
    bad_count = 0;

    zero_crosses++;
#ifdef NO_POLLING_START     // changes to interrupt mode after 2 zero crosses, does not re-enter
       if (zero_crosses > 2) {
            old_routine = 0;
            enableCompInterrupts(); // enable interrupt
        }
#else
    if (eepromBuffer.stall_protection || eepromBuffer.rc_car_reverse) {
        if (zero_crosses >= 20 && commutation_interval <= 2000) {
            old_routine = 0;
            enableCompInterrupts(); // enable interrupt
        }
    } else {
       if (commutation_interval < polling_mode_changeover) {
            old_routine = 0;
            enableCompInterrupts(); // enable interrupt
        }
    }
 #endif
}
#ifdef BRUSHED_MODE
void runBrushedLoop()
{

    uint16_t brushed_duty_cycle = 0;

    if (brushed_direction_set == 0 && adjusted_input > 48) {
        if (forward) {
            allOff();
            delayMicros(10);
            twoChannelForward();
        } else {
            allOff();
            delayMicros(10);
            twoChannelReverse();
        }
        brushed_direction_set = 1;
    }

    brushed_duty_cycle = map(adjusted_input, 48, 2047, 0,
        (TIMER1_MAX_ARR - (TIMER1_MAX_ARR / 20)));

    if (degrees_celsius > eepromBuffer.limits.temperature) {
        duty_cycle_maximum = map(degrees_celsius, eepromBuffer.limits.temperature,
            eepromBuffer.limits.temperature + 20, TIMER1_MAX_ARR / 2, 1);
    } else {
        duty_cycle_maximum = TIMER1_MAX_ARR - 50;
    }
    if (brushed_duty_cycle > duty_cycle_maximum) {
        brushed_duty_cycle = duty_cycle_maximum;
    }

    if (use_current_limit) {
        use_current_limit_adjust -= (int16_t)(doPidCalculations(&currentPid, actual_current,
                                                  eepromBuffer.limits.current * 100)
            / 10000);
        if (use_current_limit_adjust < minimum_duty_cycle) {
            use_current_limit_adjust = minimum_duty_cycle;
        }

        if (brushed_duty_cycle > use_current_limit_adjust) {
            brushed_duty_cycle = use_current_limit_adjust;
        }
    }
    if ((brushed_duty_cycle > 0) && armed) {
        SET_DUTY_CYCLE_ALL(brushed_duty_cycle);
        //	  	TIM1->CCR1 = brushed_duty_cycle;
        //		TIM1->CCR2 = brushed_duty_cycle;
        //		TIM1->CCR3 = brushed_duty_cycle;

    } else {
        SET_DUTY_CYCLE_ALL(0);
        //		TIM1->CCR1 = 0;
        //// 		TIM1->CCR2 = 0; 		TIM1->CCR3 = 0;
        brushed_direction_set = 0;
    }
}
#endif


/*
  check device info from the bootloader, confirming pin code and eeprom location
 */
static void checkDeviceInfo(void)
{
#ifdef MCU_SITL
    // no bootloader device info page in SITL
    return;
#endif
#ifdef NXP
    uint32_t pflashBlockBase  = 0U;
    uint32_t pflashTotalSize  = 0U;
    uint32_t pflashSectorSize = 0U;

    //Get flash properties
    FLASH_API->flash_get_property(&s_flashDriver, kFLASH_PropertyPflashBlockBaseAddr, &pflashBlockBase);
    FLASH_API->flash_get_property(&s_flashDriver, kFLASH_PropertyPflashSectorSize, &pflashSectorSize);
    FLASH_API->flash_get_property(&s_flashDriver, kFLASH_PropertyPflashTotalSize, &pflashTotalSize);
#else
#define DEVINFO_MAGIC1 0x5925e3da
#define DEVINFO_MAGIC2 0x4eb863d9

    const struct devinfo {
        uint32_t magic1;
        uint32_t magic2;
        const uint8_t deviceInfo[9];
    } *devinfo = (struct devinfo *)(0x1000 - 32);
    if (devinfo->magic1 != DEVINFO_MAGIC1 ||
        devinfo->magic2 != DEVINFO_MAGIC2) {
        // bootloader does not support this feature, nothing to do
        return;
    }
    // change eeprom_address based on the code in the bootloaders device info
    switch (devinfo->deviceInfo[4]) {
        case 0x1f:
            eeprom_address = 0x08007c00;
            break;
        case 0x35:
            eeprom_address = 0x0800f800;
            break;
        case 0x2b:
            eeprom_address = 0x0801f800;
            break;
    }
#endif

    // TODO: check pin code and reboot to bootloader if incorrect

}

int main(void)
{
#if defined(AT32F421K8U7) || defined(AT32F415K8U7_4)
    /* Use ERTC backup register to detect unarmed signal-timeout resets.
       BPR survives NVIC_SystemReset() but is 0 after power-on (no VBAT on ESC). */
    crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
    play_tune_on_first_dshot = (ertc_bpr_data_read(ERTC_DT1) > 0) ? 1 : 0;
    pwc_battery_powered_domain_access(TRUE);
    ertc_bpr_data_write(ERTC_DT1, 0);
#endif

#ifdef NXP
    initCorePeripherals();
    checkDeviceInfo();
    loadEEpromSettings();
    enableCorePeripherals();
    initAfterJump();
#else
    initAfterJump();
    checkDeviceInfo();
    initCorePeripherals();
    enableCorePeripherals();
    loadEEpromSettings();
#endif

    if (VERSION_MAJOR != eepromBuffer.version.major
        || VERSION_MINOR != eepromBuffer.version.minor
        || EEPROM_VERSION > eepromBuffer.eeprom_version
        || eeprom_settings_dirty) {
        eepromBuffer.version.major = VERSION_MAJOR;
        eepromBuffer.version.minor = VERSION_MINOR;
        eepromBuffer.eeprom_version = EEPROM_VERSION;
        saveEEpromSettings();
    }
    
    if (eepromBuffer.dir_reversed == 1) {
        forward = 0;
    } else {
        forward = 1;
    }
    tim1_arr = TIMER1_MAX_ARR;
    if (!eepromBuffer.comp_pwm) {
        eepromBuffer.use_sine_start = 0; // sine start requires complementary pwm.
    }

    if (eepromBuffer.rc_car_reverse) { // overrides a whole lot of things!
        throttle_max_at_low_rpm = 1000;
        eepromBuffer.bi_direction = 1;
        eepromBuffer.use_sine_start = 0;
        low_rpm_throttle_limit = 1;
        eepromBuffer.variable_pwm = 0;
        eepromBuffer.brake_on_zero_throttle = 0;
        eepromBuffer.comp_pwm = 0;
        temp_comp_pwm = 0;
        eepromBuffer.stuck_rotor_protection = 0;
        minimum_duty_cycle = minimum_duty_cycle + 50;
        stall_protect_minimum_duty = stall_protect_minimum_duty + 50;
        min_startup_duty = min_startup_duty + 50;
    }

#ifdef MCU_F031
    GPIOF->BSRR = LL_GPIO_PIN_6; // uncomment to take bridge out of standby mode
                                 // and set oc level
    GPIOF->BRR = LL_GPIO_PIN_7; // out of standby mode
    GPIOA->BRR = LL_GPIO_PIN_11;
#endif
#ifdef MCU_G031
    GPIOA->BRR = LL_GPIO_PIN_11;
    GPIOA->BSRR = LL_GPIO_PIN_12;    // Pa12 attached to enable on dev board
#endif
#ifdef USE_LED_STRIP
    send_LED_RGB(125, 0, 0);
#endif
#ifdef USE_RGB_LED
     setIndividualRGBLed(1,0,0);
#endif

#ifdef USE_CRSF_INPUT
    inputSet = 1;
    MX_IWDG_Init();
    LL_IWDG_ReloadCounter(IWDG);
#else
#if defined(FIXED_DUTY_MODE) || defined(FIXED_SPEED_MODE)
    MX_IWDG_Init();
    RELOAD_WATCHDOG_COUNTER();
    inputSet = 1;
    armed = 1;
    adjusted_input = 48;
    newinput = 48;
		comStep(2);
#ifdef FIXED_SPEED_MODE
    use_speed_control_loop = 1;
    eepromBuffer.use_sine_start = 0;
    target_e_com_time = 60000000 / FIXED_SPEED_MODE_RPM / (eepromBuffer.motor_poles / 2);
    input = 48;
#endif

#else
#ifdef BRUSHED_MODE
    // bi_direction = 1;
    commutation_interval = 5000;
    eepromBuffer.use_sine_start = 0;
    maskPhaseInterrupts();
#else
#endif
    zero_input_count = 0;
    MX_IWDG_Init();
    RELOAD_WATCHDOG_COUNTER();
#ifdef GIMBAL_MODE
    eepromBuffer.bi_direction = 1;
    eepromBuffer.use_sine_start = 1;
#endif

#ifdef USE_ADC_INPUT
    armed_count_threshold = 5000;
    inputSet = 1;

#else
    // checkForHighSignal();     // will reboot if signal line is high for 10ms
    receiveDshotDma();
    if (drive_by_rpm) {
        use_speed_control_loop = 1;
    }
#endif

#endif // end fixed duty mode ifdef
#endif // end crsf input

#ifdef MCU_F051
    MCU_Id = DBGMCU->IDCODE &= 0xFFF;
    REV_Id = DBGMCU->IDCODE >> 16;

    if (REV_Id >= 4096) {
        temperature_offset = 0;
    } else {
        temperature_offset = 230;
    }

#endif
#ifdef NEUTRONRC_G071
    setInputPullDown();
#else
    setInputPullUp();
#endif

#ifdef USE_STARTUP_BOOST
  min_startup_duty = min_startup_duty + 200 + ((eepromBuffer.pwm_frequency * 100)/24);
  minimum_duty_cycle = minimum_duty_cycle + 50 + ((eepromBuffer.pwm_frequency * 50 )/24);
  startup_max_duty_cycle = startup_max_duty_cycle + 400;
#endif

    while (1) {
e_com_time = ((commutation_intervals[0] + commutation_intervals[1] + commutation_intervals[2] + commutation_intervals[3] + commutation_intervals[4] + commutation_intervals[5]) + 4) >> 1; // COMMUTATION INTERVAL IS 0.5US INCREMENTS 

#if defined(FIXED_DUTY_MODE) || defined(FIXED_SPEED_MODE)
        setInput();
#endif

#ifdef NEED_INPUT_READY
 #ifdef MCU_F031
    if (input_ready) {
    setInput(); 
    input_ready = 0;
    }
#else
    if (input_ready) {
     processDshot();
     input_ready = 0;
     }
#endif
#endif
if(zero_crosses < 5){
    if(eepromBuffer.bi_direction){
     min_bemf_counts_up = TARGET_MIN_BEMF_COUNTS + 1;
     min_bemf_counts_down = TARGET_MIN_BEMF_COUNTS + 1;
   }else{
     min_bemf_counts_up = TARGET_MIN_BEMF_COUNTS * 2;
     min_bemf_counts_down = TARGET_MIN_BEMF_COUNTS * 2;
   }
}else{
	  min_bemf_counts_up = TARGET_MIN_BEMF_COUNTS;
	  min_bemf_counts_down = TARGET_MIN_BEMF_COUNTS;
}

       RELOAD_WATCHDOG_COUNTER();

        if (play_dshot_startup_flag && !running) {
            play_dshot_startup_flag = 0;
            playStartupTune();
        }

        if (eepromBuffer.variable_pwm == 1) {      // uses range defined by pwm frequency setting
            tim1_arr = map(commutation_interval, 96, 200, TIMER1_MAX_ARR / 2,
                TIMER1_MAX_ARR);
        }
        if (eepromBuffer.variable_pwm == 2) {      // uses automatic range   
          if(average_interval < 250 && average_interval > 100){
            tim1_arr = average_interval * (CPU_FREQUENCY_MHZ/9);
          }
          if(average_interval < 100 && average_interval > 0){
            tim1_arr = 100 * (CPU_FREQUENCY_MHZ/9);
         }
          if((average_interval >= 250) || (average_interval == 0)){
              tim1_arr = 250 * (CPU_FREQUENCY_MHZ/9);
          } 
        }
        if (signaltimeout > (LOOP_FREQUENCY_HZ >> 1)) { // half second timeout when armed;
            if (armed) {
                allOff();
                armed = 0;
                input = 0;
                inputSet = 0;
                zero_input_count = 0;
                SET_DUTY_CYCLE_ALL(0);
                resetInputCaptureTimer();
                for (int i = 0; i < 64; i++) {
                    dma_buffer[i] = 0;
                }
                NVIC_SystemReset();
            }
            if (signaltimeout > LOOP_FREQUENCY_HZ << 1) { // 2 second when not armed
                allOff();
                armed = 0;
                input = 0;
                inputSet = 0;
                zero_input_count = 0;
                SET_DUTY_CYCLE_ALL(0);
                resetInputCaptureTimer();
                for (int i = 0; i < 64; i++) {
                    dma_buffer[i] = 0;
                }
#if defined(AT32F421K8U7) || defined(AT32F415K8U7_4)
                crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
                pwc_battery_powered_domain_access(TRUE);
                ertc_bpr_data_write(ERTC_DT1, 1);
#endif
                NVIC_SystemReset();
            }
        }
#ifdef USE_CUSTOM_LED
        if ((input >= 47) && (input < 1947)) {
            if (ledcounter > (2000 >> forward)) {
                GPIOB->BSRR = LL_GPIO_PIN_3;
            } else {
                GPIOB->BRR = LL_GPIO_PIN_3;
            }
            if (ledcounter > (4000 >> forward)) {
                ledcounter = 0;
            }
        }
        if (input > 1947) {
            GPIOB->BSRR = LL_GPIO_PIN_3;
        }
        if (input < 47) {
            GPIOB->BRR = LL_GPIO_PIN_3;
        }
#endif

        if (tenkhzcounter > LOOP_FREQUENCY_HZ) { // 1s sample interval 10000
            consumed_current += (actual_current << 16) / 360;
            tenkhzcounter = 0;
            if(brake_countdown > 0){
              brake_countdown--;
            }
        }

#ifndef BRUSHED_MODE

        if ((zero_crosses > 1000) || (adjusted_input == 0)) {
            bemf_timeout_happened = 0;
        }
        if (zero_crosses > 100 && adjusted_input < 200) {
            bemf_timeout_happened = 0;
        }
        if (eepromBuffer.use_sine_start && adjusted_input < 160) {
            bemf_timeout_happened = 0;
        }

        if (crawler_mode) {
            if (adjusted_input < 400) {
                bemf_timeout_happened = 0;
            }
        } else {
            // Manafish keeps the v2.21 threshold: upstream v2.22 raised it to 300, which
            // lets a rotor jammed from standstill retry ~100 times (~2s) instead of ~10
            // at low-to-mid throttle before the stuck-rotor cutoff.
            if (adjusted_input < 150) { // startup duty cycle should be low enough to not burn motor
                bemf_timeout = 100;
            } else {
                bemf_timeout = 10;
            }
        }
#endif
        average_interval = e_com_time / 3;
        if (desync_check && zero_crosses > 10) {
            if ((getAbsDif(last_average_interval, average_interval) > average_interval >> 1) && (average_interval < 2000)) { // throttle resitricted before zc 20.
                if (eepromBuffer.stuck_rotor_protection && zero_crosses > RPM_CONFIRM_ZERO_CROSSES) {
                    // Motor was already confirmed running and just desynced hard. This is
                    // the signature of an abrupt stall (commutation_interval collapsing
                    // from spurious zero-crossings while the rotor is actually stopped -
                    // static back-EMF in polling mode, or PWM switching noise past the
                    // comparator blanking window in interrupt mode), not a brief ESD
                    // glitch. The plain resync path below would just retry forever
                    // against a held rotor (felt as continuous shaking, identical to
                    // startup-while-stuck) since commutation_interval never grows large
                    // enough to trip the fast-stall or bemf_timeout detectors. Force a
                    // hard cutoff and go through the normal 1s-off retry cycle instead.
                    allOff();
                    maskPhaseInterrupts();
                    duty_cycle_setpoint = 0;
                    running = 0;
                    old_routine = 1;
                    zero_crosses = 0;
                    stall_cooldown = STALL_RECOVERY_TICKS;
                } else {
                    zero_crosses = 0;
                    desync_happened++;
                    if ((!eepromBuffer.bi_direction && (input > 47)) || commutation_interval > 1000) {
                        running = 0;
                    }
                    old_routine = 1;
                    if (zero_crosses > 100) {
                        average_interval = 5000;
                    }
                    last_duty_cycle = min_startup_duty / 2;
                }
            }
            desync_check = 0;
            //	}
            last_average_interval = average_interval;
        }

#if !defined(MCU_G031) && !defined(NEED_INPUT_READY)
#ifdef NXP
	if (dshot_telemetry && (commutation_interval > DSHOT_PRIORITY_THRESHOLD)) {
		NVIC_SetPriority(IC_DMA_IRQ_NAME, 0);
		NVIC_SetPriority(COM_TIMER_IRQ, 1);
		NVIC_SetPriority(COMP0_IRQ, 1);
		NVIC_SetPriority(COMP1_IRQ, 1);
	} else {
		NVIC_SetPriority(IC_DMA_IRQ_NAME, 1);
		NVIC_SetPriority(COM_TIMER_IRQ, 0);
		NVIC_SetPriority(COMP0_IRQ, 0);
		NVIC_SetPriority(COMP1_IRQ, 0);
	}
#else
        if (dshot_telemetry && (commutation_interval > DSHOT_PRIORITY_THRESHOLD)) {
             NVIC_SetPriority(IC_DMA_IRQ_NAME, 0);
             NVIC_SetPriority(COM_TIMER_IRQ, 1);
             NVIC_SetPriority(COMPARATOR_IRQ, 1);
         } else {
             NVIC_SetPriority(IC_DMA_IRQ_NAME, 1);
             NVIC_SetPriority(COM_TIMER_IRQ, 0);
             NVIC_SetPriority(COMPARATOR_IRQ, 0);
         }
#endif
#endif
        if (send_telemetry) {
#ifdef USE_SERIAL_TELEMETRY
            makeTelemPackage((int8_t)degrees_celsius, battery_voltage, actual_current,
                (uint16_t)(consumed_current >> 16), e_rpm);
            send_telem_DMA(10);
            send_telemetry = 0;
#endif
        } else if(send_esc_info_flag ) {
           makeInfoPacket();
           send_telem_DMA(49);
           send_esc_info_flag = 0;
        }
        if (PROCESS_ADC_FLAG == 1) { // for adc and telemetry set adc counter at 1khz loop rate
          ADC_DMA_Callback(); // common to all, Call ADC_DMA callback to get raw data
#ifdef NO_CURRENT_SENSE
          ADC_raw_current = 0;
#endif
#ifdef NO_VOLTAGE_SENSE
          ADC_raw_volts = 0;
#endif          
#if defined(STMICRO)
            LL_ADC_REG_StartConversion(ADC1);
#ifdef USE_ADC_1_2
          LL_ADC_REG_StartConversion(ADC2);
#endif
        #ifdef HAVE_CONVERT_TEMPERATURE
            converted_degrees = convertTemperature(ADC_raw_ntc);
        #else
            converted_degrees = __LL_ADC_CALC_TEMPERATURE(3300, ADC_raw_temp, LL_ADC_RESOLUTION_12B);
        #endif
#endif
#ifdef MCU_GDE23
            // converted_degrees = (1.43 - ADC_raw_temp * 3.3 / 4096) * 1000 / 4.3 + 25;
            converted_degrees = ((int32_t)(357.5581395348837f * (1 << 16)) - ADC_raw_temp * (int32_t)(0.18736373546511628f * (1 << 16))) >> 16;
            ADC_CTL1 |= ADC_CTL1_SWRCST; // software trigger the regular group
#endif
#ifdef ARTERY            
            adc_ordinary_software_trigger_enable(ADC1, TRUE);
    #ifdef USE_NTC
            converted_degrees = getNTCDegrees(ADC_raw_ntc);
    #else     
            converted_degrees = getConvertedDegrees(ADC_raw_temp);
    #endif
#endif
#ifdef NXP
            //Convert temperature data to actual temperature in degrees Celsius
            converted_degrees = computeTemperature(ADC_raw_temp[0], ADC_raw_temp[1]);
            //Start ADC conversion
            startADCConversion();
#endif
#ifdef WCH
            startADCConversion( );
            converted_degrees = getConvertedDegrees(ADC_raw_temp);
#endif
            degrees_celsius = converted_degrees;

            // Averaged-temperature thermal lockout (runs at the ~1kHz ADC rate). Seed on
            // the first pass so a hot boot is not masked by a cold-start average, then EMA.
            if (degrees_celsius_smoothed_scaled == 0) {
                degrees_celsius_smoothed_scaled = (int32_t)degrees_celsius << TEMP_FRAC_BITS;
            } else {
                degrees_celsius_smoothed_scaled += (((int32_t)degrees_celsius << TEMP_FRAC_BITS)
                    - degrees_celsius_smoothed_scaled) >> TEMP_EMA_SHIFT;
            }
            // Only when a real temperature limit is configured (70..140; out-of-range is
            // stored as 255 = disabled). Trip at limit+margin, clear at limit (hysteresis).
            if (eepromBuffer.limits.temperature >= 70 && eepromBuffer.limits.temperature <= 140) {
                int16_t temp_avg = (int16_t)(degrees_celsius_smoothed_scaled >> TEMP_FRAC_BITS);
                if (temp_avg > (int16_t)eepromBuffer.limits.temperature + THERMAL_LOCKOUT_MARGIN) {
                    thermal_lockout = 1;
                } else if (temp_avg <= (int16_t)eepromBuffer.limits.temperature) {
                    thermal_lockout = 0;
                }
            } else {
                thermal_lockout = 0;
            }
#ifdef NXP
            //MCXA has 16-bit ADC data
            battery_voltage = ((7 * battery_voltage) + ((ADC_raw_volts * 3300 / 65535 * VOLTAGE_DIVIDER) / 100)) / 8;
            smoothed_raw_current = getSmoothedCurrent();
            //Actual current is in 10mA, so 1 = 10mA
            actual_current = (((smoothed_raw_current * 3300 / 65535) - CURRENT_OFFSET) * 100) / (MILLIVOLT_PER_AMP);
#else
            battery_voltage = ((7 * battery_voltage) + ((ADC_raw_volts * 3300 / 4095 * VOLTAGE_DIVIDER) / 100)) >> 3;
            smoothed_raw_current = getSmoothedCurrent();
            actual_current = ((smoothed_raw_current * 3300 / 41) - (CURRENT_OFFSET * 100)) / (MILLIVOLT_PER_AMP);
#endif
            if (actual_current < 0) {
                actual_current = 0;
            }
            if (eepromBuffer.low_voltage_cut_off == 1) {  
                if (battery_voltage < (cell_count * low_cell_volt_cutoff)) {
                  low_voltage_count++;
                } else {
                  if(!LOW_VOLTAGE_CUTOFF){  // if set low cutoff has happened, require power cycle to reset
                    low_voltage_count = 0;
                  }
                }
            }
            if (eepromBuffer.low_voltage_cut_off == 2 ){   // absolute cut off
              if (battery_voltage <  (eepromBuffer.absolute_voltage_cutoff * 50)) {
                low_voltage_count++;    
                } else {
                  if(!LOW_VOLTAGE_CUTOFF){
                    low_voltage_count = 0;
                  }
                }
            }
            if (low_voltage_count > (10000 - (stepper_sine * 9900))) {      // 10 second wait before cut-off for low voltage
              LOW_VOLTAGE_CUTOFF = 1;
              input = 0;
              allOff();
              maskPhaseInterrupts();
              running = 0;
              zero_input_count = 0;
              armed = 0;
             }
           
            PROCESS_ADC_FLAG = 0;
#ifdef USE_ADC_INPUT
            if (ADC_raw_input < 10) {
                zero_input_count++;
            } else {
                zero_input_count = 0;
            }
#endif
        }
#ifdef USE_ADC_INPUT
        signaltimeout = 0;
        ADC_smoothed_input = (((10 * ADC_smoothed_input) + ADC_raw_input) / 11);
        newinput = ADC_smoothed_input / 2;
        if (newinput > 2000) {
            newinput = 2000;
        }
        input_ready = 1;
#endif
        stuckcounter = 0;
        if (stepper_sine == 0) {

            e_rpm = running * (600000 / e_com_time); // in tens of rpm
            k_erpm = e_rpm / 10; // ecom time is time for one electrical revolution in microseconds

            if (low_rpm_throttle_limit) { // some hardware doesn't need this, its on
                                          // by default to keep hardware / motors
                                          // protected but can slow down the response
                                          // in the very low end a little.
                duty_cycle_maximum = map(k_erpm, low_rpm_level, high_rpm_level, throttle_max_at_low_rpm,
                    throttle_max_at_high_rpm); // for more performance lower the
                                               // high_rpm_level, set to a
                                               // consvervative number in source.
            }else{
							duty_cycle_maximum = 2000;
						}

            // Sensorless current safeguard: do not let an unconfirmed (possibly
            // false-high) RPM estimate raise the duty cap. Until enough consecutive
            // zero-crossings prove the motor is really spinning, hold the cap at the
            // fixed STARTUP_DUTY_CAP (15% nominal, <=60A). A stall or desync drops
            // zero_crosses, which instantly re-clamps duty and blocks the high-duty
            // current spike into a stalled (near-short) motor - the sub-100ms transient
            // the BMS cannot catch.
            if (eepromBuffer.stuck_rotor_protection && zero_crosses < RPM_CONFIRM_ZERO_CROSSES
                    && duty_cycle_maximum > STARTUP_DUTY_CAP) {
                duty_cycle_maximum = STARTUP_DUTY_CAP;
            }

            // Recompute the slow-spin CI threshold every tick so it scales with
            // current throttle, battery voltage, Kv and pole count.
            // Free-spin speed scales with the voltage ACTUALLY applied to the motor,
            // = (duty/2000) * Vbus - so this must reference the actual applied
            // duty_cycle, not the commanded input. Referencing commanded input is
            // wrong under load: once the cap below has already clamped duty down,
            // a rising commanded input keeps shrinking ci_free with no matching rise
            // in real RPM, so the perceived slip grows without bound and the cap
            // chases the floor as throttle keeps increasing, instead of settling.
            // Referencing the actual applied duty makes the cap self-consistent: it
            // only keeps tightening if the motor is underperforming for the duty it
            // is actually receiving right now, so a genuinely loaded-but-spinning
            // prop settles at a duty/RPM plateau instead of decaying toward the floor.
            // A true stall (RPM ~0 regardless of duty) still collapses to
            // bemf_cap_floor either way, so the stall-protection floor is unchanged.
            // Derivation: ci_free_spin = 20M*100*2000 / (Kv * Vbat100 * duty * P)
            //             threshold = STALL_SPEED_FRACTION * ci_free_spin
            // where Vbat100 = battery_voltage (units of 0.01 V, i.e. centivolts),
            // P = pole_pairs, and duty is on a 0..2000 scale (same scale as duty_cycle).
            // Constant = 20M*100*2000 = 4,000,000,000,000.
            if (eepromBuffer.stuck_rotor_protection && input >= 47 && battery_voltage > 0) {
                uint8_t pole_pairs = eepromBuffer.motor_poles >> 1;
                if (pole_pairs == 0) pole_pairs = 1;
                uint32_t duty_ref = duty_cycle;
                if (duty_ref < 1) duty_ref = 1; // guard against divide-by-zero
                uint32_t ci = (uint32_t)((uint64_t)STALL_SPEED_FRACTION * 4000000000000ULL /
                    ((uint64_t)motor_kv * battery_voltage * duty_ref * pole_pairs));
                stall_ci_threshold = (ci > 45000) ? 45000 : ci;
            }

            // Back-EMF current limiter: caps duty_cycle_maximum so estimated motor
            // current stays within the ESC rating regardless of BMS state.
            // Derivation: I = Vbus*D*(1 - speed_fraction)/R <= I_max
            //   => D_max = I_max*R/(Vbus*(1-speed_fraction))
            //            = bemf_cap_floor * ci / (ci - ci_free)
            // where ci_free = stall_ci_threshold/STALL_SPEED_FRACTION is the
            // theoretical free-spin CI at current throttle/voltage/Kv.
            // At stall (ci >> ci_free): D_max = bemf_cap_floor (10%).
            // At free-spin (ci -> ci_free): D_max -> inf (no restriction needed).
            // Between those extremes the cap scales so current is always <= 40A.
            // Raw back-EMF ceiling published to the tenKhz smoothing filter. Default to
            // "no limit" each pass; the binding branch below sets it to the real ceiling.
            bemf_cap_raw = 2000;
            if (eepromBuffer.stuck_rotor_protection && running && stall_ci_threshold > 0
                    && zero_crosses > RPM_CONFIRM_ZERO_CROSSES) {
                uint32_t ci_free = stall_ci_threshold / STALL_SPEED_FRACTION;
                // Gap between commanded duty and its EMA. >0 => accelerating (boost the
                // cap), <0 => decelerating (suppress the implausible-CI cutoff).
                int32_t cmd_duty_gap = (int32_t)commanded_duty_raw
                    - (commanded_duty_filtered_scaled >> CMD_DUTY_FRAC_BITS);
                if (commutation_interval > ci_free) {
                    // Transient acceleration boost. The cap normally holds current at
                    // bemf_cap_floor*Vbus/R (~40A) regardless of speed; raising the
                    // floor by the (decaying) accel gap raises that current limit, up
                    // to the MAX_ACCEL_BOOST burst ceiling (~100A). Because the gap
                    // decays with the ~26ms EMA, a jammed motor (which never speeds up,
                    // so the command stays above the EMA only until it catches up)
                    // falls back to the 40A floor within a few tens of ms.
                    uint32_t accel_floor = bemf_cap_floor;
                    if (cmd_duty_gap > 0) {
                        accel_floor += (cmd_duty_gap > MAX_ACCEL_BOOST)
                            ? MAX_ACCEL_BOOST : (uint32_t)cmd_duty_gap;
                    }
                    uint32_t bemf_duty_max = accel_floor
                        * commutation_interval / (commutation_interval - ci_free);
                    if (bemf_duty_max < (uint32_t)duty_cycle_maximum) {
                        duty_cycle_maximum = (uint16_t)bemf_duty_max;
                    }
                    // Publish the raw ceiling for the tenKhz opening-smoothing filter.
                    bemf_cap_raw = (bemf_duty_max < 2000) ? (uint16_t)bemf_duty_max : 2000;
                } else if (commutation_interval < ((ci_free << 1) / 3)
                        && duty_cycle > bemf_cap_floor
                        && cmd_duty_gap > -DECEL_SUPPRESS_DEADBAND) {
                    // ci_free is computed from the RATED Kv, but a real motor at no
                    // load genuinely spins at ~free-spin speed, and actual Kv often
                    // exceeds the nameplate - so commutation_interval legitimately
                    // sitting at or just below ci_free is normal, not a fault. Only a
                    // reading of more than 1.5x free-spin speed (ci < ci_free/1.5,
                    // i.e. 2*ci_free/3) is physically implausible regardless of Kv
                    // tolerance, and is the signature of spurious zero-crossings (static
                    // back-EMF in polling mode, or PWM noise past the comparator
                    // blanking window) collapsing commutation_interval while the rotor
                    // is actually stalled. Cut power immediately rather than waiting on
                    // the desync detector (which can lag 1-2 revolutions). In the
                    // (2*ci_free/3)..ci_free band the motor is at near-free-spin where
                    // current is naturally low, so no cap is applied and no cutoff is
                    // needed.
                    // Also gated on duty_cycle > bemf_cap_floor: at or below the ~10%
                    // current floor a fully stalled rotor only draws the safe design
                    // current (~40A), so the cutoff is unnecessary there. Skipping it
                    // avoids nuisance 1s timeouts when passing slowly through the
                    // zero-throttle crossover (small positive <-> small negative thrust).
                    // And gated on cmd_duty_gap > -DECEL_SUPPRESS_DEADBAND: a freshly
                    // commanded deceleration leaves the motor legitimately faster than
                    // the new (lower) commanded free-spin, which reads as ci < ci_free
                    // but is expected coasting/regen, not a spurious-ZC stall. During
                    // decel the motor is not driven hard forward, so there is no forward
                    // overcurrent to protect against and suppressing the cutoff is safe.
                    allOff();
                    maskPhaseInterrupts();
                    duty_cycle_setpoint = 0;
                    running = 0;
                    old_routine = 1;
                    zero_crosses = 0;
                    stall_cooldown = STALL_RECOVERY_TICKS;
                }
            }

            if (degrees_celsius > eepromBuffer.limits.temperature) {
              duty_cycle_maximum = map(degrees_celsius, eepromBuffer.limits.temperature - 10, eepromBuffer.limits.temperature + 10,
                throttle_max_at_high_rpm / 2, 1);
            }
            if (zero_crosses < 100 && commutation_interval > 500) {
              filter_level = 12;
            } else {
              filter_level = map(average_interval, 100, 500, 3, 12);
            }
            if (commutation_interval < 50) {
              filter_level = 2;
            }

            if (eepromBuffer.auto_advance) {
              auto_advance_level = map(duty_cycle, 100, 2000, 13, 23);
            }

            /**************** old routine*********************/
#ifdef CUSTOM_RAMP
            if (old_routine && running) {
                maskPhaseInterrupts();
                getBemfState();
                if (!zcfound) {
                    if (rising) {
                        if (bemfcounter > min_bemf_counts_up) {
                            zcfound = 1;
                            zcfoundroutine();
                        }
                    } else {
                        if (bemfcounter > min_bemf_counts_down) {
                            zcfound = 1;
                            zcfoundroutine();
                        }
                    }
                }
            }
#endif
            // Fast abrupt-stall detection (spin-then-sudden-halt). INTERVAL_TIMER_COUNT
            // is the time since the last zero-crossing; on a synced motor it stays
            // below commutation_interval. If it overshoots by STALL_OVERDUE_FACTOR x,
            // a crossing is overdue - the rotor was spinning and suddenly jammed. Kill
            // output now (in well under 1ms at speed, versus ~22ms for the absolute
            // timeout below) to stop the high-duty current dump, then hand off to the
            // stall cooldown for the 1s-off-then-retry cycle. Gated on confirmed sync
            // so it never interferes with startup, where long intervals are normal.
            // Also gated on duty_cycle > bemf_cap_floor: below the ~10% current floor a
            // stalled rotor is current-safe (~40A), so the cutoff is unnecessary there.
            //
            // The INTERVAL_TIMER_COUNT > stall_ci_threshold term is what separates a real
            // jam from a hard deceleration. commutation_interval is a heavily-lagging
            // average, so during fast decel the current interval can exceed
            // 3x commutation_interval even though the motor is fine, just slowing - the
            // relative test alone false-trips. stall_ci_threshold is the interval at the
            // 25%-of-free-spin stall line for the CURRENT throttle: when throttle is
            // dropped quickly it jumps up immediately (lower commanded free-spin) while
            // the motor's real interval lags below it, so a decel does not trip. A true
            // stall keeps throttle high, so the threshold stays small and a jammed rotor
            // crosses it within a fraction of a ms - fast cutoff preserved.
            if (eepromBuffer.stuck_rotor_protection && running == 1
                    && zero_crosses > RPM_CONFIRM_ZERO_CROSSES
                    && duty_cycle > bemf_cap_floor
                    && INTERVAL_TIMER_COUNT > stall_ci_threshold
                    && INTERVAL_TIMER_COUNT > (commutation_interval * STALL_OVERDUE_FACTOR)) {
                allOff();
                maskPhaseInterrupts();
                duty_cycle_setpoint = 0;
                zero_crosses = 0;
                old_routine = 1;
                stall_cooldown = STALL_RECOVERY_TICKS;
            }
            if (INTERVAL_TIMER_COUNT > 45000) {
              zero_throttle_brake_active = 0;   // reset zero throttle brake on back emf timeout (rotation stop)
              if (running == 1) {
                bemf_timeout_happened++;

                temp_comp_pwm = eepromBuffer.comp_pwm;
                maskPhaseInterrupts();
                old_routine = 1;
                if (input < 48) {
                    running = 0;
                    commutation_interval = 5000;
                }
                zero_crosses = 0;
                zcfoundroutine();
              }
            }
        } else { // stepper sine

#ifdef GIMBAL_MODE
            step_delay = 300;
            maskPhaseInterrupts();
            allpwm();
            if (newinput > 1000) {
                desired_angle = map(newinput, 1000, 2000, 180, 360);
            } else {
                desired_angle = map(newinput, 0, 1000, 0, 180);
            }
            if (current_angle > desired_angle) {
                forward = 1;
                advanceincrement();
                delayMicros(step_delay);
                current_angle--;
            }
            if (current_angle < desired_angle) {
                forward = 0;
                advanceincrement();
                delayMicros(step_delay);
                current_angle++;
            }
#else

            if (input > 48 && armed) {
                if (one_khz_loop_counter > PID_LOOP_DIVIDER) { // loop is no longer paced by the step delay, keep adc at 1khz
                    one_khz_loop_counter = 0;
                    PROCESS_ADC_FLAG = 1;
                }
                if (input < 137) { // sine wave stepper
                    if (do_once_sinemode) {
                        // a cancelled changeover leaves the sine timer running, stop it so it restarts below
                        stopSineTimer();
                        // disable commutation interrupt in case set
                        DISABLE_COM_TIMER_INT();
                        maskPhaseInterrupts();
                        // drop any demag watchdog or coasting state from six step, a coasting
                        // state would make the changeover commutate() skip comStep()
                        demag_watch = 0;
                        demag_state = DEMAG_NONE;
                        SET_DUTY_CYCLE_ALL(0);
                        allpwm();
                        do_once_sinemode = 0;
                    }
                    step_delay = map(input, 48, 120, 7000 / eepromBuffer.motor_poles, 810 / eepromBuffer.motor_poles);
                    sine_step_ticks = step_delay * COM_TIMER_TICKS_PER_US; // the interrupt applies it from the next step
                    sine_changeover_request = 0;
                    if (!sine_timer_active) {
                        startSineTimer();
                    }
                    e_rpm = 600 / step_delay; // in hundreds so 33 e_rpm is 3300 actual erpm
                    e_com_time = step_delay * 360;
                } else {
                    do_once_sinemode = 1;
                    if (input > 200) {
                        stopSineTimer();
                        phase_A_position = 0;
                    } else {
                        // keep stepping at the last speed until phase A reaches 0
                        sine_changeover_request = 1;
                        if (!sine_timer_active && phase_A_position != 0) {
                            startSineTimer();
                        }
                    }
                    if (!sine_timer_active && phase_A_position == 0) {
                        sine_changeover_request = 0;
                        stepper_sine = 0;
                        running = 1;
                        old_routine = 1;
                        commutation_interval = 9000;
                        average_interval = 9000;
                        last_average_interval = average_interval;
                        SET_INTERVAL_TIMER_COUNT(9000);
                        zero_crosses = 20;
                        prop_brake_active = 0;
                        demag_watch = 0;
                        demag_state = DEMAG_NONE; // commutate() must energize the changeover step
                        step = changeover_step;
                        if (eepromBuffer.stall_protection) {
                            last_duty_cycle = stall_protect_minimum_duty;
                        }
                        commutate();
                        generatePwmTimerEvent();
                    }
                }

            } else {
                stopSineTimer();
                sine_changeover_request = 0;
                running = 0;
                do_once_sinemode = 1;
                if (eepromBuffer.brake_on_stop == 1) {
#ifndef PWM_ENABLE_BRIDGE
                    prop_brake_duty_cycle =  eepromBuffer.drag_brake_strength * 200;
                    adjusted_duty_cycle =  tim1_arr - ((prop_brake_duty_cycle * tim1_arr) / 2000);
                    if(adjusted_duty_cycle < 100){
                      fullBrake();
                    }else{
                      proportionalBrake();
                      SET_DUTY_CYCLE_ALL(adjusted_duty_cycle);
                      prop_brake_active = 1;
                    } 
#else
                    // todo add braking for PWM /enable style bridges.
#endif
                } else if (eepromBuffer.brake_on_stop == 2){
                  comStep(2);
                  SET_DUTY_CYCLE_ALL(DEAD_TIME + ((eepromBuffer.active_brake_power * tim1_arr) / 2000)* 10);
                }else{
                   SET_DUTY_CYCLE_ALL(0);
                   allOff();
                }
                e_rpm = 0;
            }

#endif // gimbal mode
        } // stepper/sine mode end

#ifdef BRUSHED_MODE
        runBrushedLoop();
#endif
#if DRONECAN_SUPPORT
	DroneCAN_update();
#endif
    }
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t* file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line
       number, tex: printf("Wrong parameters value: file %s on line %d\r\n", file,
       line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
