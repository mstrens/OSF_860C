
/*
 * current_protection.h
 *
 * All the limits and settings that concern the currents.
 * Values below are given for CPROT_TEST_SCALE_PERCENT = 100 (update them if it changes).
 * Units: phase = 12 bits ADC counts (25 counts per A, compared as |I|^2); battery "steps" = 0.16 A; "15b" = steps x 32.
 *
 * +------------+---------+----------------------------------+------------------------------------------------------+----------------+----------+---------+------+------+
 * | Priority   | Type    | Field used                       | Compared to (value)                                  | Delay          | Done in  | Freq    | Code | Note |
 * +------------+---------+----------------------------------+------------------------------------------------------+----------------+----------+---------+------+------+
 * | regulation | phase   | ui32_Imag2_reg                   | > ui32_imag2_regul_max = CURRENT_REG2 (1000^2, 40 A) | none           | systick  | 1 kHz   | -    |  1   |
 * | regulation | battery | ui8_adc_battery_current_filtered | > ui8_controller_adc_battery_current_target (var.)   | none           | systick  | 1 kHz   | -    |  2   |
 * +------------+---------+----------------------------------+------------------------------------------------------+----------------+----------+---------+------+------+
 * | soft       | phase   | ui32_Imag2_filt                  | > CURRENT_RMS_WARN2 (1300^2, 52 A)                   | > 100 ms       | systick  | 1 kHz   | 135  |  3   |
 * | soft       | battery | ui8_adc_battery_current_filtered | x 32 > ui16_idc_slow_warn_15b (max 150 st., 24 A)    | > 100 ms       | systick  | 1 kHz   | 136  |  4   |
 * +------------+---------+----------------------------------+------------------------------------------------------+----------------+----------+---------+------+------+
 * | fatal      | battery | ui8_adc_battery_current_filtered | > ui8_adc_battery_overcurrent (max 183 st., 29.3 A)  | >= 8 x 25 ms   | ebike    | 40 Hz   | 132  |  5   |
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_TRIP2 (1600^2, 64 A)                  | counter = 3    | ISR1     | ~19 kHz | 130  |  6   |
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_CRITICAL2 (1850^2, 74 A)              | none           | ISR1     | ~19 kHz | 133  |  7   |
 * | fatal      | battery | ui32_adc_battery_current_15b     | > IDC_FAST_TRIP (10400, 52 A)                        | none           | ISR1     | ~19 kHz | 131  |  7   |
 * | fatal      | battery | VADC conversion result           | > CPROT_COMPARATOR_COUNTS (1625, 65 A)               | none           | ISR VADC | event   | 129  |  8   |
 * +------------+---------+----------------------------------+------------------------------------------------------+----------------+----------+---------+------+------+
 *
 * Notes
 *  1. Duty ramp down, at least 1 duty unit per ms. Filter of 32 PWM periods (about 1.7 ms). Limits the motor current.
 *  2. Duty ramp down; ramp up only when the current is below the target. The target never exceeds min(battery max of the display,
 *     power of the mode / Vbat, hardware max = 78 steps, 12.5 A). Only the regulation depends on the mode.
 *  3. Filter of 256 PWM periods (about 13 ms). Action of the soft protections: duty reduced by about 1/64 per ms while the cause
 *     lasts, no ramp up during RAMP_UP_DELAY_TICKS (2000 ms), overcurrent flag on the display during this time.
 *  4. Threshold = max(115 % of the battery max of the display, battery max + 2 A). Same action as note 3.
 *  5. Threshold = max(140 % of the battery max of the display, battery max + 5 A). The delay is longer if the display asks for it.
 *  6. Counter: +1 above the threshold, -1 below. Not active during PROTECTION_START_DELAY_MS (200 ms) after reset.
 *  7. First sample above the threshold. Not active during PROTECTION_START_DELAY_MS (200 ms) after reset.
 *  8. Hardware comparison, last resort (the threshold must be set in adc.c).
 *
 * Fatal = PWM stopped until the power is switched off. Soft = recovers by itself.
 * Display: ERROR_BATTERY_OVERCURRENT (tx byte 19) for soft and fatal + the code in tx byte 18 (latched until power off,
 * write 0 with ucProbe to clear it). A soft code never replaces a fatal one.
 * Not implemented: CPROT_SOFT_REG_FAIL (137), battery current above 150 % of the regulation current during 1000 ms.
 *
 *
 * Here the values with another CPROT_TEST_SCALE_PERCENT
 * Values below are given for CPROT_TEST_SCALE_PERCENT = 60 (update them if it changes).
 * Units: phase = 12 bits ADC counts (25 counts per A, compared as |I|^2); battery "steps" = 0.16 A; "15b" = steps x 32.
 *
 * +------------+---------+----------------------------------+-----------------------------------------------------+----------------+----------+---------+------+------+
 * | Priority   | Type    | Field used                       | Compared to (value)                                 | Delay          | Done in  | Freq    | Code | Note |
 * +------------+---------+----------------------------------+-----------------------------------------------------+----------------+----------+---------+------+------+
 * | regulation | phase   | ui32_Imag2_reg                   | > ui32_imag2_regul_max = CURRENT_REG2 (600^2, 24 A) | none           | systick  | 1 kHz   | -    |  1   |
 * | regulation | battery | ui8_adc_battery_current_filtered | > ui8_controller_adc_battery_current_target (var.)  | none           | systick  | 1 kHz   | -    |  2   |
 * +------------+---------+----------------------------------+-----------------------------------------------------+----------------+----------+---------+------+------+
 * | soft       | phase   | ui32_Imag2_filt                  | > CURRENT_RMS_WARN2 (780^2, 31.2 A)                 | > 100 ms       | systick  | 1 kHz   | 135  |  3   |
 * | soft       | battery | ui8_adc_battery_current_filtered | x 32 > ui16_idc_slow_warn_15b (max 91 st., 14.6 A)  | > 100 ms       | systick  | 1 kHz   | 136  |  4   |
 * +------------+---------+----------------------------------+-----------------------------------------------------+----------------+----------+---------+------+------+
 * | fatal      | battery | ui8_adc_battery_current_filtered | > ui8_adc_battery_overcurrent (max 109 st., 17.4 A) | >= 8 x 25 ms   | ebike    | 40 Hz   | 132  |  5   |
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_TRIP2 (960^2, 38.4 A)                | counter = 3    | ISR1     | ~19 kHz | 130  |  6   |
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_CRITICAL2 (1110^2, 44.4 A)           | none           | ISR1     | ~19 kHz | 133  |  7   |
 * | fatal      | battery | ui32_adc_battery_current_15b     | > IDC_FAST_TRIP (6240, 31.2 A)                      | none           | ISR1     | ~19 kHz | 131  |  7   |
 * | fatal      | battery | VADC conversion result           | > CPROT_COMPARATOR_COUNTS (975, 39 A)               | none           | ISR VADC | event   | 129  |  8   |
 * +------------+---------+----------------------------------+-----------------------------------------------------+----------------+----------+---------+------+------+
 *
 */



/*
 * current_protection.h
 *
 * All the limits and settings that concern the currents are grouped here.
 *
 * Three families (this is the whole logic):
 *   1. HARDWARE limits of the controller / motor : fixed by #define, never depend on what the display sends.
 *   2. LIMIT OF THE BATTERY given by the user (ui8_battery_current_max, configuration frame byte 7, already limited by the hardware):
 *      used to derive the battery protections, whatever the mode (street / off-road).
 *   3. REGULATION : min(battery current max, power of the selected mode / Vbat) (power sent every 100 ms, ui8_target_battery_max_power_div25).
 *      Only this one depends on the mode. It never feeds a protection.
 *
 * Levels (each one is above the previous one):
 *   regulation (duty control)  <  soft protection (duty reduced, recovers by itself)  <  fatal protection (PWM stopped, power off needed)
 *
 *   battery :  regulation I_reg  <  soft = 115 % of the battery max during 100 ms  <  fatal filtered = 140 % during >= 200 ms
 *              <  fatal instantaneous (ISR)  <  hardware comparator
 *   phase   :  regulation = hardware nominal (measured with Iu, Iv, Iw)  <  soft = nominal x 1.3 during 100 ms
 *              <  fatal persistent = nominal x 1.6  <  fatal critical = nominal x 1.85 (below the ADC full scale)
 *
 * Time: the soft and fatal protections only protect against failures and the electronics (100 ms .. 0.5 s).
 * The sustained current (heating of the motor) is limited by the regulation level, which must be a level that the motor can stand.
 *
 * Summary of the delays (PWM period = about 53 us at 19 kHz; systick = 1 ms; ebike_app control = 25 ms):
 *   regulation, phase |I|               : |I|^2 filtered over 32 PWM periods (about 1.7 ms) above CURRENT_REG2 (systick) -> ramp down, at least 1 duty unit per ms
 *   fatal, critical phase |I|           : first sample above CURRENT_PEAK_CRITICAL2 (ISR1, every PWM period) -> PWM stopped at once, code 133 (no peak protection during the first 200 ms after reset)
 *   fatal, persistent phase |I|         : counter (+1 above CURRENT_PEAK_TRIP2, -1 below) reaches CURRENT_PEAK_PERSIST_CYCLES (ISR1) -> PWM stopped, code 130
 *   fatal, instantaneous battery current: first sample above IDC_FAST_TRIP (ISR1, every PWM period) -> PWM stopped at once, code 131 (not during the first 200 ms after reset)
 *   fatal, hardware comparator          : battery current conversion above CPROT_COMPARATOR_COUNTS (VADC interrupt)  -> PWM stopped at once
 *   soft, phase |I|                     : |I|^2 filtered by an IIR of 256 PWM periods (about 13 ms), then above CURRENT_RMS_WARN2 during 100 ms (systick)
 *   soft, battery current               : filtered battery current above the soft threshold during 100 ms (systick)
 *   after a soft detection              : duty reduced by about 1/64 per ms while the cause lasts; no duty ramp up during 2000 ms (RAMP_UP_DELAY_TICKS);
 *                                         the overcurrent flag stays on the display during these 2000 ms
 *   fatal, filtered battery current     : above the fatal threshold during at least 8 x 25 ms = 200 ms (ebike_app)
 *   optional, regulation failure        : NOT IMPLEMENTED (battery current above 150 % of the regulation current during 1000 ms, soft)
 *   display code (byte 18)              : latched until the power is switched off (write 0 with ucProbe to clear it)
 *
 * Display: ERROR_BATTERY_OVERCURRENT (tx byte 19) for all of them + a code in tx byte 18 (see below). E04 motor blocked is not concerned.
 */
#ifndef CURRENT_PROTECTION_H_
#define CURRENT_PROTECTION_H_

#include <stdint.h>
#include <stdbool.h>

/* =====================================================================================================
 * 0. Conversion constants
 * ===================================================================================================== */
// battery current: 1 step of the 10 bits ADC = 0.16 A = 4 counts of the 12 bits ADC = 32 units of the 15 bits value (checked with a multimeter)
#define CPROT_BATT_A_PER_STEP10_X100      16       // 0.16 A
// phase current: |I| (alpha, beta) in 12 bits counts. Deduced from the power balance of the tests (Idc = 0.75 x m x I x cos(lead), m = 1.1 x duty):
//   best estimate 27 counts per A (0.037 A per count), range 25 .. 29 counts per A (0.034 .. 0.040 A per count).
// The value used here is the HIGH end of the range (0.040 A per count = 25 counts per A, the same gain as the battery channel): a limit given in amperes
// is then converted into the lowest number of counts, so that the real current at the limit is never above the limit. All the phase limits are given in amperes.
#define CPROT_PHASE_A_PER_COUNT_X1000     40

/* =====================================================================================================
 * 1. HARDWARE limits (controller / motor) - taken from the original firmware of the manufacturer (to confirm with the datasheets)
 *    Values in tenths of ampere (integers, so that they can be tested by the preprocessor).
 * ===================================================================================================== */
// First tests: reduce ALL the hardware limits (and the thresholds derived from them) with this percentage (60 = 12.6 A battery, 24 A phase). Normal use: 100.
#ifndef CPROT_TEST_SCALE_PERCENT
#define CPROT_TEST_SCALE_PERCENT          60       // FIRST TESTS: 60 %. Set 100 for the normal use.
#endif

#define CPROT_HW_BATT_CURRENT_MAX_FULL_X10  210    // 21.0 A (the original firmware limits to 21 or 23 A)
#define CPROT_HW_PHASE_NOMINAL_FULL_X10     400    // 40.0 A peak : phase current limit of the original firmware (regulation level)
#define CPROT_HW_BATT_CURRENT_MAX_X10     (CPROT_HW_BATT_CURRENT_MAX_FULL_X10 * CPROT_TEST_SCALE_PERCENT / 100)   // every value coming from the display is limited to this one
#define CPROT_HW_PHASE_NOMINAL_X10        (CPROT_HW_PHASE_NOMINAL_FULL_X10 * CPROT_TEST_SCALE_PERCENT / 100)
#define CPROT_HW_POWER_MAX_DIV25          48       // 1200 W : max power that the display can ask (was MAX_SAFE_POWER_DIV25 in ebike_app.c)

#define CPROT_PHASE_SOFT_PERCENT          130      // soft : filtered |I| above 130 % of the nominal during CPROT_SOFT_PERSIST_MS (100 ms)
#define CPROT_PHASE_PEAK_PERCENT          160      // fatal : |I| above 160 % of the nominal, confirmed by the persistence counter
#define CPROT_PHASE_CRITICAL_PERCENT      185      // fatal : first sample above 185 % of the nominal
#define CURRENT_PEAK_PERSIST_CYCLES       3U       // PWM periods

#define CPROT_HW_BATT_FAST_PERCENT_OF_PHASE 130    // fatal : instantaneous battery current (first sample, about 53 us) above 130 % of the phase nominal (the sample can be close to the phase current at low duty)
#define CPROT_COMPARATOR_PERCENT          125      // hardware comparator (VADC) at 125 % of the instantaneous trip: last resort, independent of the firmware flow

/* ---- derived (do not edit) ---- */
// battery, 10 bits ADC steps
#define CPROT_HW_BATT_CURRENT_MAX_STEPS   ((CPROT_HW_BATT_CURRENT_MAX_X10 * 10UL) / CPROT_BATT_A_PER_STEP10_X100)   // 21 A -> 131
// phase, 12 bits counts
#define CPROT_PHASE_NOMINAL_COUNTS        ((CPROT_HW_PHASE_NOMINAL_X10 * 100UL) / CPROT_PHASE_A_PER_COUNT_X1000)   // 40 A -> 1000
#define CPROT_PHASE_SOFT_COUNTS           (CPROT_PHASE_NOMINAL_COUNTS * CPROT_PHASE_SOFT_PERCENT / 100UL)          // -> 1300
#define CPROT_PHASE_PEAK_COUNTS           (CPROT_PHASE_NOMINAL_COUNTS * CPROT_PHASE_PEAK_PERCENT / 100UL)          // -> 1600
#define CPROT_PHASE_CRITICAL_COUNTS       (CPROT_PHASE_NOMINAL_COUNTS * CPROT_PHASE_CRITICAL_PERCENT / 100UL)      // -> 1850
#if (CPROT_PHASE_CRITICAL_COUNTS >= 1900) || (CPROT_PHASE_PEAK_COUNTS >= CPROT_PHASE_CRITICAL_COUNTS)
#error "phase trips: peak must be below critical, and critical must stay below the ADC full scale (+/-2047)"
#endif
// names already used by the code (current_protection.h replaces the definitions of main.h and systick.h)
#define CURRENT_PEAK_TRIP_COUNTS          (CPROT_PHASE_PEAK_COUNTS)
#define CURRENT_PEAK_TRIP2                ((uint32_t)CPROT_PHASE_PEAK_COUNTS * (uint32_t)CPROT_PHASE_PEAK_COUNTS)    // |I|^2 compared in the ISR
#define CURRENT_PEAK_CRITICAL2            ((uint32_t)CPROT_PHASE_CRITICAL_COUNTS * (uint32_t)CPROT_PHASE_CRITICAL_COUNTS) 
#define CURRENT_RMS_WARN2                 ((uint32_t)CPROT_PHASE_SOFT_COUNTS * (uint32_t)CPROT_PHASE_SOFT_COUNTS)    // filtered |I|^2 compared in systick
// regulation of the phase current (systick): filtered |I|^2 measured with Iu, Iv, Iw, limited to the hardware nominal whatever the mode
#define CURRENT_REG2                      ((uint32_t)CPROT_PHASE_NOMINAL_COUNTS * (uint32_t)CPROT_PHASE_NOMINAL_COUNTS)
#define PHASE_REG_ALPHA                   5        // IIR of |I|^2 used by the regulation: 32 PWM periods = about 1.7 ms
#define ADC_10_BIT_BATTERY_CURRENT_MAX       (CPROT_HW_BATT_CURRENT_MAX_STEPS)   // hardware limit only. The bench limit is ui8_battery_current_target_testing (no more edit of this file)
// battery instantaneous (15 bits value = 10 bits steps << 5) and comparator (12 bits counts)
#define CPROT_HW_BATT_FAST_TRIP_X10       (CPROT_HW_PHASE_NOMINAL_X10 * CPROT_HW_BATT_FAST_PERCENT_OF_PHASE / 100)   // 40 A -> 52 A
#define IDC_FAST_TRIP                     ((uint16_t)(((CPROT_HW_BATT_FAST_TRIP_X10 * 10UL) / CPROT_BATT_A_PER_STEP10_X100) << 5))                 // 52 A -> 10400
#define CPROT_COMPARATOR_COUNTS           (((CPROT_HW_BATT_FAST_TRIP_X10 * 10UL) / CPROT_BATT_A_PER_STEP10_X100) * 4UL * CPROT_COMPARATOR_PERCENT / 100UL)  // -> 1625 (adc.c must use it)
#if (CPROT_COMPARATOR_COUNTS >= 4000)
#error "the comparator threshold is outside the 12 bits range"
#endif

/* =====================================================================================================
 * 2. Limits derived from the battery current given by the user (steps of 0.16 A), same for street and off-road
 *    cfg = ui8_battery_current_max converted in steps and limited to CPROT_HW_BATT_CURRENT_MAX_STEPS
 * ===================================================================================================== */
#define CPROT_BATT_SOFT_PERCENT           115      // soft: filtered battery current above this during CPROT_SOFT_PERSIST_MS (100 ms)
#define CPROT_BATT_SOFT_MIN_MARGIN_STEPS  13       //       but at least 2 A above cfg
#define CPROT_BATT_FATAL_PERCENT          140      // fatal: filtered battery current above this during CPROT_BATT_FATAL_MIN_DELAY_CYCLES (200 ms) (today cfg + 8 A, mode dependent)
#define CPROT_BATT_FATAL_MIN_MARGIN_STEPS 31       //       but at least 5 A above cfg
#define CPROT_BATT_FATAL_MIN_DELAY_CYCLES 8        // 8 x 25 ms = 200 ms minimum, whatever the display sends (it sends 2 = 50 ms by default)
#define CPROT_REG_FAIL_PERCENT            150      // optional soft: battery current above 150 % of the regulation current I_reg during CPROT_REG_FAIL_MS (control failure, mainly in street mode)
#define CPROT_REG_FAIL_MS                 1000     // ms

// constant expressions (initial values of the variables, before the first frame of the display)
#define CPROT_MAX2(a, b)                  (((a) > (b)) ? (a) : (b))
#define CPROT_MIN2(a, b)                  (((a) < (b)) ? (a) : (b))
#define CPROT_BATT_SOFT_STEPS_OF(c)       CPROT_MAX2(((c) * CPROT_BATT_SOFT_PERCENT / 100UL), ((c) + CPROT_BATT_SOFT_MIN_MARGIN_STEPS))
#define CPROT_BATT_FATAL_STEPS_OF(c)      CPROT_MIN2(CPROT_MAX2(((c) * CPROT_BATT_FATAL_PERCENT / 100UL), ((c) + CPROT_BATT_FATAL_MIN_MARGIN_STEPS)), (IDC_FAST_TRIP >> 5))
#define CPROT_IDC_SLOW_WARN_HW_15B        ((uint16_t)(CPROT_BATT_SOFT_STEPS_OF(CPROT_HW_BATT_CURRENT_MAX_STEPS) << 5))
#define CPROT_BATT_FATAL_HW_STEPS         ((uint8_t)CPROT_BATT_FATAL_STEPS_OF(CPROT_HW_BATT_CURRENT_MAX_STEPS))

static inline uint16_t cprot_min_u16(uint16_t a, uint16_t b) { return (a < b) ? a : b; }
static inline uint16_t cprot_max_u16(uint16_t a, uint16_t b) { return (a > b) ? a : b; }

// limit of the battery as given by the user, limited by the hardware
static inline uint16_t cprot_batt_cfg_steps(uint16_t cfg_steps) { return cprot_min_u16(cfg_steps, CPROT_HW_BATT_CURRENT_MAX_STEPS); }
// soft threshold (10 bits steps)
static inline uint16_t cprot_batt_soft_steps(uint16_t cfg_steps) {
	uint16_t c = cprot_batt_cfg_steps(cfg_steps);
	return cprot_max_u16((uint16_t)((uint32_t)c * CPROT_BATT_SOFT_PERCENT / 100U), (uint16_t)(c + CPROT_BATT_SOFT_MIN_MARGIN_STEPS));
}
// fatal filtered threshold (10 bits steps); never above the instantaneous trip
static inline uint16_t cprot_batt_fatal_steps(uint16_t cfg_steps) {
	uint16_t c = cprot_batt_cfg_steps(cfg_steps);
	uint16_t t = cprot_max_u16((uint16_t)((uint32_t)c * CPROT_BATT_FATAL_PERCENT / 100U), (uint16_t)(c + CPROT_BATT_FATAL_MIN_MARGIN_STEPS));
	return cprot_min_u16(t, (uint16_t)(IDC_FAST_TRIP >> 5));
}
// regulation (the only one that depends on the mode): min(cfg, power / Vbat), limited by the hardware. To be recomputed with the voltage (not only when the power changes)
static inline uint16_t cprot_batt_reg_steps(uint16_t cfg_steps, uint8_t power_div25, uint16_t vbat_x1000) {
	uint8_t  p = (power_div25 > CPROT_HW_POWER_MAX_DIV25) ? CPROT_HW_POWER_MAX_DIV25 : power_div25;
	uint32_t i_x100 = (vbat_x1000 > 0) ? ((uint32_t)p * 2500000UL) / vbat_x1000 : 0;       // current in A x 100
	uint16_t from_power = (uint16_t)cprot_min_u16((uint16_t)(i_x100 / CPROT_BATT_A_PER_STEP10_X100), 255);
	return cprot_min_u16(cprot_batt_cfg_steps(cfg_steps), from_power);
}

/* =====================================================================================================
 * 3. Times and other settings (were in main.h and systick.h)
 * ===================================================================================================== */
#define CPROT_SOFT_PERSIST_MS             100      // ms : a soft threshold must be exceeded this long (systick, 1 kHz). Added to the filter of |I|^2 (about 13 ms)
#define RAMP_UP_DELAY_TICKS               2000     // ms : no duty ramp up after a soft protection; the display flag stays on during this time
#define PROTECTION_START_DELAY_MS         (200)    // ms : no peak protection during this delay after reset (ADC conversions and bias are not available yet)
#define PHASE_RMS_ALPHA                   8        // IIR of |I|^2: alpha = 1/256 (256 PWM periods = about 13 ms)
//#define DISABLE_PHASE_CURRENT_PEAK_PROTECTION
//#define DISABLE_IDC_FAST_PROTECTION

/* =====================================================================================================
 * 4. Display: code of the last protection (ui8_tx_buffer[18], instead of the lead angle)
 *    Latched (stays after the protection ends, so that it can be read in the menus), replaced by the next one.
 *    A soft protection never replaces a fatal one. 129..143 can not be produced by the lead angle encoding (0..127 and 144..255).
 *    The display shows this byte x 1.4. E04 (motor blocked) is not concerned.
 *
 *    Who writes the code:
 *      fatal ones (ISR1, VADC interrupt, ebike_app.c): a direct write  ui8_current_protection_code = CPROT_FATAL_xxx  (one byte, atomic, replaces any code);
 *                                                      done only when the flag of the protection goes from 0 to 1, so it costs nothing in normal operation
 *      soft ones (systick.c only)                    : a small static function there: it does not replace a fatal code (test and write with the interrupts disabled)
 *
 *    Free codes are kept between the fatal ones and the soft ones, and after the soft ones, so that codes can be added without renumbering.
 * ===================================================================================================== */

 #define CPROT_NONE                        0
// fatal: PWM stopped until the power is switched off
#define CPROT_FATAL_COMPARATOR            129      // (displayed ~181) VADC comparator (motor.c)
#define CPROT_FATAL_PHASE_PEAK            130      // (~182) persistent peak of the phase current, above CURRENT_PEAK_TRIP2 (motor.c, ISR1)  
#define CPROT_FATAL_IDC_FAST              131      // (~183) instantaneous battery current (motor.c, ISR1)
#define CPROT_FATAL_BATT_OVERCURRENT      132      // (~185) filtered battery current (ebike_app.c)
#define CPROT_FATAL_PHASE_CRITICAL        133      // (~186) one sample of the phase current above CURRENT_PEAK_CRITICAL2 (motor.c, ISR1)
//                                        134      // reserved for a future fatal code
#define CPROT_FATAL_LAST                  134      // codes 129..134 are fatal (a soft code never replaces them)
// soft: duty limited, recovers by itself
#define CPROT_SOFT_PHASE_RMS              135      // (~189) filtered |I| of the phase (systick.c)
#define CPROT_SOFT_IDC_SLOW               136      // (~190) battery current (systick.c)
#define CPROT_SOFT_REG_FAIL               137      // (~192) optional: battery current far above the regulation current
//                                        138..143 // free

extern volatile uint8_t ui8_current_protection_code;   // latched code, 0 = none (defined in ebike_app.c, sent to the display)
extern volatile bool fault_comparator;                  // set by the VADC comparator interrupt (motor.c), never cleared (fatal)
uint8_t systick_current_limit_active(void);             // 1 while a soft protection limits the duty (systick.c)
extern volatile uint16_t ui16_idc_slow_warn_15b;        // soft threshold of the battery current (15 bits), computed in ebike_app.c from the battery limit of the display (systick.c)

#endif /* CURRENT_PROTECTION_H_ */
