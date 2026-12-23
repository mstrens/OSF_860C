
/*
 *+++++++++++++++++++++++++         current_protection.h          +++++++++++++++++++++++
 *
 * All the limits and settings that concern the currents.
 * Values below are given for CPROT_TEST_SCALE_PERCENT = 100 (update them if it changes).
 * Units: phase = 12 bits ADC counts (25 counts per A, compared as |I|^2); battery "steps" = 0.16 A; "15b" = steps x 32.
 *
 * +------------+---------+----------------------------------+------------------------------------------------------+-------------+---------+--------+-----+-----+------|
 * | Priority   | Type    | Field used                       | Compared to (value)                                  | Delay       | Field   |   Checked    |Code | Note |
 * |            |         |                                  |                                                      |             | calc. in|   in    Freq |     |      |
 * +------------+---------+----------------------------------+------------------------------------------------------+-------------+---------+--------------+-----+------|
 * | regulation | phase   | ui32_Imag2_reg                   | > ui32_imag2_regul_max = CURRENT_REG2 (40 A, note 9) | none        |   ISR1  | systick 1 kHz| -   |  1   |
 * | regulation | battery | ui8_adc_battery_current_filtered | > ui8_controller_adc_battery_current_target(21A var.)| none        |   ISR1  | systick 1 kHz| -   |  2   |
 * | regulation | phase   | ui32_thermal_state_q (IIR Imag2) | > (80% I cont)^2 : regul_max lowered (note 9)        | tau 410 s   | ebike   | ebike 25 ms  | -   | 9    |
 * +------------+---------+----------------------------------+------------------------------------------------------+-------------+---------+--------------+-----+------|
 * | soft       | phase   | ui32_Imag2_filt                  | > CURRENT_RMS_WARN2 (1300^2, 52 A)                   | > 100 ms    |   ISR1  | systick 1 kHz| 112 |  3   | 
 * | soft       | battery | ui8_adc_battery_current_filtered | x 32 > ui16_idc_slow_warn_15b (max 150 st., 24 A)    | > 100 ms    |   ISR1  | systick 1 kHz| 126 |  4   | 
 * +------------+---------+----------------------------------+------------------------------------------------------+-------------+---------+--------------+-----+------|
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_TRIP2 (1600^2, 64 A)                  | counter = 3 |   ISR1  |ISR1  ~19 kHz | 14  |  6   | 
 * | fatal      | phase   | ui32_Imag2                       | > CURRENT_PEAK_CRITICAL2 (1850^2, 74 A)              | none        |   ISR1  |ISR1  ~19 kHz | 28  |  7   | 
 * | fatal      | battery | ui8_adc_battery_current_filtered | > ui8_adc_battery_overcurrent (max 183 st., 29.3 A)  | >= 8 x 25 ms|   ISR1  |ebike 40 Hz   | 42  |  5   | 
 * | fatal      | battery | ui32_adc_battery_current_15b     | > IDC_FAST_TRIP (10400, 52 A)                        | none        |   ISR1  |ISR1  ~19 kHz | 56  |  7   | 
 * | fatal      | battery | VADC conversion result           | > CPROT_COMPARATOR_COUNTS (1625, 65 A)               | none        | ISR VADC| event        | 70  |  8   | 
 * +------------+---------+----------------------------------+------------------------------------------------------+-------------+---------+--------------+-----+------|
 *
 * Notes
 *  1. Duty ramp down, at least 1 duty unit per ms. Filter of 32 PWM periods (about 1.7 ms). Limits the motor current.
 *     The limit ui32_imag2_regul_max is CURRENT_REG2 (40 A), lowered progressively by the thermal model when the motor is loaded for a long time (note 9).
 *  2. Duty ramp down; ramp up only when the current is below the target. The target never exceeds min(battery max of the display,
 *     power of the mode / Vbat, hardware max CPROT_HW_BATT_CURRENT_MAX_FULL_X10/10= 21 A). Only the regulation depends on the mode.
 *  3. Filter of 256 PWM periods (about 13 ms). Action of the soft protections: duty reduced by about 1/64 per ms while the cause
 *     lasts, no ramp up during RAMP_UP_DELAY_TICKS (2000 ms), overcurrent flag on the display during this time.
 *  4. Threshold = max(115 % of the battery max of the display, battery max + 2 A). Same action as note 3.
 *  5. Threshold = max(140 % of the battery max of the display, battery max + 5 A). The delay is longer if the display asks for it.
 *  6. Counter: +1 above the threshold, -1 below. Not active during PROTECTION_START_DELAY_MS (200 ms) after reset.
 *  7. First sample above the threshold. Not active during PROTECTION_START_DELAY_MS (200 ms) after reset.
 *  8. Hardware comparison, last resort (the threshold must be set in adc.c).
 *  9. Thermal model of the motor (it has no temperature sensor): update_motor_thermal_model() in ebike_app.c, every 25 ms.
 *     Heating is proportional to |I|^2 of the phase (Id of the field weakening included): ui32_Imag2_filt is integrated by a very slow IIR
 *     (tau = 2^CPROT_THERMAL_SHIFT x 25 ms = about 410 s). The state rises when the motor is loaded and falls by itself when it is not.
 *     Below 64 % (CPROT_THERMAL_START_PERCENT, = (80 % of the current)^2) of the state that CPROT_THERMAL_I_CONT_COUNTS (20 A, about 750 W at duty 0.9)
 *     would give: no action. Between 64 % and 100 %: ui32_imag2_regul_max goes down linearly (in amplitude) from CURRENT_REG2 (40 A) to
 *     CPROT_THERMAL_I_CONT_COUNTS^2; it never goes below it, so a load of 20 A or less is never limited. The battery current follows
 *     (Ibat = about 0.87 x duty x Iphase), its own limits are not changed. It is slow (minutes), so it acts as a limiter, not as a protection with a message:
 *     nothing is sent to the display. The state is lost at power off (the motor is assumed cold at power on).
 *     Estimated values, to be tuned on the bike: ui16_thermal_i_cont_counts (ucProbe, A x 25; for instance the value of ui8_motor_current_filtered_x5 / 5
 *     measured in a steady climb at about 750 W) and ui8_thermal_derate_percent (read only: the limit in % of the CURRENT_REG2 amplitude).
 *
 * Fatal = PWM stopped until the power is switched off. Soft = recovers by itself.
 * Display: ERROR_BATTERY_OVERCURRENT (tx byte 19) for soft and fatal + the code in tx byte 18 (latched until power off,
 * write 0 with ucProbe to clear it). A soft code never replaces a fatal one.
 * Not implemented: CPROT_SOFT_REG_FAIL (16), battery current above 150 % of the regulation current during 1000 ms.
 *
 *
 * Values below are given for CPROT_TEST_SCALE_PERCENT = 60 (update them if it changes).
 * 20->12 ; 21-> ; 24->14.6  ; 29.3->17.4  ; 40->24 ; 52->31.2 ; 64->38.4   ; 65->39   ; 74->44.4 

 *+++++++++++++++++++++++++++++++++++     monitoring on display of controller data +++++++++++++++++++++++++++
 *
 * For monitoring/debugging, 2 parameters can be filled on the display (in "Torque" menu) to get some data from controleur on the display:
 *  - "torque angle adj" (for monitoring in "FOC") : can take a value 0...40.
 *        Before sending to the controller, this values is converted by an array ui8_adc_pedal_torque_angle_adj_array[41] =
 *        {160, 138, 120, 107, 96, 88, 80, 74, 70, 66, 63, 59, 56, 52, 50, 47, 44, 42, 39, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20, 19, 18, 17, 16 };
 *  so index=0,   1    2    3   4   5   6   7   8   9  10  11  12  13  14  15  16  17  18  19  20  21  22  23  24  25  26  27  28  29  30  31  32  33  34  35  36  37  38  39  40
 *        Display send the value from the array in frame configuration in buffer[52]
 *        The controller retrieves the original index and store it in mon_id_for_foc
 *        When controller send a periodic frame to the display, it retrieves the data related to mon_id_for_foc
 *        It converts the data value in one byte and apply a ratio *10 / 14 to take care of the conversion done later on in the display
 *        The converted value is sent in buffer[18]
 *        Display multiply the received value by 14/10
 *        The adapted value is displayed as "FOC" on the screen "Terminal"
 *        Note : due to 2 rounding, about 28 % of values are +/-1 unit off after the round-trip. 
 *  - "coaster brake ADC" (for monitoring in "motor current") : can take a value 5...40.
 *        Display send the value in frame configuration in buffer[81]
 *        The controller store it in mon_id_for_motor_current
 *        When controller send a periodic frame to the display, it retrieves the data related to mon_id_for_motor_current
 *        It converts the data value in one byte taking care of the conversion done later on in the display
 *        The converted value is sent in buffer[20]
 *        Display multiply the received value by 2 and consider that it contains 1 digits
 *        Display applies filters on the value and so it can take about 2 s to settle.
 *        Converted value is displayed as "motor current" on the screen with one decimal (so 50 in buffer becoms 10,0)

 
 * Here the list of field that can be transmitted
* Id of the field              unit   Type    Field meaning          Field name (currr.prot.)             % based on 
* MON_LEAD_BASE:          5    ° (1)  actual  Lead base              
* MON_LEAD_CORR:          6    ° (2)  actual  Lead correction
* MON_LEAD_FW:            7    ° (1)  actual  Lead FW
* MON_LEAD_TOTAL:         8    ° (1)  actual  Lead total
* MON_LEAD_BASE_MAX:      9    ° (1)   max    Lead base
* MON_LEAD_CORR_MIN:      10   ° (2)   min    Lead correction
* MON_LEAD_CORR_MAX:      11   ° (2)   max    Lead correction
* MON_LEAD_CORR_ABS_MAX:  12   ° (1) abs max  Lead correction
* MON_LEAD_FW_MAX:        13   ° (1)   max    Lead FW
* MON_LEAD_TOTAL_MAX:     14   ° (1)   max    Lead total
* MON_PSI_MIN:            15   ° (2)   min    Current unprod./ prod 
* MON_PSI_MAX:            16   ° (2)   max    Current unprod./ prod
* MON_PSI_ABS_MAX:        17   ° (1) abs max  Current unprod./ prod
* MON_DUTY_MAX:           18   % (3)   max    Pwm duty               ui16_g_duty_cycle                  100 (= 100 %, i.e. 65536)
* MON_IMAG2_REG_MAX:      19   % (3)   max    Phase curr. regulation ui32_Imag2_reg                     Nominal phase current (40A) (CPROT_HW_PHASE_NOMINAL_FULL_X10)
* MON_IMAG2_FILT_MAX:     20   % (3)   max    Phase current filt.    ui32_Imag2_filt                    Nominal phase current (40A) (CPROT_HW_PHASE_NOMINAL_FULL_X10)
* MON_IMAG2_MAX:          21   % (3)   max    Phase current          ui32_Imag2                         Nominal phase current (40A) (CPROT_HW_PHASE_NOMINAL_FULL_X10)
* MON_IDC_FILT_MAX:       22   % (3)   max    Batt. current filt.    ui8_adc_battery_current_filtered   Nominal batt. current (21A) (CPROT_HW_BATT_CURRENT_MAX_FULL_X10)
* MON_IDC_MAX:            23   % (3)   max    Batt. current          ui32_adc_battery_current_15b       Nominal batt. current (21A) (CPROT_HW_BATT_CURRENT_MAX_FULL_X10)
* MON_ERROR_FLAGS:        24  binary(4)latch  See note 1
* MON_ERROR_CODE:         25  code(5)  latch  see CPROT_FATAL_... and CPROT_SOFT_... below
* MON_ERROR_CURRENT:      26  % (3)   latch  Current of the code     phase codes: 40 A, battery codes: 21 A; out of range if no code or comparator
* MON_DEBUG:              27      (5)          For debugging          ui8_mon_debug_in_foc or ui8_mon_debug_in_motor_current (free for live debugging)
*                      Others : out of range (182 in buffer[18] -> 254 in FOC on display, 255 in buffer[20] -> 51.0 in motor curent on display)
*
*   Angles: all in 1/10 of degrees rounded to the nearest. Apply for psi, lead and correction. 255 = no sample since the reset (min/max of the correction and of psi only).
*        The correction is recorded only above the speed threshold (below it, it is forced to 0); psi only when Iq is above about 2 A.
*   Percentages : refer to the FULL nominal values (40 A phase, 21 A battery), not scaled by CPROT_TEST_SCALE_PERCENT: with a scale of 60 %, the regulation limit is at 60 %.
*        Percentages are rounded to the nearest and saturated at 255. Min/max are reset when the lights are switched (long press on +) and during the first PROTECTION_START_DELAY_MS.
*   Note 1: Meaning of the bit flags (bits 3, 4 are latched in systick_security_checks; the others are derived when the frame is built)
* Bit  Test                                                                                          Meaning
* 1    if (mon_imag2_reg_max > ui32_imag2_regul_max) f |= 2;                                         regulation phase (regul_max can be lowered by the thermal model, note 9)
* 2    if ((uint32_t) mon_idc_filt_max * 160u > 100u * CPROT_HW_BATT_CURRENT_MAX_FULL_X10) f |= 4;   filtered battery current above the nominal 21 A (never set while CPROT_TEST_SCALE_PERCENT < 100)
* 3    (fault_current_rms) mon_flags |= 8;                                                           soft phase
* 4    (fault_Idc_slow) mon_flags |= 16;                                                              soft battery
* 5    if (fault_idc_fast || fault_comparator
*             || (ui8_current_protection_code == CPROT_FATAL_BATT_OVERCURRENT)) f |= 32;             fatal battery
* 6    if (fault_phase_current_peak) f |= 64;                                                        fatal phase
 */
/*
*          Next table shows how controller monitored data appear on 860c screen and how they are transmitted  
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| Note |     When            |      X is        |  in motor current    |      in buffer[20]        |        in foc     |       in buffer[18]       |
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| (1)  |   >=0° and <=50.0°  | degree * 10      | degree(+1 decimal)   |        X / 2              |        degree     |        (X+9)/14           |
|      |   < 0° or > 50.0°   |     255          |      51.0            |          255              |        254        |          182              |
|      |     ex : 12.3°      |     123          |      12.2            |          123/2=61         |         12        |            9              |
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| (2)  |   0.0..+9.9 deg     | degree * 10      | degree(+1 decimal)   |        X / 2              |  degree (0...9)   |         (X+9)/14          |
|      |   0.1..-9.9 deg     | 100+abs(deg.*10) | 10.1...19.9 (=10+abs)|        X / 2              |10+abs (so 10...19)|         (X+9)/14          |                           |
|      | <= -10.0 or >= +10.0|     255          |        51.0          |         255               |      254          |           182             |
|      |     ex 5.2          |      52          |         5.2          |    52/2= 26               |       5           |             4             |
|      |     ex -5.2         |     152          |        15.2          |   152/2= 76               |      15           |            11             |
|      |     ex -20 or 30    |     255          |        51.0          |         255               |      254          |           182             |
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| (3)  |      always         |    %             |1/10 of % (+1 decimal)|         X / 2             |       %           |        (X*10+9)/14        |
|      |     ex: 100%        |   100            |        10.0          |         50                |      100          |            72             |  
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| (4)  |      always         |   flags          | flag (+1 decimal)    |          X / 2            |    always 254     | always (255*10+9)/14    |
|      |      ex: 64         |     64           |        6.4           |          32               |                   |        always 182         |                   |  
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
| (5)  |      always         |error code        |error code(+1 decimal)|          X / 2            |        X          |         (X*10+9)/14       |
|      |      ex: 126        |     126          |        12.6          |          63               |       126         |           90              |  
|------|---------------------|------------------|----------------------|---------------------------|-------------------|---------------------------|
*/
 
 // ++++++++++++++++++++++++++++             documentation about gear shift (and brake)             ++++++++++++++++++++++++
/* =====================================================================================================
 * 
 * +---------------------------+-------------------+-------------------------------------------------------+
 * | Phase                     | Duration          | Controller & mechanical behavior                      |
 * +---------------------------+-------------------+-------------------------------------------------------+
 * | 1. Cable movement         | 0 -> 30 ms        | shift_brake_control() (1 ms) lowers duty by 0.5 unit  |
 * |                           |                   | per ms while Iq > deadband, to unload the chain       |
 * +---------------------------+-------------------+-------------------------------------------------------+
 * | 2. Derailleur shift       | 30 -> 250 ms      | PWM active; duty regulated to keep Iq near 0, within  |
 * |                           |                   | 50..100 % of the duty at brake start                  |
 * +---------------------------+-------------------+-------------------------------------------------------+
 * | 3. Sensor pulse end       | release + 600 ms  | Duty held 50 ms, then ramp up limited to              |
 * |                           |                   | SHIFT_RAMP_UP_STEP = 25 (Q8.8 per ms) for 550 ms      |
 * +---------------------------+-------------------+-------------------------------------------------------+
 * | 4. Real braking (> 1 s)   | > 1000 ms         | ui8_brake_long = 1: next 25 ms cycle calls            |
 * |                           |                   | motor_disable_pwm() (stops phase timers 0..2 only)    |
 * +---------------------------+-------------------+-------------------------------------------------------+
 *
 * Warm restart synchronization (motor_enable_pwm() & ISR0 in motor.c):
 *  - Timer 4 (slice 3) keeps running when phases 0..2 are disabled, so ISR0/ISR1 and the VADC triggers
 *    stay active and the PLL keeps tracking the rotor.
 *  - motor_enable_pwm() first waits for Timer 4 to approach the valley (counting down), then masks
 *    interrupts and asserts GSC80 just after the valley (counting up, <= 80 ticks).
 *  - The ONE match (ISR0) has then already occurred: ISR0 is only delayed until interrupts are
 *    unmasked, not lost. Timer 4 is set back by about 80 ticks at most (about 1.25 us).
 *  - GSC80 starts the timers on a rising edge: it must be low before motor_enable_pwm() is called.
 *  - On motor_just_starting, ISR0 resets the duty cycle and field weakening. pll_init() is skipped
 *    only if the PLL has a valid speed (ui32_hall_step_q8_24 != 0), i.e. at least 10 valid Hall
 *    transitions, no 50 ms timeout and a speed above RPM_LOW_SPEED (300 rpm).
 *  - Restart is requested by ebike_control_motor() only if the brake is released, there is no fault,
 *    the current target is > 0 and erps < ERPS_SPEED_OF_MOTOR_REENABLING.
 * =====================================================================================================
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
#define CPROT_TEST_SCALE_PERCENT          100       // FIRST TESTS: 60 %. Set 100 for the normal use.
#endif

#define CPROT_HW_BATT_CURRENT_MAX_FULL_X10  210    // 21.0 A (the original firmware limits to 21 or 23 A)
#define CPROT_HW_PHASE_NOMINAL_FULL_X10     400    // 40.0 A peak : phase current limit of the original firmware (regulation level)
#define CPROT_HW_BATT_CURRENT_MAX_X10     (CPROT_HW_BATT_CURRENT_MAX_FULL_X10 * CPROT_TEST_SCALE_PERCENT / 100)   // every value coming from the display is limited to this one
#define CPROT_HW_PHASE_NOMINAL_X10        (CPROT_HW_PHASE_NOMINAL_FULL_X10 * CPROT_TEST_SCALE_PERCENT / 100)
#define CPROT_HW_THERMAL_CONT_FULL_X10      200    // 20.0 A peak amplitude of the phase current: estimated continuous current of the motor (about 750 W at duty 0.9). To be tuned on the bike (note 9)
#define CPROT_HW_THERMAL_CONT_X10         (CPROT_HW_THERMAL_CONT_FULL_X10 * CPROT_TEST_SCALE_PERCENT / 100)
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
// Ajout pour le calcul en % par rapport au nominal réel (40 A = 1000 counts)
#define CPROT_PHASE_NOMINAL_FULL_COUNTS   ((CPROT_HW_PHASE_NOMINAL_FULL_X10 * 100UL) / CPROT_PHASE_A_PER_COUNT_X1000)
// continuous phase current of the thermal model (initial value of ui16_thermal_i_cont_counts, ebike_app.c)
#define CPROT_THERMAL_I_CONT_COUNTS       ((CPROT_HW_THERMAL_CONT_X10 * 100UL) / CPROT_PHASE_A_PER_COUNT_X1000)   // 20 A -> 500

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
// thermal model of the motor (note 9), update_motor_thermal_model() in ebike_app.c, called every 25 ms
#define CPROT_THERMAL_SHIFT               14       // IIR: tau = 2^14 x 25 ms = about 410 s
#define CPROT_THERMAL_INPUT_SHIFT         5        // the IIR works on |I|^2 >> 5 (keeps the state in 32 bits)
#define CPROT_THERMAL_START_PERCENT       64       // derating starts at this % of the state of the continuous current (64 % = (80 % of the current)^2)
//#define DISABLE_PHASE_CURRENT_PEAK_PROTECTION
//#define DISABLE_IDC_FAST_PROTECTION

/* =====================================================================================================
 * 4. Display: code of the last protection (can be sent in 2 fields to the display)
 *    Latched (stays after the protection ends, so that it can be read in the menus), replaced by the next one.
 *    A soft protection never replaces a fatal one. 
 *
 *    Who writes the code:
 *      fatal ones (ISR1, VADC interrupt, ebike_app.c): a direct write  ui8_current_protection_code = CPROT_FATAL_xxx  (one byte, atomic, replaces any code);
 *                                                      done only when the flag of the protection goes from 0 to 1, so it costs nothing in normal operation
 *      soft ones (systick.c only)                    : a small static function there: it does not replace a fatal code (test and write with the interrupts disabled)
 *
 *    Free codes are kept between the fatal ones and the soft ones, and after the soft ones, so that codes can be added without renumbering.
 * ===================================================================================================== */

 #define CPROT_NONE  0                      
// fatal: PWM stopped until the power is switched off
#define CPROT_FATAL_PHASE_PEAK            14      // persistent peak of the phase current, above CURRENT_PEAK_TRIP2 (motor.c, ISR1)  
#define CPROT_FATAL_PHASE_CRITICAL        28       // one sample of the phase current above CURRENT_PEAK_CRITICAL2 (motor.c, ISR1)
#define CPROT_FATAL_BATT_OVERCURRENT      42      // filtered battery current (ebike_app.c)
#define CPROT_FATAL_IDC_FAST              56      // instantaneous battery current (motor.c, ISR1)
#define CPROT_FATAL_COMPARATOR            70       // VADC comparator (motor.c)
//                                        84, 98  // reserved for future fatal codes (multiples of 14 < 100)                             
#define CPROT_FATAL_LAST                  98       // codes 1..10 are fatal (a soft code never replaces them)
// soft: duty limited, recovers by itself
#define CPROT_SOFT_PHASE_RMS             112       // filtered |I| of the phase (systick.c)
#define CPROT_SOFT_IDC_SLOW              126       // battery current (systick.c)
#define CPROT_SOFT_REG_FAIL              140       // optional: battery current far above the regulation current
//                                        154, 168, 182, 196, 210, 224, 238, 252 // free (multiples of 14)                                      
// !!!!!! use only code multiple of 14 because field sent in tx_buffer[20] is converted twice (*10/14 - in OSF and in display) and may be corrupted

extern volatile uint8_t ui8_current_protection_code;   // latched code, 0 = none (defined in ebike_app.c, sent to the display)
// raw current latched with ui8_current_protection_code: phase codes = |I|^2 (12 bits counts^2), battery codes = Idc (15 bits units)
extern volatile uint32_t ui32_error_current_raw;
extern volatile bool fault_comparator;                  // set by the VADC comparator interrupt (motor.c), never cleared (fatal)
uint8_t systick_current_limit_active(void);             // 1 while a soft protection limits the duty (systick.c)
extern volatile uint16_t ui16_idc_slow_warn_15b;        // soft threshold of the battery current (15 bits), computed in ebike_app.c from the battery limit of the display (systick.c)
extern volatile uint32_t ui32_imag2_regul_max;          // limit of |I|^2 of the phase current for the regulation (defined in systick.c, lowered by the thermal model in ebike_app.c)
extern volatile uint16_t ui16_thermal_i_cont_counts;    // continuous phase current of the thermal model (12 bits counts), tunable with ucProbe (ebike_app.c)
extern uint8_t ui8_thermal_derate_percent;              // phase current limit given by the thermal model, in % of the normal one (ebike_app.c)
 
// Code of the different fields that could be monitored and sent to the display
typedef enum __attribute__((packed)) {
    MON_LEAD_BASE = 5,      // 5
    MON_LEAD_CORR,          // 6
    MON_LEAD_FW,            // 7
    MON_LEAD_TOTAL,         // 8
    MON_LEAD_BASE_MAX,      // 9
    MON_LEAD_CORR_MIN,      // 10
    MON_LEAD_CORR_MAX,      // 11
    MON_LEAD_CORR_ABS_MAX,  // 12
    MON_LEAD_FW_MAX,        // 13
    MON_LEAD_TOTAL_MAX,     // 14
    MON_PSI_MIN,            // 15
    MON_PSI_MAX,            // 16
    MON_PSI_ABS_MAX,        // 17
    MON_DUTY_MAX,           // 18
    MON_IMAG2_REG_MAX,      // 19
    MON_IMAG2_FILT_MAX,     // 20
    MON_IMAG2_MAX,          // 21
    MON_IDC_FILT_MAX,       // 22
    MON_IDC_MAX,            // 23
    MON_ERROR_FLAGS,        // 24
    MON_ERROR_CODE,         // 25
    MON_ERROR_CURRENT,      // 26 current at the moment the error code was latched (% of the nominal current - phase or battery depending on the code)
    MON_DEBUG               // 27 ui8_mon_debug_in_foc / ui8_mon_debug_in_motor_current (debug)
} monitor_id_t;



#endif /* CURRENT_PROTECTION_H_ */
