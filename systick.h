#pragma once

#include "cybsp.h"
#include "SEGGER_RTT.h"
#include "main.h"
#include "common.h"

extern volatile uint32_t ui32_ms_counter;
// new wheel and cadence variables
// =============== VARIABLES PARTAGÉES =============== 
extern volatile uint32_t ui32_pwm_ticks;          // compteur soft 19kHz
extern volatile uint32_t ui32_cadence_last_ticks[6];   // timestamps pédalage (codes 0..5)
extern volatile uint32_t ui32_wheel_last_pwm_ticks; // dernier front roue (ui32_pwm_ticks)

// cadence sensor
extern volatile uint16_t ui16_cadence_sensor_ticks;
extern volatile uint16_t ui16_cadence_reverse_ref_counter;

// wheel speed sensor
extern volatile uint16_t ui16_wheel_speed_sensor_ticks;
extern volatile uint32_t ui32_wheel_speed_sensor_ticks_total;

extern volatile uint16_t ui16_adc_motor_phase_current; // mstrens: it was uint8 in original code

extern volatile uint16_t ui16_adc_voltage;

extern volatile uint16_t ui16_adc_torque_filtered  ; 

extern volatile uint8_t ui8_brake_state;

// battery soc
extern volatile uint8_t ui8_battery_SOC_saved_flag;
extern volatile uint8_t ui8_battery_SOC_reset_flag;

//extern volatile uint8_t ui8_pas_new_transition;

extern volatile uint8_t ui8_controller_duty_cycle_ramp_up_inverse_step;
extern volatile uint8_t ui8_controller_duty_cycle_ramp_down_inverse_step;
extern volatile uint16_t ui16_adc_voltage_cut_off;

extern volatile uint8_t ui8_controller_adc_battery_current_target;
extern volatile uint16_t ui16_g_duty_cycle;
extern volatile uint8_t ui8_controller_duty_cycle_target;

extern volatile uint8_t ui8_fw_hall_counter_offset;
extern volatile uint8_t ui8_fw_hall_counter_offset_max;
extern volatile uint8_t ui8_field_weakening_enabled;

extern uint16_t ui16_lead_base_rpm_q8_8;
extern uint16_t ui16_lead_base_current_q8_8;
extern uint16_t ui16_lead_base_total_q8_8; 
extern uint16_t ui16_lead_corr_q8_8;
extern uint16_t ui16_lead_total_q8_8;




//extern uint8_t ui8_pas_counter; // counter to detect a full pedal rotation (after 20 valid transitions)
extern uint16_t ui16_lead_total_q8_8; // sum of lead base (from a table based on velocity) and correction (based on Id)

void SysTick_Handler(void) ;
void update_lead_angle(void);
void update_duty_cycle(void);
void systick_security_checks(void);



// ---- Current protections based on the current vector |I| = sqrt(alpha² + beta²) (Clarke) ----
// For balanced currents |I| is the peak amplitude of the phase currents; it is never smaller than the largest phase current.
// Units: ADC 12 bits counts (1 step = about 0.04 A on the Idc shunt; adapt to your phase shunt/amplifier).
#define CURRENT_PEAK_TRIP_COUNTS  (1800)   // instantaneous |I| above this => motor disabled (needs a power off to reset)
#if (CURRENT_PEAK_TRIP_COUNTS >= 2000)
#error "CURRENT_PEAK_TRIP_COUNTS is too close to (or above) the ADC full scale (+/-2047): the protection could never fire"
#endif
#define CURRENT_PEAK_TRIP2        ((uint32_t)CURRENT_PEAK_TRIP_COUNTS * (uint32_t)CURRENT_PEAK_TRIP_COUNTS)   // |I|²
// filtered |I|² above this (during 100 ms) => reduce power; same level as the former motor RMS check:
// for a balanced sinus the sum of the 3 phase mean squares is 1.5 A², so A² = 2 * nominal² * ratio²
#define CURRENT_RMS_WARN2         ((uint32_t)(PHASE_PEAK_ADC_NOMINAL * PHASE_PEAK_ADC_NOMINAL * IMOTOR_RMS_WARN_RATIO * IMOTOR_RMS_WARN_RATIO * 2.0))
// no peak protection during this delay after reset (ADC conversions and bias are not available yet)
#define PROTECTION_START_DELAY_MS (200)

#define IDC_FAST_TRIP         (((uint16_t)(IDC_NOMINAL_AMPERE * IDC_FAST_TRIP_RATIO * 100.0 / 16.0)) << 5)     // 30A = 180 ADC 10 bit; here in 15 bits for IDC
#define IDC_SLOW_WARN         (((uint16_t)(IDC_NOMINAL_AMPERE * IDC_SLOW_WARN_RATIO * 100.0 / 16.0)) << 5)    // 30A = 180 ADC 10 bit; here in 15 bits for IDC


#define PHASE_RMS_ALPHA       8         // pour IIR: alpha = 1/256


