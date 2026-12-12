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
// road monitor (min/max sent to the display)
extern volatile uint8_t ui8_mon_reset_request;
uint8_t get_monitor_value_for_foc(uint8_t id);
uint8_t get_monitor_value_for_motor_current(uint8_t id);




// Current protections: all the limits (CURRENT_PEAK_TRIP2, CURRENT_RMS_WARN2, IDC_FAST_TRIP, PROTECTION_START_DELAY_MS, PHASE_RMS_ALPHA, ...) are in current_protection.h (included by main.h)


