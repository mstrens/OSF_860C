/*
 * Display Interface Abstraction Layer for TSDZ8 OSF
 * Connects the unified motor core (ebike_app.c) with specific displays (860C, VLCD5, etc.)
 */

 #ifndef _DISPLAY_INTERFACE_H_
 #define _DISPLAY_INTERFACE_H_
 
 #include <stdint.h>
 #include "main.h"
 
 // Motor init state (shared between motor core and display drivers)
 #define MOTOR_INIT_STATE_RESET                  0
 #define MOTOR_INIT_STATE_NO_INIT                1
 #define MOTOR_INIT_STATE_INIT_START_DELAY       2
 #define MOTOR_INIT_STATE_INIT_WAIT_DELAY        3
 #define MOTOR_INIT_OK                           4
 
 // Motor init status
 #define MOTOR_INIT_STATUS_RESET                 0
 #define MOTOR_INIT_STATUS_GOT_CONFIG            1
 #define MOTOR_INIT_STATUS_INIT_OK               2
 
 // ============================================================================
 // Configuration & Control variables written by Display Driver -> read by Motor
 // ============================================================================
 extern uint16_t ui16_battery_low_voltage_cut_off_x10;
 extern uint16_t ui16_adc_voltage_shutdown;
 extern uint16_t ui16_wheel_perimeter;
 extern uint8_t  ui8_wheel_speed_max;
 extern uint8_t  ui8_battery_current_max;
 extern uint8_t  ui8_target_battery_max_power_div25;
 extern uint8_t  ui8_optional_ADC_function;
 
 extern uint8_t  ui8_assist_level_flag;
 extern uint8_t  ui8_riding_mode;
 extern uint8_t  ui8_riding_mode_parameter;
 extern uint8_t  ui8_hybrid_torque_parameter;
 extern uint8_t  ui8_walk_assist_parameter;
 extern uint8_t  ui8_walk_assist_speed_flag;
 extern uint8_t  ui8_cruise_legal;
 
 extern uint16_t ui16_wheel_speed_target_received_x10; // cruise target speed x10 (0 = maintain current speed)
 
 extern uint8_t  ui8_assist_without_pedal_rotation_enabled;
 extern uint8_t  ui8_assist_without_pedal_rotation_threshold;
 extern uint8_t  ui8_assist_with_error_enabled;
 extern uint8_t  ui8_lights_configuration;
 extern uint8_t  ui8_lights_state;
 extern uint8_t  ui8_field_weakening_feature_enabled;
 extern uint8_t  ui8_battery_overcurrent_delay;
 
 extern uint8_t  ui8_duty_cycle_ramp_up_inverse_step_default;
extern uint8_t  ui8_duty_cycle_ramp_down_inverse_step_default;

 
 extern uint8_t  ui8_startup_boost_enabled;
 extern uint8_t  ui8_startup_boost_at_zero;
 extern uint8_t  ui8_startup_boost_cadence_step;
 
 extern uint8_t  ui8_smooth_start_enabled;
 extern uint8_t  ui8_smooth_start_counter_set;
 extern uint8_t  ui8_smooth_start_counter_set_temp;
 extern uint8_t  ui8_startup_assist_flag;
 
 extern uint8_t  ui8_throttle_feature_enabled;
 extern uint8_t  ui8_throttle_legal;
 extern uint8_t  ui8_throttle_virtual;
 extern uint8_t  ui8_throttle_min;
 extern uint8_t  ui8_throttle_max;
 
 extern uint8_t  ui8_coaster_brake_enabled;
 extern uint8_t  ui8_eMTB_based_on_power;
 extern uint8_t  ui8_torque_sensor_calibration_enabled;
 
 // Torque sensor linearization & calibration parameters
 extern uint8_t  ui8_pedal_torque_per_10_bit_ADC_step_x100;
 extern uint8_t  ui8_adc_pedal_torque_offset_adj;
 extern uint8_t  ui8_pedal_torque_knee_adc_percent;
 extern uint16_t ui16_adc_pedal_torque_offset_set;
 extern uint16_t ui16_adc_pedal_torque_offset_min;
 extern uint16_t ui16_adc_pedal_torque_offset_max;
 extern uint16_t ui16_adc_pedal_torque_range;
 extern uint16_t ui16_adc_pedal_torque_range_ingrease_x100;
 
 // Monitoring IDs
 extern uint8_t  ui8_mon_id_for_foc;
 extern uint8_t  ui8_mon_id_for_motor_current;
 
 // ============================================================================
 // Telemetry & Status variables written by Motor -> read by Display Driver
 // ============================================================================
 extern uint8_t  ui8_m_system_state;
 extern uint8_t  ui8_m_motor_init_state;
 extern uint8_t  ui8_m_motor_init_status;
 extern volatile uint8_t ui8_motor_enabled;
 
 extern uint8_t  ui8_voltage_cut_off_flag;
 extern uint8_t  ui8_voltage_shutdown_flag;
 extern uint8_t  ui8_speed_limit_high_exceeded;
 
 extern uint16_t ui16_battery_voltage_filtered_x1000;
 extern uint16_t ui16_adc_battery_voltage_filtered;
 extern uint8_t  ui8_battery_current_filtered_x5;
 extern uint8_t  ui8_default_flash_state; // blink phase (toggled by ebike_control_lights)
 extern uint8_t  ui8_motor_current_filtered_x5;
 extern uint8_t  ui8_adc_battery_current_max;
 
 extern uint16_t ui16_wheel_speed_x10;
 extern uint8_t  ui8_pedal_cadence_RPM;
 extern uint16_t ui16_motor_speed_erps;
 
 extern uint8_t  ui8_throttle_adc_in;
 extern uint16_t ui16_adc_throttle;
 
 extern uint16_t ui16_adc_pedal_torque;
 extern uint16_t ui16_adc_pedal_torque_offset_init;
 extern uint16_t ui16_adc_pedal_torque_delta;
 extern uint16_t ui16_adc_pedal_torque_delta_no_boost;
 extern uint16_t ui16_adc_pedal_torque_delta_display;
 
 // ============================================================================
 // Functions provided by Motor Core (ebike_app.c) to Display Drivers
 // ============================================================================
 void update_current_limits(void);
 void pedal_torque_update_linearisation_parameters(void);
 void decode_assist_parameter(uint8_t assist_parameter, uint8_t assist_mode);
 
 // ============================================================================
 // Functions implemented by each Display Driver (display_860c.c / display_vlcd5.c)
 // ============================================================================
 void display_init(void);
 void display_fill_rx_buffer(void);
 void display_process_rx(void); // Called every 50ms (slot 0 & 2 of 25ms loop)
 void display_send_tx(void);    // Called every 50ms (or 100ms depending on display)
 
 #endif /* _DISPLAY_INTERFACE_H_ */
 