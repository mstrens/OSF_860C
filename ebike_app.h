/*
 * TongSheng TSDZ2/TSDZ8 motor controller firmware
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */

 #ifndef _EBIKE_APP_H_
 #define _EBIKE_APP_H_
 
 #include "main.h"
 
 // Error state bitmask (unified across all displays)
 #define NO_ERROR                                0           // "None"
 #define ERROR_NOT_INIT                          1           // "Motor not init"
 #define ERROR_TORQUE_SENSOR                     (1 << 1)    // "Torque Fault"
 #define ERROR_CADENCE_SENSOR                    (1 << 2)    // "Cadence fault"
 #define ERROR_MOTOR_BLOCKED                     (1 << 3)    // "Motor Blocked"
 #define ERROR_THROTTLE                          (1 << 4)    // "Throttle Fault"
 #define ERROR_FATAL                             (1 << 5)    // "Fatal error" or "Undervoltage"
 #define ERROR_BATTERY_OVERCURRENT               (1 << 6)    // "Overcurrent"
 #define ERROR_SPEED_SENSOR                      (1 << 7)    // "Speed fault"
 
 // Startup boost mode
 #define CADENCE                                 0
 #define SPEED                                   1
 
 // Cadence sensor
 extern volatile uint16_t ui16_cadence_ticks_count_min_speed_adj;
 
 // Torque sensor coaster brake engaged threshold value
 extern uint16_t ui16_adc_coaster_brake_threshold;
 
 // Motor enabled & system state
 extern volatile uint8_t ui8_motor_enabled;
 extern uint8_t ui8_m_system_state;
 extern uint8_t ui8_m_motor_init_state;
 extern uint8_t ui8_m_motor_init_status;
 extern uint8_t ui8_pwm_duty_cycle_max;
 
 // Monitoring debug values
 extern uint8_t ui8_mon_debug_in_foc;
 extern uint8_t ui8_mon_debug_in_motor_current;
 
 // Testing & Hall calibration
 extern uint8_t ui8_test_mode_flag;
 extern uint8_t hall_reference_angle;
 
 void new_torque_sample(uint16_t ui16_adc_sample);
 void ebike_app_init(void);
 void ebike_app_controller(void);
 
 #endif /* _EBIKE_APP_H_ */
 