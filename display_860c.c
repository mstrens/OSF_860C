/*
 * Display driver for 860C (TSDZ8 OSF)
 * Handles UART communication, configuration reception, and telemetry transmission.
 */

 #include "main.h"

 #ifndef USE_TSDZ8_VLCD5_VERSION
 
 #include "cybsp.h"
 #include "cy_utils.h"
 #include "display_interface.h"
 #include "ebike_app.h"
 #include "motor.h"
 #include "common.h"
 #include "systick.h"
 #include "current_protection.h"
 
 // Communications package frame type
 #define COMM_FRAME_TYPE_ALIVE                   0
 #define COMM_FRAME_TYPE_STATUS                  1
 #define COMM_FRAME_TYPE_PERIODIC                2
 #define COMM_FRAME_TYPE_CONFIGURATIONS          3
 #define COMM_FRAME_TYPE_FIRMWARE_VERSION        4
 
 // UART buffers & state
 #define UART_NUMBER_DATA_BYTES_TO_RECEIVE       88
 #define UART_NUMBER_DATA_BYTES_TO_SEND          29
 
 static volatile uint8_t ui8_received_package_flag = 0;
 static volatile uint8_t ui8_rx_buffer[UART_NUMBER_DATA_BYTES_TO_RECEIVE];
 static volatile uint8_t ui8_rx_cnt = 0;
 static volatile uint8_t ui8_rx_len = 0;
 static volatile uint8_t ui8_tx_buffer[UART_NUMBER_DATA_BYTES_TO_SEND];
 static volatile uint8_t ui8_state_machine = 0;
 static uint16_t ui16_crc_rx = 0;
 static uint16_t ui16_crc_tx = 0;
 static uint8_t ui8_comm_error_counter = 0;
 
 static void communications_process_packages(uint8_t ui8_frame_type);
 static uint8_t get_torque_angle_index(uint8_t val);
 
 void display_init(void)
 {
     ui8_m_system_state = ERROR_NOT_INIT; // start with system error because configurations are empty at startup
     ui8_m_motor_init_state = MOTOR_INIT_STATE_RESET;
     ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
 }
 
 void display_fill_rx_buffer(void)
 {
     // when there is a byte received and we are not yet processing the frame
     while ((XMC_USIC_CH_RXFIFO_IsEmpty(CYBSP_DEBUG_UART_HW) == false) && (ui8_received_package_flag == 0)) {
         // get the byte
         uint8_t ui8_byte_received = (uint8_t) XMC_USIC_CH_RXFIFO_GetData(CYBSP_DEBUG_UART_HW);
         switch (ui8_state_machine) {
             case 0:
                 if (ui8_byte_received == 0x59) { // see if we get start package byte
                     ui8_rx_buffer[0] = ui8_byte_received;
                     ui8_state_machine = 1;
                 } else {
                     ui8_state_machine = 0;
                 }
                 break;
 
             case 1:
                 if (ui8_byte_received > (UART_NUMBER_DATA_BYTES_TO_RECEIVE - 2)) {
                     ui8_state_machine = 0;
                 } else {
                     ui8_rx_buffer[1] = ui8_byte_received;
                     ui8_rx_len = ui8_byte_received;
                     ui8_state_machine = 2;
                 }
                 break;
 
             case 2:
                 ui8_rx_buffer[ui8_rx_cnt + 2] = ui8_byte_received;
                 ++ui8_rx_cnt;
 
                 if (ui8_rx_cnt >= ui8_rx_len) {
                     ui8_rx_cnt = 0;
                     ui8_state_machine = 0;
                     ui8_received_package_flag = 1; // signal that we have a full package to be processed
                 }
                 break;
 
             default:
                 break;
         }
     }
 }
 
 void display_process_rx(void)
 {
     uint8_t ui8_frame_type_to_send = 0;
     uint8_t ui8_len;
 
     if (ui8_received_package_flag) {
         // just to make easy next calculations
         ui16_crc_rx = 0xffff;
         ui8_len = ui8_rx_buffer[1];
         for (uint8_t ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
             crc16(ui8_rx_buffer[ui8_i], &ui16_crc_rx);
         }
 
         // if CRC is correct read the package
         if (((((uint16_t) ui8_rx_buffer[ui8_len + 1]) << 8) +
              ((uint16_t) ui8_rx_buffer[ui8_len])) == ui16_crc_rx) {
             ui8_comm_error_counter = 0;
 
             if (ui8_m_motor_init_state == MOTOR_INIT_STATE_RESET) {
                 ui8_m_motor_init_state = MOTOR_INIT_STATE_NO_INIT;
             }
             ui8_frame_type_to_send = ui8_rx_buffer[2];
             communications_process_packages(ui8_frame_type_to_send);
         } else {
             ui8_received_package_flag = 0;
             ui8_comm_error_counter++;
         }
     } else {
         ui8_comm_error_counter++;
     }
 
     // check for communications fail or display master fail
     // can't fail more than 30 * 50ms = 1500ms
     if (ui8_comm_error_counter > 30) {
         motor_disable_pwm();
         ui8_motor_enabled = 0;
         ui8_m_system_state |= ERROR_FATAL; // Comms failed
     }
 
     if (ui8_m_motor_init_state == MOTOR_INIT_STATE_RESET) {
         communications_process_packages(COMM_FRAME_TYPE_ALIVE);
     }
 }
 
 void display_send_tx(void)
 {
     // On 860C, TX response is sent immediately inside communications_process_packages()
 }
 
 static void communications_process_packages(uint8_t ui8_frame_type)
 {
     uint8_t ui8_temp;
     uint16_t ui16_temp;
     uint8_t ui8_len = 3; // 3 bytes: 1 type of frame + 2 CRC bytes
 
     // start up byte
     ui8_tx_buffer[0] = 0x43;
     ui8_tx_buffer[2] = ui8_frame_type;
 
     // prepare payload
     switch (ui8_frame_type) {
         // periodic data
         case COMM_FRAME_TYPE_PERIODIC:
             // display will send periodic command after motor init ok, now reset so the state machine will be ready for next time
             ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
 
             // riding mode parameter
             ui8_riding_mode_parameter = ui8_rx_buffer[3];
 
             // hybrid torque parameter: parameter from torque assist mode, buffer[3] contains then the parameter from power mode
             ui8_hybrid_torque_parameter = ui8_rx_buffer[4];
 
             ui8_temp = ui8_rx_buffer[5];
             // lights state
             if (ui8_lights_state != (ui8_temp & 1)) ui8_mon_reset_request = 1; // road monitor: long press on + resets min/max
             ui8_lights_state = ui8_temp & 1;
             // walk assist
             uint8_t ui8_walk_assist = (ui8_temp & 2) >> 1;
             // assist level flag
             ui8_assist_level_flag = (ui8_temp & 4) >> 2;
             // cruise enabled
             uint8_t ui8_cruise_enabled = (ui8_temp & 8) >> 3;
             // startup assist
             ui8_startup_assist_flag = (ui8_temp & 16) >> 4;
             // throttle enabled
             ui8_throttle_feature_enabled = (ui8_temp & 32) >> 5;
             // throttle legal
             ui8_throttle_legal = (ui8_temp & 64) >> 6;
             // cruise legal
             ui8_cruise_legal = (ui8_temp & 128) >> 7;
 
             // battery max power target
             ui8_target_battery_max_power_div25 = ui8_rx_buffer[6];
 
             // Apply the hardware limit to the power asked by the display
             if (ui8_target_battery_max_power_div25 > CPROT_HW_POWER_MAX_DIV25) {
                 ui8_target_battery_max_power_div25 = CPROT_HW_POWER_MAX_DIV25;
             }
 
             // the current limits are calculated from the battery limit of the configuration frame, the power of the selected mode and the battery voltage
             update_current_limits();
 
             // walk assist parameter
             ui8_walk_assist_parameter = ui8_rx_buffer[7];
 
             // riding mode
             if ((ui8_walk_assist) && (ui16_wheel_speed_x10 < WALK_ASSIST_THRESHOLD_SPEED_X10)) {
                 // enable walk assist depending on speed
                 ui8_riding_mode = WALK_ASSIST_MODE;
             } else if ((ui8_cruise_enabled) && (ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)) {
                 if (((ui8_cruise_legal) && (ui8_pedal_cadence_RPM)) || (!ui8_cruise_legal)) {
                     // enable cruise function depending on speed
                     ui8_riding_mode = CRUISE_MODE;
                 }
             } else {
                 ui8_riding_mode = ui8_rx_buffer[8];
             }
 
             if (!ui8_walk_assist) {
                 // reset walk assist speed flag
                 ui8_walk_assist_speed_flag = 0;
             }
 
             // wheel max speed
             ui8_wheel_speed_max = ui8_rx_buffer[9];
 
             // optional ADC function, temperature sensor or throttle or not in use
             ui8_optional_ADC_function = ui8_rx_buffer[10];
 
             // virtual throttle
             ui8_throttle_virtual = ui8_rx_buffer[11];
 
             static uint8_t ui8_riding_mode_parameter_prev = 0;
             static uint8_t ui8_hybrid_torque_parameter_prev = 0;
             // when assist level changes, then LUT table has to be recalculated
             if (ui8_riding_mode_parameter != ui8_riding_mode_parameter_prev) {
                 ui8_riding_mode_parameter_prev = ui8_riding_mode_parameter;
                 decode_assist_parameter(ui8_riding_mode_parameter, 0); // 0 is the lut used for all assist mode
             }
             if (ui8_hybrid_torque_parameter != ui8_hybrid_torque_parameter_prev) {
                 ui8_hybrid_torque_parameter_prev = ui8_hybrid_torque_parameter;
                 decode_assist_parameter(ui8_hybrid_torque_parameter, 1); // 1 is the lut with POWER used for hybrid assist mode
             }
 
             ///////////////////////////////////////////////////////////////////////////////////////
             // now send data back
             // ADC 10 bits battery voltage
             ui8_tx_buffer[3] = (ui16_adc_battery_voltage_filtered & 0xff);
             ui8_tx_buffer[4] = ((uint8_t)(ui16_adc_battery_voltage_filtered >> 4)) & 0x30;
 
             // send battery_current_x5
             ui8_tx_buffer[5] = ui8_battery_current_filtered_x5;
 
             // wheel speed
             ui8_tx_buffer[6] = (uint8_t)(ui16_wheel_speed_x10 & 0xff);
             ui8_tx_buffer[7] = ((uint8_t)(ui16_wheel_speed_x10 >> 8)) & 0x07;
 
             // brake state
             ui8_tx_buffer[8] = (ui8_brake_state & 1);
             // add the hall sensors state, that should be 3 bits only, value from 0 to 7
             ui8_tx_buffer[8] |= (ui8_hall_sensors_state << 1);
             ui8_tx_buffer[8] |= ((ui8_speed_limit_high_exceeded & 1) << 4);
             ui8_tx_buffer[8] |= ((ui8_voltage_cut_off_flag & 1) << 5);
             ui8_tx_buffer[8] |= ((ui8_voltage_shutdown_flag & 1) << 6);
             // ui8_tx_buffer[8] |= ((available & 1) << 7);
 
             // throttle value from ADC
             ui8_tx_buffer[9] = (uint8_t)(ui16_adc_throttle >> 2);
 
             // throttle value with offset removed and mapped to 255 (temperature is not supported in TSDZ8)
             ui8_tx_buffer[10] = ui8_throttle_adc_in;
 
             // ADC torque_sensor (filtered value)
             ui8_tx_buffer[11] = (uint8_t)(ui16_adc_torque_filtered & 0xff);
             // ADC torque_sensor (higher bits), these bits are shared with wheel speed bits
             ui8_tx_buffer[7] |= (uint8_t)((ui16_adc_torque_filtered & 0x300) >> 2); // xx00 0000
 
             // pedal torque delta display:
             // those bytes are used in 860C to calculate human power so it may not take curves into account.
             // In 860C field is named ui16_adc_pedal_torque_delta:
             //   rt_vars.ui16_pedal_power_x10 = (rt_vars.ui16_adc_pedal_torque_delta * rt_vars.ui8_pedal_torque_per_10_bit_ADC_step_x100 * rt_vars.ui8_pedal_cadence) / 96;
             //   and ui8_pedal_torque_per_10_bit_ADC_step_x100 is transmitted in byte 83 (slope of the first segment).
             // ui16_adc_pedal_torque_delta_display uses a virtual scale so the display calculates human power using ADC step
             // without taking curves or smooth start into account (because those are only for assistance).
             ui8_tx_buffer[12] = (uint8_t)(ui16_adc_pedal_torque_delta_display & 0xff);
             ui8_tx_buffer[13] = (uint8_t)(ui16_adc_pedal_torque_delta_display >> 8);
 
             // PAS cadence
             ui8_tx_buffer[14] = ui8_pedal_cadence_RPM;
 
             // PWM duty_cycle: convert duty-cycle to 0 - 100 %
             ui16_temp = (uint16_t)(ui16_g_duty_cycle >> 8); // avoid exceeding max in next line
             ui16_temp = (ui16_temp * 100) / ui8_pwm_duty_cycle_max;
             ui8_tx_buffer[15] = (uint8_t)ui16_temp;
 
             // motor speed in ERPS
             ui8_tx_buffer[16] = (uint8_t)(ui16_motor_speed_erps & 0xff);
             ui8_tx_buffer[17] = (uint8_t)(ui16_motor_speed_erps >> 8);
 
             // Controller data can be displayed as FOC angle on the display.
             // The type of data to display is selected in "torque angle adj" parameter in "Torque" menu on display (range = 0...40).
             // Display converts the type of data value using an array and transmits the converted value in configuration frame buffer[52].
             // Controller retrieves the original type of data value 0...40 and stores it in ui8_mon_id_for_foc.
             // Display applies a ratio *14/10 on each received value prior to display it,
             // so we convert the value before sending to get nearly the expected value on the display.
             ui8_tx_buffer[18] = get_monitor_value_for_foc(ui8_mon_id_for_foc); // FOC (already scaled)
 
             // system state:
             // a soft current protection is shown with the existing overcurrent flag, only while it limits the duty (ui8_m_system_state itself is not changed)
             ui8_tx_buffer[19] = ui8_m_system_state | (systick_current_limit_active() ? ERROR_BATTERY_OVERCURRENT : 0);
 
             // Controller data can be displayed as "motor current" on main screen from display.
             // The type of data to display is selected in "coaster brake ADC" parameter in "Torque" menu on display (range = 5...40).
             // Display transmits the selected data type value in configuration frame buffer[81].
             // Controller retrieves the type of data value 5...40 and stores it in ui8_mon_id_for_motor_current.
             // Display applies a ratio *2 on each received value and displays 1 decimal (so 50 in buffer becomes 10.0),
             // so we convert the value before sending to get the most meaningful value on the display.
             // See current_protection.h for more details on conversion and data types.
             // Initially it was "motor_current_x5" -------- Reused to transmit a second selected field (see also tx_buffer[18] for the other).
             ui8_tx_buffer[20] = get_monitor_value_for_motor_current(ui8_mon_id_for_motor_current); // Motor current (already scaled)
 
             // wheel_speed_sensor_tick_counter
             ui8_tx_buffer[21] = (uint8_t)(ui32_wheel_speed_sensor_ticks_total & 0xff);
             ui8_tx_buffer[22] = (uint8_t)((ui32_wheel_speed_sensor_ticks_total >> 8) & 0xff);
             ui8_tx_buffer[23] = (uint8_t)((ui32_wheel_speed_sensor_ticks_total >> 16) & 0xff);
 
             // pedal torque delta:
             // used in OSF to calculate assistance in all modes (except cadence) taking care of normalized scale, curve and boost;
             // transmitted to display only as information (in 860C display, it is named ui16_adc_pedal_torque_delta_boost)
             ui8_tx_buffer[24] = (uint8_t)(ui16_adc_pedal_torque_delta & 0xff);
             ui8_tx_buffer[25] = (uint8_t)(ui16_adc_pedal_torque_delta >> 8);
 
             // first 8 bits of filtered battery current
             ui8_tx_buffer[26] = ui8_adc_battery_current_filtered;
 
             ui8_len += 24;
             break;
 
         // set configurations
         case COMM_FRAME_TYPE_CONFIGURATIONS:
             // disable the motor to avoid a kick of the motor while configurations are changed;
             // the motor will be enabled again in ebike_control_motor()
             motor_disable_pwm();
             ui8_motor_enabled = 0;
             ui8_m_system_state |= ERROR_NOT_INIT;
             ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_START_DELAY;
             ui8_m_motor_init_status = MOTOR_INIT_STATUS_GOT_CONFIG;
 
             // battery low voltage cut-off x10
             ui16_battery_low_voltage_cut_off_x10 = (((uint16_t)ui8_rx_buffer[4]) << 8) + ((uint16_t)ui8_rx_buffer[3]);
 
             // set low voltage cutoff (10 bit)
             ui16_adc_voltage_cut_off = (ui16_battery_low_voltage_cut_off_x10 * 100U) / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
 
             // set low voltage shutdown (10 bit)
             ui16_adc_voltage_shutdown = ui16_adc_voltage_cut_off - DIFFERENCE_CUT_OFF_SHUTDOWN_10_BIT;
 
             // wheel perimeter
             ui16_wheel_perimeter = (((uint16_t)ui8_rx_buffer[6]) << 8) + ((uint16_t)ui8_rx_buffer[5]);
 
             // battery max current
             ui8_battery_current_max = ui8_rx_buffer[7];
             update_current_limits(); // the battery limit has changed
 
             ui8_temp = ui8_rx_buffer[8];
             ui8_startup_boost_enabled = ui8_temp & 1;
             ui8_startup_boost_at_zero = (ui8_temp & 2) >> 1;
             ui8_smooth_start_enabled = (ui8_temp & 4) >> 2;
             ui8_torque_sensor_calibration_enabled = (ui8_temp & 8) >> 3;
             ui8_assist_with_error_enabled = (ui8_temp & 16) >> 4;
             ui8_assist_without_pedal_rotation_enabled = (ui8_temp & 32) >> 5;
             ui8_eMTB_based_on_power = (ui8_temp & 128) >> 7;
 
             ui8_startup_boost_cadence_step = ui8_rx_buffer[11]; // not used currently
 
             // motor over temperature min/max value limits repurposed for throttle min/max
             ui8_throttle_min = ui8_rx_buffer[12];
             ui8_throttle_max = ui8_rx_buffer[13];
 
             // motor acceleration adjustment -> duty cycle ramp up inverse step default
             ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8(ui8_rx_buffer[14],
                 0, 100, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
 
             // motor deceleration adjustment -> duty cycle ramp down inverse step default
             ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8(ui8_rx_buffer[15],
                 0, 100, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
 
             // Torque ADC offset adjustment (0 / 34): reused for checks at power on and deadzone threshold
             ui8_adc_pedal_torque_offset_adj = ui8_rx_buffer[50];
 
             // Torque ADC range adjustment (0 / 40): reused as knee point percentage
             ui8_pedal_torque_knee_adc_percent = ui8_rx_buffer[51];
 
             // Torque ADC angle adjustment on display side: 41 values in an array;
             // reused to select a data field to transmit in buffer[18] and display as "FOC" in terminal screen
             ui8_mon_id_for_foc = get_torque_angle_index(ui8_rx_buffer[52]);
 
             // Smooth start counter set
             ui8_smooth_start_counter_set = map_ui8(ui8_rx_buffer[55],
                 0, 100, 255, SMOOTH_START_RAMP_MIN);
 
             // overcurrent check delay
             ui8_battery_overcurrent_delay = ui8_rx_buffer[57];
 
             // for old display version
             if (ui8_rx_buffer[56] < 0x50) {
                 ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
                 ui8_battery_overcurrent_delay = 2; // * 25ms
             }
 
             // pedal torque adc offset min, max, for check calibration
             ui16_adc_pedal_torque_offset_set = (((uint16_t)ui8_rx_buffer[77]) << 8) + ((uint16_t)ui8_rx_buffer[76]);
             ui16_adc_pedal_torque_offset_min = ui16_adc_pedal_torque_offset_set - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
             ui16_adc_pedal_torque_offset_max = ui16_adc_pedal_torque_offset_set + ui8_adc_pedal_torque_offset_adj; // in new logic offset_init may not exceed offset_set + adj
 
             // pedal torque range (Right ADC8 - Right ADC1, weight=max); used to calculate ADC max (adding the offset)
             ui16_adc_pedal_torque_range = (((uint16_t)ui8_rx_buffer[79]) << 8) + ((uint16_t)ui8_rx_buffer[78]);
             // a range of 0 (corrupted configuration) is rejected later (range < 50 => ui8_pedal_torque_parameters_error); avoid division by 0
             if (ui16_adc_pedal_torque_range > 0U) {
                 ui16_adc_pedal_torque_range_ingrease_x100 = (ADC_TORQUE_SENSOR_RANGE_TARGET * 50) / ui16_adc_pedal_torque_range; // / 2 * 100
             }
 
             ui8_temp = ui8_rx_buffer[80];
             ui8_field_weakening_feature_enabled = (ui8_temp & 2) >> 1;
             ui8_coaster_brake_enabled = (ui8_temp & 4) >> 2;
 
             // if coaster brake enabled, enforce smooth start min/default
             if (ui8_coaster_brake_enabled && (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT)) {
                 ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
             }
             ui8_smooth_start_counter_set_temp = ui8_smooth_start_counter_set;
 
             // coaster brake threshold parameter on display (range 5...40):
             // reused to select a data field to transmit in buffer[20] and display as "motor current" on main screen
             ui8_mon_id_for_motor_current = ui8_rx_buffer[81];
 
             // lights configuration
             ui8_lights_configuration = ui8_rx_buffer[82];
 
             // torque sensor adc step (default 67 calibration disabled, default 34 calibration enabled)
             ui8_pedal_torque_per_10_bit_ADC_step_x100 = ui8_rx_buffer[83];
 
             // torque sensor ADC threshold for assist without pedal rotation
             if (ui8_assist_without_pedal_rotation_enabled) {
                 ui8_assist_without_pedal_rotation_threshold = ui8_rx_buffer[84];
                 if (ui8_assist_without_pedal_rotation_threshold > 100) {
                     ui8_assist_without_pedal_rotation_threshold = 100;
                 }
             } else {
                 ui8_assist_without_pedal_rotation_threshold = 0;
             }
 
             pedal_torque_update_linearisation_parameters(); // update all parameters used to linearise and normalise ADC torque value
             decode_assist_parameter(ui8_riding_mode_parameter, 0); // 0 is the lut used for all assist mode
             decode_assist_parameter(ui8_hybrid_torque_parameter, 1); // 1 is the lut with POWER used for hybrid assist mode
             break;
 
         // firmware version
         case COMM_FRAME_TYPE_FIRMWARE_VERSION:
             ui8_tx_buffer[3] = ui8_m_system_state;
             ui8_tx_buffer[4] = 0;
             ui8_tx_buffer[5] = 21;
             ui8_tx_buffer[6] = 51;
             ui8_len += 4;
             break;
 
         case COMM_FRAME_TYPE_ALIVE:
             // nothing to add
             break;
 
         case COMM_FRAME_TYPE_STATUS:
             ui8_tx_buffer[3] = ui8_m_motor_init_status;
             ui8_len += 1;
             break;
 
         default:
             break;
     }
 
     ui8_tx_buffer[1] = ui8_len;
 
     // prepare crc of the package
     ui16_crc_tx = 0xffff;
     for (uint8_t ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
         crc16(ui8_tx_buffer[ui8_i], &ui16_crc_tx);
     }
     ui8_tx_buffer[ui8_len] = (uint8_t)(ui16_crc_tx & 0xff);
     ui8_tx_buffer[ui8_len + 1] = (uint8_t)(ui16_crc_tx >> 8) & 0xff;
 
     // send the buffer on uart if TX FIFO has enough free space
     if ((30 - XMC_USIC_CH_TXFIFO_GetLevel(CYBSP_DEBUG_UART_HW)) >= (ui8_len + 2)) {
         for (uint8_t i = 0; i < (ui8_len + 2); i++) {
             XMC_USIC_CH_TXFIFO_PutData(CYBSP_DEBUG_UART_HW, (uint16_t)ui8_tx_buffer[i]);
         }
     }
 
     // get ready to get next package
     ui8_received_package_flag = 0;
 }
 
 // Retourne l'index (0 à 40) correspondant à la valeur exacte, ou 255 si non trouvée.
 static uint8_t get_torque_angle_index(uint8_t val) {
     // 1. Cas rapide (O(1)) : couvre les index 19 à 40 (valeurs 37 à 16)
     if (val <= 37) {
         if (val >= 16) {
             return 56 - val;
         }
         return 255; // Hors limites (< 16)
     }
 
     // 2. Arbre de recherche binaire pour les index 0 à 18 (valeurs 39 à 160)
     // Pivot central : index 9 (valeur 66)
     if (val >= 66) {
         if (val >= 96) { // Index 0 à 4
             if (val >= 120) {
                 if (val == 160) return 0;
                 if (val == 138) return 1;
                 if (val == 120) return 2;
             } else {
                 if (val == 107) return 3;
                 if (val == 96)  return 4;
             }
         } else { // Index 5 à 9
             if (val >= 74) {
                 if (val == 88) return 5;
                 if (val == 80) return 6;
                 if (val == 74) return 7;
             } else {
                 if (val == 70) return 8;
                 if (val == 66) return 9;
             }
         }
     } else { // Index 10 à 18 (valeurs 39 à 63)
         if (val >= 50) { // Index 10 à 14
             if (val >= 56) {
                 if (val == 63) return 10;
                 if (val == 59) return 11;
                 if (val == 56) return 12;
             } else {
                 if (val == 52) return 13;
                 if (val == 50) return 14;
             }
         } else { // Index 15 à 18
             if (val >= 44) {
                 if (val == 47) return 15;
                 if (val == 44) return 16;
             } else {
                 if (val == 42) return 17;
                 if (val == 39) return 18;
             }
         }
     }
     return 255; // Valeur intermédiaire non présente dans le tableau
 }
 
 #endif /* !USE_TSDZ8_VLCD5_VERSION */
 