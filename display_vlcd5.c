/*
 * Display driver for VLCD5 / VLCD6 / XH18 / EKD01 (TSDZ8 OSF)
 * Translates Flash config, EEPROM state, and button actions into the unified motor interface.
 */

 #include "main.h"

 #ifdef USE_TSDZ8_VLCD5_VERSION
 
 #include "cybsp.h"
 #include "cy_utils.h"
 #include "display_interface.h"
 #include "ebike_app.h"
 #include "config_tsdz8.h"
 #include "eeprom.h"
 #include "motor.h"
 #include "adc.h"
 #include "systick.h"
 #include "common.h"
 #include "current_protection.h"
 
 struct_configuration_variables m_configuration_variables;
 
 struct_configuration_variables* get_configuration_variables(void)
 {
     return (struct_configuration_variables*)&m_configuration_variables;
 }
 
 // Display menu & button state
 static uint8_t ui8_assist_level = ECO;
 static uint8_t ui8_assist_level_temp = ECO;
 static uint8_t ui8_assist_level_5_flag = 0;
 static uint8_t ui8_riding_mode_temp = 0;
 static uint8_t ui8_lights_flag = 0;
 static uint8_t ui8_lights_on_5s = 0;
 static uint8_t ui8_menu_flag = 0;
 static uint8_t ui8_menu_index = 0;
 static uint8_t ui8_data_index = 0;
 static uint8_t ui8_menu_counter = 0;
 static uint8_t ui8_display_function_code = 0;
 static uint8_t ui8_display_function_code_temp = 0;
 static uint8_t ui8_menu_function_enabled = 0;
 static uint8_t ui8_display_data_enabled = 0;
 static uint16_t ui16_display_data = 0;
 static uint16_t ui16_data_value = 0;
 static uint8_t ui8_auto_display_data_flag = 0;
 static uint8_t ui8_auto_display_data_status = 0;
 uint8_t ui8_auto_data_number_display;
 static uint16_t ui16_display_data_factor = 0;
 uint8_t ui8_delay_display_function;
 uint8_t ui8_display_data_on_startup;
 uint8_t ui8_set_parameter_enabled_temp;
 uint8_t ui8_auto_display_data_enabled_temp;
 uint8_t ui8_street_mode_enabled_temp;
 uint8_t ui8_torque_sensor_adv_enabled_temp;
 uint8_t ui8_assist_without_pedal_rotation_temp;
 uint8_t ui8_walk_assist_enabled_array[2];
 static uint8_t ui8_display_riding_mode = 0;
 static uint8_t ui8_display_lights_configuration = 0;
 static uint8_t ui8_display_alternative_lights_configuration = 0;
 static uint8_t ui8_display_function_status[3][5];
 uint8_t ui8_lights_configuration_2;
 uint8_t ui8_lights_configuration_3;
 uint8_t ui8_lights_configuration_temp;
 
 // System & OEM wheel speed
 static uint8_t ui8_lights_button_flag = 0;
 static uint8_t ui8_display_ready_flag = 0;
 static uint8_t ui8_startup_flag = 0;
 static uint16_t ui16_oem_wheel_speed_time = 0;
 static uint8_t ui8_oem_wheel_diameter = 0;
 //uint32_t ui32_odometer_compensation_mm = ZERO_ODOMETER_COMPENSATION; // not used anymore
 
 // Battery & SOC
 static uint16_t ui16_battery_voltage_filtered_x10 = 0;
 static uint16_t ui16_battery_voltage_calibrated_x10 = 0;
 volatile uint16_t ui16_battery_voltage_soc_filtered_x10 = 0;
 static uint16_t ui16_battery_power_x10 = 0;
 static uint16_t ui16_battery_power_filtered_x10 = 0;
 uint16_t ui16_actual_battery_capacity;
 static uint32_t ui32_wh_x10 = 0;
 static uint32_t ui32_wh_sum_x10 = 0;
 volatile uint32_t ui32_wh_offset_x10 = 0;
 static uint32_t ui32_wh_since_power_on_x10 = 0;
 volatile uint16_t ui16_battery_SOC_percentage_x10 = 0;
 static uint8_t ui8_battery_state_of_charge = 0;
 static uint16_t ui16_battery_no_load_voltage_filtered_x10 = 0;
 static uint8_t ui8_battery_current_filtered_x10 = 0;
 static uint16_t ui16_duty_cycle_percent = 0;
 static uint16_t ui16_human_power_filtered_x10 = 0;
 
 // Arrays & config parameters
 uint8_t ui8_motor_deceleration;
 uint8_t ui8_pedal_torque_per_10_bit_ADC_step_calc_x100;
 uint8_t ui8_torque_sensor_calibrated;
 uint8_t ui8_pedal_torque_per_10_bit_ADC_step_advanced_x100;
 uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100_array[2];
 uint8_t ui8_wheel_speed_max_array[2];
 uint8_t ui8_throttle_mode_array[2];
 uint8_t ui8_cruise_threshold_speed_x10_array[2];
 uint8_t ui8_startup_boost_enabled_temp;
 uint8_t ui8_walk_assist_flag = 0;
 uint8_t ui8_cruise_button_flag = 0;
 uint8_t ui8_temp_celcius = 0;
 
 uint8_t ui8_data_index_array[DATA_INDEX_ARRAY_DIM];
 uint8_t ui8_delay_display_array[DATA_INDEX_ARRAY_DIM];
 uint8_t ui8_riding_mode_parameter_array[8][5];
 
 // UART buffers
 static volatile uint8_t ui8_received_package_flag = 0;
 static volatile uint8_t ui8_rx_buffer[UART_RX_BUFFER_LEN];
 static volatile uint8_t ui8_rx_counter = 0;
 static volatile uint8_t ui8_tx_buffer[UART_TX_BUFFER_LEN];
 static volatile uint8_t ui8_state_machine = 0;
 static volatile uint8_t ui8_working_status = 0;
 static volatile uint8_t ui8_display_fault_code = 0;
 
 // Internal helper prototypes
 static void uart_receive_package_100ms(void);
 static void calc_oem_wheel_speed(void);
 static void calc_watt_hours_used(void);
 static void check_battery_soc(void);
 static uint16_t read_battery_soc(void);
 static uint16_t calc_battery_soc_x10(uint16_t offset, uint16_t step, uint16_t max_v, uint16_t min_v);
 static void sync_motor_interface_parameters(void);
 
 void display_init(void)
 {
    // Reconfigure UART from default 19200 baud (860C) to 9600 baud (VLCD5 / VLCD6 / XH18 / EKD01)
    // Stop UART channel, reconfigure baudrate to 9600 bps, flush RX FIFO, and restart
    XMC_UART_CH_Stop(CYBSP_DEBUG_UART_HW);
    XMC_UART_CH_SetBaudrate(CYBSP_DEBUG_UART_HW, 9600U, 16U);
    XMC_USIC_CH_RXFIFO_Flush(CYBSP_DEBUG_UART_HW);
    XMC_UART_CH_Start(CYBSP_DEBUG_UART_HW);

    upload_m_config();       // Load Java Configurator parameters from Flash (if main_version matches)
     m_configuration_init();  // Load persistent display settings from Flash EEPROM (or initialize defaults)
     init_extra_fields_config();
 
     // Minimum menu display delay of 7.0s for VLCD6 / 850C / EKD01 displays
     if ((m_config.enable_vlcd6) || (m_config.enable_850c) || (m_config.enable_ekd01)) {
         if (ui8_delay_display_function < 70) {
             ui8_delay_display_function = 70;
         }
     }
 
     // Populate unified motor interface configuration from Flash & EEPROM
     ui16_battery_low_voltage_cut_off_x10 = m_configuration_variables.ui16_battery_low_voltage_cut_off_x10;
     ui16_adc_voltage_cut_off = ((uint32_t)ui16_battery_low_voltage_cut_off_x10 * 100U) / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
     ui16_adc_voltage_shutdown = ui16_adc_voltage_cut_off - DIFFERENCE_CUT_OFF_SHUTDOWN_10_BIT;
 
     ui16_wheel_perimeter = m_configuration_variables.ui16_wheel_perimeter;
     ui8_battery_current_max = m_configuration_variables.ui8_battery_current_max;
     ui8_battery_overcurrent_delay = m_config.overcurrent_delay;
     ui8_field_weakening_feature_enabled = m_config.field_weakening_enabled;
     ui8_coaster_brake_enabled = m_config.coaster_brake_enabled;
     ui8_torque_sensor_calibration_enabled = m_config.torque_sensor_calibrated;
 
     ui8_throttle_min = m_config.adc_throttle_min_value;
     ui8_throttle_max = m_config.adc_throttle_max_value;
 
     if (ui8_assist_without_pedal_rotation_threshold > 100) {
         ui8_assist_without_pedal_rotation_threshold = 100;
     }
 
     // Convert user acceleration & deceleration percentages (0..100%) to PWM inverse ramp steps
     ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8(m_config.motor_acceleration,
         0, 100, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT, PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);
 
     ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8(m_config.motor_deceleration,
         0, 100, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT, PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
 
     // Smooth start ramp counter (enforced >= default if coaster brake is enabled)
     ui8_smooth_start_counter_set = map_ui8(m_config.smooth_start_set_percent,
         0, 100, 255, SMOOTH_START_RAMP_MIN);
     if (ui8_coaster_brake_enabled && (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT)) {
         ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
     }
     ui8_smooth_start_counter_set_temp = ui8_smooth_start_counter_set;
     ui8_smooth_start_enabled = m_config.smooth_start_enabled;
 
     // Torque sensor ADC step table: [0] = standard step (46), [1] = advanced/calibrated step (34)
     ui8_pedal_torque_per_10_bit_ADC_step_x100_array[0] = m_config.pedal_torque_per_10_bit_adc_step_x100;
     ui8_pedal_torque_per_10_bit_ADC_step_x100_array[1] = ui8_torque_sensor_calibrated
         ? m_config.pedal_torque_per_10_bit_adc_step_adv_x100
         : m_config.pedal_torque_per_10_bit_adc_step_x100;
     ui8_pedal_torque_per_10_bit_ADC_step_advanced_x100 = m_config.pedal_torque_per_10_bit_adc_step_adv_x100;
 
     // Two-segment torque sensor linearisation parameters for unified motor core
     ui8_adc_pedal_torque_offset_adj = m_config.pedal_torque_adc_offset_adj; // deadzone threshold (0..160 scale)
     ui8_pedal_torque_knee_adc_percent = m_config.pedal_torque_adc_range_adj; // knee point percentage (1..34%)
     ui16_adc_pedal_torque_offset_set = m_config.pedal_torque_adc_offset;
     ui16_adc_pedal_torque_offset_min = ui16_adc_pedal_torque_offset_set - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
     ui16_adc_pedal_torque_offset_max = ui16_adc_pedal_torque_offset_set + ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
     ui16_adc_pedal_torque_range = m_config.pedal_torque_adc_max - m_config.pedal_torque_adc_offset;
     if (ui16_adc_pedal_torque_range > 0U) {
         ui16_adc_pedal_torque_range_ingrease_x100 = (ADC_TORQUE_SENSOR_RANGE_TARGET * 50) / ui16_adc_pedal_torque_range;
     }
     ui8_pedal_torque_per_10_bit_ADC_step_x100 = ui8_pedal_torque_per_10_bit_ADC_step_x100_array[m_configuration_variables.ui8_torque_sensor_adv_enabled];
     pedal_torque_update_linearisation_parameters();
 
     // Restore startup display menu states from EEPROM
     ui8_display_function_status[0][OFF] = m_configuration_variables.ui8_set_parameter_enabled;
     ui8_display_function_status[1][OFF] = m_configuration_variables.ui8_auto_display_data_enabled;
     ui8_display_function_status[0][ECO] = m_configuration_variables.ui8_street_mode_enabled;
     ui8_display_function_status[1][ECO] = m_configuration_variables.ui8_startup_boost_enabled;
     ui8_display_function_status[2][ECO] = m_configuration_variables.ui8_torque_sensor_adv_enabled;
     ui8_display_function_status[1][TURBO] = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
     ui8_display_function_status[2][TURBO] = m_configuration_variables.ui8_assist_with_error_enabled;
     ui8_display_riding_mode = m_configuration_variables.ui8_riding_mode;
     ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
 
     // Restore saved battery SOC (%) and compute initial Wh offset
     ui16_battery_SOC_percentage_x10 = ((uint16_t)m_configuration_variables.ui8_battery_SOC_percentage_8b) << 2;
     if (ui16_battery_SOC_percentage_x10 > 0U) {
         ui32_wh_offset_x10 = ((uint32_t)(1000 - ui16_battery_SOC_percentage_x10) * ui16_actual_battery_capacity) / 100;
     }
 
     if (m_config.data_display_on_startup) {
         ui8_display_data_enabled = 1;
     }
 
     sync_motor_interface_parameters();
     update_current_limits();
 
     // Trigger 1s motor init delay (same state machine as 860C)
     ui8_m_system_state |= ERROR_NOT_INIT;
     ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_START_DELAY;
     ui8_m_motor_init_status = MOTOR_INIT_STATUS_GOT_CONFIG;
 }
 
 void display_fill_rx_buffer(void)
 {
    if (ui8_received_package_flag) return; // do not overwrite a frame not yet processed

    if (XMC_USIC_CH_RXFIFO_IsEmpty(CYBSP_DEBUG_UART_HW)) return;
 
     // Read incoming byte from OEM display (7-byte frame starting with RX_STX = 0x59)
     uint8_t ui8_byte_received = (uint8_t)XMC_USIC_CH_RXFIFO_GetData(CYBSP_DEBUG_UART_HW);
     switch (ui8_state_machine) {
         case 0:
             if (ui8_byte_received == RX_STX) {
                 ui8_rx_buffer[0] = ui8_byte_received;
                 ui8_rx_counter = 1;
                 ui8_state_machine = 1;
             } else {
                 ui8_rx_counter = 0;
                 ui8_state_machine = 0;
             }
             break;
 
         case 1:
             ui8_rx_buffer[ui8_rx_counter++] = ui8_byte_received;
             if (ui8_rx_counter >= UART_RX_BUFFER_LEN) {
                 ui8_rx_counter = 0;
                 ui8_state_machine = 0;
                 ui8_received_package_flag = 1; // full 7-byte package ready
             }
             break;
 
         default:
             break;
     }
 }
 
 void display_process_rx(void)
 {
     // Called every 50ms by ebike_app_controller -> divide by 2 to keep 100ms VLCD5 timing
     static uint8_t ui8_rx_div2 = 0;
     if (++ui8_rx_div2 & 0x01) {
         uart_receive_package_100ms();
     }
 }
 
 // Translates VLCD5 assist levels, street/offroad toggle, throttle mode, and menu settings
 // into the unified variables expected by ebike_app.c (emulating 860C display logic)
 static void sync_motor_interface_parameters(void)
 {
     uint8_t street = m_configuration_variables.ui8_street_mode_enabled ? 1 : 0;
 
     // 1. Assist active flag & riding mode
     ui8_assist_level_flag = (ui8_assist_level != OFF) ? 1 : 0;
     ui8_riding_mode = m_configuration_variables.ui8_riding_mode;
 
     // 2. Riding mode parameter (0..249) & Hybrid torque parameter
     uint8_t mode_idx = (ui8_riding_mode > 0) ? (ui8_riding_mode - 1) : 0;
     if (mode_idx > 7) mode_idx = 0;
 
     ui8_riding_mode_parameter = ui8_riding_mode_parameter_array[mode_idx][ui8_assist_level];
     if (m_config.assist_level_5_mode && ui8_assist_level_5_flag) {
         ui8_riding_mode_parameter = (uint8_t)(((uint16_t)ui8_riding_mode_parameter * m_config.assist_level_5_percent) / 100U);
     }
 
     // For Hybrid mode, LUT 0 uses Power parameter and LUT 1 uses Torque parameter
     ui8_hybrid_torque_parameter = ui8_riding_mode_parameter_array[TORQUE_ASSIST_MODE - 1][ui8_assist_level];
 
     // Walk assist speed target (in 0.1 km/h)
     ui8_walk_assist_parameter = ui8_riding_mode_parameter_array[WALK_ASSIST_MODE - 1][ui8_assist_level];
 
     // Recompute 161-entry torque -> current LUTs only when parameters change
     static uint8_t prev_param_0 = 255;
     static uint8_t prev_param_1 = 255;
     if (ui8_riding_mode_parameter != prev_param_0) {
         prev_param_0 = ui8_riding_mode_parameter;
         decode_assist_parameter(ui8_riding_mode_parameter, 0);
     }
     if (ui8_hybrid_torque_parameter != prev_param_1) {
         prev_param_1 = ui8_hybrid_torque_parameter;
         decode_assist_parameter(ui8_hybrid_torque_parameter, 1);
     }
 
     // 3. Cruise mode threshold & automatic fallback to Cadence Assist below threshold
     uint8_t cruise_thresh = ui8_cruise_threshold_speed_x10_array[street];
     ui8_cruise_legal = m_config.cruise_mode_walk_enabled ? 0 : 1;
     if (ui8_riding_mode == CRUISE_MODE) {
         bool cruise_allowed = m_config.cruise_mode_enabled && (!street || m_config.street_mode_cruise_enabled);
         bool speed_ok = (ui16_wheel_speed_x10 >= cruise_thresh);
         bool pedal_or_btn_ok = (ui8_pedal_cadence_RPM > 0U) || (m_config.cruise_mode_walk_enabled && m_config.enable_brake_sensor && ui8_cruise_button_flag);
         if (!cruise_allowed || !speed_ok || !pedal_or_btn_ok) {
             ui8_riding_mode = CADENCE_ASSIST_MODE;
             ui8_riding_mode_parameter = ui8_riding_mode_parameter_array[CADENCE_ASSIST_MODE - 1][ui8_assist_level];
         }
     }

     // VLCD5 cruise: target speed is given by the assist level (CRUISE_TARGET_SPEED_LEVEL_x, in km/h).
     // The target follows assist level changes while cruise is active.
     ui16_wheel_speed_target_received_x10 = (uint16_t)ui8_riding_mode_parameter_array[CRUISE_MODE - 1][ui8_assist_level] * 10U; 

    // 4. Throttle configuration mapping (Street vs Offroad)
     uint8_t throttle_mode = m_config.throttle_mode ? ui8_throttle_mode_array[street] : DISABLED;
     ui8_optional_ADC_function = (throttle_mode != DISABLED) ? THROTTLE_CONTROL : NOT_IN_USE;
     ui8_throttle_feature_enabled = (throttle_mode != DISABLED) ? 1 : 0;
     ui8_throttle_legal = ((throttle_mode == PEDALING) || ((throttle_mode == W_O_P_6KM_H_AND_PEDALING) && (ui16_wheel_speed_x10 > WALK_ASSIST_THRESHOLD_SPEED_X10))) ? 1 : 0;
 
     // 5. Speed limit mapping (including Walk Assist, Startup Assist, and 6 km/h Throttle mode)
     if ((ui8_riding_mode == WALK_ASSIST_MODE) || (ui8_startup_assist_flag)) {
         ui8_wheel_speed_max = WALK_ASSIST_THRESHOLD_SPEED;
     } else if ((throttle_mode == W_O_P_6KM_H_ONLY) && (ui8_throttle_adc_in > 0)) {
         ui8_wheel_speed_max = WALK_ASSIST_THRESHOLD_SPEED;
     } else {
         ui8_wheel_speed_max = ui8_wheel_speed_max_array[street];
     }
 
     // 6. Power limit mapping (Street vs Offroad, converted to multiples of 25 W)
     uint16_t max_power_w = (street && m_config.street_mode_power_limit_enabled)
         ? m_config.street_mode_power_limit
         : m_config.target_max_battery_power;
     ui8_target_battery_max_power_div25 = (uint8_t)(max_power_w / 25U);
     if (ui8_target_battery_max_power_div25 > CPROT_HW_POWER_MAX_DIV25) {
         ui8_target_battery_max_power_div25 = CPROT_HW_POWER_MAX_DIV25;
     }
 
     // 7. Lights, Errors & Torque sensor ADC step (switches between standard 46 and advanced 34)
     ui8_lights_configuration = m_configuration_variables.ui8_lights_configuration;
     ui8_assist_without_pedal_rotation_enabled = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
     ui8_assist_with_error_enabled = m_configuration_variables.ui8_assist_with_error_enabled;
     ui8_startup_boost_enabled = m_configuration_variables.ui8_startup_boost_enabled;
 
     uint8_t prev_adc_step = ui8_pedal_torque_per_10_bit_ADC_step_x100;
     ui8_pedal_torque_per_10_bit_ADC_step_x100 = ui8_pedal_torque_per_10_bit_ADC_step_x100_array[m_configuration_variables.ui8_torque_sensor_adv_enabled];
     if (ui8_pedal_torque_per_10_bit_ADC_step_x100 != prev_adc_step) {
         pedal_torque_update_linearisation_parameters();
     }
 }
 
 static void uart_receive_package_100ms(void)
{
    uint8_t ui8_rx_check_code;
    uint8_t ui8_assist_level_mask;
    static uint8_t no_rx_counter = 0;
    static uint8_t ui8_lights_counter = 0;
    static uint8_t ui8_walk_assist_button_pressed = 0;
    static uint8_t ui8_walk_assist_debounce_flag = 0;
    static uint8_t ui8_walk_assist_debounce_counter = 0;
    static uint8_t ui8_walk_assist_level = 0;

    ui8_walk_assist_debounce_counter++;
    no_rx_counter++;
    ui8_lights_counter++;
    ui8_menu_counter++;

    if (ui8_received_package_flag) {
        // Verify checksum (sum of bytes 0..5 == byte 6)
        ui8_rx_check_code = 0x00;
        for (uint8_t i = 0; i < RX_CHECK_CODE; i++) {
            ui8_rx_check_code += ui8_rx_buffer[i];
        }

        if (ui8_rx_check_code == ui8_rx_buffer[RX_CHECK_CODE]) {
            no_rx_counter = 0;
            ui8_lights_button_flag = ui8_rx_buffer[1] & 0x01;
            ui8_walk_assist_button_pressed = ui8_rx_buffer[1] & 0x20;
            ui8_assist_level_mask = ui8_rx_buffer[1] & 0xDE;
            ui8_assist_level_5_flag = 0;

            // Decode assist level button state from display
            switch (ui8_assist_level_mask) {
                case ASSIST_PEDAL_LEVEL0: ui8_assist_level = OFF; break;
                case ASSIST_PEDAL_LEVEL1: ui8_assist_level = ECO; break;
                case ASSIST_PEDAL_LEVEL2: ui8_assist_level = TOUR; break;
                case ASSIST_PEDAL_LEVEL3: ui8_assist_level = SPORT; break;
                case ASSIST_PEDAL_LEVEL4: ui8_assist_level = TURBO; break;
                case ASSIST_PEDAL_LEVEL01:
                    if (m_config.assist_level_5_mode == 1) {
                        ui8_assist_level = ECO;
                        ui8_assist_level_5_flag = 1;
                    } else if (m_config.assist_level_5_mode == 2) {
                        ui8_assist_level = TURBO;
                        ui8_assist_level_5_flag = 1;
                    }
                    break;
            }

            if (!ui8_display_ready_flag) {
                ui8_assist_level_temp = ui8_assist_level;
            }
            ui8_display_ready_flag = 1;

            // Lights button & hidden menu navigation (E02 / E03 / E04 codes via short light toggles)
            if (ui8_lights_button_flag) {
                if ((!ui8_lights_flag) && ((m_configuration_variables.ui8_set_parameter_enabled) || (ui8_assist_level == OFF))) {
                    if (!ui8_startup_flag) ui8_startup_flag = 1;
                    ui8_lights_on_5s = 1;

                    if (!ui8_menu_flag) {
                        ui8_menu_flag = 1;
                        if (++ui8_menu_index > 3) ui8_menu_index = 1;
                        ui8_display_alternative_lights_configuration = 0;

                        // Restore previous uncommitted menu toggle when cycling through E02 -> E03 -> E04
                        switch (ui8_assist_level) {
                            case OFF:
                                if (ui8_menu_index == 2) {
                                    m_configuration_variables.ui8_set_parameter_enabled = ui8_set_parameter_enabled_temp;
                                    ui8_display_function_status[0][OFF] = m_configuration_variables.ui8_set_parameter_enabled;
                                } else if (ui8_menu_index == 3) {
                                    m_configuration_variables.ui8_auto_display_data_enabled = ui8_auto_display_data_enabled_temp;
                                    ui8_display_function_status[1][OFF] = m_configuration_variables.ui8_auto_display_data_enabled;
                                }
                                break;
                            case ECO:
                                if (ui8_menu_index == 2) {
                                    m_configuration_variables.ui8_street_mode_enabled = ui8_street_mode_enabled_temp;
                                    ui8_display_function_status[0][ECO] = m_configuration_variables.ui8_street_mode_enabled;
                                } else if (ui8_menu_index == 3) {
                                    m_configuration_variables.ui8_startup_boost_enabled = ui8_startup_boost_enabled_temp;
                                    ui8_display_function_status[1][ECO] = m_configuration_variables.ui8_startup_boost_enabled;
                                    m_configuration_variables.ui8_torque_sensor_adv_enabled = ui8_torque_sensor_adv_enabled_temp;
                                    ui8_display_function_status[2][ECO] = m_configuration_variables.ui8_torque_sensor_adv_enabled;
                                }
                                break;
                            case TURBO:
                                if (ui8_menu_index == 2 && ui8_lights_configuration_2 == 9) {
                                    m_configuration_variables.ui8_lights_configuration = ui8_lights_configuration_temp;
                                    ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
                                    ui8_display_alternative_lights_configuration = 1;
                                } else if (ui8_menu_index == 3) {
                                    if (ui8_lights_configuration_2 == 9) {
                                        m_configuration_variables.ui8_assist_without_pedal_rotation_enabled = ui8_assist_without_pedal_rotation_temp;
                                        ui8_display_function_status[1][TURBO] = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
                                    } else {
                                        m_configuration_variables.ui8_lights_configuration = ui8_lights_configuration_temp;
                                        ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
                                    }
                                    if (ui8_lights_configuration_3 == 10) ui8_display_alternative_lights_configuration = 1;
                                }
                                break;
                        }

                        ui8_display_function_code = ui8_menu_index + 1; // E02, E03 or E04
                        ui8_display_function_code_temp = ui8_display_function_code;
                        ui8_display_data_enabled = 1;
                        ui8_lights_counter = 0;
                        ui8_menu_counter = 0;
                    }

                    // Timeout or assist level change exits menu and turns lights on normally
                    if ((ui8_lights_counter >= ui8_delay_display_function) || ((ui8_assist_level != ui8_assist_level_temp) && (!ui8_auto_display_data_flag))) {
                        ui8_lights_flag = 1;
                        ui8_lights_on_5s = 0;
                        ui8_menu_flag = 0;
                        ui8_menu_index = 0;
                        ui8_menu_counter = ui8_delay_display_function;
                        ui8_lights_counter = m_config.delay_menu_on;
                        ui8_display_function_code = NO_FUNCTION;
                    }
                } else {
                    ui8_lights_flag = 1;
                }
            } else {
                // Light button turned OFF while in menu -> validate & execute the selected menu option
                if (!ui8_lights_flag) {
                    if (ui8_menu_flag) {
                        ui8_menu_flag = 0;
                        ui8_lights_on_5s = 0;
                        ui8_menu_counter = 0;
                        ui8_menu_function_enabled = 1;
                    }
                } else {
                    ui8_lights_flag = 0;
                }
            }

            if ((ui8_menu_counter >= ui8_delay_display_function) || ((ui8_assist_level != ui8_assist_level_temp) && (!ui8_auto_display_data_flag))) {
                ui8_menu_flag = 0;
                ui8_menu_index = 0;
                ui8_menu_counter = ui8_delay_display_function;
                ui8_menu_function_enabled = 0;
                ui8_display_data_enabled = 0;
                ui8_display_function_code = NO_FUNCTION;
            }

            // Execute selected hidden menu option depending on assist level (OFF, ECO, TOUR, SPORT, TURBO)
            if (ui8_menu_function_enabled) {
                ui8_display_alternative_lights_configuration = 0;
                if (((m_configuration_variables.ui8_set_parameter_enabled) && (!ui8_assist_level_5_flag)) || (ui8_assist_level == OFF)) {
                    switch (ui8_assist_level) {
                        case OFF:
                            // E02: Set parameter enable | E03: Auto data display | E04: Save settings to Flash EEPROM
                            if (ui8_menu_index == 1) {
                                ui8_set_parameter_enabled_temp = m_configuration_variables.ui8_set_parameter_enabled;
                                m_configuration_variables.ui8_set_parameter_enabled = !m_configuration_variables.ui8_set_parameter_enabled;
                                ui8_display_function_status[0][OFF] = m_configuration_variables.ui8_set_parameter_enabled;
                            } else if (ui8_menu_index == 2) {
                                ui8_auto_display_data_enabled_temp = m_configuration_variables.ui8_auto_display_data_enabled;
                                m_configuration_variables.ui8_auto_display_data_enabled = !m_configuration_variables.ui8_auto_display_data_enabled;
                                ui8_display_function_status[1][OFF] = m_configuration_variables.ui8_auto_display_data_enabled;
                            } else if (ui8_menu_index == 3) {
                                EEPROM_write();
                            }
                            break;
                        case ECO:
                            // E02: Street/Offroad mode | E03: Startup boost | E04: Torque sensor advanced step (34 vs 46)
                            if (ui8_menu_index == 1) {
                                ui8_street_mode_enabled_temp = m_configuration_variables.ui8_street_mode_enabled;
                                m_configuration_variables.ui8_street_mode_enabled = !m_configuration_variables.ui8_street_mode_enabled;
                                ui8_display_function_status[0][ECO] = m_configuration_variables.ui8_street_mode_enabled;
                            } else if (ui8_menu_index == 2) {
                                ui8_startup_boost_enabled_temp = m_configuration_variables.ui8_startup_boost_enabled;
                                m_configuration_variables.ui8_startup_boost_enabled = !m_configuration_variables.ui8_startup_boost_enabled;
                                ui8_display_function_status[1][ECO] = m_configuration_variables.ui8_startup_boost_enabled;
                            } else if (ui8_menu_index == 3) {
                                ui8_torque_sensor_adv_enabled_temp = m_configuration_variables.ui8_torque_sensor_adv_enabled;
                                m_configuration_variables.ui8_torque_sensor_adv_enabled = !m_configuration_variables.ui8_torque_sensor_adv_enabled;
                                ui8_display_function_status[2][ECO] = m_configuration_variables.ui8_torque_sensor_adv_enabled;
                            }
                            break;
                        case TOUR:
                            // E02: Power mode | E03: Torque mode | E04: Cadence mode
                            if (ui8_menu_index == 1) m_configuration_variables.ui8_riding_mode = POWER_ASSIST_MODE;
                            else if (ui8_menu_index == 2) m_configuration_variables.ui8_riding_mode = TORQUE_ASSIST_MODE;
                            else if (ui8_menu_index == 3) m_configuration_variables.ui8_riding_mode = CADENCE_ASSIST_MODE;
                            ui8_display_riding_mode = m_configuration_variables.ui8_riding_mode;
                            break;
                        case SPORT:
                            // E02: eMTB mode | E03: Hybrid mode | E04: Cruise mode
                            if (ui8_menu_index == 1) m_configuration_variables.ui8_riding_mode = eMTB_ASSIST_MODE;
                            else if (ui8_menu_index == 2) m_configuration_variables.ui8_riding_mode = HYBRID_ASSIST_MODE;
                            else if (ui8_menu_index == 3) m_configuration_variables.ui8_riding_mode = CRUISE_MODE;
                            ui8_display_riding_mode = m_configuration_variables.ui8_riding_mode;
                            break;
                        case TURBO:
                            // E02/E03/E04: Lights configurations or Assist without pedal rotation / Assist with error
                            if (ui8_menu_index == 1) {
                                ui8_lights_configuration_temp = m_configuration_variables.ui8_lights_configuration;
                                m_configuration_variables.ui8_lights_configuration = (m_configuration_variables.ui8_lights_configuration != m_config.lights_configuration_on_startup)
                                    ? m_config.lights_configuration_on_startup : m_config.lights_configuration_1;
                            } else if (ui8_menu_index == 2) {
                                if (ui8_lights_configuration_2 == 9) {
                                    ui8_assist_without_pedal_rotation_temp = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
                                    m_configuration_variables.ui8_assist_without_pedal_rotation_enabled = !m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
                                    ui8_display_function_status[1][TURBO] = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
                                    ui8_display_alternative_lights_configuration = 1;
                                } else {
                                    m_configuration_variables.ui8_lights_configuration = m_config.lights_configuration_2;
                                    ui8_lights_configuration_temp = m_configuration_variables.ui8_lights_configuration;
                                }
                            } else if (ui8_menu_index == 3) {
                                if (ui8_lights_configuration_3 == 10) {
                                    m_configuration_variables.ui8_assist_with_error_enabled = !m_configuration_variables.ui8_assist_with_error_enabled;
                                    ui8_display_function_status[2][TURBO] = m_configuration_variables.ui8_assist_with_error_enabled;
                                    ui8_display_alternative_lights_configuration = 1;
                                } else {
                                    m_configuration_variables.ui8_lights_configuration = m_config.lights_configuration_3;
                                }
                            }
                            ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
                            break;
                    }
                    ui8_display_data_enabled = 1;
                }
            }

            if ((m_config.enable_vlcd5) || (m_config.enable_vlcd6) || (m_config.enable_ekd01)) {
                if (ui8_menu_flag) {
                    if (ui8_menu_counter >= c_DELAY_FUNCTION_STATUS) ui8_display_function_code = NO_FUNCTION;
                } else {
                    if ((ui8_menu_counter >= (m_config.delay_menu_on - c_DELAY_FUNCTION_STATUS)) &&
                        (ui8_menu_counter < m_config.delay_menu_on) && (ui8_menu_index > 0U)) {
                        ui8_display_function_code = ui8_display_function_code_temp;
                    } else {
                        ui8_display_function_code = NO_FUNCTION;
                    }
                }
            }
            ui8_menu_function_enabled = 0;

            // Walk assist, Startup assist, Cruise button & SOC reset on startup
            if ((ui8_walk_assist_button_pressed) && (!ui8_startup_flag)) {
                // Holding Walk button right at power-on resets battery SOC from current resting voltage
                ui16_battery_SOC_percentage_x10 = read_battery_soc();
                ui32_wh_offset_x10 = ((uint32_t)(1000 - ui16_battery_SOC_percentage_x10) * ui16_actual_battery_capacity) / 100;
                ui8_display_data_on_startup = 1;
                ui8_display_data_enabled = 1;
            }
            else if (m_configuration_variables.ui8_riding_mode == CRUISE_MODE) {
                ui8_cruise_button_flag = ((ui8_walk_assist_button_pressed) && (ui8_startup_flag)) ? 1 : 0;
            }
            else if (ui8_assist_level != OFF) {
                if (m_config.startup_assist_enabled) {
                    ui8_startup_assist_flag = ((ui8_walk_assist_button_pressed) && (ui8_startup_flag) && (!ui8_walk_assist_flag) && (ui8_lights_flag)) ? 1 : 0;
                }
                if (m_config.enable_walk_assist) {
                    if ((ui8_walk_assist_button_pressed) && (ui8_startup_flag) && (!ui8_startup_assist_flag)
                        && (ui8_walk_assist_enabled_array[m_configuration_variables.ui8_street_mode_enabled])) {
                        if (!ui8_walk_assist_flag) {
                            ui8_walk_assist_flag = 1;
                            ui8_riding_mode_temp = m_configuration_variables.ui8_riding_mode;
                            m_configuration_variables.ui8_riding_mode = WALK_ASSIST_MODE;
                        }
                    } else {
                        if ((m_config.walk_assist_debounce_enabled) && (m_config.enable_brake_sensor)) {
                            if (ui8_walk_assist_flag) {
                                if (!ui8_walk_assist_debounce_flag) {
                                    ui8_walk_assist_debounce_flag = 1;
                                    ui8_walk_assist_debounce_counter = 0;
                                    ui8_walk_assist_level = ui8_assist_level;
                                }
                                if ((ui8_walk_assist_debounce_counter >= m_config.walk_assist_debounce_time)
                                    || (ui8_assist_level != ui8_walk_assist_level) || (ui8_brake_state) || (m_configuration_variables.ui8_street_mode_enabled)) {
                                    m_configuration_variables.ui8_riding_mode = ui8_riding_mode_temp;
                                    ui8_walk_assist_flag = 0;
                                    ui8_walk_assist_debounce_flag = 0;
                                    ui8_walk_assist_speed_flag = 0;
                                }
                            }
                        } else {
                            if (ui8_walk_assist_flag) m_configuration_variables.ui8_riding_mode = ui8_riding_mode_temp;
                            ui8_walk_assist_flag = 0;
                            ui8_walk_assist_flag = 0;
                            ui8_walk_assist_debounce_flag = 0;
                            ui8_walk_assist_speed_flag = 0;
                        }
                    }
                }
            } else {
                ui8_startup_assist_flag = 0;
                ui8_walk_assist_flag = 0;
            }

            // Auto display data cycling (cycles through display_data_1..6 when lights are turned ON)
            if (m_configuration_variables.ui8_auto_display_data_enabled) {
                if ((ui8_lights_flag) && (ui8_menu_index == 0U) && (ui8_startup_flag)) {
                    if (!ui8_auto_display_data_flag) {
                        ui8_auto_display_data_flag = 1;
                        ui8_auto_display_data_status = 1;
                        ui8_display_data_enabled = 1;
                        ui8_menu_counter = 0;
                        ui8_data_index = 0;
                        ui8_assist_level_temp = ui8_assist_level;
                        ui8_delay_display_function = ui8_delay_display_array[ui8_data_index] ? ui8_delay_display_array[ui8_data_index] : m_config.delay_menu_on;
                    }
                    if (!ui8_delay_display_array[ui8_data_index]) ui8_menu_counter = 0;

                    if ((ui8_data_index + 1) < ui8_auto_data_number_display) {
                        if ((ui8_menu_counter >= (ui8_delay_display_function - 4)) || (ui8_assist_level != ui8_assist_level_temp)) {
                            ui8_menu_counter = 0;
                            ui8_data_index++;
                            ui8_delay_display_function = ui8_delay_display_array[ui8_data_index] ? ui8_delay_display_array[ui8_data_index] : m_config.delay_menu_on;
                        }
                    } else if (ui8_menu_counter >= ui8_delay_display_function) {
                        ui8_auto_display_data_status = 0;
                    }
                } else if (ui8_auto_display_data_flag) {
                    ui8_auto_display_data_flag = 0;
                    ui8_auto_display_data_status = 0;
                    ui8_display_data_enabled = 0;
                }
            }

            ui8_assist_level_temp = ui8_assist_level;

            if (m_config.enable_lights) {
                ui8_lights_state = ((ui8_lights_flag) || (ui8_lights_on_5s)) ? 1 : 0;
            }

            // Wheel diameter byte sent by display (used to encode wheel revolution time on speedometer digits)
            ui8_oem_wheel_diameter = ui8_rx_buffer[3];
            ui16_display_data_factor = (m_config.units_type ? 900U : 1435U) * ui8_oem_wheel_diameter;

            if (m_config.enable_wheel_max_speed_from_display) {
                ui8_wheel_speed_max_array[OFFROAD_MODE] = ui8_rx_buffer[5];
                if (ui8_wheel_speed_max_array[STREET_MODE] > ui8_wheel_speed_max_array[OFFROAD_MODE]) {
                    ui8_wheel_speed_max_array[STREET_MODE] = ui8_wheel_speed_max_array[OFFROAD_MODE];
                }
            }

            // Translate all VLCD5 states into the unified motor interface
            sync_motor_interface_parameters();
        }
        ui8_received_package_flag = 0;
    }

    // Safety: cut assistance if UART connection is lost for > 400ms
    if (no_rx_counter > 3) {
        ui8_assist_level = OFF;
        ui8_assist_level_flag = 0;
    }
}


static uint8_t ui8_config_version_error = 0;

// Verify that Flash configuration version matches firmware MAIN_CONFIGURATOR_VERSION.
// Called on every display_send_tx(), even when no display is connected, so that the motor stays blocked.
static void check_config_version(void)
{
    #if (USE_CONFIG_FROM_COMPILATION != 1)
    uint16_t *pConfig = (uint16_t *)ADDRESS_OF_M_CONFIG_FLASH;
    if (*pConfig != m_config.main_version) {
        ui8_config_version_error = 1;
        ui8_m_system_state |= ERROR_FATAL; // block motor
    }
    #endif
}

static uint8_t map_system_state_to_oem_fault(void)
{
    if (ui8_config_version_error) {
        return c_ERROR_MOTOR_CHECK;        // E09 on VLCD5 (E08 blinking on XH18)
    }
    // XMC1302 internal MCU temperature check (TSDZ8 has no external motor temperature sensor)
    uint32_t temp_k = XMC_SCU_CalcTemperature();
    ui8_temp_celcius = (temp_k > 273U) ? (uint8_t)(temp_k - 273U) : 0;
    if (ui8_temp_celcius > 80U) {
        return c_ERROR_OVERTEMPERATURE;    // E06
    }

    // Translate unified error bitmask into highest-priority OEM numeric error code
    uint8_t state = ui8_m_system_state & ~ERROR_NOT_INIT;
    if (state & ERROR_MOTOR_BLOCKED)       return c_ERROR_MOTOR_BLOCKED;
    if (state & ERROR_BATTERY_OVERCURRENT) return c_ERROR_BATTERY_OVERCURRENT;
    if (state & ERROR_THROTTLE)            return c_ERROR_THROTTLE;
    if (state & ERROR_TORQUE_SENSOR)       return c_ERROR_TORQUE_SENSOR;
    if (state & ERROR_CADENCE_SENSOR)      return c_ERROR_CADENCE_SENSOR;
    if (state & ERROR_SPEED_SENSOR)        return c_ERROR_SPEED_SENSOR; //
    if (state & ERROR_FATAL)               return c_ERROR_MOTOR_CHECK ; // 9

    return NO_FAULT;
}


// Division protected against 0: result 0 is sent as 0x0707 (= value 0 on the VLCD5)
static inline uint16_t div_or_zero(uint16_t ui16_num, uint16_t ui16_den)
{
    return (ui16_den != 0U) ? (uint16_t)(ui16_num / ui16_den) : 0U;
}


void display_send_tx(void)
{
    check_config_version();
    static uint8_t ui8_soc_saved_at_shutdown = 0;
    if ((ui8_voltage_shutdown_flag) && (!ui8_soc_saved_at_shutdown)) {
        ui8_soc_saved_at_shutdown = 1;
        EEPROM_write();
    }

    
    // Called every 100ms in slot 1 of ebike_app_controller()
    ui8_battery_current_filtered_x10 = ui8_battery_current_filtered_x5 << 1;

    calc_oem_wheel_speed();
    calc_watt_hours_used();
    check_battery_soc();

    if (!ui8_display_ready_flag) return;

    ui8_tx_buffer[0] = TX_STX;
    ui8_display_fault_code = map_system_state_to_oem_fault();
    ui8_working_status &= 0xFE;

    // Byte 1: Battery SOC bar mask (4 bars for VLCD6/XH18, 6 bars for VLCD5/850C/EKD01)
    if ((m_config.enable_vlcd6) || (m_config.enable_xh18)) {
        switch (ui8_battery_state_of_charge) {
            case 0: ui8_working_status |= 0x01; ui8_tx_buffer[1] = 0x00; break;
            case 1: ui8_tx_buffer[1] = 0x00; break;
            case 2: ui8_tx_buffer[1] = 0x02; break;
            case 3: ui8_tx_buffer[1] = 0x06; break;
            case 4: ui8_tx_buffer[1] = 0x09; break;
            case 5:
            case 6: ui8_tx_buffer[1] = 0x0C; break;
            case 7: ui8_tx_buffer[1] = 0x0C; ui8_display_fault_code = c_ERROR_OVERVOLTAGE; break;
        }
    } else {
        switch (ui8_battery_state_of_charge) {
            case 0: ui8_working_status |= 0x01; ui8_tx_buffer[1] = 0x00; break;
            case 1: ui8_tx_buffer[1] = 0x00; break;
            case 2: ui8_tx_buffer[1] = 0x02; break;
            case 3: ui8_tx_buffer[1] = 0x04; break;
            case 4: ui8_tx_buffer[1] = 0x06; break;
            case 5: ui8_tx_buffer[1] = 0x08; break;
            case 6: ui8_tx_buffer[1] = 0x0A; break;
            case 7:
            case 8: ui8_tx_buffer[1] = 0x0C; break;
            case 9: ui8_tx_buffer[1] = 0x0C; ui8_display_fault_code = c_ERROR_OVERVOLTAGE; break;
        }
    }

    // Bytes 3-4: Torque sensor diagnostic on VLCD5, or Current & Power (Watts / 10) on stock 850C / EKD01
    if (m_config.enable_vlcd5) {
        ui8_tx_buffer[3] = (uint8_t)ui16_adc_pedal_torque_offset_init;
        ui8_tx_buffer[4] = (ui16_adc_pedal_torque > ui16_adc_pedal_torque_offset_init)
            ? (uint8_t)(ui16_adc_pedal_torque - ui16_adc_pedal_torque_offset_init) : 0;
    } else if (m_config.enable_850c) {
        ui8_tx_buffer[3] = ui8_battery_current_filtered_x10;
        ui16_battery_power_filtered_x10 = filter(ui16_battery_power_x10, ui16_battery_power_filtered_x10, 13);
        ui8_tx_buffer[4] = (uint8_t)(ui16_battery_power_filtered_x10 / 100);
    } else if (m_config.enable_ekd01) {
        ui8_tx_buffer[3] = 0;
        ui16_battery_power_filtered_x10 = filter(ui16_battery_power_x10, ui16_battery_power_filtered_x10, 8);
        ui8_tx_buffer[4] = (uint8_t)(ui16_battery_power_filtered_x10 / 100);
    } else {
        ui8_tx_buffer[3] = 0x46;
        ui8_tx_buffer[4] = 0x46;
    }

    // Byte 5: Error code or hidden menu function code (E02..E04)
    if ((ui8_display_fault_code != NO_FAULT) && (ui8_display_function_code == NO_FUNCTION)) {
        if ((m_config.enable_vlcd5) || (m_config.enable_vlcd6) || (m_config.enable_ekd01)) {
            ui8_tx_buffer[5] = ((ui8_auto_display_data_status) || (m_configuration_variables.ui8_assist_with_error_enabled))
                ? CLEAR_DISPLAY : ui8_display_fault_code;
        } else {
            ui8_tx_buffer[5] = ui8_display_fault_code;
        }
    } else if (ui8_display_function_code != NO_FUNCTION) {
        if (m_config.enable_ekd01) {
            ui8_display_function_code = (ui8_menu_index == 3) ? 4 : ui8_menu_index;
        }

        if ((!ui8_menu_flag) && (ui8_menu_index > 0U)
            && ((m_configuration_variables.ui8_set_parameter_enabled) || (ui8_assist_level == OFF))) {
            // waiting for validation: blink the function code
            ui8_tx_buffer[5] = ui8_default_flash_state ? ui8_display_function_code : CLEAR_DISPLAY;
        } else {
            ui8_tx_buffer[5] = ui8_display_function_code;
        }
    } else {
        ui8_tx_buffer[5] = CLEAR_DISPLAY;
    }

    // Bytes 6-7: Cyclic data value (when display_data_enabled) or wheel revolution time (ms/2)
    if (ui8_display_data_enabled) {
        uint16_t human_torque_x100 = ui16_adc_pedal_torque_delta_no_boost * ui8_pedal_torque_per_10_bit_ADC_step_x100;
        uint16_t human_power_x10 = (uint16_t)(((uint32_t)human_torque_x100 * ui8_pedal_cadence_RPM) / 96U);

        if ((ui8_display_data_on_startup) && (!ui8_startup_flag)) {
            if (ui8_display_data_on_startup == 1) {
                ui16_display_data = (m_config.units_type == MILES)
                        ? (div_or_zero(ui16_display_data_factor, ui16_battery_SOC_percentage_x10)) * 10U : (div_or_zero(ui16_display_data_factor, ui16_battery_SOC_percentage_x10));
            } else {
                ui16_battery_voltage_calibrated_x10 = (ui16_battery_voltage_filtered_x10 * m_config.actual_battery_voltage_percent) / 100U;
                ui16_display_data = div_or_zero(ui16_display_data_factor, ui16_battery_voltage_calibrated_x10);
            }
        } else if ((ui8_menu_counter <= ui8_delay_display_function) && (ui8_menu_index > 0U)) {
            if ((ui8_assist_level < 2) || (ui8_display_alternative_lights_configuration)) {
                uint8_t st = ui8_display_function_status[ui8_menu_index - 1][ui8_assist_level];
                ui16_display_data = ui16_display_data_factor / (st ? FUNCTION_STATUS_ON : FUNCTION_STATUS_OFF);
            } else if (ui8_assist_level == TURBO) {
                ui16_display_data = ui16_display_data_factor / (ui8_display_lights_configuration * 100U + DISPLAY_STATUS_OFFSET);
            } else {
                ui16_display_data = ui16_display_data_factor / (ui8_display_riding_mode * 100U + DISPLAY_STATUS_OFFSET);
            }
        } else {
            switch (ui8_data_index_array[ui8_data_index]) {
                case 0: ui16_display_data = div_or_zero(ui16_display_data_factor, (ui8_temp_celcius * 10U)); break; // internal MCU temp (°C)
                case 1: ui16_display_data = (m_config.units_type == MILES) ? (div_or_zero(ui16_display_data_factor, ui16_battery_SOC_percentage_x10)) * 10U : (div_or_zero(ui16_display_data_factor, ui16_battery_SOC_percentage_x10)); break; // SOC (%)
                case 2: ui16_battery_voltage_calibrated_x10 = (ui16_battery_voltage_filtered_x10 * m_config.actual_battery_voltage_percent) / 100U; ui16_display_data = div_or_zero(ui16_display_data_factor, ui16_battery_voltage_calibrated_x10); break; // Battery V
                case 3: ui16_display_data = div_or_zero(ui16_display_data_factor, ui8_battery_current_filtered_x10); break; // Battery A
                case 4: ui16_battery_power_filtered_x10 = filter(ui16_battery_power_x10, ui16_battery_power_filtered_x10, 13); ui16_display_data = (m_config.units_type == MILES) ? (div_or_zero(ui16_display_data_factor, ui16_battery_power_filtered_x10)) : (div_or_zero(ui16_display_data_factor, (ui16_battery_power_filtered_x10 / 10U))); break; // Battery W
                case 5: ui16_display_data = div_or_zero(ui16_display_data_factor, (ui16_adc_throttle >> 2)); break; // Throttle raw ADC
                case 6: ui16_display_data = div_or_zero(ui16_display_data_factor, ui16_adc_pedal_torque); break; // Torque raw ADC
                case 7: ui16_display_data = (ui8_pedal_cadence_RPM > 99 && m_config.units_type != MILES) ? (div_or_zero(ui16_display_data_factor, ui8_pedal_cadence_RPM)) : (div_or_zero(ui16_display_data_factor, ui8_pedal_cadence_RPM)) * 10U; break; // Cadence RPM
                case 8: ui16_human_power_filtered_x10 = filter(human_power_x10, ui16_human_power_filtered_x10, 13); ui16_display_data = div_or_zero(ui16_display_data_factor, (ui16_human_power_filtered_x10 / 10U)); break; // Human power W
                case 9: ui16_display_data = div_or_zero(ui16_display_data_factor, ui16_adc_pedal_torque_delta); break; // Normalized torque delta
                case 10: ui16_display_data = (m_config.units_type == MILES) ? (div_or_zero(ui16_display_data_factor, (uint16_t)ui32_wh_x10)) : (div_or_zero(ui16_display_data_factor, (uint16_t)(ui32_wh_x10 / 10U))); break; // Wh consumed
                case 11: ui16_display_data = div_or_zero(ui16_display_data_factor, ui16_motor_speed_erps); break; // Motor eRPS
                case 12: ui16_duty_cycle_percent = (uint16_t)((((ui16_g_duty_cycle + 0x80) >> 8) * 100U) / PWM_DUTY_CYCLE_MAX); ui16_display_data = (div_or_zero(ui16_display_data_factor, ui16_duty_cycle_percent)) * 10U; break; // Duty cycle %
                default: break;                   
            }
        }

        if (ui16_display_data > 0U) {
            ui8_tx_buffer[6] = (uint8_t)(ui16_display_data & 0xFF);
            ui8_tx_buffer[7] = (uint8_t)(ui16_display_data >> 8);
        } else {
            ui8_tx_buffer[6] = 0x07;
            ui8_tx_buffer[7] = 0x07;
        }
    } else {
        if (ui16_oem_wheel_speed_time > 0U) {
            ui16_data_value = m_config.alternative_miles ? ((ui16_oem_wheel_speed_time * 16) / 10) : ui16_oem_wheel_speed_time;
            ui8_tx_buffer[6] = (uint8_t)(ui16_data_value & 0xFF);
            ui8_tx_buffer[7] = (uint8_t)(ui16_data_value >> 8);
        } else {
            ui8_tx_buffer[6] = 0x07;
            ui8_tx_buffer[7] = 0x07;
        }
    }

    // Byte 2: Working status flags
    if (m_config.enable_display_always_on) ui8_working_status |= 0x04;
    if (m_config.enable_display_working_flag) {
        if (ui16_oem_wheel_speed_time > 0U) ui8_working_status |= 0x80; else ui8_working_status &= 0x7F;
        if (ui16_g_duty_cycle > (10 << 8)) ui8_working_status |= 0x40; else ui8_working_status &= 0xBF;
        if (ui8_working_status & 0xC0) ui8_working_status |= 0x04; else ui8_working_status &= 0xFB;
    }

    ui8_tx_buffer[2] = (ui8_working_status & 0x1F);
    ui8_working_status &= 0x3B;

    // Byte 8: Checksum
    uint8_t ui8_tx_check_code = 0x00;
    for (uint8_t i = 0; i < TX_CHECK_CODE; i++) {
        ui8_tx_check_code += ui8_tx_buffer[i];
    }
    ui8_tx_buffer[TX_CHECK_CODE] = ui8_tx_check_code;

    // Send 9-byte packet over UART
    if ((30 - XMC_USIC_CH_TXFIFO_GetLevel(CYBSP_DEBUG_UART_HW)) >= 10) {
        for (uint8_t i = 0; i < 9; i++) {
            XMC_USIC_CH_TXFIFO_PutData(CYBSP_DEBUG_UART_HW, (uint16_t)ui8_tx_buffer[i]);
        }
    }
}

// Compute wheel revolution period (in ms/2) for OEM display speedometer
static void calc_oem_wheel_speed(void)
{
    if (ui8_display_ready_flag) {
        ui16_oem_wheel_speed_time = (uint16_t)((uint32_t)(uint16_t)(ui8_oem_wheel_diameter * 80U * 10U) * ui16_wheel_speed_sensor_ticks
            / ((uint32_t)ui16_wheel_perimeter * OEM_WHEEL_SPEED_DIVISOR));
    }
}

// Integrate battery power (0.1 W) every 100 ms into Watt-hours (0.1 Wh): 3600s * 10Hz / 10 = 32400
static void calc_watt_hours_used(void)
{
    ui16_battery_power_x10 = (uint16_t)(((uint32_t)ui16_battery_voltage_filtered_x10 * ui8_battery_current_filtered_x10) / 10U);
    ui32_wh_sum_x10 += ui16_battery_power_x10;
    ui32_wh_since_power_on_x10 = ui32_wh_sum_x10 / 32400U;
    ui32_wh_x10 = ui32_wh_offset_x10 + ui32_wh_since_power_on_x10;
}

// Compute battery SOC bars and percentage (from resting voltage or Wh integration)
static void check_battery_soc(void)
{
    #define BATTERY_SOC_COUNTER_THRESHOLD 100 // 100 * 100ms = 10 seconds anti-flicker delay
    static uint8_t ui8_no_load_counter = 20;
    static uint8_t ui8_battery_state_of_charge_temp = 0;
    static uint8_t ui8_battery_state_of_charge_counter = 0;
    static uint8_t ui8_startup_counter = 0;
    static uint8_t ui8_battery_SOC_reset_flag = 0;

    uint16_t ui16_battery_voltage_x10 = ui16_battery_voltage_filtered_x1000 / 100U;
    ui16_battery_voltage_filtered_x10 = filter(ui16_battery_voltage_x10, ui16_battery_voltage_filtered_x10, 4);

    // Update no-load battery voltage when battery current < 2 ADC steps (~0.32 A) for 2.0 seconds
    if (ui8_adc_battery_current_filtered < 2) {
        if (++ui8_no_load_counter > 20) {
            ui16_battery_no_load_voltage_filtered_x10 = ui16_battery_voltage_x10;
            ui8_no_load_counter--;
        }
    } else {
        ui8_no_load_counter = 0;
    }

    ui16_battery_voltage_soc_filtered_x10 = filter(ui16_battery_no_load_voltage_filtered_x10, ui16_battery_voltage_soc_filtered_x10, 3);

    // Determine battery bar level from cell voltage thresholds
    if ((m_config.enable_vlcd6) || (m_config.enable_xh18)) {
        if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_6_X10) ui8_battery_state_of_charge = 7;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_5_X10) ui8_battery_state_of_charge = 6;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_4_X10) ui8_battery_state_of_charge = 5;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_3_X10) ui8_battery_state_of_charge = 4;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_2_X10) ui8_battery_state_of_charge = 3;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_1_X10) ui8_battery_state_of_charge = 2;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_0_X10) ui8_battery_state_of_charge = 1;
        else ui8_battery_state_of_charge = 0;
    } else {
        if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_8_X10) ui8_battery_state_of_charge = 9;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_7_X10) ui8_battery_state_of_charge = 8;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_6_X10) ui8_battery_state_of_charge = 7;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_5_X10) ui8_battery_state_of_charge = 6;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_4_X10) ui8_battery_state_of_charge = 5;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_3_X10) ui8_battery_state_of_charge = 4;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_2_X10) ui8_battery_state_of_charge = 3;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_1_X10) ui8_battery_state_of_charge = 2;
        else if (ui16_battery_voltage_soc_filtered_x10 > c_BATTERY_SOC_VOLTS_0_X10) ui8_battery_state_of_charge = 1;
        else ui8_battery_state_of_charge = 0;
    }

    // Anti-flicker filter on battery bars
    if (ui8_display_ready_flag) {
        if (ui8_battery_state_of_charge_temp != ui8_battery_state_of_charge) {
            ui8_battery_state_of_charge_counter++;
        } else {
            ui8_battery_state_of_charge_counter = 0;
        }
        if (ui8_battery_state_of_charge_counter >= BATTERY_SOC_COUNTER_THRESHOLD) {
            ui8_battery_state_of_charge_temp = ui8_battery_state_of_charge;
        } else {
            ui8_battery_state_of_charge = ui8_battery_state_of_charge_temp;
        }
    } else {
        ui8_battery_state_of_charge_temp = ui8_battery_state_of_charge;
    }

    if (m_configuration_variables.ui8_soc_percent_calculation == SOC_CALC_VOLTS) {
        ui16_battery_SOC_percentage_x10 = read_battery_soc();
    } else {
        uint16_t used = (uint16_t)(((uint32_t)ui32_wh_x10 * 100U) / ui16_actual_battery_capacity);
        if (used > 1000U) used = 1000U;
        ui16_battery_SOC_percentage_x10 = 1000U - used;
    }

    // Automatic SOC reset at power-on (if fully charged or > 15% discrepancy in AUTO mode)
    if ((ui8_display_ready_flag) && (!ui8_startup_flag)) {
        if (ui8_startup_counter < m_config.delay_menu_on) {
            ui8_startup_counter++;
            if ((!ui8_battery_SOC_reset_flag) && (ui16_battery_voltage_filtered_x10 > c_BATTERY_VOLTAGE_RESET_SOC_PERCENT_X10)) {
                ui16_battery_SOC_percentage_x10 = 1000;
                ui32_wh_offset_x10 = 0;
                ui8_battery_SOC_reset_flag = 1;
            }
            if ((!ui8_battery_SOC_reset_flag) && (ui8_startup_counter >= (m_config.delay_menu_on >> 1))) {
                if (m_configuration_variables.ui8_soc_percent_calculation == SOC_CALC_AUTO) {
                    uint16_t actual_soc = read_battery_soc();
                    if (((actual_soc + BATTERY_SOC_PERCENT_THRESHOLD_X10) < ui16_battery_SOC_percentage_x10)
                        || (actual_soc > (ui16_battery_SOC_percentage_x10 + BATTERY_SOC_PERCENT_THRESHOLD_X10))) {
                        ui16_battery_SOC_percentage_x10 = actual_soc;
                        ui32_wh_offset_x10 = ((uint32_t)(1000 - ui16_battery_SOC_percentage_x10) * ui16_actual_battery_capacity) / 100U;
                    }
                }
                ui8_battery_SOC_reset_flag = 1;
            }
        } else {
            ui8_startup_flag = 1;
            ui8_battery_SOC_reset_flag = 1;
        }
    }

    m_configuration_variables.ui8_battery_SOC_percentage_8b = (uint8_t)(ui16_battery_SOC_percentage_x10 >> 2);
}

static uint16_t read_battery_soc(void)
{
    if ((m_config.enable_vlcd6) || (m_config.enable_xh18)) {
        switch (ui8_battery_state_of_charge) {
            case 0: return 10;
            case 1: return calc_battery_soc_x10(1, 250, c_LI_ION_CELL_VOLTS_1_X100, c_LI_ION_CELL_VOLTS_0_X100);
            case 2: return calc_battery_soc_x10(250, 250, c_LI_ION_CELL_VOLTS_2_X100, c_LI_ION_CELL_VOLTS_1_X100);
            case 3: return calc_battery_soc_x10(500, 250, c_LI_ION_CELL_VOLTS_3_X100, c_LI_ION_CELL_VOLTS_2_X100);
            case 4: return calc_battery_soc_x10(750, 250, c_LI_ION_CELL_VOLTS_4_X100, c_LI_ION_CELL_VOLTS_3_X100);
            default: return 1000;
        }
    } else {
        switch (ui8_battery_state_of_charge) {
            case 0: return 10;
            case 1: return calc_battery_soc_x10(1, 167, c_LI_ION_CELL_VOLTS_1_X100, c_LI_ION_CELL_VOLTS_0_X100);
            case 2: return calc_battery_soc_x10(167, 167, c_LI_ION_CELL_VOLTS_2_X100, c_LI_ION_CELL_VOLTS_1_X100);
            case 3: return calc_battery_soc_x10(334, 167, c_LI_ION_CELL_VOLTS_3_X100, c_LI_ION_CELL_VOLTS_2_X100);
            case 4: return calc_battery_soc_x10(500, 167, c_LI_ION_CELL_VOLTS_4_X100, c_LI_ION_CELL_VOLTS_3_X100);
            case 5: return calc_battery_soc_x10(667, 167, c_LI_ION_CELL_VOLTS_5_X100, c_LI_ION_CELL_VOLTS_4_X100);
            case 6: return calc_battery_soc_x10(834, 167, c_LI_ION_CELL_VOLTS_6_X100, c_LI_ION_CELL_VOLTS_5_X100);
            default: return 1000;
        }
    }
    return 1000;
}

static uint16_t calc_battery_soc_x10(uint16_t offset, uint16_t step, uint16_t max_v, uint16_t min_v)
{
    uint16_t cell_v = (ui16_battery_voltage_soc_filtered_x10 * 10U) / m_config.battery_cells_number;
    if (cell_v <= min_v) return offset; 
    if (cell_v >= max_v) return offset + step;
    return (uint16_t)(offset + (step * (cell_v - min_v) / (max_v - min_v + 8U)));
}

#endif /* USE_TSDZ8_VLCD5_VERSION */
