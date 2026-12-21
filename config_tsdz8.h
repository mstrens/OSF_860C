/*
 * config_tsdz8.h
 *
 *  Automatically created by TSDS2 Parameter Configurator
 *  Author: stancecoke
 */
#ifdef USE_TSDZ8_VLCD5_VERSION

#ifndef CONFIG_TSDZ8_H_
#define CONFIG_TSDZ8_H_

#include "cybsp.h"
#include "cy_utils.h"

// Version & FOC parameters
#define _MAIN_VERSION                                   MAIN_CONFIGURATOR_VERSION
#define _SUB_VERSION                                    SUB_CONFIGURATOR_VERSION
#define _GLOBAL_OFFSET_ANGLE                            0             // not used anymore
#define _FOC_ANGLE_MULTIPLIER                           FOC_ANGLE_MULTIPLIER   // not used anymore
#define _RESERVE_3                                      0
#define _RESERVE_4                                      0
#define _RESERVE_5                                      0
#define _RESERVE_6                                      0
#define _RESERVE_7                                      0
#define _RESERVE_8                                      0

// Motor & Torque sensor defaults (adapted for unified TSDZ8 core)
#define _MOTOR_TYPE                                     0   // 0 = 48V, 1 = 36V
#define _TORQUE_SENSOR_CALIBRATED                       1   // 1 = allows switching between step (46) and step_adv (34)
#define _MOTOR_ACCELERATION                             35
#define _MOTOR_ASSISTANCE_WITHOUT_PEDAL_ROTATION        0
#define _ASSISTANCE_WITHOUT_PEDAL_ROTATION_THRESHOLD    20
#define _PEDAL_TORQUE_PER_10_BIT_ADC_STEP_X100          46  // First segment slope (K1)
#define _PEDAL_TORQUE_ADC_MAX                           450 // With offset 160 -> range = 290 (validates K1 <= K2)
#define _STARTUP_BOOST_TORQUE_FACTOR                    250
#define _MOTOR_BLOCKED_COUNTER_THRESHOLD                2
#define _MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10    20
#define _MOTOR_BLOCKED_ERPS_THRESHOLD                   10

#define _STARTUP_BOOST_CADENCE_STEP                     25
#define _BATTERY_CURRENT_MAX                            18  // Amps
#define _TARGET_MAX_BATTERY_POWER                       500 // Watts
#define _TARGET_MAX_BATTERY_CAPACITY                    500 // Wh
#define _BATTERY_CELLS_NUMBER                           10  // 10S = 36V, 13S = 48V
#define _MOTOR_DECELERATION                             35
#define _BATTERY_LOW_VOLTAGE_CUT_OFF                    30  // Volts
#define _ACTUAL_BATTERY_VOLTAGE_PERCENT                 100
#define _ACTUAL_BATTERY_CAPACITY_PERCENT                90
#define _LI_ION_CELL_OVERVOLT                           4.35
#define _LI_ION_CELL_RESET_SOC_PERCENT                  4.10
#define _LI_ION_CELL_VOLTS_FULL                         4.10
#define _LI_ION_CELL_VOLTS_3_OF_4                       3.85
#define _LI_ION_CELL_VOLTS_2_OF_4                       3.60
#define _LI_ION_CELL_VOLTS_1_OF_4                       3.35
#define _LI_ION_CELL_VOLTS_5_OF_6                       3.94
#define _LI_ION_CELL_VOLTS_4_OF_6                       3.76
#define _LI_ION_CELL_VOLTS_3_OF_6                       3.60
#define _LI_ION_CELL_VOLTS_2_OF_6                       3.44
#define _LI_ION_CELL_VOLTS_1_OF_6                       3.26
#define _LI_ION_CELL_VOLTS_EMPTY                        3.10
#define _WHEEL_PERIMETER                                2200
#define _WHEEL_MAX_SPEED                                25  // km/h
#define _ENABLE_LIGHTS                                  1
#define _ENABLE_WALK_ASSIST                             1
#define _ENABLE_BRAKE_SENSOR                            1
#define _ENABLE_THROTTLE                                1
#define _ENABLE_TEMPERATURE_LIMIT                       0
#define _ENABLE_STREET_MODE_ON_STARTUP                  1
#define _ENABLE_SET_PARAMETER_ON_STARTUP                0
#define _ENABLE_ODOMETER_COMPENSATION                   0
#define _STARTUP_BOOST_ON_STARTUP                       0
#define _TORQUE_SENSOR_ADV_ON_STARTUP                   0   // 0 = uses step (46), 1 = uses step_adv (34)
#define _LIGHTS_CONFIGURATION_ON_STARTUP                0
#define _RIDING_MODE_ON_STARTUP                         2   // 1=POWER, 2=TORQUE, 3=CADENCE, 4=eMTB, 5=HYBRID, 6=CRUISE

#define _LIGHTS_CONFIGURATION_1                         1
#define _LIGHTS_CONFIGURATION_2                         9
#define _LIGHTS_CONFIGURATION_3                         10
#define _STREET_MODE_POWER_LIMIT_ENABLED                0
#define _STREET_MODE_POWER_LIMIT                        250
#define _STREET_MODE_SPEED_LIMIT                        25
#define _STREET_MODE_THROTTLE_ENABLED                   1
#define _STREET_MODE_CRUISE_ENABLED                     1
#define _ADC_THROTTLE_MIN_VALUE                         55
#define _ADC_THROTTLE_MAX_VALUE                         176
#define _MOTOR_TEMPERATURE_MIN_VALUE_LIMIT              65
#define _MOTOR_TEMPERATURE_MAX_VALUE_LIMIT              95
#define _ENABLE_TEMPERATURE_ERROR_MIN_LIMIT             0
#define _ENABLE_VLCD6                                   0
#define _ENABLE_VLCD5                                   1
#define _ENABLE_XH18                                    0
#define _ENABLE_DISPLAY_WORKING_FLAG                    1
#define _ENABLE_DISPLAY_ALWAYS_ON                       0
#define _ENABLE_WHEEL_MAX_SPEED_FROM_DISPLAY            0
#define _DELAY_MENU_ON                                  50
#define _COASTER_BRAKE_ENABLED                          0
#define _COASTER_BRAKE_TORQUE_THRESHOLD                 30
#define _ENABLE_AUTO_DATA_DISPLAY                       1
#define _STARTUP_ASSIST_ENABLED                         0

#define _DELAY_DISPLAY_DATA_1                           50
#define _DELAY_DISPLAY_DATA_2                           50
#define _DELAY_DISPLAY_DATA_3                           50
#define _DELAY_DISPLAY_DATA_4                           50
#define _DELAY_DISPLAY_DATA_5                           50
#define _DELAY_DISPLAY_DATA_6                           50
#define _DISPLAY_DATA_1                                 2
#define _DISPLAY_DATA_2                                 3
#define _DISPLAY_DATA_3                                 2
#define _DISPLAY_DATA_4                                 3
#define _DISPLAY_DATA_5                                 2
#define _DISPLAY_DATA_6                                 3

// Assist levels encoded for unified LUT (50*current_group + 5*saturation_digit + curve)
#define _POWER_ASSIST_LEVEL_1                           68
#define _POWER_ASSIST_LEVEL_2                           73
#define _POWER_ASSIST_LEVEL_3                           78
#define _POWER_ASSIST_LEVEL_4                           83

#define _TORQUE_ASSIST_LEVEL_1                          68
#define _TORQUE_ASSIST_LEVEL_2                          73
#define _TORQUE_ASSIST_LEVEL_3                          78
#define _TORQUE_ASSIST_LEVEL_4                          83

#define _CADENCE_ASSIST_LEVEL_1                         80
#define _CADENCE_ASSIST_LEVEL_2                         100
#define _CADENCE_ASSIST_LEVEL_3                         130
#define _CADENCE_ASSIST_LEVEL_4                         160

#define _EMTB_ASSIST_LEVEL_1                            66
#define _EMTB_ASSIST_LEVEL_2                            71
#define _EMTB_ASSIST_LEVEL_3                            76
#define _EMTB_ASSIST_LEVEL_4                            81

#define _WALK_ASSIST_LEVEL_1                            30
#define _WALK_ASSIST_LEVEL_2                            35
#define _WALK_ASSIST_LEVEL_3                            40
#define _WALK_ASSIST_LEVEL_4                            45
#define _WALK_ASSIST_THRESHOLD_SPEED_X10                60
#define _WALK_ASSIST_DEBOUNCE_ENABLED                   0
#define _WALK_ASSIST_DEBOUNCE_TIME                      60

#define _CRUISE_TARGET_SPEED_LEVEL_1                    15
#define _CRUISE_TARGET_SPEED_LEVEL_2                    18
#define _CRUISE_TARGET_SPEED_LEVEL_3                    21
#define _CRUISE_TARGET_SPEED_LEVEL_4                    24
#define _CRUISE_MODE_WALK_ENABLED                       0
#define _CRUISE_THRESHOLD_SPEED                         10

// Torque sensor linearization & deadzone
#define _PEDAL_TORQUE_ADC_OFFSET                        160 // Offset at rest (range = 450 - 160 = 290)
#define _AUTO_DATA_NUMBER_DISPLAY                       6
#define _UNITS_TYPE                                     0
#define _ASSIST_THROTTLE_MIN_VALUE                      0
#define _ASSIST_THROTTLE_MAX_VALUE                      255
#define _STREET_MODE_WALK_ENABLED                       1
#define _DATA_DISPLAY_ON_STARTUP                        1
#define _FIELD_WEAKENING_ENABLED                        0
#define _PEDAL_TORQUE_ADC_OFFSET_ADJ                    6   // Deadzone in normalized torque (0..160 -> 6 = 3 kg)
#define _PEDAL_TORQUE_ADC_RANGE_ADJ                     6   // Knee point percentage (6%)
#define _PEDAL_TORQUE_ADC_ANGLE_ADJ                     36
#define _PEDAL_TORQUE_PER_10_BIT_ADC_STEP_ADV_X100      34  // Advanced / calibrated ADC step
#define _SOC_PERCENT_CALC                               0
#define _TORQUE_SENSOR_ESTIMATED                         0
#define _STARTUP_BOOST_AT_ZERO                          0
#define _ENABLE_850C                                    0
#define _STREET_MODE_THROTTLE_LEGAL                     0
#define _BRAKE_TEMPERATURE_SWITCH                       0
#define _eMTB_BASED_ON_POWER                            1
#define _SMOOTH_START_ENABLED                           1
#define _SMOOTH_START_SET_PERCENT                       35
#define _TEMPERATURE_SENSOR_TYPE                        0
#define _CRUISE_MODE_ENABLED                            1
#define _THROTTLE_MODE                                  4
#define _STREET_MODE_THROTTLE_MODE                      4
#define _ASSIST_LEVEL_5_PERCENT                         60
#define _ALTERNATIVE_MILES                              0
#define _PWM_FREQ                                       19
#define _OVERCURRENT_DELAY                              2
#define _MOTOR_TYPE_TSDZ8                               1
#define _ENABLE_EKD01                                   0
#define _ASSIST_LEVEL_5_MODE                            0

typedef struct _config
{
    uint16_t main_version;
    uint16_t sub_version;
    uint8_t  global_offset_angle;   // not used anymore
    uint8_t  foc_angle_multiplier;  // not used anymore
    uint16_t reserve_3;
    uint16_t reserve_4;
    uint16_t reserve_5;
    uint16_t reserve_6;
    uint16_t reserve_7;
    uint16_t reserve_8;
    uint16_t motor_type;
    uint8_t  torque_sensor_calibrated;
    uint8_t  motor_acceleration;
    uint8_t  motor_assistance_without_pedal_rotation;
    uint8_t  assistance_without_pedal_rotation_threshold;
    uint8_t  pedal_torque_per_10_bit_adc_step_x100;
    uint16_t pedal_torque_adc_max;
    uint16_t startup_boost_torque_factor;
    uint8_t  motor_blocked_counter_threshold;
    uint8_t  motor_blocked_battery_current_threshold_x10;
    uint8_t  motor_blocked_erps_threshold;
    uint8_t  startup_boost_cadence_step;
    uint8_t  battery_current_max;
    uint16_t target_max_battery_power;
    uint16_t target_max_battery_capacity;
    uint8_t  battery_cells_number;
    uint8_t  motor_deceleration;
    uint8_t  battery_low_voltage_cut_off;
    uint8_t  actual_battery_voltage_percent;
    uint8_t  actual_battery_capacity_percent;
    float    li_ion_cell_overvolt;
    float    li_ion_cell_reset_soc_percent;
    float    li_ion_cell_volts_full;
    float    li_ion_cell_volts_3_of_4;
    float    li_ion_cell_volts_2_of_4;
    float    li_ion_cell_volts_1_of_4;
    float    li_ion_cell_volts_5_of_6;
    float    li_ion_cell_volts_4_of_6;
    float    li_ion_cell_volts_3_of_6;
    float    li_ion_cell_volts_2_of_6;
    float    li_ion_cell_volts_1_of_6;
    float    li_ion_cell_volts_empty;
    uint16_t wheel_perimeter;
    uint8_t  wheel_max_speed;
    uint8_t  enable_lights;
    uint8_t  enable_walk_assist;
    uint8_t  enable_brake_sensor;
    uint8_t  enable_throttle;
    uint8_t  enable_temperature_limit;
    uint8_t  enable_street_mode_on_startup;
    uint8_t  enable_set_parameter_on_startup;
    uint8_t  enable_odometer_compensation;
    uint8_t  startup_boost_on_startup;
    uint8_t  torque_sensor_adv_on_startup;
    uint8_t  lights_configuration_on_startup;
    uint8_t  riding_mode_on_startup;
    uint8_t  lights_configuration_1;
    uint8_t  lights_configuration_2;
    uint8_t  lights_configuration_3;
    uint8_t  street_mode_power_limit_enabled;
    uint16_t street_mode_power_limit;
    uint8_t  street_mode_speed_limit;
    uint8_t  street_mode_throttle_enabled;
    uint8_t  street_mode_cruise_enabled;
    uint8_t  adc_throttle_min_value;
    uint8_t  adc_throttle_max_value;
    uint8_t  motor_temperature_min_value_limit;
    uint8_t  motor_temperature_max_value_limit;
    uint8_t  enable_temperature_error_min_limit;
    uint8_t  enable_vlcd6;
    uint8_t  enable_vlcd5;
    uint8_t  enable_xh18;
    uint8_t  enable_display_working_flag;
    uint8_t  enable_display_always_on;
    uint8_t  enable_wheel_max_speed_from_display;
    uint8_t  delay_menu_on;
    uint8_t  coaster_brake_enabled;
    uint8_t  coaster_brake_torque_threshold;
    uint8_t  enable_auto_data_display;
    uint8_t  startup_assist_enabled;
    uint8_t  delay_display_data_1;
    uint8_t  delay_display_data_2;
    uint8_t  delay_display_data_3;
    uint8_t  delay_display_data_4;
    uint8_t  delay_display_data_5;
    uint8_t  delay_display_data_6;
    uint8_t  display_data_1;
    uint8_t  display_data_2;
    uint8_t  display_data_3;
    uint8_t  display_data_4;
    uint8_t  display_data_5;
    uint8_t  display_data_6;
    uint16_t power_assist_level_1;
    uint16_t power_assist_level_2;
    uint16_t power_assist_level_3;
    uint16_t power_assist_level_4;
    uint8_t  torque_assist_level_1;
    uint8_t  torque_assist_level_2;
    uint8_t  torque_assist_level_3;
    uint8_t  torque_assist_level_4;
    uint8_t  cadence_assist_level_1;
    uint8_t  cadence_assist_level_2;
    uint8_t  cadence_assist_level_3;
    uint8_t  cadence_assist_level_4;
    uint8_t  emtb_assist_level_1;
    uint8_t  emtb_assist_level_2;
    uint8_t  emtb_assist_level_3;
    uint8_t  emtb_assist_level_4;
    uint8_t  walk_assist_level_1;
    uint8_t  walk_assist_level_2;
    uint8_t  walk_assist_level_3;
    uint8_t  walk_assist_level_4;
    uint8_t  walk_assist_threshold_speed_x10;
    uint8_t  walk_assist_debounce_enabled;
    uint8_t  walk_assist_debounce_time;
    uint8_t  cruise_target_speed_level_1;
    uint8_t  cruise_target_speed_level_2;
    uint8_t  cruise_target_speed_level_3;
    uint8_t  cruise_target_speed_level_4;
    uint8_t  cruise_mode_walk_enabled;
    uint8_t  cruise_threshold_speed;
    uint8_t  pedal_torque_adc_offset;
    uint8_t  auto_data_number_display;
    uint8_t  units_type;
    uint8_t  assist_throttle_min_value;
    uint8_t  assist_throttle_max_value;
    uint8_t  street_mode_walk_enabled;
    uint8_t  data_display_on_startup;
    uint8_t  field_weakening_enabled;
    uint8_t  pedal_torque_adc_offset_adj;
    uint8_t  pedal_torque_adc_range_adj;
    uint8_t  pedal_torque_adc_angle_adj;
    uint8_t  pedal_torque_per_10_bit_adc_step_adv_x100;
    uint8_t  soc_percent_calc;
    uint8_t  torque_sensor_estimated;
    uint8_t  startup_boost_at_zero;
    uint8_t  enable_850c;
    uint8_t  street_mode_throttle_legal;
    uint8_t  brake_temperature_switch;
    uint8_t  emtb_based_on_power;
    uint8_t  smooth_start_enabled;
    uint8_t  smooth_start_set_percent;
    uint8_t  temperature_sensor_type;
    uint8_t  cruise_mode_enabled;
    uint8_t  throttle_mode;
    uint8_t  street_mode_throttle_mode;
    uint8_t  assist_level_5_percent;
    uint8_t  alternative_miles;
    uint8_t  pwm_freq;
    uint8_t  overcurrent_delay;
    uint8_t  motor_type_tsdz8;
    uint8_t  enable_ekd01;
    uint8_t  assist_level_5_mode;
} struct_config;

extern struct_config m_config;

extern uint16_t ui16_actual_battery_capacity;
extern uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100;

extern uint8_t c_DELAY_LIGHTS_ON;
extern uint8_t c_DELAY_FUNCTION_STATUS;

extern uint16_t c_LI_ION_CELL_VOLTS_8_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_7_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_6_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_5_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_4_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_3_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_2_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_1_X100;
extern uint16_t c_LI_ION_CELL_VOLTS_0_X100;
extern uint16_t c_BATTERY_SOC_VOLTS_8_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_7_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_6_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_5_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_4_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_3_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_2_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_1_X10;
extern uint16_t c_BATTERY_SOC_VOLTS_0_X10;

extern uint16_t c_BATTERY_VOLTAGE_RESET_SOC_PERCENT_X10;

extern uint16_t c_CRUISE_THRESHOLD_SPEED_X10;
extern uint16_t c_CRUISE_OFFROAD_THRESHOLD_SPEED_X10;
extern uint16_t c_CRUISE_STREET_THRESHOLD_SPEED_X10;

extern uint8_t c_ERROR_OVERVOLTAGE;
extern uint8_t c_ERROR_TORQUE_SENSOR;
extern uint8_t c_ERROR_CADENCE_SENSOR;
extern uint8_t c_ERROR_MOTOR_BLOCKED;
extern uint8_t c_ERROR_THROTTLE;
extern uint8_t c_ERROR_OVERTEMPERATURE;
extern uint8_t c_ERROR_BATTERY_OVERCURRENT;
extern uint8_t c_ERROR_SPEED_SENSOR;
extern uint8_t c_ERROR_WRITE_EEPROM;
extern uint8_t c_ERROR_MOTOR_CHECK;

void init_extra_fields_config(void);
void upload_m_config(void);

#endif /* CONFIG_TSDZ8_H_ */
#endif /* USE_TSDZ8_VLCD5_VERSION */
