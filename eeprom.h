#pragma once

#include <stdint.h>

// system
#define DEFAULT_VALUE_KEY     204
#define SET_TO_DEFAULT        0
#define READ_FROM_MEMORY      1
#define WRITE_TO_MEMORY       2

typedef struct _configuration_variables
{
    uint32_t version;
    uint8_t  ui8_battery_current_max;
    uint16_t ui16_battery_low_voltage_cut_off_x10;
    uint16_t ui16_wheel_perimeter;
    uint8_t  ui8_wheel_speed_max;
    uint8_t  ui8_torque_sensor_estimated;
    uint8_t  ui8_pedal_torque_per_10_bit_ADC_step_est_x100;
    uint8_t  ui8_assist_without_pedal_rotation_enabled;
    uint8_t  ui8_assist_with_error_enabled;
    uint8_t  ui8_battery_SOC_percentage_8b;
    uint8_t  ui8_set_parameter_enabled;
    uint8_t  ui8_street_mode_enabled;
    uint8_t  ui8_riding_mode;
    uint8_t  ui8_lights_configuration;
    uint8_t  ui8_startup_boost_enabled;
    uint8_t  ui8_auto_display_data_enabled;
    uint8_t  ui8_torque_sensor_adv_enabled;
    uint8_t  ui8_soc_percent_calculation;
} struct_configuration_variables;

extern volatile struct_configuration_variables m_configuration_variables;

void m_configuration_init(void);
void EEPROM_init(void);
void EEPROM_write(void);
