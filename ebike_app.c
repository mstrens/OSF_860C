/*
 * TongSheng TSDZ2/TSDZ8 motor controller firmware - Unified Motor Core
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */
#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"
#include "ebike_app.h"
#include "display_interface.h"
#include "main.h"
#include "motor.h"
#include "common.h"
#include "adc.h"
#include "systick.h"
#include "current_protection.h"

// Variables for various system functions
uint8_t ui8_m_system_state = ERROR_NOT_INIT; // start with system error until configuration/init completes
uint8_t ui8_m_motor_init_state = MOTOR_INIT_STATE_RESET;
uint8_t ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
static uint8_t m_ui8_got_configurations_timer = 0;

// Initial configuration values (updated by display_860c.c or display_vlcd5.c)
uint16_t ui16_battery_low_voltage_cut_off_x10 = 300; // 36 V battery, 30.0V (3.0 * 10)
uint8_t ui8_voltage_cut_off_flag = 0;
uint16_t ui16_wheel_perimeter = 2050;               // 26'' wheel: 2050 mm perimeter
uint8_t ui8_wheel_speed_max = 25;                   // 25 Km/h
uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100 = 67;
uint8_t ui8_target_battery_max_power_div25 = 20;    // 500W (500/25 = 20)
uint8_t ui8_optional_ADC_function = 0;              // 0 = no function

// System & Riding Mode variables
uint8_t ui8_assist_level_flag = 0;
uint8_t ui8_riding_mode = OFF_MODE;
uint8_t ui8_riding_mode_parameter = 0;
uint8_t ui8_hybrid_torque_parameter = 0;            // torque assist parameter when HYBRID_ASSIST_MODE is active
uint8_t ui8_walk_assist_parameter = 0;
volatile uint8_t ui8_motor_enabled = 1;
uint8_t ui8_assist_without_pedal_rotation_threshold = 0;
uint8_t ui8_assist_without_pedal_rotation_enabled = 0;
uint8_t ui8_lights_configuration = 0;
uint8_t ui8_assist_with_error_enabled = 0;
uint8_t ui8_lights_state = 0;
uint8_t ui8_field_weakening_feature_enabled = 0;
uint8_t ui8_error_battery_overcurrent = 0;
static uint8_t ui8_error_battery_overcurrent_counter = 0;
uint8_t ui8_battery_overcurrent_delay = 2;
uint8_t ui8_adc_battery_overcurrent = CPROT_BATT_FATAL_HW_STEPS; // fatal threshold of filtered battery current; updated in update_current_limits()
uint16_t ui16_adc_voltage_shutdown = 0;
uint8_t ui8_voltage_shutdown_flag = 0;

// Power control
uint8_t ui8_battery_current_max = DEFAULT_VALUE_BATTERY_CURRENT_MAX;
uint8_t ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;     // 194 = low acceleration
uint8_t ui8_duty_cycle_ramp_up_inverse_step_default = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT; // 73 = low deceleration
uint8_t ui8_duty_cycle_ramp_down_inverse_step_default = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
uint8_t ui8_battery_current_filtered_x5 = 0;
uint8_t ui8_motor_current_filtered_x5 = 0;
uint16_t ui16_adc_battery_voltage_filtered = 0; // also used by systick.c
uint8_t ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
uint8_t ui8_adc_battery_current_target = 0;
uint8_t ui8_duty_cycle_target = 0;

// ----------------------------------------------------------------------------
// Current protections reported to the display (see current_protection.h)
//  - ui8_current_protection_code : last protection that occurred, latched until power off
//    (the fatal ones are written directly in motor.c and here, the soft ones in systick.c)
//  - flag ERROR_BATTERY_OVERCURRENT : set for the fatal ones (in ui8_m_system_state) and,
//    only while active, for the soft ones
// ----------------------------------------------------------------------------
volatile uint8_t ui8_current_protection_code = CPROT_NONE;
volatile uint32_t ui32_error_current_raw = 0; // current latched with the code (see current_protection.h)

// Current limits (called when configuration changes and every 25 ms because of battery voltage).
//  - the regulation of the duty uses min(battery limit of the display, power of the selected mode / battery voltage)
//  - the phase current limit is the hardware one (protects FETs and motor, not the battery)
//  - the protections (soft threshold in systick.c, fatal threshold here) are derived from the battery limit of the display
void update_current_limits(void)
{
    // recalculate only when an input changes (voltage: by 1 V or more)
    static uint8_t ui8_prev_cfg = 0;
    static uint8_t ui8_prev_power = 0;
    static uint16_t ui16_prev_voltage = 0;
    uint16_t ui16_voltage = ui16_battery_voltage_filtered_x1000;
    uint16_t ui16_delta = (ui16_voltage > ui16_prev_voltage) ? (ui16_voltage - ui16_prev_voltage) : (ui16_prev_voltage - ui16_voltage);
    if ((ui8_battery_current_max == ui8_prev_cfg) && (ui8_target_battery_max_power_div25 == ui8_prev_power) && (ui16_delta < 1000U)) {
        return;
    }
    ui8_prev_cfg = ui8_battery_current_max;
    ui8_prev_power = ui8_target_battery_max_power_div25;
    ui16_prev_voltage = ui16_voltage;

    // battery current limit given by the user, in ADC steps of 0.16 A, limited by the hardware
    uint16_t ui16_cfg = cprot_batt_cfg_steps((uint16_t)(((uint16_t) ui8_battery_current_max * 100U) / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100));
    ui8_adc_battery_current_max = (uint8_t) cprot_batt_reg_steps(ui16_cfg, ui8_target_battery_max_power_div25, ui16_battery_voltage_filtered_x1000);
    ui8_adc_battery_overcurrent = (uint8_t) cprot_batt_fatal_steps(ui16_cfg);
    ui16_idc_slow_warn_15b = (uint16_t) (cprot_batt_soft_steps(ui16_cfg) << 5);
}

// Motor ERPS & Cadence sensor
uint16_t ui16_motor_speed_erps = 0;
// CADENCE_SENSOR_CALC_COUNTER_MIN = 4270 is from TSDZ2; here divided by 19 because timeout counter runs at 1kHz instead of 19kHz
volatile uint16_t ui16_cadence_ticks_count_min_speed_adj = (CADENCE_SENSOR_CALC_COUNTER_MIN / 19);
uint8_t ui8_pedal_cadence_RPM = 0;
uint8_t ui8_pedal_cadence_RPM_previous = 0;

// Torque sensor
uint16_t ui16_adc_pedal_torque_offset = ADC_TORQUE_SENSOR_OFFSET_DEFAULT;
uint16_t ui16_adc_pedal_torque_offset_init = ADC_TORQUE_SENSOR_OFFSET_DEFAULT;
uint16_t ui16_adc_pedal_torque_offset_set = ADC_TORQUE_SENSOR_OFFSET_DEFAULT;
uint16_t ui16_adc_pedal_torque_offset_min = ADC_TORQUE_SENSOR_OFFSET_DEFAULT - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD; // 170-40
uint16_t ui16_adc_pedal_torque_offset_max = ADC_TORQUE_SENSOR_OFFSET_DEFAULT + ADC_TORQUE_SENSOR_OFFSET_THRESHOLD; // 170+40
static uint8_t ui8_adc_pedal_torque_offset_error = 0;
uint8_t ui8_adc_pedal_torque_offset_adj = 0; // deadzone threshold in normalized torque units (0..160)
uint16_t ui16_adc_pedal_torque_range = 160;
uint16_t ui16_adc_pedal_torque_range_ingrease_x100 = 0;
uint16_t ui16_adc_coaster_brake_threshold = 0;
uint8_t ui8_coaster_brake_enabled = 0;
uint16_t ui16_adc_pedal_torque = 0;
static uint16_t ui16_adc_pedal_torque_filtered_no_curve = 0; // torque after averaging, normalisation, linearisation (0..160)

uint16_t ui16_adc_pedal_torque_delta = 0;        // normalized linearised torque (0..160), may be modified by smooth start / start state
static uint16_t ui16_adc_pedal_torque_delta_temp = 0; // copy to restore original value in cadence assist mode
uint16_t ui16_adc_pedal_torque_delta_no_boost = 0;    // torque after normalisation & linearisation (used for cadence error check)
uint8_t ui8_torque_sensor_calibration_enabled = 0;
uint8_t ui8_eMTB_based_on_power = 1; // legacy flag (eMTB now uses the unified torque LUT)

#define TOFFSET_CYCLES 120 // 3sec (25ms * 120)
static uint8_t toffset_cycle_counter = 0;

// Spider logic (20-sample crank-revolution circular buffer)
static uint16_t ui16_TSamples[21];
static uint8_t ui8_TSamplesNum = 0;
static uint8_t ui8_TSamplesPos = 0;
static uint16_t ui16_TSum = 0;
static int16_t i16_TorqueDiffSamePosition = 0;         // difference between two samples taken at the same PAS position
static int16_t i16_TorqueDiffSamePositionFiltered = 0;
static uint16_t ui16_TorqueInstantFiltered = 0;        // filtered instantaneous torque in get_pedal_torque (at 40Hz)

extern volatile uint8_t ui8_pas_active;                // updated in systick
extern volatile uint16_t ui16_torque_event_adc;
extern volatile uint8_t ui8_torque_event_seq;
static uint8_t ui8_torque_event_seq_consumed = 0;
static uint8_t ui8_pas_active_prev = 0;

// Pedal torque state management (handles standing starts smoothly)
#define ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT  1
#define TORQUE_START_MIN_WHEEL_SPEED_X10      20
#define TORQUE_START_CAPTURE_TRANSITIONS      20
#define TORQUE_START_BLEND_TRANSITIONS        10
#define TORQUE_START_MAX_TORQUE               40

#define TORQUE_IDLE                           0
#define TORQUE_START                          1
#define TORQUE_NORMAL                         2

static uint8_t ui8_torque_state = TORQUE_IDLE;
static uint8_t ui8_torque_start_transition_count = 0;
static uint16_t ui16_torque_start_max = 0;
static uint16_t ui16_torque_start_first_sample = 0;
static uint16_t ui16_torque_last_pas_sample = 0; // latest normalised sample received at a PAS transition
static uint8_t ui8_torque_new_pas_sample = 0;

#define LUT_CURRENT_SIZE 161 // 161 entries because normalized torque varies from 0 up to 160
uint8_t adc_assist_current_lut[2][161] = {0}; // precalculated torque -> current conversion table ([0]=primary, [1]=hybrid torque)

static void reset_torque_samples(void);
static void update_pedal_torque_state(void);
uint8_t pedal_torque_linearise_adc(uint16_t ui16_adc_torque_filtered);
static uint16_t pedal_torque_denormalize_for_display(uint16_t ui16_torque_norm);
static void update_ramp_up_with_torque_impulse(void);
void swd_log_init(void);
void fill_swd_data(void);

// Values used to linearise and normalise ADC torque (two-segment piecewise linear model)
uint16_t ui16_adc_pedal_torque_adc_knee;          // ADC at knee point
uint32_t ui32_pedal_torque_k1_q16;                // slope of segment 1, Q16
uint32_t ui32_pedal_torque_k2_q16;                // slope of segment 2, Q16
uint8_t  ui8_pedal_torque_knee_value;             // normalized output at knee point (0..160)
uint8_t  ui8_pedal_torque_parameters_error = 10;  // cleared to 0 when valid configuration parameters are loaded
uint16_t ui16_adc_pedal_torque_delta_display;     // virtual ADC scale transmitted to display for human power calculation

// Wheel speed sensor
uint16_t ui16_wheel_speed_x10 = 0;
uint8_t ui8_speed_limit_high_exceeded = 0;
uint8_t ui8_wheel_speed_simulate = 0; // allows simulating a fixed speed without a speed sensor

// Throttle control
static uint8_t ui8_adc_throttle_assist = 0;
uint8_t ui8_throttle_adc_in = 0;
uint8_t ui8_throttle_virtual = 0;
uint8_t ui8_throttle_legal = 0;
uint8_t ui8_throttle_feature_enabled = 0;
uint8_t ui8_throttle_min = ADC_THROTTLE_MIN_VALUE;
uint8_t ui8_throttle_max = ADC_THROTTLE_MAX_VALUE;

// Cruise control
static uint8_t ui8_cruise_PID_initialize = 1;

uint16_t ui16_wheel_speed_target_received_x10 = 0; // set by display driver; 0 = maintain current speed at cruise engagement
uint8_t ui8_cruise_legal = 0;

// Walk assist
static uint8_t ui8_walk_assist_speed_target_x10 = 0;
static uint8_t ui8_walk_assist_duty_cycle_counter = 0;
static uint8_t ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint8_t ui8_walk_assist_duty_cycle_max = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint8_t ui8_walk_assist_adj_delay = WALK_ASSIST_ADJ_DELAY_MIN;
static uint16_t ui16_walk_assist_wheel_speed_counter = 0;
static uint16_t ui16_walk_assist_erps_target = 0;
static uint16_t ui16_walk_assist_erps_min = 0;
static uint16_t ui16_walk_assist_erps_max = 0;
uint8_t ui8_walk_assist_speed_flag = 0;

// Startup boost & Smooth start & Startup assist
uint8_t ui8_startup_boost_enabled = 0;
uint8_t ui8_startup_boost_at_zero = 0;
uint8_t ui8_startup_boost_cadence_step = 0;

uint8_t ui8_smooth_start_enabled = 1;
static uint8_t ui8_smooth_start_flag = 0;
static uint8_t ui8_smooth_start_counter = 0;
uint8_t ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
uint8_t ui8_smooth_start_counter_set_temp = SMOOTH_START_RAMP_DEFAULT;

uint8_t ui8_startup_assist_flag = 0;
static uint8_t ui8_startup_assist_adc_battery_current_target = 0;

// Debug & Testing
uint16_t debug1 = 0, debug2 = 0, debug3 = 0, debug4 = 0, debug5 = 0, debug6 = 0, debug7 = 0, debug8 = 0, debug9 = 0;
uint16_t ui16_adc_throttle;
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
uint8_t ui8_test_mode_flag = DEFAULT_TEST_MODE_FLAG;
uint8_t ui8_battery_current_target_testing = DEFAULT_BATTERY_CURRENT_TARGET_TESTING_A;
uint8_t ui8_duty_cycle_target_testing = DEFAULT_DUTY_CYCLE_TARTGET_TESTING;

#define AVERAGING_BITS 6
#define AVERAGING_CNT (1<<AVERAGING_BITS) // 25 msec per cycle; 64 = 1.6 sec
uint32_t ui32_battery_current_mA_acc = 0;
uint32_t ui32_battery_current_mA_cnt = AVERAGING_CNT;
uint32_t ui32_battery_current_mA_avg = 0;

uint8_t ui8_pedal_torque_knee_adc_percent = 10; // percentage of ADC range above knee point
uint32_t ui32_current_1_rotation_ma = 0;         // average current over 1 electric rotation

// Monitoring variables (selected via display config or left at 0)
uint8_t ui8_mon_id_for_foc = 0;
uint8_t ui8_mon_id_for_motor_current = 0;
uint8_t ui8_mon_debug_in_foc = 100;
uint8_t ui8_mon_debug_in_motor_current = 200;

// System static prototypes
static void get_battery_voltage(void);
static void get_pedal_torque(void);
static void calc_wheel_speed(void);
static void calc_cadence(void);
static void ebike_control_lights(void);
static void ebike_control_motor(void);
static void check_system(void);
static void set_motor_ramp(void);
static void apply_smooth_start(void);
static void apply_torque_assist(void);
static void apply_cadence_assist(void);
static void apply_cruise(void);
static void apply_walk_assist(void);
static void apply_calibration_assist(void);
static void apply_throttle(void);
static void apply_speed_limit(void);

// Integer square root (used every 25 ms only)
static uint32_t isqrt_u32(uint32_t x)
{
    uint32_t res = 0U;
    uint32_t bit = 1UL << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0U) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

void ebike_app_init(void)
{
    #if GENERATE_LOG_DATA == (1)
    swd_log_init(); // clear SWD log area once after power on
    #endif
    display_init(); // initialize display driver (UART wait for 860C, or Flash/EEPROM load for VLCD5)
}

void ebike_app_controller(void) // is called every 25ms by main()
{
    // Speed is calculated in PLL based on interval between 2 hall edges (with PLL correction)
    ui16_motor_speed_erps = pll_get_erps();

    // Calculate the wheel speed
    calc_wheel_speed();

    // Calculate the cadence and set timeout limits from wheel speed
    calc_cadence();

    // Calculate filtered Battery Voltage (mV)
    get_battery_voltage();

    // Calculate filtered Battery Current (Amp x 5)
    ui8_battery_current_filtered_x5 = (uint8_t)(((uint16_t) ui8_adc_battery_current_filtered * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) / 20);

    // Calculate filtered Motor Current (Amp x 5): peak phase current = 0.040 A/count -> A x 5 = counts / 5
    {
        uint32_t ui32_counts = ui8_motor_enabled ? isqrt_u32(ui32_Imag2_filt) : 0U;
        uint32_t ui32_motor_current_x5 = ui32_counts / 5U;
        ui8_motor_current_filtered_x5 = (ui32_motor_current_x5 > 255U) ? 255U : (uint8_t) ui32_motor_current_x5;
    }

    // Prepare pedal torque samples from PAS transitions
    uint8_t ui8_pas_active_now = ui8_pas_active; // save state from systick ISR
    if (ui8_pas_active_now != ui8_pas_active_prev) {
        if (!ui8_pas_active_now) {
            reset_torque_samples(); // pedaling stopped: reset sliding torque buffer
            ui8_torque_event_seq_consumed = ui8_torque_event_seq; // discard any pending torque sample
        }
        ui8_pas_active_prev = ui8_pas_active_now;
    }

    if (ui8_pas_active_now) {
        uint8_t ui8_seq_before = ui8_torque_event_seq;
        if (ui8_seq_before != ui8_torque_event_seq_consumed) {
            uint16_t ui16_adc_sample = ui16_torque_event_adc; // raw ADC captured when PAS transition occurred
            uint8_t ui8_seq_after = ui8_torque_event_seq;
            if (ui8_seq_before == ui8_seq_after) { // check that sample was not overwritten during read
                if (ui8_pas_active) {
                    ui8_torque_event_seq_consumed = ui8_seq_before;
                    new_torque_sample(ui16_adc_sample); // process new raw ADC captured during PAS transition
                }
            }
        }
    }

    // Calculate pedal torque and human power
    get_pedal_torque();

    // Adjust torque according to the current pedaling state (standing start handling)
    update_pedal_torque_state();

    // Handle display communication (every 2 cycles = 50ms), lights (100ms), and system checks (100ms)
    static uint8_t ui8_counter;
    switch (ui8_counter++ & 0x03) {
        case 0:
            display_process_rx();
            break;
        case 1:
            ebike_control_lights();
            display_send_tx();
            break;
        case 2:
            display_process_rx();
            break;
        case 3:
            check_system();
            hall_calibrate(); // calibrate hall sensor positions once speed threshold is reached
            break;
    }

    // Use received data and sensor inputs to control motor
    ebike_control_motor();

    #if (GENERATE_DATA_FOR_REGRESSION_ANGLES == (1))
    // Output intervals between hall edges to calculate regressions
    // allow to calculate the regressions for each interval; 
	// first is the duty cycle
	// second value is the previous ticks for 360°
	// next one is the ticks between 5 and 1; then between 1 and 3, between 3 and 2 ...

    if (ticks_intervals_status == 2)  {// when all 8 values have been written by irq0 in motor.c
        SEGGER_RTT_printf(0, "%u,%u,%u,%u,%u,%u,%u,%u\r\n", ticks_intervals[7], ticks_intervals[0], ticks_intervals[1], ticks_intervals[3], ticks_intervals[2], ticks_intervals[6], ticks_intervals[4], ticks_intervals[5]);
        ticks_intervals_status = 0; // reset status to allow a new capture
    }
    #endif

    #if GENERATE_LOG_DATA == (1)
    // Copy main variables into fixed RAM log area read by RP2040 via SWD (every 25 ms)
    fill_swd_data();
    #endif
}

// ---------------------------------------------------------------------------
// Motor thermal model (the motor has no temperature sensor). See note 9 and the CPROT_THERMAL_xxx settings in current_protection.h.
// The state is an IIR of ui32_Imag2_filt (|I|^2 of the phase current, Id included) with tau of about 410 s. When it gets high,
// the phase current regulation limit (ui32_imag2_regul_max, systick.c) goes down progressively from CURRENT_REG2 (40 A)
// to the continuous current ui16_thermal_i_cont_counts. The battery current then follows. The state is lost at power off.
// ---------------------------------------------------------------------------
volatile uint16_t ui16_thermal_i_cont_counts = CPROT_THERMAL_I_CONT_COUNTS;
uint32_t ui32_thermal_state_q = 0;             // IIR state (|I|^2 >> CPROT_THERMAL_INPUT_SHIFT, x 2^CPROT_THERMAL_SHIFT)
uint8_t  ui8_thermal_derate_percent = 100;     // phase current limit in % of the normal one (100 = no derating)

static void update_motor_thermal_model(void) // called every 25 ms
{
    uint32_t ui32_input = ui8_motor_enabled ? (ui32_Imag2_filt >> CPROT_THERMAL_INPUT_SHIFT) : 0U;
    ui32_thermal_state_q = (uint32_t)((int32_t)ui32_thermal_state_q + (int32_t)ui32_input - (int32_t)(ui32_thermal_state_q >> CPROT_THERMAL_SHIFT));

    uint32_t ui32_nominal = (uint32_t) CPROT_PHASE_NOMINAL_COUNTS;   // normal limit of the phase current amplitude (counts)
    uint32_t ui32_cont = ui16_thermal_i_cont_counts;
    uint32_t ui32_limit = ui32_nominal;                               // phase current limit (amplitude, counts)

    if ((ui32_cont > 0U) && (ui32_cont < ui32_nominal)) {
        uint32_t ui32_x = ui32_thermal_state_q >> CPROT_THERMAL_SHIFT;
        uint32_t ui32_full = (ui32_cont * ui32_cont) >> CPROT_THERMAL_INPUT_SHIFT;      // state reached at the continuous current
        uint32_t ui32_start = (ui32_full * CPROT_THERMAL_START_PERCENT) / 100U;
        if (ui32_x >= ui32_full) {
            ui32_limit = ui32_cont;
        }
        else if (ui32_x > ui32_start) {
            ui32_limit = ui32_nominal - (((ui32_nominal - ui32_cont) * (ui32_x - ui32_start)) / (ui32_full - ui32_start));
        }
    }
    ui32_imag2_regul_max = ui32_limit * ui32_limit;                    // equal to CURRENT_REG2 when there is no derating
    ui8_thermal_derate_percent = (uint8_t)((ui32_limit * 100U) / ui32_nominal);
}

static void ebike_control_motor(void) // is called every 25ms by ebike_app_controller()
{
    // Reset control variables (safety)
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;     // 194 = low acceleration
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT; // 73 = low deceleration
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;

    // Recalculate current limits as battery voltage changes
    update_current_limits();
 
    // Motor thermal model (lowers the phase current regulation limit when the motor is loaded for a long time)
    update_motor_thermal_model();

    // Field weakening permission: speed condition, lead amount, ramps and Id limits are in systick.c (update_field_weakening).
    // Permission is released only after FW_RELEASE_CYCLES x 25 ms without request so a short dip does not stop FW.
    {
        const uint8_t FW_RELEASE_CYCLES = 4;
        static uint8_t ui8_fw_release_counter = 0;
        if ((ui8_field_weakening_feature_enabled)
            && (ui8_adc_battery_current_filtered < ui8_controller_adc_battery_current_target)) { 
            ui8_fw_release_counter = FW_RELEASE_CYCLES;
            ui8_field_weakening_enabled = 1;
        }
        else if (ui8_fw_release_counter > 0) {
            ui8_fw_release_counter--;
        }
        else {
            ui8_field_weakening_enabled = 0;
        }
    }

    // Reset initialization of Cruise PID controller
    if (ui8_riding_mode != CRUISE_MODE) {
        ui8_cruise_PID_initialize = 1;
    }

    // Two main ways to run the motor: normal riding mode vs. testing/calibration mode
    if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {
        switch (ui8_riding_mode) {
            case POWER_ASSIST_MODE:
            case TORQUE_ASSIST_MODE:
            case eMTB_ASSIST_MODE:
            case HYBRID_ASSIST_MODE:
                apply_torque_assist(); // all torque/power/eMTB/hybrid modes share the unified LUT assist function
                break;
            case CADENCE_ASSIST_MODE:
                apply_cadence_assist();
                break;
            case CRUISE_MODE:
                apply_cruise();
                break;
            case WALK_ASSIST_MODE:
                apply_walk_assist();
                break;
            case MOTOR_CALIBRATION_MODE:
                apply_calibration_assist();
                break;
        }
    } else { // TESTING_MODE (driven by uC/Probe parameters)
        {
            		// for testing, we force the 4 parameters used to control the motor
            uint16_t ui16_target_testing = ((uint16_t) ui8_battery_current_target_testing * 100U) / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
            if (ui16_target_testing > ADC_10_BIT_BATTERY_CURRENT_MAX) ui16_target_testing = ADC_10_BIT_BATTERY_CURRENT_MAX;
            ui8_adc_battery_current_target = (uint8_t) ui16_target_testing;
        }
        if (ui8_m_system_state) {
            ui8_adc_battery_current_target = 0;
        }
        ui8_duty_cycle_target = ui8_duty_cycle_target_testing;
        if (ui8_duty_cycle_target >= ui8_pwm_duty_cycle_max) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
        ui8_riding_mode_parameter = 50; // non-zero so safety checks allow motor operation
        ui8_duty_cycle_ramp_up_inverse_step = DEFAULT_RAMP_UP_INVERSE_TESTING;
        ui8_duty_cycle_ramp_down_inverse_step = DEFAULT_RAMP_DOWN_INVERSE_TESTING;
    }

    // Optional ADC function (throttle)
    switch (ui8_optional_ADC_function) {
        case THROTTLE_CONTROL:
            apply_throttle();
            break;
        case TEMPERATURE_CONTROL:
            if (ui8_throttle_virtual) { apply_throttle(); }
            break;
        default:
            if (ui8_throttle_virtual) { apply_throttle(); }
            break;
    }

    // Speed limit: reduce ui8_adc_battery_current_target progressively (down to 0) near/above speed limit
    apply_speed_limit();

    // Motor initialization startup delay (40 * 25ms = 1.0 second)
    switch (ui8_m_motor_init_state) {
        case MOTOR_INIT_STATE_INIT_START_DELAY:
            m_ui8_got_configurations_timer = 40;
            ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_WAIT_DELAY;
            // fallthrough

        case MOTOR_INIT_STATE_INIT_WAIT_DELAY:
            if (m_ui8_got_configurations_timer > 0) {
                m_ui8_got_configurations_timer--;
            }
            else {
                ui8_m_motor_init_state = MOTOR_INIT_OK;
                ui8_m_motor_init_status = MOTOR_INIT_STATUS_INIT_OK;
                ui8_m_system_state &= ~ERROR_NOT_INIT;
            }
            break;
    }

    // Check battery voltage against shutdown threshold (requires 4 consecutive 25ms samples below threshold)
    #define VOLTAGE_SHUTDOWN_DELAY_COUNT 4
    static uint8_t ui8_voltage_shutdown_count = 0;
    if ((ui16_adc_voltage < ui16_adc_voltage_shutdown)
      && (ui8_m_motor_init_state == MOTOR_INIT_OK)) {
        if (ui8_voltage_shutdown_count < VOLTAGE_SHUTDOWN_DELAY_COUNT) ui8_voltage_shutdown_count++;
        if (ui8_voltage_shutdown_count >= VOLTAGE_SHUTDOWN_DELAY_COUNT) {
            ui8_m_system_state |= ERROR_FATAL; // Undervoltage shutdown
            ui8_voltage_shutdown_flag = 1;
        }
    } else {
        ui8_voltage_shutdown_count = 0;
    }

    // Fatal battery over-current check (enforces at least CPROT_BATT_FATAL_MIN_DELAY_CYCLES x 25 ms)
    {
        static uint8_t ui8_batt_overcurrent_reported = 0;
        uint8_t ui8_delay = (ui8_battery_overcurrent_delay > CPROT_BATT_FATAL_MIN_DELAY_CYCLES) ? ui8_battery_overcurrent_delay : CPROT_BATT_FATAL_MIN_DELAY_CYCLES;
        if (ui8_adc_battery_current_filtered > ui8_adc_battery_overcurrent) {
            if (ui8_error_battery_overcurrent_counter < 255) ui8_error_battery_overcurrent_counter++;
        } else {
            ui8_error_battery_overcurrent_counter = 0;
        }
        if (ui8_error_battery_overcurrent_counter >= ui8_delay) {
            if (!ui8_batt_overcurrent_reported) {
                // Mask interrupts so protection code and latched current stay paired
                uint32_t ui32_primask = __get_PRIMASK();
                __disable_irq();
                if ((ui8_current_protection_code == CPROT_NONE) || (ui8_current_protection_code > CPROT_FATAL_LAST)) {
                    ui32_error_current_raw = (uint32_t)ui8_adc_battery_current_filtered << 5;
                    ui8_current_protection_code = CPROT_FATAL_BATT_OVERCURRENT;
                }
                __set_PRIMASK(ui32_primask);
                ui8_batt_overcurrent_reported = 1;
            }
            ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT;
        }
    }

    // Propagate ISR hardware/fast current protection flags from motor.c
    if (fault_phase_current_peak || fault_idc_fast || fault_comparator) ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT;

    // Debug average battery current in mA over ~1.6 sec
    ui32_current_1_rotation_ma = (ui8_adc_battery_current_filtered * 10 * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100);
    ui32_battery_current_mA_acc += ui32_current_1_rotation_ma;
    ui32_battery_current_mA_cnt--;
    if (ui32_battery_current_mA_cnt == 0) {
        ui32_battery_current_mA_avg = ui32_battery_current_mA_acc >> AVERAGING_BITS;
        ui32_battery_current_mA_cnt = AVERAGING_CNT;
        ui32_battery_current_mA_acc = 0;
    }

    // Reset control parameters if any safety condition is triggered
    if ((ui8_brake_state)
      || (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
      || (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
      || (ui8_m_system_state & ERROR_THROTTLE)
      || (ui8_m_system_state & ERROR_FATAL)
      || (!ui8_motor_enabled)
      || (!ui8_assist_level_flag)
      || ((ui8_m_system_state) && (!ui8_assist_with_error_enabled))) {
        ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
        ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
        ui8_controller_adc_battery_current_target = 0;
        ui8_controller_duty_cycle_target = 0;
    }
    else { // Motor can run: clamp targets to hardware and user safety limits
        if (ui8_adc_battery_current_max > ADC_10_BIT_BATTERY_CURRENT_MAX) {
            ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
        }
        if (ui8_adc_battery_current_target > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
        if (ui8_duty_cycle_target > ui8_pwm_duty_cycle_max) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
        if (ui8_duty_cycle_ramp_up_inverse_step < PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
        }
        if (ui8_duty_cycle_ramp_down_inverse_step < PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
        }

        ui8_controller_duty_cycle_ramp_up_inverse_step = ui8_duty_cycle_ramp_up_inverse_step;
        ui8_controller_duty_cycle_ramp_down_inverse_step = ui8_duty_cycle_ramp_down_inverse_step;
        ui8_controller_adc_battery_current_target = ui8_adc_battery_current_target;
        ui8_controller_duty_cycle_target = ui8_duty_cycle_target;
    }

    // Check if the motor PWM should be enabled or disabled
    extern volatile uint8_t ui8_brake_long; // systick.c (a short brake for gear shift does not disable PWM)
    if (ui8_motor_enabled
        && ((ui8_brake_long)
            || (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
            || (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
            || (ui8_m_system_state & ERROR_THROTTLE)
            || (ui8_m_system_state & ERROR_FATAL)
            || (((ui16_motor_speed_erps == 0u) || (ui8_test_mode_flag == TESTING_MODE))
                && (ui8_adc_battery_current_target == 0u)
                && (ui16_g_duty_cycle == 0u)))) {
        ui8_motor_enabled = 0;
        motor_disable_pwm();
    }
    else if (!ui8_motor_enabled
            && (!ui8_brake_state)
            && (ui16_motor_speed_erps < ERPS_SPEED_OF_MOTOR_REENABLING) // enable only if rotor is stopped or rotating slowly
            && (ui8_adc_battery_current_target > 0U)
            && (!fault_phase_current_peak) && (!fault_idc_fast) && (!fault_comparator)
            && (ui8_assist_level_flag)
            && (ui8_m_motor_init_state == MOTOR_INIT_OK)
            && (!(ui8_m_system_state && !ui8_assist_with_error_enabled))
            && (!(ui8_m_system_state & (ERROR_MOTOR_BLOCKED | ERROR_BATTERY_OVERCURRENT | ERROR_THROTTLE | ERROR_FATAL)))) {
        ui8_motor_enabled = 1;
        motor_enable_pwm();
    }
}

// Calculate motor ramp depending on speed and cadence (faster reaction when running fast)
static void set_motor_ramp(void)
{
    uint8_t ui8_tmp;
    if (ui16_wheel_speed_x10 >= 200) { // above 20 km/h use fast acceleration
        ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;     // 24
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN; // 9
    }
    else {
        ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10 >> 2), // at low speed, use user slower acceleration
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default, // value set by user between 194 and 24
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);    // 24
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM, // at low cadence, use user slower acceleration
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);    // 24
        if (ui8_tmp < ui8_duty_cycle_ramp_up_inverse_step) {
            ui8_duty_cycle_ramp_up_inverse_step = ui8_tmp; // fastest acceleration set by wheel and cadence
        }
        ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10 >> 2),
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);  // 9
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM,
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);  // 9
        if (ui8_tmp < ui8_duty_cycle_ramp_down_inverse_step) {
            ui8_duty_cycle_ramp_down_inverse_step = ui8_tmp;
        }
    }
}

#define TORQUE_DIFF_MIN             20
#define TORQUE_DIFF_MAX             60
#define TORQUE_RAMP_BOOST_MAX_PCT   50
#define TORQUE_RAMP_BOOST_FACTOR_Q8 ((100U - TORQUE_RAMP_BOOST_MAX_PCT) * 256U / 100U)

// Boost ramp-up responsiveness when pedal torque rises sharply compared to the previous crank revolution
static void update_ramp_up_with_torque_impulse(void)
{
    int16_t diff = i16_TorqueDiffSamePositionFiltered;
    if (diff > TORQUE_DIFF_MIN) {
        uint8_t ramp_normal = ui8_duty_cycle_ramp_up_inverse_step;
        uint8_t ramp_min = (uint8_t)(((uint16_t)ramp_normal * TORQUE_RAMP_BOOST_FACTOR_Q8) >> 8);
        if (ramp_min < PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN) {
            ramp_min = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
        }
        ui8_duty_cycle_ramp_up_inverse_step = map_ui8(
            (uint8_t)diff,
            TORQUE_DIFF_MIN,
            TORQUE_DIFF_MAX,
            ramp_normal,
            ramp_min
        );
    }
}

// Calculate smooth start & progressively scale pedal torque delta from 0% to 100%
static void apply_smooth_start(void)
{
    if ((!ui8_pedal_cadence_RPM) && (!ui16_motor_speed_erps)) {
        ui8_smooth_start_flag = 1;
        ui8_smooth_start_counter = ui8_smooth_start_counter_set;
    }
    else if (ui8_smooth_start_flag) {
        if (ui8_smooth_start_counter > 0) {
            ui8_smooth_start_counter--;
        }
        else {
            ui8_smooth_start_flag = 0;
        }
        uint16_t ui16_temp = 100 - ((ui8_smooth_start_counter * 100) / ui8_smooth_start_counter_set);
        ui16_adc_pedal_torque_delta = (ui16_adc_pedal_torque_delta * ui16_temp) / 100;
    }
}

// Unified torque-based assistance (handles POWER, TORQUE, eMTB, and HYBRID modes via precalculated LUT)
static void apply_torque_assist(void)
{
    // Smooth start progressively ramps ui16_adc_pedal_torque_delta when starting from standstill
    if (ui8_smooth_start_enabled) {
        apply_smooth_start();
    }

    // Check for assist without pedal rotation when cadence is 0
    if (ui8_assist_without_pedal_rotation_enabled) {
        if ((ui8_pedal_cadence_RPM == 0U) &&
            (ui16_adc_pedal_torque_delta > (120 - ui8_assist_without_pedal_rotation_threshold)) &&
            (ui16_adc_pedal_torque_delta > 40) ) {  // for safety, due to possible offset error on torque sensor, I increase the margin.
            ui8_pedal_cadence_RPM = 1;
        }
    }

    if (ui8_assist_with_error_enabled) {
        ui8_pedal_cadence_RPM = 1;
    }

    // Calculate torque assistance using precalculated LUT (0..255 represents 0..100% of max current)
    if (((ui16_adc_pedal_torque_delta) && (ui8_pedal_cadence_RPM > 0U))
      || (ui8_startup_assist_adc_battery_current_target)) {
        if (ui16_adc_pedal_torque_delta > 160) ui16_adc_pedal_torque_delta = 160; // safety check
        uint8_t assist_current_0 = adc_assist_current_lut[0][ui16_adc_pedal_torque_delta];
        if (ui8_riding_mode == HYBRID_ASSIST_MODE) {
            // In hybrid mode, take the maximum of the two configured assist LUTs
            uint8_t assist_current_1 = adc_assist_current_lut[1][ui16_adc_pedal_torque_delta];
            if (assist_current_1 > assist_current_0) assist_current_0 = assist_current_1;
        }
        uint16_t ui16_adc_battery_current_target_torque_assist = ((uint16_t)assist_current_0 * (uint16_t)ui8_adc_battery_current_max) >> 8;

        // Set motor acceleration / deceleration ramps
        set_motor_ramp();
        update_ramp_up_with_torque_impulse();

        // Clamp battery current target
        if (ui16_adc_battery_current_target_torque_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
        else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_torque_assist;
        }

        // Startup assist: holds highest current target seen since activation
        if (ui8_startup_assist_flag) {
            if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
                ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
            }
            ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
        }
        else {
            ui8_startup_assist_adc_battery_current_target = 0;
        }

        // Set duty cycle target
        ui8_duty_cycle_target = (ui8_adc_battery_current_target) ? ui8_pwm_duty_cycle_max : 0;
    }
}

static void apply_cadence_assist(void)
{
    // Simulate a torque target based on cadence + riding mode assist parameter
    if (ui8_pedal_cadence_RPM > 0U) {
        ui16_adc_pedal_torque_delta = ((uint16_t)ui8_riding_mode_parameter + (uint16_t)ui8_pedal_cadence_RPM) >> 2;

        // Smooth start progressively increases simulated torque from 0 up to target
        if (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT) {
            ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
        }
        apply_smooth_start();
        ui8_smooth_start_counter_set = ui8_smooth_start_counter_set_temp;

        uint16_t ui16_adc_battery_current_target_cadence_assist = ui16_adc_pedal_torque_delta;

        // Restore original pedal torque delta
        ui16_adc_pedal_torque_delta = ui16_adc_pedal_torque_delta_temp;

        // Set motor acceleration / deceleration ramps
        set_motor_ramp();

        // Clamp battery current target
        if (ui16_adc_battery_current_target_cadence_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
        else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_cadence_assist;
        }

        // Set duty cycle target
        ui8_duty_cycle_target = (ui8_adc_battery_current_target) ? ui8_pwm_duty_cycle_max : 0;
    }
}

static void apply_walk_assist(void)
{
    if (ui8_assist_with_error_enabled) {
        // Fallback open-loop duty cycle when speed sensor error is bypassed
        ui8_walk_assist_duty_cycle_target = ui8_walk_assist_parameter + 20;
    }
    else {
        ui8_walk_assist_speed_target_x10 = ui8_walk_assist_parameter;

        if ((!ui8_walk_assist_speed_flag) && (ui16_motor_speed_erps == 0U)) {
            ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_STARTUP;
            ui8_walk_assist_duty_cycle_max = WALK_ASSIST_DUTY_CYCLE_STARTUP;
            ui16_walk_assist_wheel_speed_counter = 0;
            ui16_walk_assist_erps_target = 0;
        }
        else if (ui8_walk_assist_speed_flag) {
            if (ui16_motor_speed_erps < ui16_walk_assist_erps_min) {
                ui8_walk_assist_adj_delay = WALK_ASSIST_ADJ_DELAY_MIN;
                if (ui8_walk_assist_duty_cycle_counter++ > ui8_walk_assist_adj_delay) {
                    if (ui8_walk_assist_duty_cycle_target < ui8_walk_assist_duty_cycle_max) {
                        ui8_walk_assist_duty_cycle_target++;
                    }
                    else {
                        ui8_walk_assist_duty_cycle_max++;
                    }
                    ui8_walk_assist_duty_cycle_counter = 0;
                }
            }
            else if (ui16_motor_speed_erps < ui16_walk_assist_erps_target) {
                ui8_walk_assist_adj_delay = (ui16_motor_speed_erps - ui16_walk_assist_erps_min) * WALK_ASSIST_ADJ_DELAY_MIN;
                if (ui8_walk_assist_duty_cycle_counter++ > ui8_walk_assist_adj_delay) {
                    if (ui8_walk_assist_duty_cycle_target < ui8_walk_assist_duty_cycle_max) {
                        ui8_walk_assist_duty_cycle_target++;
                    }
                    ui8_walk_assist_duty_cycle_counter = 0;
                }
            }
            else if (ui16_motor_speed_erps < ui16_walk_assist_erps_max) {
                ui8_walk_assist_adj_delay = (ui16_walk_assist_erps_max - ui16_motor_speed_erps) * WALK_ASSIST_ADJ_DELAY_MIN;
                if (ui8_walk_assist_duty_cycle_counter++ > ui8_walk_assist_adj_delay) {
                    if (ui8_walk_assist_duty_cycle_target > WALK_ASSIST_DUTY_CYCLE_MIN) {
                        ui8_walk_assist_duty_cycle_target--;
                    }
                    ui8_walk_assist_duty_cycle_counter = 0;
                }
            }
            else if (ui16_motor_speed_erps >= ui16_walk_assist_erps_max) {
                ui8_walk_assist_adj_delay = WALK_ASSIST_ADJ_DELAY_MIN;
                if (ui8_walk_assist_duty_cycle_counter++ > ui8_walk_assist_adj_delay) {
                    if (ui8_walk_assist_duty_cycle_target > WALK_ASSIST_DUTY_CYCLE_MIN) {
                        ui8_walk_assist_duty_cycle_target--;
                        ui8_walk_assist_duty_cycle_max--;
                    }
                    ui8_walk_assist_duty_cycle_counter = 0;
                }
            }
        }
        else {
            ui8_walk_assist_adj_delay = WALK_ASSIST_ADJ_DELAY_STARTUP;
            if (ui8_walk_assist_duty_cycle_counter++ > ui8_walk_assist_adj_delay) {
                if (ui16_wheel_speed_x10 > 0U) {
                    if (ui16_wheel_speed_x10 > WALK_ASSIST_WHEEL_SPEED_MIN_DETECT_X10) {
                        if (ui8_walk_assist_duty_cycle_target > WALK_ASSIST_DUTY_CYCLE_MIN) ui8_walk_assist_duty_cycle_target--;
                    }
                    if (ui16_walk_assist_wheel_speed_counter++ >= 10) {
                        ui8_walk_assist_duty_cycle_max += 10;
                        // Lock target electrical RPM to measured wheel speed ratio
                        ui16_walk_assist_erps_target = ((ui16_motor_speed_erps * ui8_walk_assist_speed_target_x10) / ui16_wheel_speed_x10);
                        ui16_walk_assist_erps_min = (ui16_walk_assist_erps_target > WALK_ASSIST_ERPS_THRESHOLD) ? ui16_walk_assist_erps_target - WALK_ASSIST_ERPS_THRESHOLD : 0;
                        ui16_walk_assist_erps_max = ui16_walk_assist_erps_target + WALK_ASSIST_ERPS_THRESHOLD;
                        ui8_walk_assist_speed_flag = 1;
                    }
                }
                else {
                    if ((ui8_walk_assist_duty_cycle_max + 10) < WALK_ASSIST_DUTY_CYCLE_MAX) {
                        ui8_walk_assist_duty_cycle_target++;
                        ui8_walk_assist_duty_cycle_max++;
                    }
                }
                ui8_walk_assist_duty_cycle_counter = 0;
            }
        }
    }

    if (ui8_walk_assist_duty_cycle_target > WALK_ASSIST_DUTY_CYCLE_MAX) {
        ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MAX;
    }

    ui8_duty_cycle_ramp_up_inverse_step = WALK_ASSIST_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
    ui8_adc_battery_current_target = ui8_min(WALK_ASSIST_ADC_BATTERY_CURRENT_MAX, ui8_adc_battery_current_max);
    ui8_duty_cycle_target = ui8_walk_assist_duty_cycle_target; // duty_cycle_target can be < 255 in walk assist
}

static void apply_cruise(void)
{
#define CRUISE_PID_KP                           4
#define CRUISE_PID_KD                           6
#define CRUISE_PID_KI                           0.6
#define CRUISE_PID_INTEGRAL_LIMIT               1000
#define CRUISE_PID_OUTPUT_LIMIT                 1000
    static int16_t i16_error;
    static int16_t i16_last_error;
    static int16_t i16_integral;
    static int16_t i16_derivative;
    static int16_t i16_control_output;
    static uint16_t ui16_wheel_speed_target_x10;

    if ((ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)
      || ((ui16_wheel_speed_x10 > WALK_ASSIST_THRESHOLD_SPEED_X10) && (!ui8_cruise_PID_initialize))) {
        if (ui8_cruise_PID_initialize) {
            ui8_cruise_PID_initialize = 0;
            i16_error = 0;
            i16_last_error = 0;
            i16_integral = 500; // initialize integral so motor does not start from zero
            i16_derivative = 0;
            i16_control_output = 0;

            if (ui16_wheel_speed_target_received_x10) {
                ui16_wheel_speed_target_x10 = ui16_wheel_speed_target_received_x10;
            }
            else {
                ui16_wheel_speed_target_x10 = ui16_wheel_speed_x10; // maintain current speed
            }
        }
 
        // Target given by the display (VLCD5: assist level) follows level changes while cruising
        if (ui16_wheel_speed_target_received_x10) {
            ui16_wheel_speed_target_x10 = ui16_wheel_speed_target_received_x10;
        }
    
        i16_error = (ui16_wheel_speed_target_x10 - ui16_wheel_speed_x10);
        i16_integral = i16_integral + i16_error;
        if (i16_integral > CRUISE_PID_INTEGRAL_LIMIT) i16_integral = CRUISE_PID_INTEGRAL_LIMIT;
        else if (i16_integral < 0) i16_integral = 0;

        i16_derivative = i16_error - i16_last_error;
        i16_last_error = i16_error;

        i16_control_output = (CRUISE_PID_KP * i16_error)
                            + (CRUISE_PID_KI * i16_integral)
                            + (CRUISE_PID_KD * i16_derivative);

        if (i16_control_output < 0) i16_control_output = 0;
        if (i16_control_output > CRUISE_PID_OUTPUT_LIMIT) i16_control_output = CRUISE_PID_OUTPUT_LIMIT;

        ui8_duty_cycle_ramp_up_inverse_step = CRUISE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
        ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        ui8_duty_cycle_target = map_ui8((uint8_t)(i16_control_output >> 2),
            (uint8_t)0,
            (uint8_t)250,
            (uint8_t)0,
            (uint8_t)ui8_pwm_duty_cycle_max);
    }
}

static void apply_calibration_assist(void)
{
    // ui8_riding_mode_parameter contains the target duty cycle
    uint8_t ui8_calibration_assist_duty_cycle_target = ui8_riding_mode_parameter;
    if (ui8_calibration_assist_duty_cycle_target >= ui8_pwm_duty_cycle_max) {
        ui8_calibration_assist_duty_cycle_target = (uint8_t)(ui8_pwm_duty_cycle_max - 1);
    }
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
    ui8_adc_battery_current_target = ui8_adc_battery_current_max;
    ui8_duty_cycle_target = ui8_calibration_assist_duty_cycle_target;
}

static void apply_throttle(void)
{
    // Read 12-bit throttle ADC from VADC group 1 and shift to 10-bit (moved from motor.c IRQ1 to save ISR time)
    ui16_adc_throttle = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW, VADC_POT_RESULT_REG) & 0x0FFF) >> 2;
    if (ui8_throttle_feature_enabled) {
        // Map 8-bit throttle value from [min..max] to [0..255]
        ui8_throttle_adc_in = map_ui8((uint8_t)(ui16_adc_throttle >> 2),
            ui8_throttle_min,
            ui8_throttle_max,
            (uint8_t)0,
            (uint8_t)255);

        if (ui8_throttle_virtual) {
            ui8_adc_throttle_assist = ui8_throttle_virtual;
        }
        else if ((ui8_optional_ADC_function == THROTTLE_CONTROL) && (ui8_throttle_adc_in)) {
            ui8_adc_throttle_assist = ui8_throttle_adc_in;
        }
        else {
            ui8_adc_throttle_assist = 0;
        }

        // Legal throttle mode: require pedaling cadence > 0
        if ((ui8_throttle_legal) && (ui8_pedal_cadence_RPM == 0U)) {
            ui8_adc_throttle_assist = 0;
        }

        if (ui8_adc_throttle_assist) {
            uint8_t ui8_adc_battery_current_target_throttle = map_ui8(ui8_adc_throttle_assist,
                (uint8_t)0,
                (uint8_t)255,
                (uint8_t)0,
                (uint8_t)ui8_adc_battery_current_max);

            // Throttle only overrides pedal assist if it requests a higher current
            if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_target) {
                if (ui16_wheel_speed_x10 >= 255) { // >= 25.5 km/h
                    ui8_duty_cycle_ramp_up_inverse_step = THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
                    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
                }
                else {
                    ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t)ui16_wheel_speed_x10,
                        (uint8_t)40,
                        (uint8_t)255,
                        (uint8_t)THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT,
                        (uint8_t)THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);

                    ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t)ui16_wheel_speed_x10,
                        (uint8_t)40,
                        (uint8_t)255,
                        (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,
                        (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
                }

                ui8_adc_battery_current_target = (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_max)
                    ? ui8_adc_battery_current_max : ui8_adc_battery_current_target_throttle;
                ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
            }
        }
        ui8_adc_throttle_assist = 0;
    }
}

static void apply_speed_limit(void)
{
    if (ui8_wheel_speed_max > 0U) {
        uint16_t speed_limit_low  = (uint16_t)((uint8_t)(ui8_wheel_speed_max - 2U) * (uint8_t)10U);
        uint16_t speed_limit_high = (uint16_t)((uint8_t)(ui8_wheel_speed_max + 2U) * (uint8_t)10U);

        ui8_speed_limit_high_exceeded = 0;
        if (ui16_wheel_speed_x10 > speed_limit_high) {
            if (ui8_adc_battery_current_target > 0U) {
                ui8_speed_limit_high_exceeded = 1;
            }
            ui8_duty_cycle_target = 0;
        }

        // Smoothly taper battery current target down to 0 between (max - 2 km/h) and (max + 2 km/h)
        ui8_adc_battery_current_target = (uint8_t)map_ui16(ui16_wheel_speed_x10,
                speed_limit_low,
                speed_limit_high,
                ui8_adc_battery_current_target,
                0U);
    }
}

static void calc_wheel_speed(void)
{
    // Calc wheel speed (km/h x 10):
    // rps = PWM_CYCLES_SECOND / ui16_wheel_speed_sensor_ticks (rev/sec)
    // km/h * 10 = rps * ui16_wheel_perimeter * ((3600 / (1000 * 1000)) * 10)
    uint16_t ui16_tmp = ui16_wheel_speed_sensor_ticks;
    if (ui16_tmp) {
        ui16_wheel_speed_x10 = (uint16_t)(((uint32_t)ui16_wheel_perimeter * ((PWM_CYCLES_SECOND * 36u) / 1000u)) / ui16_tmp);
    }
    else {
        #if WHEEL_SPEED_SENSOR_SIMULATION
        if (ui16_motor_speed_erps > 2) {
            ui16_wheel_speed_x10 = (ui16_motor_speed_erps * 8) / 14;
        } else {
            ui16_wheel_speed_x10 = 0;
        }
        #else
        ui16_wheel_speed_x10 = 0;
        #endif
    }
    if (ui8_wheel_speed_simulate > 0) {
        ui16_wheel_speed_x10 = ui8_wheel_speed_simulate * 10;
    }
}

static void calc_cadence(void)
{
    uint16_t ui16_cadence_sensor_ticks_temp = ui16_cadence_sensor_ticks;

    // Cadence timeout (in ms) decreases with wheel speed so stopping pedalling is detected faster at high speed.
    // Must stay longer than interval between 2 reference pulses (20 per pedal turn: 60000 / (20 * rpm) ms).
    // 4 km/h: 4270 / 19 = 224 ms ; 40 km/h: 1520 / 19 = 80 ms
    ui16_cadence_ticks_count_min_speed_adj = map_ui16(ui16_wheel_speed_x10,
        40,
        400,
        CADENCE_SENSOR_CALC_COUNTER_MIN / 19,            // 224 ms
        CADENCE_SENSOR_TICKS_COUNTER_MIN_AT_SPEED / 19); // 80 ms

    // Formula: Cadence in RPM = (60 * PWM_CYCLES_SECOND / 20 magnets) / ticks = (PWM_CYCLES_SECOND * 3) / ticks
    // calculate cadence in RPM and avoid zero division
    // !!!warning if PWM_CYCLES_SECOND > 21845
	// * 3 because 60 sec in 1 min and 20 magnetic in one pedal rotation

    if (ui16_cadence_sensor_ticks_temp > 0U) {
        uint32_t ui32_pedal_cadence_RPM = (PWM_CYCLES_SECOND * 3U) / ui16_cadence_sensor_ticks_temp;
        if (ui32_pedal_cadence_RPM > 120U) {
            ui32_pedal_cadence_RPM = 120U;
        }
        ui8_pedal_cadence_RPM = (uint8_t)ui32_pedal_cadence_RPM;
    }
    else {
        ui8_pedal_cadence_RPM = 0;
    }

	/*-------------------------------------------------------------------------------------------------

     NOTE: regarding the cadence calculation

     Cadence is calculated by counting how many ticks there are between two LOW to HIGH transitions.

     Formula for calculating the cadence in RPM:

     (1) Cadence in RPM = (60 * PWM_CYCLES_SECOND) / CADENCE_SENSOR_NUMBER_MAGNETS) / ticks

     (2) Cadence in RPM = (PWM_CYCLES_SECOND * 3) / ticks

     -------------------------------------------------------------------------------------------------*/
	 // added by mstrens
	 // we also calculate the ratio of decrease of cadence in order to allow faster reaction of assistance when pedal pressure reduce
	// i16_pedal_cadence_RPM_decrease_ratio = 0;
	// if ( ui8_pedal_cadence_RPM > 0){
	//	int16_t i16_pedal_cadence_RPM_difference = (int16_t) ui8_pedal_cadence_RPM_previous - (int16_t) ui8_pedal_cadence_RPM;
	//	if (i16_pedal_cadence_RPM_difference > 0) {
	//		i16_pedal_cadence_RPM_decrease_ratio = (i16_pedal_cadence_RPM_difference << 8) / ui8_pedal_cadence_RPM;
	//	} 
	//} 
    ui8_pedal_cadence_RPM_previous = ui8_pedal_cadence_RPM;
}

static void get_battery_voltage(void)
{
#define READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT   2
    static uint16_t ui16_adc_battery_voltage_accumulated;

    // Low-pass filter battery ADC voltage; initialize immediately on first pass to avoid slow startup ramp
    if (ui16_adc_battery_voltage_accumulated == 0)
        ui16_adc_battery_voltage_accumulated = ui16_adc_voltage << READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_adc_battery_voltage_accumulated -= ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_adc_battery_voltage_accumulated += ui16_adc_voltage;
    ui16_adc_battery_voltage_filtered = ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_battery_voltage_filtered_x1000 = ui16_adc_battery_voltage_filtered * BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000; // 87 mV/step
}

// Called only when a valid PAS transition occurs (20 transitions/revolution, one every 18 deg).
// Updates the circular buffer of 20 normalized torque samples and computes same-position torque delta.
// here the code for get_pedal_torque()
// 20 transtions/revolution (one every 18 deg)
// @120 rmp: 40 transitions/sec 1 every 25 ms
// on exit, ui16_TSum contains the sum of 20 values (if ui8_TSampleNum = 20 = buffer is full)

void new_torque_sample(uint16_t ui16_adc_sample)
{
    uint16_t ui16_TorqueDeltaADC_norm;
    uint16_t ui16_TSampleOld;

    ui16_TorqueDeltaADC_norm = pedal_torque_linearise_adc(ui16_adc_sample); // linearise and normalise raw ADC (0..160)

    #if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
    ui16_torque_last_pas_sample = ui16_TorqueDeltaADC_norm;
    ui8_torque_new_pas_sample = 1;
    #endif

    ui16_TSampleOld = ui16_TSamples[ui8_TSamplesPos];
    if (ui8_TSamplesNum == 20) {
        // Signed difference between samples at the same crank angle on consecutive strokes
        i16_TorqueDiffSamePosition = (int16_t)ui16_TorqueDeltaADC_norm - (int16_t)ui16_TSampleOld;
        ui16_TSum -= ui16_TSampleOld; // remove oldest sample from rolling sum
    } else {
        i16_TorqueDiffSamePosition = 0;
        ui8_TSamplesNum++;
    }

    ui16_TSamples[ui8_TSamplesPos] = ui16_TorqueDeltaADC_norm;
    ui16_TSum += ui16_TorqueDeltaADC_norm;

    ui8_TSamplesPos++;
    if (ui8_TSamplesPos >= 20) {
        ui8_TSamplesPos = 0;
    }
}

//for SPIDER LOGIC 
// ui16_adc_pedal_torque_offset_init = filtered raw ADC after 3 sec = offset when no weight on pedal
// ui16_adc_pedal_torque_offset_set = offset received from display
// ui16_adc_torque_filtered = raw value (with filter) calculated in motor because calculated in irq
// ui16_adc_torque = local copy of ui16_adc_torque_filtered (because value can change in irq)
// ui16_TorqueDeltaADC_norm =  converted ui16_adc_torque_filtered with linearization and normalisation (0...160 for 0...80kg) (filled in buffer)
// ui16_adc_pedal_torque_filtered_no_curve = averaging of ui16_TorqueDeltaADC_norm on one pedal rotation (spider logic) (0...160) (in spider logic)
//                                           To be use as basis for human power calculation (see also ui16_adc_pedal_torque_delta_display); 
// ui16_adc_pedal_torque_delta =  ui16_adc_pedal_torque_filtered_no_curve eventually modified by e.g. smooth start (to be used for assistance)
// ui16_adc_pedal_torque_delta_temp = copy of ui16_adc_pedal_torque_filtered_no_curve (used in cadence mode to restore original value)
// ui16_adc_pedal_torque_delta_no_boost = ui16_adc_pedal_torque_delta used for cadence sensor check(ERR03); sent in tx_buffer[]
// uint16_t ui16_adc_pedal_torque_delta_display; // ADC vitual scale; use to transmit the adc torque being used by display when it calculates human torque (multiplying by ADC step)
//                                               // based on ui16_adc_pedal_torque_filtered_no_curve
// uint32_t ui32_pedal_torque_x100 (in controler) = ((uint32_t)ui16_adc_pedal_torque_delta * 167U + 1U) >> 1; // to get the same value as the display calculation
#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MIN  20  // 10 Kg
#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX  40  // 20 kg
#define TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_RATIO_Q8     192 // 75%
static void get_pedal_torque(void) {
	if (toffset_cycle_counter < TOFFSET_CYCLES) {  // less than 3 sec
		ui16_adc_pedal_torque_offset_init = filter(ui16_adc_torque_filtered, ui16_adc_pedal_torque_offset_init , 4) ; // get filtered torque captured in motor.c irq1
        toffset_cycle_counter++;
		ui16_adc_pedal_torque = ui16_adc_pedal_torque_offset_init;
	} else { // after 3 sec
		ui16_adc_pedal_torque = ui16_adc_torque_filtered; // ui16_adc_torque_filtered is the value calculated in irq
	}
	ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set ; // this value is received from the config (in 860C)
	ui16_adc_pedal_torque_delta = 0; // this is the final value to retun 
	uint16_t ui16_TorqueDeltaADC_norm = 0;
	uint16_t ui16_adc_torque = ui16_adc_torque_filtered; // save the value being calculated in motor.c because it can change in irq
	// check that init value (calculated at power on) is valid with parameters from display
	if ((toffset_cycle_counter >= TOFFSET_CYCLES)&&(ui8_m_motor_init_status == MOTOR_INIT_STATUS_INIT_OK)) {
		if ((ui16_adc_pedal_torque_offset_init > ui16_adc_pedal_torque_offset_min) && // min = value from display - 60 
		  (ui16_adc_pedal_torque_offset_init < ui16_adc_pedal_torque_offset_max)) {  // max = value from display + offset adj
			ui8_adc_pedal_torque_offset_error = 0;
		}
		else {
			ui8_adc_pedal_torque_offset_error = 1;
			ui16_adc_torque = 0; // reset for safety so motor can't start
		}
	}

	// linearisation and normalisation of current adc torque (not the one from latest PAS transition done in new pas sample (value is in now in range 0...160)
	ui16_TorqueDeltaADC_norm = pedal_torque_linearise_adc(ui16_adc_torque);
	// Update instantaneous torque filter continuously
	ui16_TorqueInstantFiltered = filter(ui16_TorqueDeltaADC_norm, ui16_TorqueInstantFiltered, 5);

	// Filter signed same-position difference (IIR coefficient = 1/4)
	int32_t i32_diff = (int32_t)i16_TorqueDiffSamePosition - (int32_t)i16_TorqueDiffSamePositionFiltered;
	i16_TorqueDiffSamePositionFiltered += i32_diff / 4;
	
	// Calculate final torque value to use for human power, assistance, ...
	if (ui8_TSamplesNum == 20) {
		uint16_t ui16_TorqueAverage = ui16_TSum / 20; // Average torque over one complete crank revolution
		// Absolute value of filtered same-position torque difference
		uint16_t ui16_abs_diff = (i16_TorqueDiffSamePositionFiltered >= 0) ? (uint16_t)i16_TorqueDiffSamePositionFiltered : (uint16_t)(-i16_TorqueDiffSamePositionFiltered);
		// Calculate instantaneous torque weight (Q8: 256 = 100%)
		uint16_t ui16_alpha_q8 = 0;
		if (ui16_abs_diff > TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MIN) {
			if (ui16_abs_diff >= TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX) {
				ui16_alpha_q8 = 256;
			} else {
				ui16_alpha_q8 = ((uint32_t)(ui16_abs_diff - TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MIN) << 8) /
					(TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MAX - TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_MIN); }
		}
		// Limit instantaneous torque weight using the configured ratio
		ui16_alpha_q8 = (ui16_alpha_q8 * TORQUE_SENSOR_ADC_REMAP_NORM_DIFF_RATIO_Q8) >> 8;
	
		// Blend average torque and filtered instantaneous torque
		ui16_adc_pedal_torque_filtered_no_curve = ((uint32_t)ui16_TorqueAverage * (256 - ui16_alpha_q8) +
				(uint32_t)ui16_TorqueInstantFiltered * ui16_alpha_q8) >> 8;
	} else if (ui8_TSamplesNum > 0) {
		// Partial buffer: use the available average
		ui16_adc_pedal_torque_filtered_no_curve = ui16_TSum / ui8_TSamplesNum;
	} else {
		// No PAS sample available, use current value
		ui16_adc_pedal_torque_filtered_no_curve = ui16_TorqueDeltaADC_norm;
	}
	
	// When curves are used, conversion torque to target current is done directly in apply torque assist function
	// this conversion uses ui16_adc_pedal_torque_delta (but this field can be modified inside torque assist function e.g. for smooth start)
	// when linear normalised torque is smaller than offset, then set torque to 0 (security thresehold for sensor depending on pedal position)
	if (ui16_adc_pedal_torque_filtered_no_curve < ui8_adc_pedal_torque_offset_adj) {
		ui16_adc_pedal_torque_delta = 0;
	} else {
		ui16_adc_pedal_torque_delta = ui16_adc_pedal_torque_filtered_no_curve ;
	}
	
	// here ui16_adc_pedal_torque_delta is known
	ui16_adc_pedal_torque_delta_temp = ui16_adc_pedal_torque_delta;
	
	// for cadence sensor check and sent in TX_buffer[12..13] for calculation of human power by display 860c
	ui16_adc_pedal_torque_delta_no_boost = ui16_adc_pedal_torque_filtered_no_curve; // mstrens it was = ui16_adc_pedal_torque_delta;
	// 860c performs his own calculation of human power. So we have to send a special value in buffer[12...13]
	ui16_adc_pedal_torque_delta_display = pedal_torque_denormalize_for_display(ui16_adc_pedal_torque_filtered_no_curve);
}

static void reset_torque_samples(void)
{
    for (uint8_t i = 0; i < 20; i++) {
        ui16_TSamples[i] = 0;
    }
    ui8_TSamplesNum = 0;
    ui8_TSamplesPos = 0;
    ui16_TSum = 0;
    i16_TorqueDiffSamePosition = 0;
    i16_TorqueDiffSamePositionFiltered = 0;

    #if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
    ui8_torque_state = TORQUE_IDLE;
    ui8_torque_start_transition_count = 0;
    ui16_torque_start_max = 0;
    ui16_torque_start_first_sample = 0;
    ui16_torque_last_pas_sample = 0;
    ui8_torque_new_pas_sample = 0;
    #endif
}

// Standing-start state machine:
// - First PAS pulse at standstill: TORQUE_START, sample 1 activates motor (capped at TORQUE_START_MAX_TORQUE = 40)
// - Transitions 2..20: captures peak torque while keeping assistance capped at 40
// - Transitions 21..29: linearly blends captured peak into normal crank-averaged torque
// - Transition 30+: switches to TORQUE_NORMAL
static void update_pedal_torque_state(void)
{
#if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
    if (ui8_adc_pedal_torque_offset_error) {
        ui8_torque_new_pas_sample = 0;
        ui16_adc_pedal_torque_delta = 0;
        return;
    }
    // Process a new PAS sample only once.
    if (ui8_torque_new_pas_sample) {
        uint16_t ui16_sample = ui16_torque_last_pas_sample; // norm value from last pas transition
        ui8_torque_new_pas_sample = 0;
        // Apply the same minimum torque threshold as get_pedal_torque().
        if (ui16_sample < ui8_adc_pedal_torque_offset_adj) { ui16_sample = 0; } // same as in get_pedal_torque()
        if (ui8_torque_state == TORQUE_IDLE) {
            // First PAS transition after a period without pedaling.
            if (ui16_wheel_speed_x10 < TORQUE_START_MIN_WHEEL_SPEED_X10) {
                // Starting from an apparently stopped bicycle.
                ui8_torque_state = TORQUE_START;
                ui8_torque_start_transition_count = 1;
                // First sample is used for motor activation,
                // but is NOT used for maximum torque capture.
                ui16_torque_start_first_sample = ui16_sample;
                ui16_torque_start_max = 0;
            } else {
                ui8_torque_state = TORQUE_NORMAL; // bicycle already moving
            }
        }
        else if (ui8_torque_state == TORQUE_START) {
            if (ui8_torque_start_transition_count < (TORQUE_START_CAPTURE_TRANSITIONS + TORQUE_START_BLEND_TRANSITIONS)) {
                ui8_torque_start_transition_count++;
                // Capture maximum only during transitions 2 to 20.
                if (ui8_torque_start_transition_count <= TORQUE_START_CAPTURE_TRANSITIONS) {
                    if (ui16_sample > ui16_torque_start_max) {
                        ui16_torque_start_max = ui16_sample;
                    }
                }
            }
        }
    }

    // Apply the start torque correction at every 25 ms cycle.
    // This is necessary because get_pedal_torque() recalculates ui16_adc_pedal_torque_delta at every cycle.
	// 
    if (ui8_torque_state == TORQUE_START) {
        uint16_t ui16_start_torque;
        if (ui8_torque_start_transition_count == 1) {
            // First PAS sample: immediate activation, limited to 40.
            ui16_start_torque = ui16_torque_start_first_sample;
        } else if (ui8_torque_start_transition_count <= TORQUE_START_CAPTURE_TRANSITIONS) {
            // Capture phase: use the maximum of samples 2 to 20.
            ui16_start_torque = ui16_torque_start_max;
        } else {
            // Blend phase: progressively return to normal torque.
            uint8_t ui8_blend_step = ui8_torque_start_transition_count - TORQUE_START_CAPTURE_TRANSITIONS;
            uint16_t ui16_limited_max = ui16_torque_start_max;
            if (ui16_limited_max > TORQUE_START_MAX_TORQUE) {
                ui16_limited_max = TORQUE_START_MAX_TORQUE;
            }
            if (ui8_blend_step >= TORQUE_START_BLEND_TRANSITIONS) {
                // End of blend: normal torque.
                ui16_adc_pedal_torque_delta = ui16_adc_pedal_torque_filtered_no_curve;
                ui8_torque_state = TORQUE_NORMAL;
                ui16_torque_start_max = 0;
                return;
            }
            // Linear interpolation between limited maximum and
            // the normal torque calculated by get_pedal_torque().
            ui16_start_torque = (uint16_t)(((uint32_t)ui16_limited_max * (TORQUE_START_BLEND_TRANSITIONS - ui8_blend_step) +
                 (uint32_t)ui16_adc_pedal_torque_filtered_no_curve * ui8_blend_step) / TORQUE_START_BLEND_TRANSITIONS);
        }
        // Limit the compensation torque during the initial phase.
        if (ui16_start_torque > TORQUE_START_MAX_TORQUE && ui8_torque_start_transition_count <= TORQUE_START_CAPTURE_TRANSITIONS) {
            ui16_start_torque = TORQUE_START_MAX_TORQUE;
        }
        ui16_adc_pedal_torque_delta = ui16_start_torque;
    }
#endif
}

// Recompute two-segment piecewise linearisation slopes (K1, K2) whenever configuration parameters change
void pedal_torque_update_linearisation_parameters(void)
{
    uint32_t ui32_adc_max;
    uint32_t ui32_adc_knee_delta;
    uint32_t ui32_adc_segment2;
    uint32_t ui32_knee_norm;
    uint32_t ui32_k1_q16;
    uint32_t ui32_k2_q16;

    ui8_pedal_torque_parameters_error = 0;
    ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set;
    ui32_adc_max = (uint32_t)ui16_adc_pedal_torque_offset + (uint32_t)ui16_adc_pedal_torque_range;

    // Basic parameter range checks
    if ((ui16_adc_pedal_torque_offset < 100U) ||
        (ui16_adc_pedal_torque_offset > 300U) ||
        (ui16_adc_pedal_torque_range < 50U) ||
        (ui32_adc_max < 100U) ||
        (ui32_adc_max > 600U) ||
        (ui8_pedal_torque_knee_adc_percent == 0U) ||
        (ui8_pedal_torque_knee_adc_percent > 34U) ||
        (ui8_pedal_torque_per_10_bit_ADC_step_x100 == 0U))
    {
        ui8_pedal_torque_parameters_error = 1;
        return;
    }

    // ADC delta from offset to knee (knee_adc_percent is % of ADC range between knee and ADC max)
    ui32_adc_knee_delta = ((uint32_t)ui16_adc_pedal_torque_range * (100U - ui8_pedal_torque_knee_adc_percent)) / 100U;
    if (ui32_adc_knee_delta == 0U || ui32_adc_knee_delta >= ui16_adc_pedal_torque_range) {
        ui8_pedal_torque_parameters_error = 2;
        return;
    }

    ui16_adc_pedal_torque_adc_knee = ui16_adc_pedal_torque_offset + (uint16_t)ui32_adc_knee_delta;

    // First segment slope (0 kg -> 0, 80 kg -> 160): normalized = ADC_delta * (2 * ADC_step) / 167 in Q16
    ui32_k1_q16 = ((uint32_t)ui8_pedal_torque_per_10_bit_ADC_step_x100 * 2UL * 65536UL) / 167UL;
    ui32_pedal_torque_k1_q16 = ui32_k1_q16;
    if (ui32_k1_q16 == 0U) {
        ui8_pedal_torque_parameters_error = 3;
        return;
    }

    ui32_knee_norm = ((uint64_t)ui32_adc_knee_delta * ui32_k1_q16 + 32768ULL) >> 16;
    if (ui32_knee_norm == 0U || ui32_knee_norm >= 160U) {
        ui8_pedal_torque_parameters_error = 4;
        return;
    }
    ui8_pedal_torque_knee_value = (uint8_t)ui32_knee_norm;

    // Second segment slope: ADC knee -> ADC max maps to knee_norm -> 160
    ui32_adc_segment2 = (uint32_t)ui16_adc_pedal_torque_range - ui32_adc_knee_delta;
    if (ui32_adc_segment2 == 0U) {
        ui8_pedal_torque_parameters_error = 5;
        return;
    }
    ui32_k2_q16 = ((uint64_t)(160U - ui32_knee_norm) * 65536ULL) / ui32_adc_segment2;
    ui32_pedal_torque_k2_q16 = ui32_k2_q16;

    // Expected sensor characteristic: first segment must not be steeper than second segment
    if (ui32_pedal_torque_k1_q16 > ui32_pedal_torque_k2_q16) {
        ui8_pedal_torque_parameters_error = 6;
        return;
    }
}

uint8_t pedal_torque_linearise_adc(uint16_t ui16_adc_torque_filtered)
{
    uint32_t ui32_delta;
    uint32_t ui32_result;
    if (ui8_pedal_torque_parameters_error > 0) return 0;
    if (ui16_adc_torque_filtered <= ui16_adc_pedal_torque_offset) return 0;
    if ((uint32_t)ui16_adc_torque_filtered >= ((uint32_t)ui16_adc_pedal_torque_offset + (uint32_t)ui16_adc_pedal_torque_range)) return 160;

    // First segment
    if (ui16_adc_torque_filtered <= ui16_adc_pedal_torque_adc_knee) {
        ui32_delta = (uint32_t)ui16_adc_torque_filtered - (uint32_t)ui16_adc_pedal_torque_offset;
        ui32_result = ((uint32_t)ui32_delta * ui32_pedal_torque_k1_q16 + 32768U) >> 16;
        if (ui32_result >= 160U) return 160;
        return (uint8_t)ui32_result;
    }

    // Second segment
    ui32_delta = (uint32_t)ui16_adc_torque_filtered - (uint32_t)ui16_adc_pedal_torque_adc_knee;
    ui32_result = (uint32_t)ui8_pedal_torque_knee_value + (((uint32_t)ui32_delta * ui32_pedal_torque_k2_q16 + 32768U) >> 16);
    if (ui32_result >= 160U) return 160;
    return (uint8_t)ui32_result;
}

static uint16_t pedal_torque_denormalize_for_display(uint16_t ui16_torque_norm)
{
    uint32_t ui32_result;
    uint8_t ui8_adc_step = ui8_pedal_torque_per_10_bit_ADC_step_x100;
    if (ui8_adc_step == 0U) return 0;
    ui32_result = (((uint32_t)ui16_torque_norm * 167UL) + (uint32_t)ui8_adc_step) / ((uint32_t)ui8_adc_step * 2UL);
    return (uint16_t)ui32_result;
}

// ============================================================================
// TSDZ8 - Pedal torque -> motor current assist curves
// Assist parameter (0..249) = 50 * current_group + 5 * saturation_digit + curve_index
//  - current_group (0..4): 20%, 40%, 60%, 80%, 100% of max current
//  - saturation_digit (0..9): pedal weight for saturation (9=16kg ... 0=88kg)
//  - curve_index (0..4): 0=Slow, 1=Medium(Quad), 2=High, 3=Linear, 4=Decreasing
// ============================================================================
#define ASSIST_CURVE_COUNT       5
#define ASSIST_CURVE_POINTS     17
#define ASSIST_CMAX_COUNT       10
#define ASSIST_PARAMETER_MAX   249
#define Q24_ONE   16777216UL

static const uint8_t assist_curve_lut[ASSIST_CURVE_COUNT][ASSIST_CURVE_POINTS] = {
    { 0,0,0,2,6,11,19,28,39,53,68,87,109,135,166,204,255 },      // Slow
    { 0,0,1,7,15,25,37,50,65,81,99,119,140,163,189,219,255 },    // Medium (Quadratic)
    { 0,0,8,19,31,44,58,73,90,107,125,144,164,185,207,231,255 }, // High
    { 0,0,14,32,50,67,83,100,116,133,149,166,182,200,217,236,255 }, // Linear
    { 0,0,21,46,67,86,103,118,133,146,159,172,186,200,216,234,255 } // Decreasing
};

static const uint8_t assist_cmax_kg[ASSIST_CMAX_COUNT] = {16, 20, 24, 28, 32, 36, 40, 48, 64, 88};

// Decode assist parameter (0..249) and precalculate the 161-entry torque -> current LUT
// Code to decode the assist level (for torque) and to convert normalised torque to target current (using a LUT)
//================================================================
 // TSDZ8 - Pedal torque -> motor current assist curves
//================================================================ 
 // Convert the normalized pedal torque (0 ... 160) into a normalized motor-current (0 ... 255)
 // The assist level (0...249) combines 3 parameters:
 // Assistlevel  = 50 * current_group +  5 * saturation_digit +  profile
 //  current_group = Maximum motor current for selected assist level (in %; 100% = 255) 
 //           5 values 0=20%, 1=40%, 2=60%, 3=80%, 4=100%)
 //  saturation_digit = Pedal torque at which maximum current is reached (10 values specified in an array in trange 0...80kg) (So torque = Kg * 2)
 //           9=16kg, 8=20kg, 7=24kg, 6=28kg, 5=32kg, 4=36kg, 3=40kg, 2=48kg, 1=64kg, 0=88kg
 //  curve_index =  One of five torque/current curve profiles (each curve is defined in a LUT of 17 items, one index = interval of 16, so values are in range 0..255  )
//          0=Low, 1=medium=quadratic, 2=high, 3=linear, 4=decreasing
 // When assist level change, a LUT of 161 items is pre-calculated.
 // So when torque value changes, code just read the LUT

void decode_assist_parameter(uint8_t assist_parameter, uint8_t assist_mode)
{
	 uint8_t max_current; // 0=51=20%, 1=102=40%, 2=153=60%, 3=204=80%, 4=255=100%
	 uint16_t cmax; // Saturation torque in internal torque units (0...160
	 uint8_t curve_index; // 0...4
 
    uint8_t current_group;
    uint8_t saturation_digit;
    uint8_t saturation_index;
    uint8_t remainder;
    uint32_t reciprocal_q24;
    uint16_t torque;

    if (assist_parameter > ASSIST_PARAMETER_MAX) assist_parameter = ASSIST_PARAMETER_MAX;
	 //Extract maximum-current group( avoid a division)
    if (assist_parameter < 50)          current_group = 0;
    else if (assist_parameter < 100)    current_group = 1;
    else if (assist_parameter < 150)    current_group = 2;
    else if (assist_parameter < 200)    current_group = 3;
    else                                current_group = 4;

    remainder = assist_parameter - (current_group * 50);

	 // Extract saturation digit.(the 50 values in each group are divided into ten blocks of five values)
    if (remainder < 5)         saturation_digit = 0;
    else if (remainder < 10)   saturation_digit = 1;
    else if (remainder < 15)   saturation_digit = 2;
    else if (remainder < 20)   saturation_digit = 3;
    else if (remainder < 25)   saturation_digit = 4;
    else if (remainder < 30)   saturation_digit = 5;
    else if (remainder < 35)   saturation_digit = 6;
    else if (remainder < 40)   saturation_digit = 7;
    else if (remainder < 45)   saturation_digit = 8;
    else                       saturation_digit = 9;

	 // Extract profile.
    curve_index = remainder - saturation_digit * 5;
 
	// Calculate maximum current. (group 0 ->  51, group 1 -> 102, group 4 -> 255)
    max_current = (uint8_t)((current_group + 1) * 51);
	 
	 // Convert saturation digit into CMAX table index. digit 9 = index 0 = 16Kg, ...digit 0= index 9 = 88 kg
    saturation_index = 9 - saturation_digit;
    cmax = ((uint16_t)assist_cmax_kg[saturation_index]) << 1; // internal torque = kg * 2
    reciprocal_q24 = (Q24_ONE + (cmax >> 1)) / cmax;

	 // PRECALCULATE THE COMPLETE TORQUE -> CURRENT TABLE
	 // The generated table therefore contains exactly one current value for every possible torque value.
    for (torque = 0; torque <= 160; torque++)
    {
        uint32_t position_q16;
        uint8_t lut_index;
        uint8_t fraction;
        uint8_t y0, y1;
        uint16_t y;
        uint32_t current;

        if (torque == 0) {
            adc_assist_current_lut[assist_mode][torque] = 0;
            continue;
        }
        if (torque >= cmax) {
            adc_assist_current_lut[assist_mode][torque] = max_current;
            continue;
        }

		 // Calculate position in the 17-point curve LUT. position = torque / Cmax * 16
		 // position_q16:  integer part   = LUT segment
		 //                fractional     = interpolation position
        position_q16 = ((uint32_t)torque * reciprocal_q24) >> 8;
        position_q16 <<= 4;
		 // Extract LUT segment.
        lut_index = (uint8_t)(position_q16 >> 16);
        if (lut_index > 15) lut_index = 15;
        fraction = (uint8_t)((position_q16 >> 12) & 0x0F);

        y0 = assist_curve_lut[curve_index][lut_index];
        y1 = assist_curve_lut[curve_index][lut_index + 1];
        if (y1 >= y0) {
            y = (uint16_t)y0 + (((uint16_t)(y1 - y0) * fraction) >> 4);
        } else {
            y = (uint16_t)y0 - (((uint16_t)(y0 - y1) * fraction) >> 4);
        }

        // Scale curve output to maximum current. (current = y * max_current / 255) (1/255 ~= 257/65536).		 
        current = ((uint32_t)y * (uint32_t)max_current * 257UL + 32768UL) >> 16;
        if (current > max_current) current = max_current;
        adc_assist_current_lut[assist_mode][torque] = (uint8_t)current;
    }  // end for
}

static void check_system(void)
{
    // Voltage cut-off warning flag
    if (ui16_adc_battery_voltage_filtered < ui16_adc_voltage_cut_off) {
        ui8_voltage_cut_off_flag = 1;
    } else {
        ui8_voltage_cut_off_flag = 0;
    }

    // E02 ERROR_TORQUE_SENSOR
    static uint8_t ui8_riding_torque_mode = 0;
	
	// set riding torque mode
    if (((ui8_riding_mode == POWER_ASSIST_MODE)
      || (ui8_riding_mode == TORQUE_ASSIST_MODE)
      || (ui8_riding_mode == HYBRID_ASSIST_MODE)
      || (ui8_riding_mode == eMTB_ASSIST_MODE))
      && (ui8_adc_throttle_assist == 0U)) {
        ui8_riding_torque_mode = 1;
    } else {
        ui8_riding_torque_mode = 0;
    }
    // check torque sensor
    if (ui8_riding_torque_mode) {
        if ((ui16_adc_pedal_torque_offset > 300)
          || (ui16_adc_pedal_torque_offset < 10)
          || (ui16_adc_pedal_torque > 700)
          || (ui8_adc_pedal_torque_offset_error)) {
            ui8_m_system_state |= ERROR_TORQUE_SENSOR;
        }
    }

    // E03 ERROR_CADENCE_SENSOR (auto-clears when condition goes away)
#define CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD          250 // 250 * 100ms = 25 seconds
#define ADC_TORQUE_SENSOR_DELTA_THRESHOLD               (uint16_t)((ADC_TORQUE_SENSOR_RANGE_TARGET >> 1) + 20)
    static uint8_t ui8_check_cadence_sensor_counter;

    if ((ui16_adc_pedal_torque_delta_no_boost > ADC_TORQUE_SENSOR_DELTA_THRESHOLD)
      && (!ui8_startup_assist_flag) && (ui8_riding_torque_mode)
      && ((ui8_pedal_cadence_RPM > 130) || (ui8_pedal_cadence_RPM == 0U))) {
        ui8_check_cadence_sensor_counter++;
    } else {
        ui8_check_cadence_sensor_counter = 0;
        ui8_m_system_state &= ~ERROR_CADENCE_SENSOR;
    }

    if (ui8_check_cadence_sensor_counter > CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD) {
        ui8_m_system_state |= ERROR_CADENCE_SENSOR;
    }

    // E08 ERROR_SPEED_SENSOR (90 eRPS for TSDZ8 4-pole motor vs 180 eRPS for TSDZ2 8-pole)
#define CHECK_SPEED_SENSOR_COUNTER_THRESHOLD          125 // 125 * 100ms = 12.5 seconds
#define MOTOR_ERPS_SPEED_THRESHOLD                    90
    if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {
        static uint16_t ui16_check_speed_sensor_counter;
        if ((ui16_motor_speed_erps > MOTOR_ERPS_SPEED_THRESHOLD)
        && (ui8_riding_mode != WALK_ASSIST_MODE)
        && (ui8_riding_mode != CRUISE_MODE)) {
            ui16_check_speed_sensor_counter++;
        } else {
            ui16_check_speed_sensor_counter = 0;
        }

        if (ui16_wheel_speed_x10) {
            ui16_check_speed_sensor_counter = 0;
        }

        if (ui16_check_speed_sensor_counter > CHECK_SPEED_SENSOR_COUNTER_THRESHOLD) {
            ui8_m_system_state |= ERROR_SPEED_SENSOR;
        }
    }

    // E04 ERROR_MOTOR_BLOCKED (10 eRPS for TSDZ8 4-pole motor vs 20 eRPS for TSDZ2)
#define MOTOR_BLOCKED_COUNTER_THRESHOLD                 10  // 10 * 100ms = 1.0 second
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10     30  // 3.0 amps
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5      (uint8_t)(MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10 / 2)
#define MOTOR_BLOCKED_ERPS_THRESHOLD                    10
    static uint8_t ui8_motor_blocked_counter;

    if ((ui8_battery_current_filtered_x5 > MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5)
      && (ui16_motor_speed_erps < MOTOR_BLOCKED_ERPS_THRESHOLD)) {
        ++ui8_motor_blocked_counter;
        if (ui8_motor_blocked_counter > MOTOR_BLOCKED_COUNTER_THRESHOLD) {
            ui8_m_system_state |= ERROR_MOTOR_BLOCKED;
        }
    } else {
        ui8_motor_blocked_counter = 0;
    }

    // E05 ERROR_THROTTLE (checked during first 2.0 seconds after boot)
#define THROTTLE_CHECK_COUNTER_THRESHOLD         20
    uint8_t ui8_throttle_min_threshold = (uint8_t)(ui8_throttle_min + 5);
    static uint8_t ui8_throttle_check_counter;

    if ((ui8_throttle_feature_enabled) && (ui8_optional_ADC_function == THROTTLE_CONTROL)) {
        if (ui8_throttle_check_counter < THROTTLE_CHECK_COUNTER_THRESHOLD) {
            ui8_throttle_check_counter++;
            if ((ui16_adc_throttle >> 2) > ui8_throttle_min_threshold) {
                ui8_m_system_state |= ERROR_THROTTLE;
            }
        }
    }
}


// Blink phase of the lights patterns, also used by display drivers (blinking of function code)
uint8_t ui8_default_flash_state = 0;


// External lights & brake-light patterns (0..8)
static void ebike_control_lights(void)
{
#define DEFAULT_FLASH_ON_COUNTER_MAX      3
#define DEFAULT_FLASH_OFF_COUNTER_MAX     2
#define BRAKING_FLASH_ON_COUNTER_MAX      1
#define BRAKING_FLASH_OFF_COUNTER_MAX     1

    //static uint8_t ui8_default_flash_state; // there is another global variable. we must use the global variable
    static uint8_t ui8_default_flash_state_counter; // increments every function call -> 100 ms
    static uint8_t ui8_braking_flash_state;
    static uint8_t ui8_braking_flash_state_counter;

    ++ui8_default_flash_state_counter;
    ++ui8_braking_flash_state_counter;

    /****************************************************************************/

    // set default flash state
    if ((ui8_default_flash_state) && (ui8_default_flash_state_counter > DEFAULT_FLASH_ON_COUNTER_MAX)) {
        // reset flash state counter
        ui8_default_flash_state_counter = 0;

        // toggle flash state
        ui8_default_flash_state = 0;
    }
	else if ((!ui8_default_flash_state) && (ui8_default_flash_state_counter > DEFAULT_FLASH_OFF_COUNTER_MAX)) {
        // reset flash state counter
        ui8_default_flash_state_counter = 0;

        // toggle flash state
        ui8_default_flash_state = 1;
    }

    /****************************************************************************/

    // set braking flash state
    if ((ui8_braking_flash_state) && (ui8_braking_flash_state_counter > BRAKING_FLASH_ON_COUNTER_MAX)) {
        // reset flash state counter
        ui8_braking_flash_state_counter = 0;

        // toggle flash state
        ui8_braking_flash_state = 0;
    }
	else if ((!ui8_braking_flash_state) && (ui8_braking_flash_state_counter > BRAKING_FLASH_OFF_COUNTER_MAX)) {
        // reset flash state counter
        ui8_braking_flash_state_counter = 0;

        // toggle flash state
        ui8_braking_flash_state = 1;
    }

    /****************************************************************************/

    // select lights configuration
    switch (ui8_lights_configuration) {
      case 0:
        // set lights
        lights_set_state(ui8_lights_state);
        break;
      case 1:
        // check lights state
        if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 2:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
        case 3:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
            break;
        case 4:
        // check light and brake state
        if (ui8_lights_state && ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
            break;
      case 5:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
      case 6:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
        break;
        case 7:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_brake_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
            break;
        case 8:
        // check brake state
        if (ui8_brake_state) {
            // set lights
            lights_set_state(ui8_braking_flash_state);
        }
		else if (ui8_lights_state) {
            // set lights
            lights_set_state(ui8_default_flash_state);
        }
		else {
            // set lights
            lights_set_state(ui8_lights_state);
        }
            break;
	  default:
        // set lights
        lights_set_state(ui8_lights_state);
        break;
    }

    /*------------------------------------------------------------------------------------------------------------------

     NOTE: regarding the various light modes

     (0) lights ON when enabled
     (1) lights FLASHING when enabled

     (2) lights ON when enabled and BRAKE-FLASHING when braking
     (3) lights FLASHING when enabled and ON when braking
     (4) lights FLASHING when enabled and BRAKE-FLASHING when braking

     (5) lights ON when enabled, but ON when braking regardless if lights are enabled
     (6) lights ON when enabled, but BRAKE-FLASHING when braking regardless if lights are enabled

     (7) lights FLASHING when enabled, but ON when braking regardless if lights are enabled
     (8) lights FLASHING when enabled, but BRAKE-FLASHING when braking regardless if lights are enabled

     ------------------------------------------------------------------------------------------------------------------*/
}


#if GENERATE_LOG_DATA == (1)
// **********************  log data to be read by a rp2040 logger via SWD
/*
 * Structure lue par le logger RP2040 via SWD (sans arreter le coeur).
 * Taille : 48 octets = 12 mots de 32 bits (little-endian).
 *   -> cote RP2040 : ARRAY_WORDS = 12, ARRAY_ADDR = 0x20003F00 (adresse fixe, hors .bss/.data)
 *
 * Le mot 0 (seq) est un compteur de sequence 32 bits :
 *   impair = mise a jour en cours, pair = donnees coherentes. Echantillon n = seq / 2.
 *
 * Les valeurs sont stockees brutes (shifts + saturation seulement). La conversion en
 * unites physiques (A, V, deg...) se fait cote PC avec les facteurs indiques ci-dessous.
 * "A CONFIRMER" = unite deduite du nom de la variable, a verifier dans le firmware.
 */
typedef struct {
    volatile uint32_t seq;                      /* compteur de sequence (voir ci-dessus)                    */

    /* ---- 10 x uint16 ---- */
    uint16_t adc_torque_filtered;      /* [pas ADC] couple pedalier filtre (N.m = calibration PC)  */  
    uint16_t motor_speed_erps;         /* [eRPS] tr/min = v*15 (4 paires de poles)                 */
    uint16_t battery_voltage_mv;       /* [mV] V = v/1000                                          */
	uint16_t wheel_speed_x10;          /* [0,1 km/h] km/h = v/10                                   */
    uint16_t imag2_max;                /* [pas ADC 12 bits] sqrt(Imag2) : amplitude crete du courant de phase, A = v*0.04 (1000 = 40 A) */
    uint16_t mon_imag2_reg_max;        /* idem imag2_max (crete en regulation)                     */
    uint16_t mon_imag2_filt_max;       /* idem imag2_max (crete du courant filtre)                 */
    uint16_t mon_idc_max_15b;          /* [pas ADC 10 bits x 32] crete du courant batterie, A = v*0.005 (0,16 A par pas 10 bits) */
    uint16_t lead_total_q8_8;          /* [360/65536 deg] deg = v*360/65536                        */
    uint16_t error_current;            /* [2 mA] courant latche avec le code d'erreur (phase ou batterie selon le code), A = v/500, sature a 131 A ; 0 = pas de mesure */
    /* ---- 24 x uint8 / int8 ---- */
    uint8_t  pedal_torque_normalized;   /* [0..160] couple pedalier linearise et normalise          */
    uint8_t  adc_battery_current_target;   /* [pas ADC 10 bits] A = v*0.16                         */
	uint8_t  adc_battery_current_max;      /* idem                                                 */
	uint8_t  adc_battery_current_filtered; /* idem                                                 */
	uint8_t  duty_cycle_target;        /* [0..255 = 0..100 %] % = v*100/255                        */
	uint8_t  duty_cycle_actual;        /* [0..255 = 0..100 %] (ui16_g_duty_cycle >> 8)             */
	uint8_t  pedal_cadence_rpm;        /* [tr/min]                                                 */
	uint8_t  throttle;                 /* [0..255 = 0..100 %] % = v*100/255                        */
	uint8_t  assistance_1;             /* ui8_riding_mode_parameter, brut                          */
	uint8_t  assistance_2;             /* ui8_hybrid_torque_parameter, brut                        */

	uint8_t  riding_mode;              /* ui8_riding_mode, brut                                    */
	uint8_t  throttle_virtual;         /* ui8_throttle_virtual, brut                               */
	uint8_t  lead_base_total;          /* [360/65536 deg >> SH_LEAD_BASE] deg = v*2^SH_LEAD_BASE*360/65536 */
	int8_t   lead_corr;                /* [360/65536 deg >> SH_LEAD_CORR, signe] deg = v*2^SH_LEAD_CORR*360/65536 */
	uint8_t  fw_lead_offset;           /* [360/65536 deg >> SH_LEAD_FW] deg = v*2^SH_LEAD_FW*360/65536 (offset FW >= 0) */
	int8_t   mon_corr_min;             /* idem lead_corr ; +127 / -128 = pas encore de mesure (MON_NONE) */
	int8_t   mon_corr_max;             /* idem                                                     */
	int8_t   mon_psi_min_x10;          /* [0,1 deg >> SH_PSI, signe] deg = v*2^SH_PSI/10 ; sature a +127 / -128 */
	int8_t   mon_psi_max_x10;          /* idem                                                     */
    uint8_t  current_protection_code;  /* code brut (donne la nature du courant de error_current_2mA) */

	uint8_t  mon_debug_in_foc;         /* brut                                                     */
    uint8_t  monitor_system_state;     /* brut                                                     */
    uint8_t  mon_debug_in_motor_current; /* brut                                                   */
    uint8_t  reserve_u8;               /* libre (ex. etats binaires frein/PAS/..., ou temperature) */
} swd_log_t;

/* Erreur de compilation si la taille n'est pas 48 octets (compatible C99) */
typedef char swd_log_size_check[(sizeof(swd_log_t) == 48u) ? 1 : -1];

/* Decalages a droite appliques avant saturation (le PC multiplie par 2^SH). A ajuster
* selon la plage reelle observee : augmenter si la valeur sature, diminuer pour plus de precision. */
#define SH_LEAD_BASE   5   /* 360/65536 deg >> 5 : 0,176 deg par pas, max 44,8 deg (base total max 35 deg) */
#define SH_LEAD_FW     5   /* idem pour l'offset field weakening (>= 0) */
#define SH_LEAD_CORR   4   /* >> 4 : 0,088 deg par pas, +-11,2 deg (correction max +-7 deg) */
#define SH_PSI         1   /* psi en 0,2 deg par pas, +-25,4 deg */

static inline uint8_t  sat_u8 (uint32_t v) { return (v > 255u)   ? 255u   : (uint8_t)v;  }
static inline uint16_t sat_u16(uint32_t v) { return (v > 65535u) ? 65535u : (uint16_t)v; }
static inline int8_t   sat_s8 (int32_t v)  { return (v > 127) ? 127 : ((v < -128) ? -128 : (int8_t)v); }

extern volatile uint32_t ui32_Imag2_max;
extern volatile uint32_t ui32_mon_idc_max_15b;
extern uint32_t mon_imag2_reg_max;
extern uint32_t mon_imag2_filt_max;
extern int32_t  fw_lead_offset_q8_8;
extern int32_t  mon_corr_min;
extern int32_t  mon_corr_max;
extern int32_t  mon_psi_min_x10;
extern int32_t  mon_psi_max_x10;

// Fixed RAM address, free : .bss ends at 0x200017D0 and .no_init is at 0x20003FFC (see the link map).
// Must be the same value as ARRAY_ADDR in the rp2040 logger. Check the map after each build.
#define SWD_LOG_ADDR 0x20003F00u
#define g_swd_log ((volatile swd_log_t *)SWD_LOG_ADDR)

// The area is outside .data/.bss/.no_init : its content is random after power on, so clear it once.
__attribute__((constructor, used))
void swd_log_init(void)  // this attribute force the execution immediately after reset.
{
    volatile uint32_t *p = (volatile uint32_t *)SWD_LOG_ADDR;
    p[0] = 1u; // odd = not ready yet
    for (uint32_t i = 1; i < (sizeof(swd_log_t) / 4u); i++) {
        p[i] = 0u;
    }
}


// Latched error current converted in units of 2 mA (A = v / 500, max 131 A), whatever the unit of the raw value:
//   phase codes   : raw = Imag2 (square of the amplitude, ADC counts^2), 1 count = CPROT_PHASE_A_PER_COUNT_X1000 / 1000 A (0.04 A)
//                   -> isqrt(raw) * 0.04 A / 2 mA = isqrt(raw) * CPROT_PHASE_A_PER_COUNT_X1000 / 2
//   battery codes : raw = battery current in 15 bits = 10-bit steps * 32, 1 step = CPROT_BATT_A_PER_STEP10_X100 / 100 A (0.16 A)
//                   -> raw * 0.16 A / 32 / 2 mA = raw * CPROT_BATT_A_PER_STEP10_X100 * 5 / 32
// The code and the raw value are read together with the interrupts masked (they are written together).
static uint16_t error_current_to_2mA(uint8_t *p_code)
{
    uint32_t ui32_primask = __get_PRIMASK();
    __disable_irq();
    uint8_t  code = ui8_current_protection_code;
    uint32_t raw  = ui32_error_current_raw;
    __set_PRIMASK(ui32_primask);

    *p_code = code;
    switch (code) {
        case CPROT_FATAL_PHASE_PEAK:
        case CPROT_FATAL_PHASE_CRITICAL:
        case CPROT_SOFT_PHASE_RMS:
            return sat_u16((isqrt_u32(raw) * CPROT_PHASE_A_PER_COUNT_X1000) / 2u);
        case CPROT_FATAL_BATT_OVERCURRENT:
        case CPROT_FATAL_IDC_FAST:
        case CPROT_SOFT_IDC_SLOW:
            return sat_u16((raw * CPROT_BATT_A_PER_STEP10_X100 * 5u) >> 5);
        default:
			return 0;    // no code, or comparator (no measurement)
    }
}

void fill_swd_data(void)
{
    volatile swd_log_t *l = g_swd_log;
    uint8_t code;
	// Tant que l'initialisation avec le display n'est pas terminée, on maintient seq impair; so logger does not record the data
    if (ui8_m_motor_init_state != MOTOR_INIT_OK) {
        l->seq = 1u;
        return;
    }

	// Au tout premier cycle valide, si seq vaut 1, on le remet à 0 pour que le ++ suivant le passe à 1 (impair) puis 2 (pair)
    if (l->seq == 1u) {
        l->seq = 0u;
    }

    l->seq++;
    __DMB(); // force compiler to keep the same sequence
    /* ---- uint16 ---- */
    l->adc_torque_filtered          = ui16_adc_torque_filtered;
    l->motor_speed_erps             = ui16_motor_speed_erps;
    l->battery_voltage_mv           = ui16_battery_voltage_filtered_x1000;
    l->wheel_speed_x10              = ui16_wheel_speed_x10;
    l->imag2_max                    = sat_u16(isqrt_u32(ui32_Imag2_max));
    l->mon_imag2_reg_max            = sat_u16(isqrt_u32(mon_imag2_reg_max));
    l->mon_imag2_filt_max           = sat_u16(isqrt_u32(mon_imag2_filt_max));
    l->mon_idc_max_15b              = sat_u16(ui32_mon_idc_max_15b);
    l->lead_total_q8_8              = ui16_lead_total_q8_8;

    /* ---- uint8 / int8 ---- */
	l->pedal_torque_normalized    = sat_u8 (ui16_adc_pedal_torque_delta);
    l->adc_battery_current_target   = ui8_adc_battery_current_target;
    l->adc_battery_current_max      = ui8_adc_battery_current_max;
    l->adc_battery_current_filtered = ui8_adc_battery_current_filtered;
    l->duty_cycle_target            = ui8_duty_cycle_target;
    l->duty_cycle_actual            = (uint8_t)(ui16_g_duty_cycle >> 8);
    l->pedal_cadence_rpm            = ui8_pedal_cadence_RPM;
    l->throttle                     = ui8_throttle_adc_in;
    l->assistance_1                 = ui8_riding_mode_parameter;
    l->assistance_2                 = ui8_hybrid_torque_parameter;

    l->riding_mode                  = ui8_riding_mode;
    l->throttle_virtual             = ui8_throttle_virtual;
    l->lead_base_total              = sat_u8((uint32_t)ui16_lead_base_total_q8_8 >> SH_LEAD_BASE);
    l->lead_corr                    = sat_s8(((int32_t)(int16_t)ui16_lead_corr_q8_8) >> SH_LEAD_CORR);
    l->fw_lead_offset               = (fw_lead_offset_q8_8 > 0) ? sat_u8((uint32_t)fw_lead_offset_q8_8 >> SH_LEAD_FW) : 0u;
    l->mon_corr_min                 = sat_s8(mon_corr_min >> SH_LEAD_CORR);
    l->mon_corr_max                 = sat_s8(mon_corr_max >> SH_LEAD_CORR);
    l->mon_psi_min_x10              = sat_s8(mon_psi_min_x10 >> SH_PSI);
    l->mon_psi_max_x10              = sat_s8(mon_psi_max_x10 >> SH_PSI);
    l->error_current                = error_current_to_2mA(&code);

    l->current_protection_code      = code;
    l->mon_debug_in_foc             = ui8_mon_debug_in_foc;
    l->monitor_system_state         = ui8_m_system_state;
    l->mon_debug_in_motor_current   = ui8_mon_debug_in_motor_current;
    l->reserve_u8                   = 0;

    __DMB();
    l->seq++;
}
#endif
