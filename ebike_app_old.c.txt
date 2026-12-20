/*
 * TongSheng TSDZ2 motor controller firmware
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */
#include "cybsp.h"
#include "cy_utils.h"
#include "cy_retarget_io.h"
#include "ebike_app.h"
#include "main.h"
#include "motor.h"
#include "common.h"
#include "adc.h"
#include "systick.h"
#include "current_protection.h"

//#include "uart.h"

// for debug


// Motor init state
#define MOTOR_INIT_STATE_RESET                  0
#define MOTOR_INIT_STATE_NO_INIT                1
#define MOTOR_INIT_STATE_INIT_START_DELAY       2
#define MOTOR_INIT_STATE_INIT_WAIT_DELAY        3
#define MOTOR_INIT_OK                           4

// Motor init status
#define MOTOR_INIT_STATUS_RESET                 0
#define MOTOR_INIT_STATUS_GOT_CONFIG            1
#define MOTOR_INIT_STATUS_INIT_OK               2

// Communications package frame type
#define COMM_FRAME_TYPE_ALIVE                         0
#define COMM_FRAME_TYPE_STATUS                        1
#define COMM_FRAME_TYPE_PERIODIC                      2
#define COMM_FRAME_TYPE_CONFIGURATIONS                3
#define COMM_FRAME_TYPE_FIRMWARE_VERSION              4

// variables for various system functions
uint8_t ui8_m_system_state = ERROR_NOT_INIT; // start with system error because configurations are empty at startup
// mstrens remove static to use them as extern in main.c
uint8_t ui8_m_motor_init_state = MOTOR_INIT_STATE_RESET;
uint8_t ui8_m_motor_init_status = MOTOR_INIT_STATUS_RESET;
static uint8_t m_ui8_got_configurations_timer = 0;

// Initial configuration values
static uint16_t ui16_battery_low_voltage_cut_off_x10 = 300; 	// 36 V battery, 30.0V (3.0 * 10)
static uint8_t ui8_voltage_cut_off_flag = 0;
static uint16_t ui16_wheel_perimeter = 2050 ;               	// 26'' wheel: 2050 mm perimeter
static uint8_t ui8_wheel_speed_max = 25;                  		// 25 Km/h
uint8_t ui8_pedal_torque_per_10_bit_ADC_step_x100 = 67;
static uint8_t ui8_target_battery_max_power_div25 = 20;    		// 500W (500/25 = 20)
static uint8_t ui8_optional_ADC_function = 0;               	// 0 = no function

// system
static uint8_t ui8_assist_level_flag = 0;
static uint8_t ui8_riding_mode = OFF_MODE;
uint8_t ui8_riding_mode_parameter = 0;
static uint8_t ui8_walk_assist_parameter = 0;
//static uint8_t ui8_cruise_parameter = 0;
volatile uint8_t ui8_motor_enabled = 1;
uint8_t ui8_assist_without_pedal_rotation_threshold = 0;
static uint8_t ui8_assist_without_pedal_rotation_enabled = 0;
static uint8_t ui8_lights_configuration = 0;
static uint8_t ui8_assist_with_error_enabled = 0;
uint8_t ui8_lights_state = 0;
static uint8_t ui8_field_weakening_feature_enabled = 0;
uint8_t ui8_error_battery_overcurrent = 0;
static uint8_t ui8_error_battery_overcurrent_counter = 0;
static uint8_t ui8_battery_overcurrent_delay = 2;
uint8_t ui8_adc_battery_overcurrent = CPROT_BATT_FATAL_HW_STEPS; // fatal threshold of the filtered battery current; updated in update_current_limits()
static uint16_t ui16_adc_voltage_shutdown = 0;
static uint8_t ui8_voltage_shutdown_flag = 0;

// power control
static uint8_t ui8_battery_current_max = DEFAULT_VALUE_BATTERY_CURRENT_MAX;
uint8_t ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_up_inverse_step_default = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint8_t ui8_duty_cycle_ramp_down_inverse_step_default = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
uint16_t ui16_battery_voltage_filtered_x1000 = 0;
static uint8_t ui8_battery_current_filtered_x5 = 0;
static uint8_t ui8_motor_current_filtered_x5 = 0;
uint16_t ui16_adc_battery_voltage_filtered = 0; // also used by systick.c
uint8_t ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
uint8_t ui8_adc_battery_current_target = 0;
uint8_t ui8_duty_cycle_target = 0;

// ---------------------------------------------------
// Current protections reported to the display (see current_protection.h)
//  - ui8_current_protection_code : last protection that occurred, latched until power off
//    (the fatal ones are written directly in motor.c and here, the soft ones in systick.c)
//  - flag ERROR_BATTERY_OVERCURRENT in tx byte 19 : set for the fatal ones (in ui8_m_system_state) and, only while active, for the soft ones
// ---------------------------------------------------
volatile uint8_t ui8_current_protection_code = CPROT_NONE;
volatile uint32_t ui32_error_current_raw = 0; // current latched with the code (see current_protection.h)

// Current limits (called when a frame of the display arrives and every 25 ms because of the battery voltage).
//  - the regulation of the duty uses min(battery limit of the display, power of the selected mode / battery voltage): the only limit that depends on the mode
//  - the phase current limit is the hardware one (it protects the FETs and the motor, not the battery)
//  - the protections (soft threshold in systick.c, fatal threshold here) are derived from the battery limit of the display, whatever the mode
static void update_current_limits(void)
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
	// save new values.
	ui8_prev_cfg = ui8_battery_current_max;
	ui8_prev_power = ui8_target_battery_max_power_div25;
	ui16_prev_voltage = ui16_voltage;

	// battery current limit given by the user (configuration frame), in ADC steps of 0.16 A, limited by the hardware
	uint16_t ui16_cfg = cprot_batt_cfg_steps((uint16_t)(((uint16_t) ui8_battery_current_max * 100U) / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100));
	ui8_adc_battery_current_max = (uint8_t) cprot_batt_reg_steps(ui16_cfg, ui8_target_battery_max_power_div25, ui16_battery_voltage_filtered_x1000);
	ui8_adc_battery_overcurrent = (uint8_t) cprot_batt_fatal_steps(ui16_cfg);
	ui16_idc_slow_warn_15b = (uint16_t) (cprot_batt_soft_steps(ui16_cfg) << 5);
}



// Motor ERPS
uint16_t ui16_motor_speed_erps = 0;

// cadence sensor
// CADENCE_SENSOR_CALC_COUNTER_MIN = 4270 is from TSDZ2; here divided by 19 to take care that timeout counter is at 1khz instead of 19khz 
volatile uint16_t ui16_cadence_ticks_count_min_speed_adj = (CADENCE_SENSOR_CALC_COUNTER_MIN/19);

static uint8_t ui8_pedal_cadence_RPM = 0;
// added by mstrens to allow faster torque decrease 
uint8_t ui8_pedal_cadence_RPM_previous = 0;
//int16_t i16_pedal_cadence_RPM_decrease_ratio = 0 ;

// torque sensor
static uint16_t ui16_adc_pedal_torque_offset = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
static uint16_t ui16_adc_pedal_torque_offset_init = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
//static uint16_t ui16_adc_pedal_torque_offset_cal = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; // mstrens : not used in adapted logic 
static uint16_t ui16_adc_pedal_torque_offset_set = ADC_TORQUE_SENSOR_OFFSET_DEFAULT; 
static uint16_t ui16_adc_pedal_torque_offset_min = ADC_TORQUE_SENSOR_OFFSET_DEFAULT - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD; // 120
static uint16_t ui16_adc_pedal_torque_offset_max = ADC_TORQUE_SENSOR_OFFSET_DEFAULT ; // mstrens in new logic init may not exceed offset 
static uint8_t ui8_adc_pedal_torque_offset_error = 0;
//static uint8_t ui8_adc_torque_calibration_offset = 0; // mstrens - not used anymore
//static uint8_t ui8_adc_torque_middle_offset_adj = 0; // mstrens - not used anymore
static uint8_t ui8_adc_pedal_torque_offset_adj = 0; // mstrens 
//static uint8_t ui8_adc_pedal_torque_delta_adj = 0; // mstrens - not used anymore
//static uint8_t ui8_adc_pedal_torque_range_adj = 0; // mstrens not used anymore 
static uint16_t ui16_adc_pedal_torque_range = 160;
static uint16_t ui16_adc_pedal_torque_range_ingrease_x100 = 0;
//static uint8_t ui8_adc_pedal_torque_angle_adj = 0; // not used currently
//static uint16_t ui16_adc_pedal_torque_range_target_max = 0; // mstrens not used anymore 
uint16_t ui16_adc_coaster_brake_threshold = 0;
uint8_t ui8_coaster_brake_enabled = 0;
static uint8_t ui8_coaster_brake_torque_threshold = 0;
static uint16_t ui16_adc_pedal_torque = 0;
static uint16_t ui16_adc_pedal_torque_filtered_no_curve = 0; // torque after averaging, normalisation, linearization  

static uint16_t ui16_adc_pedal_torque_delta = 0; // torque after averaging, normalisation, linearization (sometime modified e.g by smoort startup)(no curve)
static uint16_t ui16_adc_pedal_torque_delta_temp = 0; // idem ; copy to be able to restore (not modified by some functions); used for cadence assist mode
static uint16_t ui16_adc_pedal_torque_delta_no_boost = 0; // torque after normalisation, linearization but no curve
//static uint16_t ui16_pedal_torque_x100 = 0; // mstrens :  not used because hybrid mode recalculate it
static uint8_t ui8_torque_sensor_calibration_enabled = 0;
static uint8_t ui8_hybrid_torque_parameter = 0;
static uint8_t ui8_eMTB_based_on_power = 1;  // this parameter is not used anymore because emtb uses the same code as torque assist mode (does not depend directly on battery voltage)
// added by mstrens
#define TOFFSET_CYCLES 120 // 3sec (25ms*120)
static uint8_t toffset_cycle_counter = 0;
// get_pedal_torque has been totally rewrittent for TSDZ8 (do not update based on TSDZ2)

// for Spider logic  
static uint16_t ui16_TSamples[21];
static uint8_t ui8_TSamplesNum = 0;
static uint8_t ui8_TSamplesPos = 0;
static uint16_t ui16_TSum = 0;

// Difference between two samples taken at the same PAS position
static int16_t i16_TorqueDiffSamePosition = 0;
static int16_t i16_TorqueDiffSamePositionFiltered = 0;

// Filtered instantaneous torque in in get_pedal_torque (at 40Hz)
static uint16_t ui16_TorqueInstantFiltered = 0;

extern volatile uint8_t ui8_pas_active;  // updated in systick
extern volatile uint16_t ui16_torque_event_adc;
extern volatile uint8_t ui8_torque_event_seq;
static uint8_t ui8_torque_event_seq_consumed = 0;
static uint8_t ui8_pas_active_prev = 0;

// Pedal torque state management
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

// Latest normalised sample received at a PAS transition
static uint16_t ui16_torque_last_pas_sample = 0;
static uint8_t ui8_torque_new_pas_sample = 0;

#define LUT_CURRENT_SIZE 161 // Lut is 161 because normalized torque varies from 0 up to 160; so table can be read directly
uint8_t adc_assist_current_lut[2][161] = {0}; //current conversion table
static void reset_torque_samples(void);
static void update_pedal_torque_state(void);
uint8_t pedal_torque_linearise_adc(uint16_t ui16_adc_torque_filtered);
static uint16_t pedal_torque_denormalize_for_display( uint16_t ui16_torque_norm);
static void update_ramp_up_with_torque_impulse();
void swd_log_init(void);
void fill_swd_data(void);

// values used to linearise and normalise ADC torque
uint16_t ui16_adc_pedal_torque_adc_knee;    // ADC at knee point
uint32_t ui32_pedal_torque_k1_q16;           // pente segment 1, Q16
uint32_t ui32_pedal_torque_k2_q16;           // pente segment 2, Q16
uint8_t  ui8_pedal_torque_knee_value;        // output at knee point (0...160)
uint8_t ui8_pedal_torque_parameters_error = 10;   // this value should be replaced by 0 when configuration parameters are received from display
uint16_t ui16_adc_pedal_torque_delta_display; // use to transmit the adc torque being used by display when it calculates human torque (multiplying by ADC step)


// wheel speed sensor
static uint16_t ui16_wheel_speed_x10 = 0;
static uint8_t ui8_speed_limit_high_exceeded = 0;
uint8_t ui8_wheel_speed_simulate = 0;  //added by mstrens to simulate a fixed speed whithout having a speed sensor like for non 860C version


// motor temperature control
//static uint16_t ui16_motor_temperature_filtered_x10 = 0;
//static uint8_t ui8_motor_temperature_max_value_to_limit = 0;
//static uint8_t ui8_motor_temperature_min_value_to_limit = 0;

// throttle control
static uint8_t ui8_adc_throttle_assist = 0;
static uint8_t ui8_throttle_adc_in = 0;
static uint8_t ui8_throttle_virtual = 0;
static uint8_t ui8_throttle_legal = 0;
static uint8_t ui8_throttle_feature_enabled = 0;
// added by mstrens to allow to change the limit with the display
static uint8_t ui8_throttle_min = ADC_THROTTLE_MIN_VALUE ;
static uint8_t ui8_throttle_max = ADC_THROTTLE_MAX_VALUE ;

// cruise control
static uint8_t ui8_cruise_PID_initialize = 1;
static uint16_t ui16_wheel_speed_target_received_x10 = 0;
static uint8_t ui8_cruise_legal = 0;

// walk assist
static uint8_t ui8_walk_assist_speed_target_x10 = 0;
static uint8_t ui8_walk_assist_duty_cycle_counter = 0;
static uint8_t ui8_walk_assist_duty_cycle_target = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint8_t ui8_walk_assist_duty_cycle_max = WALK_ASSIST_DUTY_CYCLE_MIN;
static uint8_t ui8_walk_assist_adj_delay = WALK_ASSIST_ADJ_DELAY_MIN;
static uint16_t ui16_walk_assist_wheel_speed_counter = 0;
static uint16_t ui16_walk_assist_erps_target = 0;
static uint16_t ui16_walk_assist_erps_min = 0;
static uint16_t ui16_walk_assist_erps_max = 0;
static uint8_t ui8_walk_assist_speed_flag = 0;

// startup boost
static uint8_t ui8_startup_boost_enabled = 0;
static uint8_t ui8_startup_boost_at_zero = 0;
static uint8_t ui8_startup_boost_flag = 0;
//static uint16_t ui16_startup_boost_factor_array[120];
static uint8_t ui8_startup_boost_cadence_step = 0;

// smooth start
static uint8_t ui8_smooth_start_enabled = 1;
static uint8_t ui8_smooth_start_flag = 0;
static uint8_t ui8_smooth_start_counter = 0;
static uint8_t ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
static uint8_t ui8_smooth_start_counter_set_temp = SMOOTH_START_RAMP_DEFAULT;

// startup assist
static uint8_t ui8_startup_assist_flag = 0;
static uint8_t ui8_startup_assist_adc_battery_current_target = 0;

// UART
#define UART_NUMBER_DATA_BYTES_TO_RECEIVE   88
#define UART_NUMBER_DATA_BYTES_TO_SEND      29

volatile uint8_t ui8_received_package_flag = 0;
volatile uint8_t ui8_rx_buffer[UART_NUMBER_DATA_BYTES_TO_RECEIVE];
//volatile uint8_t ui8_rx_counter = 0;
volatile uint8_t ui8_rx_cnt = 0;
volatile uint8_t ui8_rx_len = 0;
volatile uint8_t ui8_tx_buffer[UART_NUMBER_DATA_BYTES_TO_SEND];
// initialize the ui8_tx_counter like at the end of send operation to enable the first send.
//volatile uint8_t ui8_tx_counter = UART_NUMBER_DATA_BYTES_TO_SEND + 1;
static volatile uint8_t ui8_m_tx_buffer_index = 0;
volatile uint8_t ui8_i = 0;
volatile uint8_t ui8_byte_received = 0;
volatile uint8_t ui8_state_machine = 0;
static uint16_t ui16_crc_rx = 0;
static uint16_t ui16_crc_tx = 0;
//volatile uint8_t ui8_message_ID = 0;
static uint8_t ui8_comm_error_counter = 0;

static void communications_controller(void);
static void communications_process_packages(uint8_t ui8_frame_type);
//static void uart_receive_package(void);
//static void uart_send_package(void);
// to debug
uint16_t debug1 =0;
uint16_t debug2 =0;
uint16_t debug3 =0;
uint16_t debug4 =0;
uint16_t debug5 =0;
uint16_t debug6 =0;
uint16_t debug7 =0;
uint16_t debug8 =0;
uint16_t debug9 =0;

// added by mstrens to optimise hall positions
//extern volatile uint8_t ui8_best_ref_angles[8];

uint16_t ui16_adc_throttle;
// added by mstrens in order to allow changes in ucPorobe for testing with different speed  and same load
uint8_t ui8_pwm_duty_cycle_max = PWM_DUTY_CYCLE_MAX;
// added by mstrens for using testing mode
uint8_t ui8_test_mode_flag = DEFAULT_TEST_MODE_FLAG ; // can be changed in uc_probe
uint8_t ui8_battery_current_target_testing = DEFAULT_BATTERY_CURRENT_TARGET_TESTING_A ; // value is in A ; this is a default value that can be changed with uc_probe
uint8_t ui8_duty_cycle_target_testing = DEFAULT_DUTY_CYCLE_TARTGET_TESTING; // max is 245, this is a default value that can be changed with uc_probe
#define AVERAGING_BITS 6
#define AVERAGING_CNT (1<<AVERAGING_BITS) // 25 msec per cycle; 64 = 1,5 sec
uint32_t ui32_battery_current_mA_acc =0;
uint32_t ui32_battery_current_mA_cnt = AVERAGING_CNT;
uint32_t ui32_battery_current_mA_avg = 0;

//added by mstrens to get torque knee weight (range 0/40) based on another value received from an array
//static uint8_t ui8_adc_pedal_torque_angle_adj_array[41] = {160, 138, 120, 107, 96, 88, 80, 74, 70, 66, 63, 59, 56, 52,
//	50, 47, 44, 42, 39, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20, 19, 18, 17, 16 };
uint8_t ui8_pedal_torque_knee_adc_percent= 10; // filled with buffer[50] = value from ui8_adc_pedal_torque_offset_adj (0...34)
//uint8_t ui8_pedal_torque_max_weight = 80; // filled with buffer[81] = 2 * value from ui8_coast_brake_adc (5...50) 

uint32_t ui32_current_1_rotation_ma = 0; // average current over 1 electric rotation

//uint8_t ui8_lead_angle_to_display = 10; // select the lead angle to transmit to the display
                                       // 10 = total lead angle, 
									   // 11 =  part of base lead angle depending on rpm
									   // 12 =  part of base lead angle depending on current
									   // 13 = base lead angle (sum of 2 parts)
									   // 14 = correction based on Id 
// added to select one field that can be monitored on display (when it is the max of a field, it can be reset switching the light on or off - pressing long on + key )
uint8_t ui8_mon_id_for_foc = 0; // based on index in an array. Value in array received in rx_buffer[52] from communication frame = torque angle adj on 860c display
uint8_t ui8_mon_id_for_motor_current = 0; // based Value received in rx_buffer[81] from communication frame = coaster threshold on 860C display
uint8_t ui8_mon_debug_in_foc = 100;             // value displayed in FOC (on technical menu) for MON_DEBUG
uint8_t ui8_mon_debug_in_motor_current = 200;   // value displayed in "motor current" (on main screen) for MON_DEBUG

// system functions
static void get_battery_voltage(void);
static void get_pedal_torque(void);
static void calc_wheel_speed(void);
static void calc_cadence(void);

static void ebike_control_lights(void);
static void ebike_control_motor(void);
static void check_system(void);

static void set_motor_ramp(void);
//static void apply_startup_boost(void); not used anymore (power assist mode deleted)
static void apply_smooth_start(void);

//static void apply_power_assist(void);
static void apply_torque_assist(void);
static void apply_cadence_assist(void);
//static void apply_emtb_assist(void);
//static void apply_hybrid_assist(void);
static void apply_cruise(void);
static void apply_walk_assist(void);
static void apply_calibration_assist(void);
static void apply_throttle(void);
static void apply_temperature_limiting(void);
static void apply_speed_limit(void);


// integer square root (used every 25 ms only)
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

void ebike_app_controller(void) // is called every 25ms by main()
{
	// calculate motor ERPS = electrical rotation per sec ; ui16_hall_counter_total is the number of tick (4usec/tick) for a full electric rotation
    // 0x8000 was the value for TSDZ2; 
	// TSDZ8 should test on a value that is 2 * because there is 4 poles instead of 8 and so it takes more ticks for the same mecanical speed
	//if ((ui16_hall_counter_total >= 0x8000 ) || (ui16_hall_counter_total < 10)) { For TSDZ2
	// > 0X8000 = >32000 ; *4 usec = 0,131 sec per electric rotation ; for TSDZ2 * 8 = 1 sec per rotation = 60 rotations mecanical /sec
	// normally this should not happens because there is already a check in motor.c that set ui16_hall_counter_total = 0xffff when enlapsed time is more than a value
	// So, we should not exceed a uint16_t variable
	
	//if ((ui16_hall_counter_total >= 0xF000 ) || (ui16_hall_counter_total < 10)) {
    //    ui16_motor_speed_erps = 0;  // speed is 0 if number of ticks is to high
    //} else {
        //ui16_motor_speed_erps = (uint16_t)(HALL_COUNTER_FREQ >> 2) / (uint16_t)(ui16_tmp >> 2); // 250000/nrOfTicks; so in sec
	//	ui16_motor_speed_erps = ((uint32_t) HALL_COUNTER_FREQ) / ui16_hall_counter_total; // 250000/nrOfTicks; so rotation in sec
	//}
	ui16_motor_speed_erps = pll_get_erps(); // speed is calculated in PLL based on interval between 2 hall front (usually with pll correction)
	// calculate the wheel speed
	calc_wheel_speed();
	
	// calculate the cadence and set limits from wheel speed
	calc_cadence();

	// Calculate filtered Battery Voltage (mV)
    get_battery_voltage(); // get a ui16_adc_voltage filtered value and convert it in mv with ui16_battery_voltage_filtered_x1000
	
    
    // Calculate filtered Battery Current (Ampx5)
    ui8_battery_current_filtered_x5 = (uint8_t)(((uint16_t) ui8_adc_battery_current_filtered * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) / 20);
	
	// Calculate filtered Motor Current (Ampx5)
    {   // peak phase current: 0.040 A per count, so A x 5 = counts / 5; saturated at 255
        uint32_t ui32_counts = ui8_motor_enabled ? isqrt_u32(ui32_Imag2_filt) : 0U;
        uint32_t ui32_motor_current_x5 = ui32_counts / 5U;
        ui8_motor_current_filtered_x5 = (ui32_motor_current_x5 > 255U) ? 255U : (uint8_t) ui32_motor_current_x5;
    }
	
	// prepare pedal torque to be used
	uint8_t ui8_pas_active_now = ui8_pas_active; // save the value from systick ISR
	if (ui8_pas_active_now != ui8_pas_active_prev) {
		if (!ui8_pas_active_now) { 	
			reset_torque_samples(); // Pedaling stopped: reset the sliding torque buffer.
			ui8_torque_event_seq_consumed = ui8_torque_event_seq; // Discard any pending torque sample.
		}
		ui8_pas_active_prev = ui8_pas_active_now;
	}

	if (ui8_pas_active_now) { 
		uint8_t ui8_seq_before = ui8_torque_event_seq;
		if (ui8_seq_before != ui8_torque_event_seq_consumed) {
			uint16_t ui16_adc_sample = ui16_torque_event_adc; // = raw adc when pas trensition occured
			uint8_t ui8_seq_after = ui8_torque_event_seq;
			if (ui8_seq_before == ui8_seq_after) { // Check that the sample was not replaced during the read.
				if (ui8_pas_active) { // Check that PAS is still active.
					ui8_torque_event_seq_consumed = ui8_seq_before;
					new_torque_sample(ui16_adc_sample); // process new raw ADC captured during a PAS transition
				}
			}
		}
	}

	// Get actual torque value (independent of PAS events).
	//uint16_t ui16_adc_torque = ui16_adc_torque_filtered;

	// Calculate pedal torque and human power.
	get_pedal_torque();

	// Adjust torque according to the current pedaling state.
	update_pedal_torque_state();
	
	// send/receive data every 2 cycles (25ms * 2)
	// control external lights every 4 cycles (25ms * 4)
	// check system errors every 4 cycles (25ms * 4)	
    static uint8_t ui8_counter;

	switch (ui8_counter++ & 0x03) {
		case 0: 
			communications_controller();
			break;
		case 1:
			ebike_control_lights();
			break;
		case 2:
			communications_controller(); 
			break;
		case 3:
			check_system();
			hall_calibrate();  // calibrate the hall position (using result of data saved by ISR when speed is high enough)
			/*
			// added by mstrens
			ui8_best_ref_angles[1] = ui8_best_ref_angles1;
			ui8_best_ref_angles[2] = ui8_best_ref_angles2;
			ui8_best_ref_angles[3] = ui8_best_ref_angles3;
			ui8_best_ref_angles[4] = ui8_best_ref_angles4;
			ui8_best_ref_angles[5] = ui8_best_ref_angles5;
			ui8_best_ref_angles[6] = ui8_best_ref_angles6; 			break;
			*/
			break;
	}
	
	// use received data and sensor input to control motor
    ebike_control_motor();

    /*------------------------------------------------------------------------

     NOTE: regarding function call order

     Do not change order of functions if not absolutely sure it will
     not cause any undesirable consequences.

     ------------------------------------------------------------------------*/
	// for debugging
	//debug1 = ui8_best_ref_angles[2];
	//debug2 = ui8_best_ref_angles[3];
	//debug3 = ui8_best_ref_angles[4];
	//debug4 = ui8_best_ref_angles[5];
	//debug5 = ui8_best_ref_angles[6];
	
	#if ( GENERATE_DATA_FOR_REGRESSION_ANGLES == (1) )
	// allow to calculate the regressions for each interval; 
	// first is the duty cycle
	// second value is the previous ticks for 360°
	// next one is the ticks between 5 and 1; then between 1 and 3, between 3 and 2 ...
	if (ticks_intervals_status == 2) { // when all 8 values have been written by irq0 in motor.c
		SEGGER_RTT_printf(0,"%u,%u,%u,%u,%u,%u,%u,%u\r\n", ticks_intervals[7],ticks_intervals[0],ticks_intervals[1],ticks_intervals[3],ticks_intervals[2],ticks_intervals[6],ticks_intervals[4],ticks_intervals[5] );
		ticks_intervals_status = 0; // reset status to allow a new capture
	}
	#endif
	
	#if GENERATE_LOG_DATA == (1)
	// copy the main values in the log area read by the rp2040 via SWD (every 25 ms)
	fill_swd_data();
	#endif

}


static void ebike_control_motor(void) // is called every 25ms by ebike_app_controller()
{
    // reset control variables (safety)
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT; // 194 = low acceleration
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT; // 73 = low deceleration
    ui8_adc_battery_current_target = 0;
    ui8_duty_cycle_target = 0;
	
	// the current limits depend on the battery voltage: recalculate them (before, they were only calculated when the power of the display changed)
	update_current_limits();
	
	// field weakening: this is only the PERMISSION. The speed condition, the amount of lead, the ramps and the limits (duty, battery voltage, Id)
	// are all in systick.c (update_field_weakening). The permission is released only after FW_RELEASE_CYCLES x 25 msec without request,
	// so that a short dip of the conditions does not stop the field weakening.
	{
		const uint8_t FW_RELEASE_CYCLES = 4;
		static uint8_t ui8_fw_release_counter = 0;
		if ((ui8_field_weakening_feature_enabled)                                                   // option of the display
			&& (ui8_adc_battery_current_filtered < ui8_controller_adc_battery_current_target)       // the controller wants more current than the motor receives
			&& (!ui8_adc_throttle_assist)) {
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

    // reset initialization of Cruise PID controller
    if (ui8_riding_mode != CRUISE_MODE) {
		ui8_cruise_PID_initialize = 1;
	}
	
	

	// added by mstrens (test mode flag)
	 // ********************* here the 2 main ways to run the motor (one for test/calibration, the other for normal use) *****************
	if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {
    // select riding mode and calculate ui8_adc_battery_current_target and ui8_duty_cycle_target is 255 (or 0)
    //        It also adapt the ramp up and down inverse step that has an impact on how fast the motor react to a change.
		switch (ui8_riding_mode) {
			case POWER_ASSIST_MODE: apply_torque_assist(); break;
			case TORQUE_ASSIST_MODE: apply_torque_assist(); break;
			case CADENCE_ASSIST_MODE: apply_cadence_assist(); break;
			case eMTB_ASSIST_MODE: apply_torque_assist(); break;
			case HYBRID_ASSIST_MODE: apply_torque_assist(); break;
			
			//case POWER_ASSIST_MODE: apply_power_assist(); break;
			//case TORQUE_ASSIST_MODE: apply_torque_assist(); break;
			//case CADENCE_ASSIST_MODE: apply_cadence_assist(); break;
			//case eMTB_ASSIST_MODE: apply_emtb_assist(); break;
			//case HYBRID_ASSIST_MODE: apply_hybrid_assist(); break;
			case CRUISE_MODE: apply_cruise(); break;
			case WALK_ASSIST_MODE: apply_walk_assist(); break;
			case MOTOR_CALIBRATION_MODE: apply_calibration_assist(); break;
		}
	} else { // we are in testing mode 
		// for testing, we force the 4 parameters used to control the motor
		ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;     // 194 = low acceleration
		ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;  // 73 = low deceleration
		// set current target to the testing value and check with max
		{   // compute on 16 bits and clamp BEFORE storing in the 8 bits variable (else a target of 41 A or more wraps around)
			uint16_t ui16_target_testing = ((uint16_t) ui8_battery_current_target_testing * 100U) / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
			if (ui16_target_testing > ADC_10_BIT_BATTERY_CURRENT_MAX) ui16_target_testing = ADC_10_BIT_BATTERY_CURRENT_MAX;
			ui8_adc_battery_current_target = (uint8_t) ui16_target_testing;
		}
		// in case of error, force current target to 0 to avoid that motor starts again (with code for motor enable)
		// todo : added by mstrens change ui8_system_state because 860c uses another field
		if(	ui8_m_system_state )  {
			ui8_adc_battery_current_target = 0;
		}	
		// set duty cycle target to the tesing value and check against max
		ui8_duty_cycle_target = ui8_duty_cycle_target_testing;
		if (ui8_duty_cycle_target >= ui8_pwm_duty_cycle_max ) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;  
		}
		ui8_riding_mode_parameter =  50; // if it is set on 0 , it means that there is no assist and motor stays/goes off in safety checks
		// todo : check if those fields are ok for 860C version
		ui8_duty_cycle_ramp_up_inverse_step = DEFAULT_RAMP_UP_INVERSE_TESTING; // 194 = low acceleration
		ui8_duty_cycle_ramp_down_inverse_step = DEFAULT_RAMP_DOWN_INVERSE_TESTING; // 73 = low deceleration
	}

    // select optional ADC function
    switch (ui8_optional_ADC_function) {   //  received from display
		case THROTTLE_CONTROL:    // 2 = throttle
			apply_throttle();
			break;
		case TEMPERATURE_CONTROL:  // 1 = temperature
			//apply_temperature_limiting();  // in TSDZ8, there is no temperature control foreseen currently
			if (ui8_throttle_virtual) {apply_throttle();}
			break;
		default:
			if (ui8_throttle_virtual) {apply_throttle();}
			break;
    }

    // speed limit :  reduce ui8_adc_battery_current_target progressively (up to 0) when close to speed limit (or exceed)
    apply_speed_limit();

	// used only in 860C version
	// check if motor init delay has to be done (from v.1.1.0)
	switch (ui8_m_motor_init_state)	{
	  case MOTOR_INIT_STATE_INIT_START_DELAY:
		m_ui8_got_configurations_timer = 40;
		ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_WAIT_DELAY;
		// no break to execute next code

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

	// only for 860C version (strange!)
	// Check battery voltage if lower than shutdown value (safety)
	// ui16_adc_voltage is a single unfiltered sample: the shutdown needs VOLTAGE_SHUTDOWN_DELAY_COUNT successive checks (4 x 25 msec) below the threshold
	#define VOLTAGE_SHUTDOWN_DELAY_COUNT 4
	static uint8_t ui8_voltage_shutdown_count = 0;
	if ((ui16_adc_voltage < ui16_adc_voltage_shutdown)
	  &&(ui8_m_motor_init_state == MOTOR_INIT_OK)) {
		if (ui8_voltage_shutdown_count < VOLTAGE_SHUTDOWN_DELAY_COUNT) ui8_voltage_shutdown_count++;
		if (ui8_voltage_shutdown_count >= VOLTAGE_SHUTDOWN_DELAY_COUNT) {
			ui8_m_system_state |= ERROR_FATAL; // Undervoltage
			ui8_voltage_shutdown_flag = 1;
		}
	} else {
		ui8_voltage_shutdown_count = 0;
	}
	
	// Check battery Over-current (read current here in case PWM interrupt for some error was disabled)
	//the resistance/gain in TSDZ8 is 4X smaller than in TSDZ2; still ADC is 12 bits instead of 10; so ADC 12bits TSDZ8 = ADC 10 bits TSDZ2
	// in TSDZ2, we used only the 8 lowest bits of adc; 1 adc step = 0,16A
	// In tsdz8, the resistance is (I expect) 0.003 Ohm ; So 1A => 0,003V => 0,03V (gain aop is 10)*4096/5Vcc = 24,576 steps
	//      SO 1 adc step = 1/24,576 = 0,040A
	// For 10 A, TSDZ2 should gives 10/0,16 = 62 steps
	// For 10 A, TSDZ8 shoud give 10*24,576 steps
	// to convert TSDZ8 steps in the same units as TSDZ2, we shoud take ADC *62/245,76 = 0,25 and divide by 4 (or >>2)
	// current is available in gr0 ch1 result 8 in queue 0 p2.8 and/or in gr0 ch0 result in 12 (p2.8)
	
	// Fatal: filtered battery current above the threshold (derived from the battery limit of the display, see update_current_limits())
	// during the delay of the display but at least CPROT_BATT_FATAL_MIN_DELAY_CYCLES x 25 ms (the check can no more be disabled by the display)
	{
		static uint8_t ui8_batt_overcurrent_reported = 0;
		uint8_t ui8_delay = (ui8_battery_overcurrent_delay > CPROT_BATT_FATAL_MIN_DELAY_CYCLES) ? ui8_battery_overcurrent_delay : CPROT_BATT_FATAL_MIN_DELAY_CYCLES;
		if ( ui8_adc_battery_current_filtered > ui8_adc_battery_overcurrent) {
			if (ui8_error_battery_overcurrent_counter < 255) ui8_error_battery_overcurrent_counter++;
		} else {
			ui8_error_battery_overcurrent_counter = 0;
		}
		if (ui8_error_battery_overcurrent_counter >= ui8_delay) {
			if (!ui8_batt_overcurrent_reported) {
				// interrupts masked: the code and its current must stay paired (fatal codes are also written from interrupts)
				uint32_t ui32_primask = __get_PRIMASK();
				__disable_irq();
				if ((ui8_current_protection_code == CPROT_NONE) || (ui8_current_protection_code > CPROT_FATAL_LAST)) {
					ui32_error_current_raw = (uint32_t)ui8_adc_battery_current_filtered << 5;
					ui8_current_protection_code = CPROT_FATAL_BATT_OVERCURRENT;// code for the display, only the first time
				}
				__set_PRIMASK(ui32_primask);
				ui8_batt_overcurrent_reported = 1;
			}
			ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT ; 
		}
	}

	

	// added by mstrens to use also checks done in motor.c (in ISR) that are only to protect controller (does not take care of user parameter in congig or 860c setup)
	// (the code for the display has already been written by the interrupt that set the flag)
	if (fault_phase_current_peak || fault_idc_fast || fault_comparator) ui8_m_system_state |= ERROR_BATTERY_OVERCURRENT ;

	// for debug
	// calculate an average in mA (to find parameters giving lowest current)
	ui32_current_1_rotation_ma = (ui8_adc_battery_current_filtered * 10 * BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100) ;
	
	ui32_battery_current_mA_acc += ui32_current_1_rotation_ma;
	ui32_battery_current_mA_cnt--;
	if (ui32_battery_current_mA_cnt == 0){ // so about 1.5 sec
		// calculate avg current of avg of each rotation
		ui32_battery_current_mA_avg = ui32_battery_current_mA_acc >> AVERAGING_BITS;
		//  Var = (SumSq − (Sum × Sum) / n) / (n − 1)  Wikipedia
		ui32_battery_current_mA_cnt = AVERAGING_CNT ;
		ui32_battery_current_mA_acc = 0;		
	}

    // reset control parameters if... (safety)
    if ((ui8_brake_state)
	  || (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
	  || (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
	  || (ui8_m_system_state & ERROR_THROTTLE)
	  || (ui8_m_system_state & ERROR_FATAL)
	  || (!ui8_motor_enabled)
	  || (!ui8_assist_level_flag)
	  || ((ui8_m_system_state)&&(!ui8_assist_with_error_enabled))) {
        ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT;
		ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
		ui8_controller_adc_battery_current_target = 0;
		ui8_controller_duty_cycle_target = 0;
    }
	else { // motor can run (no safety issue)
        // limit max current if higher than configured hardware limit (safety)
        if (ui8_adc_battery_current_max > ADC_10_BIT_BATTERY_CURRENT_MAX) {
            ui8_adc_battery_current_max = ADC_10_BIT_BATTERY_CURRENT_MAX;
        }

        // limit target current if higher than max value (safety)
        if (ui8_adc_battery_current_target > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }

        // limit target duty cycle if higher than max value
        if (ui8_duty_cycle_target > ui8_pwm_duty_cycle_max) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		
        // limit target duty cycle ramp up inverse step if lower than min value (safety)
        if (ui8_duty_cycle_ramp_up_inverse_step < PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
        }

        // limit target duty cycle ramp down inverse step if lower than min value (safety)
        if (ui8_duty_cycle_ramp_down_inverse_step < PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN) {
            ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
        }
		
        // set duty cycle ramp up in controller
        ui8_controller_duty_cycle_ramp_up_inverse_step = ui8_duty_cycle_ramp_up_inverse_step;

        // set duty cycle ramp down in controller
        ui8_controller_duty_cycle_ramp_down_inverse_step = ui8_duty_cycle_ramp_down_inverse_step;

        // set target battery current in controller
        ui8_controller_adc_battery_current_target = ui8_adc_battery_current_target;

        // set target duty cycle in controller
        ui8_controller_duty_cycle_target = ui8_duty_cycle_target;
	}
	
    // check if the motor should be enabled or disabled
	extern volatile uint8_t ui8_brake_long; // systick.c
	// stop the motor e.g. if erps = 0 (or at once in TESTING_MODE) and current target and duty cycle are both 0
    if (ui8_motor_enabled
		&& ((ui8_brake_long)	// a short brake (gear shift) does not disable the PWM
			|| (ui8_m_system_state & ERROR_MOTOR_BLOCKED)
			|| (ui8_m_system_state & ERROR_BATTERY_OVERCURRENT)
			|| (ui8_m_system_state & ERROR_THROTTLE)
			|| (ui8_m_system_state & ERROR_FATAL)
			|| (((ui16_motor_speed_erps == 0u) || (ui8_test_mode_flag == TESTING_MODE)) // in TESTING_MODE we do not wait for the rotor to stop: an active PWM at duty 0 brakes a rotating motor electrically
				&& (ui8_adc_battery_current_target == 0u)
				&& (ui16_g_duty_cycle == 0u)))) {
        ui8_motor_enabled = 0;
        motor_disable_pwm();
    }
	else if (!ui8_motor_enabled
			&& (!ui8_brake_state)
			&& (ui16_motor_speed_erps < ERPS_SPEED_OF_MOTOR_REENABLING) // enable the motor only if it rotates slowly or is stopped
			&& (ui8_adc_battery_current_target > 0U)
			&& (!fault_phase_current_peak) && (!fault_idc_fast) && (!fault_comparator)   // a protection interrupt may have stopped the motor just before the error bit is set above
			&& (ui8_assist_level_flag)
			&& (ui8_m_motor_init_state == MOTOR_INIT_OK)
			&& (!(ui8_m_system_state && !ui8_assist_with_error_enabled))
			&& (!(ui8_m_system_state & (ERROR_MOTOR_BLOCKED | ERROR_BATTERY_OVERCURRENT | ERROR_THROTTLE | ERROR_FATAL)))) { // same errors as the ones that stop the motor
		ui8_motor_enabled = 1;
		motor_enable_pwm(); // sets motor_just_starting: ISR0 (motor.c) then resets duty cycle and FW; Hall angle and PLL only if speed is unknown
		// note: motor_enable_pwm() can force ui8_motor_enabled to 0 again because it checks that an error managed in an ISR did not occured (race control) 
	}
}


// calculate motor ramp depending on speed and cadence
static void set_motor_ramp(void)
{
	uint8_t ui8_tmp;
	if (ui16_wheel_speed_x10 >= 200) {    // above 20 km/h use fast acceleration
        ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN; //24
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN; //9
    }
	else {
        ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10>>2), // at very low speed, use (user) slower acceleration 
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default, // value set by user between 194 and 24
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN); //24
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM,   // at very low cadence, use (user) slower acceleration
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_up_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN); //24
        if (ui8_tmp < ui8_duty_cycle_ramp_up_inverse_step) {
            ui8_duty_cycle_ramp_up_inverse_step = ui8_tmp; // fastest acceleration set by wheel and cadence
		}
        ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t)(ui16_wheel_speed_x10>>2),
                (uint8_t)10, // 10*4 = 40 -> 4 kph
                (uint8_t)50, // 50*4 = 200 -> 20 kph
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN); // 9
        ui8_tmp = map_ui8(ui8_pedal_cadence_RPM,
                (uint8_t)20, // 20 rpm
                (uint8_t)70, // 70 rpm
                (uint8_t)ui8_duty_cycle_ramp_down_inverse_step_default,
                (uint8_t)PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN); //9
        if (ui8_tmp < ui8_duty_cycle_ramp_down_inverse_step) {
            ui8_duty_cycle_ramp_down_inverse_step = ui8_tmp;
		}
    }
}

#define TORQUE_DIFF_MIN             20
	#define TORQUE_DIFF_MAX             60
	#define TORQUE_RAMP_BOOST_MAX_PCT   50
	#define TORQUE_RAMP_BOOST_FACTOR_Q8 ((100U - TORQUE_RAMP_BOOST_MAX_PCT) * 256U / 100U)

static void update_ramp_up_with_torque_impulse(){
	
	int16_t diff = i16_TorqueDiffSamePositionFiltered;
	if (diff > TORQUE_DIFF_MIN) {
		uint8_t ramp_normal = ui8_duty_cycle_ramp_up_inverse_step;
		uint8_t ramp_min = (uint8_t)( ((uint16_t)ramp_normal * TORQUE_RAMP_BOOST_FACTOR_Q8) >> 8 );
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


// calculate smooth start & new pedal torque delta
static void apply_smooth_start(void)
{
	if ((!ui8_pedal_cadence_RPM)&&(!ui16_motor_speed_erps)) {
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
		// pedal torque delta & smooth start
		uint16_t ui16_temp = 100 - ((ui8_smooth_start_counter * 100) / ui8_smooth_start_counter_set);
		ui16_adc_pedal_torque_delta = (ui16_adc_pedal_torque_delta * ui16_temp) / 100;
	}
}

/*
static void apply_power_assist(void)
{
	//mstrens :here current is based on adc_pedal_torque_delta * cadence * assist_factor * some ratio
	uint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter;
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((!ui8_pedal_cadence_RPM) &&
		   (ui16_adc_pedal_torque_delta > (120 - ui8_assist_without_pedal_rotation_threshold))) {
			ui8_pedal_cadence_RPM = 5; // substitute cadence for power formula (it was 1 instead of 5 but 1 gives near-zero at low PAS)	
		}
	}
	
  	// startup boost
	if (ui8_startup_boost_enabled) {
		apply_startup_boost(); // this change the value of ui16_adc_pedal_torque_delta (so pedal_torque_X100 that was calculated in get_pedal_torque is not valid)
	}
	
	if ((ui8_pedal_cadence_RPM)||(ui8_startup_assist_adc_battery_current_target)) {
		// calculate torque on pedals taking care of expo + startup boost (because based on ui16_adc_pedal_torque_delta  )
		//uint32_t ui32_pedal_torque_x100 = (uint32_t)(ui16_adc_pedal_torque_delta * ui8_pedal_torque_per_10_bit_ADC_step_x100);
		uint32_t ui32_pedal_torque_x100 =  ((uint32_t)ui16_adc_pedal_torque_delta * 167UL) >> 1; // for new logic to get the same torque as on display


		// calculate power assist by multiplying human power with the power assist multiplier
		uint32_t ui32_power_assist_x100 = (((uint32_t)(ui8_pedal_cadence_RPM * ui8_power_assist_multiplier_x50))
            * ui32_pedal_torque_x100) >> (9-1); // >> 9 is a fast estimation of a division by 480; 1 is to get a higher current for TSDZ8 
			
		//------------------------------------------------------------------------
		NOTE: regarding the human power calculation
		(1) Formula: pedal power = torque * rotations per second * 2 * pi
		(2) Formula: pedal power = torque * rotations per minute * 2 * pi / 60
		(3) Formula: pedal power = torque * rotations per minute * 0.1047
		(4) Formula: pedal power = torque * 100 * rotations per minute * 0.001047
		(5) Formula: pedal power = torque * 100 * rotations per minute / 955
		(6) Formula: pedal power * 100  =  torque * 100 * rotations per minute * (100 / 955)
		(7) Formula: assist power * 100  =  torque * 100 * rotations per minute * (100 / 955) * (ui8_power_assist_multiplier_x50 / 50)
		(8) Formula: assist power * 100  =  torque * 100 * rotations per minute * (2 / 955) * ui8_power_assist_multiplier_x50
		(9) Formula: assist power * 100  =  torque * 100 * rotations per minute * ui8_power_assist_multiplier_x50 / 480
		------------------------------------------------------------------------
		// calculate target current
		uint32_t ui32_battery_current_target_x100 = (ui32_power_assist_x100 * 1000) / ui16_battery_voltage_filtered_x1000;
	
		// set battery current target in ADC steps
		uint16_t ui16_adc_battery_current_target = (uint16_t)ui32_battery_current_target_x100 / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
	
		// set motor acceleration / deceleration
		set_motor_ramp();
	
		// set battery current target
		if (ui16_adc_battery_current_target > ui8_adc_battery_current_max) {
			ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		}
		else {
			ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target;
		}
	
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
	
		// set duty cycle target
		if (ui8_adc_battery_current_target) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
		}
		else {
			ui8_duty_cycle_target = 0;
		}
	}
}
*/

static void apply_torque_assist(void)
{
	// initially ui16_adc_pedal_torque_delta contains the nomalized linearised torque (no curve)
	// this field can be modified here when smooth start is applied
	// here current is based on torque_no curve
	// smooth start
	if (ui8_smooth_start_enabled) {
		apply_smooth_start();   // ui16_adc_pedal torque delta grows progressively ()
	}
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > (120 - ui8_assist_without_pedal_rotation_threshold))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}

    // calculate torque assistance
    if (((ui16_adc_pedal_torque_delta)&&(ui8_pedal_cadence_RPM > 0U))
	  ||(ui8_startup_assist_adc_battery_current_target)) {
        // get the torque assist factor
        	//uint8_t ui8_torque_assist_factor = ui8_riding_mode_parameter;

        // calculate torque assist target current
        	//uint16_t ui16_adc_battery_current_target_torque_assist = (ui16_adc_pedal_torque_delta
        	//        * ui8_torque_assist_factor) / TORQUE_ASSIST_FACTOR_DENOMINATOR; // denominator is 60 for TSDZ8 and 120 for TSDZ2 (to get twice more assist for same weight on pedal)
		// adc_assist_current_lut max value is 255 and represent 100% of max current.
		if (ui16_adc_pedal_torque_delta > 160) ui16_adc_pedal_torque_delta = 160; // safety check
		uint8_t assist_current_0 = adc_assist_current_lut[0][ui16_adc_pedal_torque_delta];
		if (ui8_riding_mode == HYBRID_ASSIST_MODE) {      // for hybrid mode, we use the max of the 2 assist level given by the adc_asssit_current_lut[][]
			uint8_t assist_current_1 = adc_assist_current_lut[1][ui16_adc_pedal_torque_delta]; // lut 1 = hybrid torque parameter (filled in decode_assist_parameter(..., 1))
			if (assist_current_1 > assist_current_0) assist_current_0 = assist_current_1;
		}	 
		uint16_t ui16_adc_battery_current_target_torque_assist = ((uint16_t)assist_current_0 * (uint16_t) ui8_adc_battery_current_max) >> 8; // convert torque to ADC	current	
		
		// set motor acceleration / deceleration (adapt the ramp up and down inverse step) based on wheel speed and cadence (to react faster when running fast)
		set_motor_ramp();
		update_ramp_up_with_torque_impulse();

        // set battery current target
	    if (ui16_adc_battery_current_target_torque_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_torque_assist;
        }
		
		// set startup assist battery current target (flag is set/reset in display when pressing UP button more than 4 sec)
		// When on, current target remain the highiest since activation.

		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
		

		// set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}// at this point, ui8_adc_battery_current_target is set and ui8_duty_cycle_target is 255 (or 0)

static void apply_cadence_assist(void)
{
    // here we simulate a torque based on cadence * assist_factor
	if (ui8_pedal_cadence_RPM > 0U) {
		// simulated pedal torque delta ; riding mode parameter is the value based on assist mode and assist level selected on the display
		ui16_adc_pedal_torque_delta = ((uint16_t)ui8_riding_mode_parameter + (uint16_t)ui8_pedal_cadence_RPM) >> 2;
		
		// smooth start (increase progressively adc_pedal_torque_delta from 0 up to the asked value)
		if (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT) {
			 ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
		}
		apply_smooth_start();
		ui8_smooth_start_counter_set = ui8_smooth_start_counter_set_temp;
		
        // set cadence assist current target
		uint16_t ui16_adc_battery_current_target_cadence_assist = ui16_adc_pedal_torque_delta;
		
		// restore pedal torque delta
		ui16_adc_pedal_torque_delta = ui16_adc_pedal_torque_delta_temp;
		
		// set motor acceleration / deceleration // calculate motor ramp depending on speed and cadence
		set_motor_ramp();
		
        // set battery current target
        if (ui16_adc_battery_current_target_cadence_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_cadence_assist;
        }
		
		// set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}

/*
static void apply_emtb_assist(void)
{
#define eMTB_ASSIST_DENOMINATOR_MIN			10
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > (120 - ui8_assist_without_pedal_rotation_threshold))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}
	
	if (((ui16_adc_pedal_torque_delta)&&(ui8_pedal_cadence_RPM > 0U))
	  ||(ui8_startup_assist_adc_battery_current_target)) {
		
		// for compatibility with v20.1C-4.4 display
		if (ui8_riding_mode_parameter < 21) {
			uint16_t ui16_temp = (uint16_t)(ui8_riding_mode_parameter * 127) / 10;
			ui8_riding_mode_parameter = (uint8_t) ui16_temp;
		}
		// get the eMTB assist denominator torque based
		uint16_t ui16_eMTB_assist_denominator = (508 - (ui8_riding_mode_parameter << 1));
		// get the eMTB assist denominator power based
		if (ui8_eMTB_based_on_power) {
			if (ui16_eMTB_assist_denominator >= ui8_pedal_cadence_RPM) {
				ui16_eMTB_assist_denominator -= ui8_pedal_cadence_RPM;
			}
			else {
				ui16_eMTB_assist_denominator = 0;
			}
		}
		ui16_eMTB_assist_denominator += eMTB_ASSIST_DENOMINATOR_MIN;
		
		// eMTB pedal torque delta calculation (progressive)
		uint16_t ui16_eMTB_adc_pedal_torque_delta = (uint16_t)((uint32_t)((ui16_adc_pedal_torque_delta * ui16_adc_pedal_torque_delta) + ui16_eMTB_assist_denominator)
			/ ui16_eMTB_assist_denominator);
		
		// set eMTB assist target current
		uint16_t ui16_adc_battery_current_target_eMTB_assist = ui16_eMTB_adc_pedal_torque_delta;
		
        // set motor acceleration / deceleration
		set_motor_ramp();
		
        // set battery current target
        if (ui16_adc_battery_current_target_eMTB_assist > ui8_adc_battery_current_max) {
            ui8_adc_battery_current_target = ui8_adc_battery_current_max;
        }
		else {
            ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target_eMTB_assist;
        }
		
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
		
        // set duty cycle target
        if (ui8_adc_battery_current_target) {
            ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
        }
		else {
            ui8_duty_cycle_target = 0;
        }
    }
}


static void apply_hybrid_assist(void)
{
	// here current is max of current calculated based on power and on torque assist mode.
	uint16_t ui16_adc_battery_current_target_power_assist;
	uint16_t ui16_adc_battery_current_target_torque_assist;
	uint16_t ui16_adc_battery_current_target;
	
	// smooth start
	if (ui8_smooth_start_enabled) {
		apply_smooth_start(); 
	}
	
	// check for assist without pedal rotation when there is no pedal rotation
	if (ui8_assist_without_pedal_rotation_enabled) {
		if ((ui8_pedal_cadence_RPM == 0U)&&
			(ui16_adc_pedal_torque_delta > (120 - ui8_assist_without_pedal_rotation_threshold))) {
				ui8_pedal_cadence_RPM = 1;
		}
	}
	
	if (ui8_assist_with_error_enabled) {
		ui8_pedal_cadence_RPM = 1;
	}
	
	if ((ui8_pedal_cadence_RPM > 0U)||(ui8_startup_assist_adc_battery_current_target)) {
		// calculate torque assistance
		if (ui16_adc_pedal_torque_delta > 0U) {
			// get the torque assist factor
			uint8_t ui8_torque_assist_factor = ui8_hybrid_torque_parameter;
		
			// calculate torque assist target current
			ui16_adc_battery_current_target_torque_assist = ((uint16_t) ui16_adc_pedal_torque_delta * ui8_torque_assist_factor) / TORQUE_ASSIST_FACTOR_DENOMINATOR;
		}
		else {
			ui16_adc_battery_current_target_torque_assist = 0;
		}
	
		// calculate power assistance
		// get the power assist multiplier
		uint8_t ui8_power_assist_multiplier_x50 = ui8_riding_mode_parameter;

		// calculate torque on pedals taking care of expo (because based on ui16_adc_pedal_torque_delta  )
		//uint32_t ui32_pedal_torque_x100 = (uint32_t)(ui16_adc_pedal_torque_delta * ui8_pedal_torque_per_10_bit_ADC_step_x100);
		uint32_t ui32_pedal_torque_x100 = ((uint32_t)ui16_adc_pedal_torque_delta * 167UL) >> 1; // for new logic to get the same torque as on display

		// calculate power assist by multiplying power with the power assist multiplier
		uint32_t ui32_power_assist_x100 = (((uint32_t)(ui8_pedal_cadence_RPM * ui8_power_assist_multiplier_x50))
            * ui32_pedal_torque_x100) >> 8; // see note below ; IN tsdz2, it is 9; with 8 we can double the current for the same level
	
		// calculate power assist target current x100
		uint32_t ui32_battery_current_target_x100 = (ui32_power_assist_x100 * 1000) / ui16_battery_voltage_filtered_x1000;
	
		// calculate power assist target current
		ui16_adc_battery_current_target_power_assist = (uint16_t)ui32_battery_current_target_x100 / BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100;
	
		// set battery current target in ADC steps
		if (ui16_adc_battery_current_target_power_assist > ui16_adc_battery_current_target_torque_assist) {
			ui16_adc_battery_current_target = ui16_adc_battery_current_target_power_assist;
		}
		else {
			ui16_adc_battery_current_target = ui16_adc_battery_current_target_torque_assist;
		}

		// set motor acceleration / deceleration
		set_motor_ramp();
	
		// set battery current target
		if (ui16_adc_battery_current_target > ui8_adc_battery_current_max) {
			ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		}
		else {
			ui8_adc_battery_current_target = (uint8_t)ui16_adc_battery_current_target;
		}
	
		// set startup assist battery current target
		if (ui8_startup_assist_flag) {
			if (ui8_adc_battery_current_target > ui8_startup_assist_adc_battery_current_target) {
				ui8_startup_assist_adc_battery_current_target = ui8_adc_battery_current_target;
			}
			ui8_adc_battery_current_target = ui8_startup_assist_adc_battery_current_target;
		}
		else {
			ui8_startup_assist_adc_battery_current_target = 0;
		}
	
		// set duty cycle target
		if (ui8_adc_battery_current_target) {
			ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
		}
		else {
			ui8_duty_cycle_target = 0;
		}
	}
}
*/

static void apply_walk_assist(void)
{
	if (ui8_assist_with_error_enabled) {
		// get walk assist duty cycle target
		ui8_walk_assist_duty_cycle_target = ui8_walk_assist_parameter + 20;
	}
	else {
		// get walk assist speed target x10
		ui8_walk_assist_speed_target_x10 = ui8_walk_assist_parameter;
		
		// set walk assist duty cycle target
		if ((!ui8_walk_assist_speed_flag)&&(ui16_motor_speed_erps == 0U)) {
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
					
						// set walk assist erps target
						ui16_walk_assist_erps_target = ((ui16_motor_speed_erps * ui8_walk_assist_speed_target_x10) / ui16_wheel_speed_x10);
						
						ui16_walk_assist_erps_min =  (ui16_walk_assist_erps_target > WALK_ASSIST_ERPS_THRESHOLD)  ? ui16_walk_assist_erps_target - WALK_ASSIST_ERPS_THRESHOLD : 0;
						ui16_walk_assist_erps_max = ui16_walk_assist_erps_target + WALK_ASSIST_ERPS_THRESHOLD;
					
						// set walk assist speed flag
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
	
	// set motor acceleration / deceleration
	ui8_duty_cycle_ramp_up_inverse_step = WALK_ASSIST_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;	
	ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
	
	// set battery current target
	ui8_adc_battery_current_target = ui8_min(WALK_ASSIST_ADC_BATTERY_CURRENT_MAX, ui8_adc_battery_current_max);
	
	// set duty cycle targett   // so here duty_cycle_target can be less than 255
	ui8_duty_cycle_target = ui8_walk_assist_duty_cycle_target;
}

static void apply_cruise(void)
{
#define CRUISE_PID_KP							4
#define CRUISE_PID_KD							6
#define CRUISE_PID_KI 							0.6
#define CRUISE_PID_INTEGRAL_LIMIT				1000
#define CRUISE_PID_OUTPUT_LIMIT					1000
	static int16_t i16_error;
	static int16_t i16_last_error;
	static int16_t i16_integral;
	static int16_t i16_derivative;
	static int16_t i16_control_output;
	static uint16_t ui16_wheel_speed_target_x10;
	
    if ((ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)
	  ||((ui16_wheel_speed_x10 > WALK_ASSIST_THRESHOLD_SPEED_X10)&&(!ui8_cruise_PID_initialize))) {
		// initialize cruise PID controller
		if (ui8_cruise_PID_initialize) {
			ui8_cruise_PID_initialize = 0;
			
			// reset PID variables
			i16_error = 0;
			i16_last_error = 0;
			i16_integral = 500; // initialize integral to a value so the motor does not start from zero
			i16_derivative = 0;
			i16_control_output = 0;
			
            // check what target wheel speed to use (received or current)
            //uint16_t ui16_wheel_speed_target_received_x10 = ui8_riding_mode_parameter * (uint8_t)10;
			
			if (ui16_wheel_speed_target_received_x10) {
                // set received target wheel speed to target wheel speed
				ui16_wheel_speed_target_x10 = ui16_wheel_speed_target_received_x10;
			}
			else {
                // set current wheel speed to maintain
				ui16_wheel_speed_target_x10 = ui16_wheel_speed_x10;
			}
		}
		
		// calculate error
		i16_error = (ui16_wheel_speed_target_x10 - ui16_wheel_speed_x10);
		
		// calculate integral
		i16_integral = i16_integral + i16_error;
		
		// limit integral
		if (i16_integral > CRUISE_PID_INTEGRAL_LIMIT) {
			i16_integral = CRUISE_PID_INTEGRAL_LIMIT;
		}
		else if (i16_integral < 0) {
			i16_integral = 0;
		}
		
		// calculate derivative
		i16_derivative = i16_error - i16_last_error;
		
		// save error to last error
		i16_last_error = i16_error;

		// calculate control output ( output =  P I D )
		i16_control_output = (CRUISE_PID_KP * i16_error)
							+ (CRUISE_PID_KI * i16_integral)
							+ (CRUISE_PID_KD * i16_derivative);
		
		// limit control output to just positive values
		if (i16_control_output < 0) {
			i16_control_output = 0;
		}
		
		// limit control output to the maximum value
		if (i16_control_output > CRUISE_PID_OUTPUT_LIMIT) {
			i16_control_output = CRUISE_PID_OUTPUT_LIMIT;
		}
		
		// set motor acceleration / deceleration
        ui8_duty_cycle_ramp_up_inverse_step = CRUISE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP;
        ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT;
		
		// set battery current target
		ui8_adc_battery_current_target = ui8_adc_battery_current_max;
		
		// set duty cycle target  |  map the control output to an appropriate target PWM value
		ui8_duty_cycle_target = map_ui8((uint8_t) (i16_control_output >> 2),
			(uint8_t) 0,					// minimum control output from PID
			(uint8_t) 250,					// maximum control output from PID
			(uint8_t) 0,					// minimum duty cycle
			(uint8_t) ui8_pwm_duty_cycle_max);	// maximum duty cycle
	}
}


static void apply_calibration_assist(void)
{
    // ui8_riding_mode_parameter contains the target duty cycle
    uint8_t ui8_calibration_assist_duty_cycle_target = ui8_riding_mode_parameter;

    // limit cadence assist duty cycle target
    if (ui8_calibration_assist_duty_cycle_target >= ui8_pwm_duty_cycle_max) {
        ui8_calibration_assist_duty_cycle_target = (uint8_t)(ui8_pwm_duty_cycle_max-1);
    }

    // set motor acceleration / deceleration
    ui8_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
    ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;

    // set battery current target
    ui8_adc_battery_current_target = ui8_adc_battery_current_max;

    // set duty cycle target
    ui8_duty_cycle_target = ui8_calibration_assist_duty_cycle_target;
}



static void apply_throttle(void)
{
	//Next line has been moved from motor.c to here to save time in irq 1 ; >>2 because we use 10 bits instead of 12 bits
	//ui16_adc_throttle = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , 5 ) & 0x0FFF) >> 2; // throttle gr1 ch7 result 5  in bg  p2.5
    // changed by mstrens to take care of infineon init
	ui16_adc_throttle = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_POT_RESULT_REG ) & 0x0FFF) >> 2; // throttle gr1 ch7 result 7  in bg  p2.5
    if (ui8_throttle_feature_enabled) {
		// map adc value from 0 to 255
		ui8_throttle_adc_in = map_ui8((uint8_t)(ui16_adc_throttle >> 2),
            ui8_throttle_min,
            ui8_throttle_max,
            (uint8_t) 0,
            (uint8_t) 255);
			
		// set throttle assist, virtual or adc
		if (ui8_throttle_virtual) {
			ui8_adc_throttle_assist = ui8_throttle_virtual;
		}
		else if ((ui8_optional_ADC_function == THROTTLE_CONTROL)&&(ui8_throttle_adc_in)) {
			ui8_adc_throttle_assist = ui8_throttle_adc_in;
		}
		else {
			ui8_adc_throttle_assist = 0;
		}
		
		// throttle with pedaling
		if ((ui8_throttle_legal)&&(ui8_pedal_cadence_RPM == 0U)) {
			ui8_adc_throttle_assist = 0;
		}
	
		if (ui8_adc_throttle_assist) {
			// map ADC throttle value from 0 to max battery current
			uint8_t ui8_adc_battery_current_target_throttle = map_ui8(ui8_adc_throttle_assist,
				(uint8_t) 0,
				(uint8_t) 255,
				(uint8_t) 0,
				(uint8_t) ui8_adc_battery_current_max);
			
			if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_target) {
				// set motor acceleration / deceleration // 255= 25,5 km/h
				if (ui16_wheel_speed_x10 >= 255) {
					ui8_duty_cycle_ramp_up_inverse_step = THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN;
					ui8_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN;
				}
				else {
					ui8_duty_cycle_ramp_up_inverse_step = map_ui8((uint8_t) ui16_wheel_speed_x10,
						(uint8_t) 40,
						(uint8_t) 255,
						(uint8_t) THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT,
						(uint8_t) THROTTLE_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);

					ui8_duty_cycle_ramp_down_inverse_step = map_ui8((uint8_t) ui16_wheel_speed_x10,
						(uint8_t) 40,
						(uint8_t) 255,
						(uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,
						(uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);
				}
				
				// set battery current target
				if (ui8_adc_battery_current_target_throttle > ui8_adc_battery_current_max) {
					ui8_adc_battery_current_target = ui8_adc_battery_current_max;
				}
				else {
					ui8_adc_battery_current_target = ui8_adc_battery_current_target_throttle;
				}

				// set duty cycle target
				ui8_duty_cycle_target = ui8_pwm_duty_cycle_max;
			}
		}
		ui8_adc_throttle_assist = 0;
	}
}

/*  Not implemented for TSDZ8 currently
static void apply_temperature_limiting(void)
{
	static uint16_t ui16_adc_motor_temperature_filtered;
	
    // get ADC measurement
    uint16_t ui16_temp = ui16_adc_throttle;

    // filter ADC measurement to motor temperature variable
    ui16_adc_motor_temperature_filtered = filter(ui16_temp, ui16_adc_motor_temperature_filtered, 8);

    // convert ADC value
    ui16_motor_temperature_filtered_x10 = (uint16_t)(((uint32_t) ui16_adc_motor_temperature_filtered * 10000) / 2048);

    // min temperature value can not be equal or higher than max temperature value
    if (ui8_motor_temperature_min_value_to_limit >= ui8_motor_temperature_max_value_to_limit) {
        ui8_adc_battery_current_target = 0;
    }
	else {
        // adjust target current if motor over temperature limit
        ui8_adc_battery_current_target = map_ui16((uint16_t) ui16_motor_temperature_filtered_x10,
				(uint16_t) ((uint8_t)ui8_motor_temperature_min_value_to_limit * (uint8_t)10U),
				(uint16_t) ((uint8_t)ui8_motor_temperature_max_value_to_limit * (uint8_t)10U),
				ui8_adc_battery_current_target,
				0);
	}
}
*/

static void apply_speed_limit(void)
{
    if (ui8_wheel_speed_max > 0U) {
		uint16_t speed_limit_low  = (uint16_t)((uint8_t)(ui8_wheel_speed_max - 2U) * (uint8_t)10U); // casting literal to uint8_t ensures usage of MUL X,A
		uint16_t speed_limit_high = (uint16_t)((uint8_t)(ui8_wheel_speed_max + 2U) * (uint8_t)10U);
		
		ui8_speed_limit_high_exceeded = 0;
		if (ui16_wheel_speed_x10 > speed_limit_high) {
			if (ui8_adc_battery_current_target > 0U) {
				ui8_speed_limit_high_exceeded = 1;
			}
			ui8_duty_cycle_target = 0;
		}
		
        // set battery current target
        ui8_adc_battery_current_target = (uint8_t)map_ui16(ui16_wheel_speed_x10,
                speed_limit_low,
                speed_limit_high,
                ui8_adc_battery_current_target,
                0U);
    }
}


static void calc_wheel_speed(void)
{
    // calc wheel speed (km/h x10)
	uint16_t ui16_tmp = ui16_wheel_speed_sensor_ticks; // copy the value from isr    
    if (ui16_tmp) {
		// rps = PWM_CYCLES_SECOND / ui16_wheel_speed_sensor_ticks (rev/sec)
        // km/h*10 = rps * ui16_wheel_perimeter * ((3600 / (1000 * 1000)) * 10)
        // !!!warning if PWM_CYCLES_SECOND is not a multiple of 1000
        ui16_wheel_speed_x10 = (uint16_t)(((uint32_t) ui16_wheel_perimeter * ((PWM_CYCLES_SECOND*36u)/1000u)) / ui16_tmp);
    }
	else {
		#if WHEEL_SPEED_SENSOR_SIMULATION
		if(ui16_motor_speed_erps > 2) {
			ui16_wheel_speed_x10 = (ui16_motor_speed_erps * 8) / 14;
		} else {
			ui16_wheel_speed_x10 = 0;
		}
		#else
		ui16_wheel_speed_x10 = 0;
		#endif
	}
	if (ui8_wheel_speed_simulate > 0){ 
		ui16_wheel_speed_x10 = ui8_wheel_speed_simulate * 10;
	}
}

static void calc_cadence(void)
{
    // get the cadence sensor ticks from the ISR (save the value)
    uint16_t ui16_cadence_sensor_ticks_temp = ui16_cadence_sensor_ticks;


    // The cadence timeout (in ms) decreases with the wheel speed, so that a stop of pedalling is detected faster at high speed.
    // Limit to this timeout: it must stay longer than the interval between 2 reference pulses of the sensor
    // (20 per pedal turn: 60000 / (20 * rpm) ms, e.g. 80 ms for 37 rpm).
    // Values are given in PWM ticks (about 19 kHz) and divided by 19 to get ms:
    // 4 km/h: 4270 / 19 = 224 ms ; 40 km/h: 1520 / 19 = 80 ms
    ui16_cadence_ticks_count_min_speed_adj = map_ui16(ui16_wheel_speed_x10,
		40,
		400,
		CADENCE_SENSOR_CALC_COUNTER_MIN / 19,            // 224 ms
		CADENCE_SENSOR_TICKS_COUNTER_MIN_AT_SPEED / 19); // 80 ms


    // calculate cadence in RPM and avoid zero division
    // !!!warning if PWM_CYCLES_SECOND > 21845
	// * 3 because 60 sec in 1 min and 20 magnetic in one pedal rotation
    if (ui16_cadence_sensor_ticks_temp > 0U) {
        // compute on 32 bits and clamp BEFORE the cast to 8 bits (a result > 255, e.g. for a very short interval due to a glitch, would wrap instead of being clamped)
        uint32_t ui32_pedal_cadence_RPM = (PWM_CYCLES_SECOND * 3U) / ui16_cadence_sensor_ticks_temp;
		if (ui32_pedal_cadence_RPM > 120U) {
			ui32_pedal_cadence_RPM = 120U;
		}
		ui8_pedal_cadence_RPM = (uint8_t) ui32_pedal_cadence_RPM;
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



void get_battery_voltage(void) 
{
#define READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT   2

    /*---------------------------------------------------------
     NOTE: regarding filter coefficients

     Possible values: 0, 1, 2, 3, 4, 5, 6
     0 equals to no filtering and no delay, higher values
     will increase filtering but will also add a bigger delay.
     ---------------------------------------------------------*/

    static uint16_t ui16_adc_battery_voltage_accumulated;
	
    // low pass filter the voltage readed value, to avoid possible fast spikes/noise
    if (ui16_adc_battery_voltage_accumulated == 0) // first pass: start the filter on the measured value
        ui16_adc_battery_voltage_accumulated = ui16_adc_voltage << READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_adc_battery_voltage_accumulated -= ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_adc_battery_voltage_accumulated += ui16_adc_voltage;
	ui16_adc_battery_voltage_filtered = ui16_adc_battery_voltage_accumulated >> READ_BATTERY_VOLTAGE_FILTER_COEFFICIENT;
    ui16_battery_voltage_filtered_x1000 = ui16_adc_battery_voltage_filtered * BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000; // BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000 = 87
}

//in openTX expo : f(x) = (k*x*x*x/(1024*1024) + x*(256-k) + 128) / 256 ; k is between 0 and 256, x is between 0 and 1024
//expo : f(x) = (k*x*x*x/(256*256) + x*(256-k) + 128) / 256 ; k is between 0 and 256, x is between 0 and 256

// return is in range 0/255
//#define EXTENDED_EXPO 1
// calculate expo only for positive number with positive ratio
unsigned int expou(unsigned int x, unsigned int k)
{
#if defined(EXTENDED_EXPO)
  bool extended;
  if (k > 204) {  // it was 80 when k was in range 0/100 ; so 80* 256 /100 = 204
    extended=true;
  }
  else {
    k += (k>>2);  // use bigger values before extend, because the effect is anyway very very low
    extended=false;
  }
#endif

  //k = calc100to256(k);  // was activated when k was in range 0/100

  uint32_t value = (uint32_t) x*x;
  value *= (uint32_t)k;
  value *= (uint32_t)x;

#if defined(EXTENDED_EXPO)
  if (extended) {  // for higher values do more multiplications to get a stronger expo curve
    value >>= 16;
    value *= (uint32_t)x;
    value >>= 4;
    value *= (uint32_t)x;
  }
#endif

  value >>= 16;
  value += (uint32_t)(256-k) * x + 128;

  return value >> 8;
}

//#define RESXu 1024u for openTX
#define RESXu 256u
// calculate expo for positive or negative parameters
int expo(int x, int k)
{
  if (k == 0) {
    return x;
  }

  int y;
  bool neg = (x < 0);

  if (neg) {
    x = -x;
  }
  if (x > (int)RESXu) {
    x = RESXu;
  }
  if (k < 0) {
    y = RESXu - expou(RESXu-x, -k);
  }
  else {
    y = expou(x, k);
  }
  return neg ? -y : y;
}

// here the code for get_pedal_torque()
// 20 transtions/revolution (one every 18 deg)
// @120 rmp: 40 transitions/sec 1 every 25 ms
// on exit, ui16_TSum contains the sum of 20 values (if ui8_TSampleNum = 20 = buffer is full)
void new_torque_sample(uint16_t ui16_adc_sample) // called only when a valid pas transition occurs (by ebike_app_controller() running at 40Hz). 
{
    uint16_t ui16_TorqueDeltaADC_norm;
    uint16_t ui16_TSampleOld;

    ui16_TorqueDeltaADC_norm = pedal_torque_linearise_adc(ui16_adc_sample); // linearise and normalise the raw value
	
	#if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
    ui16_torque_last_pas_sample = ui16_TorqueDeltaADC_norm;
    ui8_torque_new_pas_sample = 1;
	#endif

    ui16_TSampleOld = ui16_TSamples[ui8_TSamplesPos];
    if (ui8_TSamplesNum == 20) {
		// Signed difference between samples at the same PAS position
		i16_TorqueDiffSamePosition = (int16_t)ui16_TorqueDeltaADC_norm - (int16_t)ui16_TSampleOld;
        ui16_TSum -= ui16_TSampleOld; // Remove oldest sample from sum
    } else {
        // Buffer not yet full: no valid same-position comparison
        i16_TorqueDiffSamePosition = 0;
        ui8_TSamplesNum++;
    }

    // Store new sample
    ui16_TSamples[ui8_TSamplesPos] = ui16_TorqueDeltaADC_norm;
    ui16_TSum += ui16_TorqueDeltaADC_norm;

    // Advance circular buffer position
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

static void reset_torque_samples(void) {
    uint8_t i;
    // Reset sample buffer
    for (i = 0; i < 20; i++) {
        ui16_TSamples[i] = 0;
    }

    ui8_TSamplesNum = 0;
    ui8_TSamplesPos = 0;
    ui16_TSum = 0;

    // Reset same-position difference
    i16_TorqueDiffSamePosition = 0;
    i16_TorqueDiffSamePositionFiltered = 0;

	#if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
    // Reset torque state machine
    ui8_torque_state = TORQUE_IDLE;
    ui8_torque_start_transition_count = 0;
    ui16_torque_start_max = 0;
    ui16_torque_start_first_sample = 0;
    ui16_torque_last_pas_sample = 0;
    ui8_torque_new_pas_sample = 0;
	#endif
}
/* State handling
Événement	                    Comportement
Premier PAS, vélo arrêté	    TORQUE_START, échantillon 1 utilisé, plafonné à 40
Transitions 2 à 20	            Capture du maximum, assistance plafonnée à 40
Transitions 21 à 29	            Mélange progressif maximum / moyenne
Transition 30	                Passage à TORQUE_NORMAL
Premier PAS, vélo déjà roulant	Passage direct à TORQUE_NORMAL
Arrêt du pédalage	            Retour à TORQUE_IDLE et réinitialisation

Le point important est bien respecté : le premier échantillon n'entre pas dans le calcul du maximum. Le maximum réel est conservé dans ui16_torque_start_max, et seul le couple utilisé pour l'assistance est plafonné.

Le calcul de mélange est également correct. À la transition 30, le résultat est exactement la moyenne normale.
*/
// take care of startup from stillstand
// this can further update ui16_adc_pedal_torque_delta that was calculated by get_pedal_torque().
// still it does not update other pedal_torque like 
static void update_pedal_torque_state(void) {
#if ENABLE_PEDAL_TORQUE_STATE_MANAGEMENT
	if (ui8_adc_pedal_torque_offset_error) {
		ui8_torque_new_pas_sample = 0; // Discard pending sample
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
            } else {                 // Bicycle was already moving: normal torque processing.
                ui8_torque_state = TORQUE_NORMAL;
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
            ui16_start_torque = (uint16_t)( ((uint32_t)ui16_limited_max * (TORQUE_START_BLEND_TRANSITIONS - ui8_blend_step) +
				 (uint32_t)ui16_adc_pedal_torque_filtered_no_curve * ui8_blend_step) / TORQUE_START_BLEND_TRANSITIONS 	);	
        }
        // Limit the compensation torque during the initial phase.
        if (ui16_start_torque > TORQUE_START_MAX_TORQUE && ui8_torque_start_transition_count <= TORQUE_START_CAPTURE_TRANSITIONS) {
            ui16_start_torque = TORQUE_START_MAX_TORQUE;
        }
        ui16_adc_pedal_torque_delta = ui16_start_torque;
    }
#endif
}


// this function is called when new parameters are received from display
void pedal_torque_update_linearisation_parameters(void) {
    uint32_t ui32_adc_max;
    uint32_t ui32_adc_knee_delta;
    uint32_t ui32_adc_segment2;
    uint32_t ui32_knee_norm;
    uint32_t ui32_k1_q16;
    uint32_t ui32_k2_q16;

    ui8_pedal_torque_parameters_error = 0 ; // erase the error

    // Effective offset received from display
    ui16_adc_pedal_torque_offset = ui16_adc_pedal_torque_offset_set;

    // ADC maximum corresponding to the measured range
    ui32_adc_max = (uint32_t)ui16_adc_pedal_torque_offset + (uint32_t)ui16_adc_pedal_torque_range;

    // Basic parameter checks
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

    // ADC delta from offset to knee : knee_adc_percent is the percentage of the ADC range between the knee and ADC maximum.
    // Therefore: delta_knee = range * (100 - knee_percent) / 100
    ui32_adc_knee_delta = ((uint32_t)ui16_adc_pedal_torque_range * (100U - ui8_pedal_torque_knee_adc_percent)) / 100U;
    if (ui32_adc_knee_delta == 0U || ui32_adc_knee_delta >= ui16_adc_pedal_torque_range)     {
        ui8_pedal_torque_parameters_error = 2;
        return;
    }

    ui16_adc_pedal_torque_adc_knee = ui16_adc_pedal_torque_offset + (uint16_t)ui32_adc_knee_delta;

    // First segment slope : Normalized range:   0 kg  -> 0   and  80 kg -> 160
    // ADC step from the display determines the first-segment
    // slope:  normalized = ADC_delta * (2 * ADC_step) / 167  in Q16
    ui32_k1_q16 = ((uint32_t)ui8_pedal_torque_per_10_bit_ADC_step_x100 * 2UL * 65536UL) / 167UL;
    ui32_pedal_torque_k1_q16 = ui32_k1_q16;
    if (ui32_k1_q16 == 0U)     {
        ui8_pedal_torque_parameters_error = 3;
        return;
    }

    // Normalized value at knee
    ui32_knee_norm =  ((uint64_t)ui32_adc_knee_delta * ui32_k1_q16  + 32768ULL) >> 16;
    if (ui32_knee_norm == 0U ||  ui32_knee_norm >= 160U)     {
        ui8_pedal_torque_parameters_error = 4;
        return;
    }
    ui8_pedal_torque_knee_value = (uint8_t)ui32_knee_norm;

    // Second segment : ADC knee -> ADC max
    // normalized knee -> 160
    ui32_adc_segment2 = (uint32_t)ui16_adc_pedal_torque_range - ui32_adc_knee_delta;
    if (ui32_adc_segment2 == 0U)     {
        ui8_pedal_torque_parameters_error = 5;
        return;
    }
    ui32_k2_q16 = ((uint64_t)(160U - ui32_knee_norm) * 65536ULL) / ui32_adc_segment2;
    ui32_pedal_torque_k2_q16 = ui32_k2_q16;

    // Check expected sensor characteristic: first segment must be steeper than second segment.
    if (ui32_pedal_torque_k1_q16 > ui32_pedal_torque_k2_q16) {
        ui8_pedal_torque_parameters_error = 6;
        return;
    }
}

// linearisation and normalisation of adc torque using precalculated K1, K2, ...
uint8_t pedal_torque_linearise_adc(uint16_t ui16_adc_torque_filtered)
{
    uint32_t ui32_delta;
    uint32_t ui32_result;
    if (ui8_pedal_torque_parameters_error > 0)
        return 0;
    // Below zero kg
    if (ui16_adc_torque_filtered <= ui16_adc_pedal_torque_offset)    {
        return 0;
    }
	if ((uint32_t) ui16_adc_torque_filtered >= ((uint32_t)ui16_adc_pedal_torque_offset + (uint32_t)ui16_adc_pedal_torque_range))
		return 160;
    // First segment
    if (ui16_adc_torque_filtered <= ui16_adc_pedal_torque_adc_knee)     {
        ui32_delta = (uint32_t)ui16_adc_torque_filtered - (uint32_t)ui16_adc_pedal_torque_offset;
        ui32_result = ((uint32_t)ui32_delta * ui32_pedal_torque_k1_q16 + 32768U) >> 16;
        if (ui32_result >= 160U)  return 160;
        return (uint8_t)ui32_result;
    }
    // Second segment
    ui32_delta = (uint32_t)ui16_adc_torque_filtered - (uint32_t)ui16_adc_pedal_torque_adc_knee;
    ui32_result = (uint32_t)ui8_pedal_torque_knee_value + (((uint32_t)ui32_delta * ui32_pedal_torque_k2_q16 + 32768U) >> 16);
    if (ui32_result >= 160U)    return 160;
    return (uint8_t)ui32_result;
}

static uint16_t pedal_torque_denormalize_for_display( uint16_t ui16_torque_norm){
    uint32_t ui32_result;
    uint8_t ui8_adc_step = ui8_pedal_torque_per_10_bit_ADC_step_x100;
    if (ui8_adc_step == 0U)
        return 0;
    ui32_result = (((uint32_t)ui16_torque_norm * 167UL) + (uint32_t) ui8_adc_step) / ((uint32_t)ui8_adc_step * 2UL);
    return (uint16_t)ui32_result;
}




// Code to decode the assist level (for torque) and to convert normalised torque to target current (using a LUT)
//================================================================
 // TSDZ8 - Pedal torque -> motor current assist curves
//================================================================ 
 // Convert the normalized pedal torque (0 ... 160) into a normalized motor-current (0 ... 255)
 // The assist level (0...249) combines 3 parameters:
 // Assistlevel  = 50 * current_group + +  5 * saturation_digit +  profile
 //  current_group = Maximum motor current for selected assist level (in %; 100% = 255) 
 //           5 values 0=20%, 1=40%, 2=60%, 3=80%, 4=100%)
 //  saturation_digit = Pedal torque at which maximum current is reached (10 values specified in an array in trange 0...80kg) (So torque = Kg * 2)
 //           9=16kg, 8=20kg, 7=24kg, 6=28kg, 5=32kg, 4=36kg, 3=40kg, 2=48kg, 1=64kg, 0=88kg
 //  curve_index =  One of five torque/current curve profiles (each curve is defined in a LUT of 17 items, one index = interval of 16, so values are in range 0..255  )
//          0=Low, 1=medium=quadratic, 2=high, 3=linear, 4=decreasing
 // When assist level change, a LUT of 161 items is pre-calculated.
 // So when torque value changes, code just read the LUT
 
 #define ASSIST_CURVE_COUNT       5
 #define ASSIST_CURVE_POINTS     17
 #define ASSIST_CMAX_COUNT       10
 #define ASSIST_PARAMETER_MAX   249
 #define Q24_ONE   16777216UL  //2^24 = 16,777,216
 
 static const uint8_t assist_curve_lut
	 [ASSIST_CURVE_COUNT][ASSIST_CURVE_POINTS] = {  
	 { 0,0,0,2,6,11,19,28,39,53,68,87,109,135,166,204,255}, // Slow
	 { 0,0,1,7,15,25,37,50,65,81,99,119,140,163,189,219,255}, // Medium = Quadratique
	 { 0,0,8,19,31,44,58,73,90,107,125,144,164,185,207,231,255    }, // High
	 { 0,0,14,32,50,67,83,100,116,133,149,166,182,200,217,236,255}, // Linear
	 { 0,0,21,46,67,86,103,118,133,146,159,172,186,200,216,234,255 } // Decreasing
 };
 
 // CMAX TABLE
 static const uint8_t assist_cmax_kg[ASSIST_CMAX_COUNT] = 
	 {16, 20, 24, 28, 32, 36, 40, 48, 64, 88};
 
 
 // Decode the value received from the display and PRECALCULATE the complete torque -> current LUT.
 // called only when the assistance level changes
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
	 // Get CMAX in internal torque units.(CMAX table is expressed in kg while Internal torque = kg * 2)
	 cmax = ((uint16_t)assist_cmax_kg[saturation_index]) << 1;
	 // Calculate reciprocal in Q24.(to avoid 161 divisions)
	 reciprocal_q24 = (Q24_ONE + (cmax >> 1)) / cmax;
 
	 // PRECALCULATE THE COMPLETE TORQUE -> CURRENT TABLE
	 // The generated table therefore contains exactly one current value for every possible torque value.
	 for (torque = 0; torque <= 160; torque++)
	 {
		 uint32_t position_q16;
		 uint8_t lut_index;
		 uint8_t fraction;
		 uint8_t y0;
		 uint8_t y1;
		 uint16_t y;
		 uint32_t current;
 
		 if (torque == 0) { // Zero torque
			 adc_assist_current_lut[assist_mode][torque] = 0;
			 continue;
		 }
 
		 if (torque >= cmax) { // Saturation 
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
 
		 y0 = assist_curve_lut [curve_index] [lut_index];
		 y1 = assist_curve_lut [curve_index] [lut_index + 1];
		 // Linear interpolation (Division by 16 is replaced by >> 4.)
		 if (y1 >= y0){
			 y = (uint16_t)y0 + (  ((uint16_t)(y1 - y0) * fraction) >> 4 );
		 } else {
			 y = (uint16_t)y0 - (  ((uint16_t)(y0 - y1) * fraction) >> 4 );
		 }
 
		 // Scale curve output to maximum current. (current = y * max_current / 255) (1/255 ~= 257/65536).
		 current = ( (uint32_t)y * (uint32_t)max_current * 257UL + 32768UL ) >> 16;
 
		 if (current > max_current) current = max_current;
		 adc_assist_current_lut[assist_mode][torque] = (uint8_t)current;
	 } // end for
 }

static void check_system(void)
{
// voltage cut-off warning msg
	if(ui16_adc_battery_voltage_filtered < ui16_adc_voltage_cut_off) {
		ui8_voltage_cut_off_flag = 1;
	}
	else {
		ui8_voltage_cut_off_flag = 0;
	}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E02 ERROR_TORQUE_SENSOR
	static uint8_t ui8_riding_torque_mode = 0;
	
	// set riding torque mode
	if (((ui8_riding_mode == POWER_ASSIST_MODE)
	  ||(ui8_riding_mode == TORQUE_ASSIST_MODE)
	  ||(ui8_riding_mode == HYBRID_ASSIST_MODE)
	  ||(ui8_riding_mode == eMTB_ASSIST_MODE))
	  && (ui8_adc_throttle_assist == 0U)) {
		ui8_riding_torque_mode = 1;
	}
	else {
		ui8_riding_torque_mode = 0;
	}
    // check torque sensor
    if (ui8_riding_torque_mode) {
		if ((ui16_adc_pedal_torque_offset > 300)
		  ||(ui16_adc_pedal_torque_offset < 10)
		  ||(ui16_adc_pedal_torque > 700)
		  ||(ui8_adc_pedal_torque_offset_error)) {
			// set torque sensor error code
			ui8_m_system_state |= ERROR_TORQUE_SENSOR;
		}
	}
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E03 ERROR_CADENCE_SENSOR
#define CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD          250 // 250 * 100ms = 25 seconds
#define ADC_TORQUE_SENSOR_DELTA_THRESHOLD				(uint16_t)((ADC_TORQUE_SENSOR_RANGE_TARGET >> 1) + 20)
	static uint8_t ui8_check_cadence_sensor_counter;
	
	// check cadence sensor
	if ((ui16_adc_pedal_torque_delta_no_boost > ADC_TORQUE_SENSOR_DELTA_THRESHOLD)
	  &&(!ui8_startup_assist_flag)&&(ui8_riding_torque_mode)
	  &&((ui8_pedal_cadence_RPM > 130)||(ui8_pedal_cadence_RPM == 0U))) {
		ui8_check_cadence_sensor_counter++;
	}
	else {
		ui8_check_cadence_sensor_counter = 0;
		// auto-clear cadence error when condition goes away (no restart needed)
		ui8_m_system_state &= ~ERROR_CADENCE_SENSOR;
	}

	if (ui8_check_cadence_sensor_counter > CHECK_CADENCE_SENSOR_COUNTER_THRESHOLD) {
		// set cadence sensor error code
		ui8_m_system_state |= ERROR_CADENCE_SENSOR;
	}
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E08 ERROR_SPEED_SENSOR
#define CHECK_SPEED_SENSOR_COUNTER_THRESHOLD          125 // 125 * 100ms = 12.5 seconds
#define MOTOR_ERPS_SPEED_THRESHOLD	                  90 // 180 for TSDZ2; should be 2 X less for TSDZ8 (4 poles instead of 8)
// "if" added by mstrens to avoid error while testing
	if (ui8_test_mode_flag == NORMAL_RUNNING_MODE) {  // check only in normal running mode ; not when
		static uint16_t ui16_check_speed_sensor_counter;
		
		// check speed sensor
		if ((ui16_motor_speed_erps > MOTOR_ERPS_SPEED_THRESHOLD)
		&&(ui8_riding_mode != WALK_ASSIST_MODE)
		&&(ui8_riding_mode != CRUISE_MODE)) {
			ui16_check_speed_sensor_counter++;
		}
		else {
			ui16_check_speed_sensor_counter = 0;
		}
		
		if (ui16_wheel_speed_x10) {
			ui16_check_speed_sensor_counter = 0;
		}
		
		if (ui16_check_speed_sensor_counter > CHECK_SPEED_SENSOR_COUNTER_THRESHOLD) {
			// set speed sensor error code
			ui8_m_system_state |= ERROR_SPEED_SENSOR;
		}
	} // end speed sensor
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E04 ERROR_MOTOR_BLOCKED
#define MOTOR_BLOCKED_COUNTER_THRESHOLD               	10  // 10 * 100ms = 1.0 seconds
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10   	30 // 30 = 3.0 amps
#define MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5   	(uint8_t)(MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X10 / 2)
#define MOTOR_BLOCKED_ERPS_THRESHOLD                  	10 // 20 ERPS for TSDZ2; so 10 for TSDZ8 (4 poles instead of 8 poles)

    static uint8_t ui8_motor_blocked_counter;
    
	// if battery current is over the current threshold and the motor ERPS is below threshold start setting motor blocked error code
	if ((ui8_battery_current_filtered_x5 > MOTOR_BLOCKED_BATTERY_CURRENT_THRESHOLD_X5)
	  && (ui16_motor_speed_erps < MOTOR_BLOCKED_ERPS_THRESHOLD)) {
		// increment motor blocked counter with 100 milliseconds
		++ui8_motor_blocked_counter;

		// check if motor is blocked for more than some safe threshold
		if (ui8_motor_blocked_counter > MOTOR_BLOCKED_COUNTER_THRESHOLD) {
			// set error code
			ui8_m_system_state |= ERROR_MOTOR_BLOCKED;
		}
	}
	else {
		// current is below the threshold and/or motor ERPS is above the threshold so reset the counter
		ui8_motor_blocked_counter = 0;
	}
	
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// E05 ERROR_THROTTLE
#define THROTTLE_CHECK_COUNTER_THRESHOLD		 20 // 20 * 100ms = 2.0 seconds
#define ADC_THROTTLE_MIN_VALUE_THRESHOLD		(uint8_t)(ADC_THROTTLE_MIN_VALUE + 5)

    static uint8_t ui8_throttle_check_counter;
	
	if ((ui8_throttle_feature_enabled)&&(ui8_optional_ADC_function == THROTTLE_CONTROL)) {
		if (ui8_throttle_check_counter < THROTTLE_CHECK_COUNTER_THRESHOLD) {
			ui8_throttle_check_counter++;
		
			if ((ui16_adc_throttle >> 2) > ADC_THROTTLE_MIN_VALUE_THRESHOLD) {
				ui8_m_system_state |= ERROR_THROTTLE;
			}
		}
	}
}


void ebike_control_lights(void)
{
#define DEFAULT_FLASH_ON_COUNTER_MAX      3
#define DEFAULT_FLASH_OFF_COUNTER_MAX     2
#define BRAKING_FLASH_ON_COUNTER_MAX      1
#define BRAKING_FLASH_OFF_COUNTER_MAX     1

    static uint8_t ui8_default_flash_state;
    static uint8_t ui8_default_flash_state_counter; // increments every function call -> 100 ms
    static uint8_t ui8_braking_flash_state;
    static uint8_t ui8_braking_flash_state_counter; // increments every function call -> 100 ms

    /****************************************************************************/

    // increment flash counters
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

// Retourne l'index (0 à 40) correspondant à la valeur exacte, ou 255 si non trouvée.
uint8_t get_torque_angle_index(uint8_t val) {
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
  
// Variables defined in other files. Those of systick.c are NOT static any more.
// If the compiler reports "conflicting types", remove the line : the type is already declared in a header.
extern volatile uint32_t ui32_Imag2_max;          // motor.c
extern volatile uint32_t ui32_mon_idc_max_15b;    // motor.c
extern uint32_t mon_imag2_reg_max;                // systick.c
extern uint32_t mon_imag2_filt_max;               // systick.c
extern int32_t  fw_lead_offset_q8_8;              // systick.c
extern int32_t  mon_corr_min;                     // systick.c
extern int32_t  mon_corr_max;                     // systick.c
extern int32_t  mon_psi_min_x10;                  // systick.c
extern int32_t  mon_psi_max_x10;                  // systick.c
  
// Fixed RAM address, free : .bss ends at 0x200017D0 and .no_init is at 0x20003FFC (see the link map).
// Must be the same value as ARRAY_ADDR in the rp2040 logger. Check the map after each build.
#define SWD_LOG_ADDR 0x20003F00u
#define g_swd_log ((volatile swd_log_t *)SWD_LOG_ADDR)

// The area is outside .data/.bss/.no_init : its content is random after power on, so clear it once.
__attribute__((constructor, used))
void swd_log_init(void)  // this attribute force the execution immediately after reset.
{
    volatile uint32_t *p = (volatile uint32_t *) SWD_LOG_ADDR;
    p[0] = 1u; // Impair : indique au RP2040 que la structure n'est pas encore prête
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

void fill_swd_data(void){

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

    l->seq++;                                              /* impair : mise a jour en cours (1, 3, 5...) */
	__DMB();          // force compiler to keep the same sequence

    /* ---- uint16 ---- */
    l->adc_torque_filtered       = ui16_adc_torque_filtered;
    l->motor_speed_erps          = ui16_motor_speed_erps;
    l->battery_voltage_mv        = ui16_battery_voltage_filtered_x1000;
    l->wheel_speed_x10           = ui16_wheel_speed_x10;
    l->imag2_max                 = sat_u16(isqrt_u32(ui32_Imag2_max));
    l->mon_imag2_reg_max         = sat_u16(isqrt_u32(mon_imag2_reg_max));
    l->mon_imag2_filt_max        = sat_u16(isqrt_u32(mon_imag2_filt_max));

    l->mon_idc_max_15b           = sat_u16(ui32_mon_idc_max_15b);
    l->lead_total_q8_8           = ui16_lead_total_q8_8;

    /* ---- uint8 / int8 ---- */
	l->pedal_torque_normalized    = sat_u8 (ui16_adc_pedal_torque_delta);
	l->adc_battery_current_target   = ui8_adc_battery_current_target;
    l->adc_battery_current_max      = ui8_adc_battery_current_max;
    l->adc_battery_current_filtered = ui8_adc_battery_current_filtered;
    l->duty_cycle_target         = ui8_duty_cycle_target;
    l->duty_cycle_actual         = (uint8_t)(ui16_g_duty_cycle >> 8);
    l->pedal_cadence_rpm         = ui8_pedal_cadence_RPM;
    l->throttle                  = ui8_throttle_adc_in;
    l->assistance_1              = ui8_riding_mode_parameter;
    l->assistance_2              = ui8_hybrid_torque_parameter;
    
	l->riding_mode               = ui8_riding_mode;
	l->throttle_virtual          = ui8_throttle_virtual;
    l->lead_base_total           = sat_u8 ((uint32_t)ui16_lead_base_total_q8_8 >> SH_LEAD_BASE);
    l->lead_corr                 = sat_s8 (((int32_t)(int16_t)ui16_lead_corr_q8_8) >> SH_LEAD_CORR); /* signed value stored in a uint16 */
    l->fw_lead_offset            = (fw_lead_offset_q8_8 > 0) ? sat_u8((uint32_t)fw_lead_offset_q8_8 >> SH_LEAD_FW) : 0u;
    l->mon_corr_min              = sat_s8 (mon_corr_min >> SH_LEAD_CORR);
    l->mon_corr_max              = sat_s8 (mon_corr_max >> SH_LEAD_CORR);
    l->mon_psi_min_x10           = sat_s8 (mon_psi_min_x10 >> SH_PSI);
    l->mon_psi_max_x10           = sat_s8 (mon_psi_max_x10 >> SH_PSI);
	l->error_current             = error_current_to_2mA(&code);   /* code and current read together ; 1 unit = 2 mA*/ 

	l->current_protection_code   = code;
    l->mon_debug_in_foc          = ui8_mon_debug_in_foc;
	l->monitor_system_state      = ui8_m_system_state;     /* same as tx byte 19 but without the soft overcurrent flag */
    l->mon_debug_in_motor_current = ui8_mon_debug_in_motor_current;
    l->reserve_u8                = 0;
	
	__DMB();
    l->seq++;                                              /* pair : donnees coherentes (2, 4, 6...) */
}

#endif // logger

void fillRxBuffer(void)
{
	// when there is a byte received and we are not yet processing the frame
	while ((XMC_USIC_CH_RXFIFO_IsEmpty(	CYBSP_DEBUG_UART_HW	) == false) && (ui8_received_package_flag == 0)){
		// get the byte
		uint8_t	ui8_byte_received = (uint8_t) XMC_USIC_CH_RXFIFO_GetData(CYBSP_DEBUG_UART_HW);
 		switch (ui8_state_machine) {
			case 0:
				if (ui8_byte_received == 0x59) { // see if we get start package byte
					ui8_rx_buffer[0] = ui8_byte_received;
					ui8_state_machine = 1;
				}
				else {
					ui8_state_machine = 0;
				}
				break;

			case 1:
				if (ui8_byte_received > (UART_NUMBER_DATA_BYTES_TO_RECEIVE - 2)) {
					ui8_state_machine = 0;
				}
				else {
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

static void communications_controller(void)
{
	uint8_t ui8_frame_type_to_send = 0;
	uint8_t ui8_len;

	if (ui8_received_package_flag) {
		// just to make easy next calculations
		ui16_crc_rx = 0xffff;
		ui8_len = ui8_rx_buffer[1];
		for (ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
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
		}
		else {
			ui8_received_package_flag = 0;
			ui8_comm_error_counter++;
		}
	}
	else {
		ui8_comm_error_counter++;
	}

	// check for communications fail or display master fail
	// can't fail more then 1000ms ??? 20 * 50ms
	if (ui8_comm_error_counter > 30) {
		motor_disable_pwm();
		ui8_motor_enabled = 0;
		ui8_m_system_state |= ERROR_FATAL; // Comms failed
	}

	if (ui8_m_motor_init_state == MOTOR_INIT_STATE_RESET) {
		communications_process_packages(COMM_FRAME_TYPE_ALIVE); 
	}
}


static void communications_process_packages(uint8_t ui8_frame_type)
{
	uint8_t ui8_temp;
	uint16_t ui16_temp;
	//uint32_t ui32_temp;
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
	  
		//m_config_vars.ui16_assist_level_factor_x1000 = (((uint16_t) ui8_rx_buffer[4]) << 8) + ((uint16_t) ui8_rx_buffer[3]);
		// riding mode parameter
		ui8_riding_mode_parameter = ui8_rx_buffer[3];
		
		// hybrid torque parameter
		ui8_hybrid_torque_parameter = ui8_rx_buffer[4]; // is the parameter from torque assist mode, buffer[3] contains then the parameter from power mode.
		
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
		if ((ui8_walk_assist)&&(ui16_wheel_speed_x10 < WALK_ASSIST_THRESHOLD_SPEED_X10)) {
			// enable walk assist depending on speed
			ui8_riding_mode = WALK_ASSIST_MODE;
		}
		else if ((ui8_cruise_enabled)&& (ui16_wheel_speed_x10 > CRUISE_THRESHOLD_SPEED_X10)) {
			if (((ui8_cruise_legal)&&(ui8_pedal_cadence_RPM))||(!ui8_cruise_legal)) {
				// enable cruise function depending on speed
				ui8_riding_mode = CRUISE_MODE;
			}
		}
		else {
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
		// when assist level or battery current max change, then LUT table has to be recalculated
		if (ui8_riding_mode_parameter != ui8_riding_mode_parameter_prev) {
			ui8_riding_mode_parameter_prev = ui8_riding_mode_parameter;
			decode_assist_parameter(ui8_riding_mode_parameter,0); // 0 is the lut used for all assist mode
		}
		if (ui8_hybrid_torque_parameter != ui8_hybrid_torque_parameter_prev) {
			ui8_hybrid_torque_parameter_prev = ui8_hybrid_torque_parameter;
			decode_assist_parameter(ui8_hybrid_torque_parameter,1); // 1 is the lut with POWER used for hybrid assist mode
	}

		///////////////////////////////////////////////////////////////////////////////////////
		
		// now send data back
		// ADC 10 bits battery voltage
		ui8_tx_buffer[3] = (ui16_adc_battery_voltage_filtered & 0xff);
		ui8_tx_buffer[4] = ((uint8_t) (ui16_adc_battery_voltage_filtered >> 4)) & 0x30;

		// send battery_current_x5
		ui8_tx_buffer[5] = ui8_battery_current_filtered_x5;

		// wheel speed
		ui8_tx_buffer[6] = (uint8_t) (ui16_wheel_speed_x10 & 0xff);
		ui8_tx_buffer[7] = ((uint8_t) (ui16_wheel_speed_x10 >> 8)) & 0x07;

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
		// adjusted throttle value or temperature limit depending on user setup
		//if (ui8_optional_ADC_function == TEMPERATURE_CONTROL) {
		//	// temperature value
		//	ui8_tx_buffer[10] = (uint8_t) (ui16_motor_temperature_filtered_x10 / 10);
		//}
		//else {
		//	// throttle value with offset removed and mapped to 255
		//	ui8_tx_buffer[10] = ui8_throttle_adc_in;
		//}

		// throttle value with offset removed and mapped to 255
		ui8_tx_buffer[10] = ui8_throttle_adc_in; // mstrens : added to replace previous if because temperature is not supported in TSDZ8

		// ADC torque_sensor // changed by ms to use filtered value
		ui8_tx_buffer[11] = (uint8_t) (ui16_adc_torque_filtered & 0xff);
		// ADC torque_sensor (higher bits), this bits are shared with wheel speed bits
		ui8_tx_buffer[7] |= (uint8_t) ((ui16_adc_torque_filtered & 0x300) >> 2); //xx00 0000

		// pedal torque delta no boost
		// those bytes are used in 860C to calculate human power so it may not take curves into account
		// In 860C field is named ui16_adc_pedal_torque_delta
		//    860C calculate human power with rt_vars.ui16_pedal_power_x10 = 
		//       (rt_vars.ui16_adc_pedal_torque_delta * rt_vars.ui8_pedal_torque_per_10_bit_ADC_step_x100 * rt_vars.ui8_pedal_cadence) / 96;
		//       and ui8_pedal_torque_per_10_bit_ADC_step_x100 is transmitted in byte 83 (it is the slope of the first segment)
		// ui16_adc_pedal_torque_delta_no_boost has been filled in get_pedal_torque() ;
		//ui8_tx_buffer[12] = (uint8_t) (ui16_adc_pedal_torque_delta_no_boost & 0xff);
		//ui8_tx_buffer[13] = (uint8_t) (ui16_adc_pedal_torque_delta_no_boost >> 8);
		
		// in this version ui16_adc_pedal_torque_delta_display used a vitual scale in order to let the display calculate the human power using ADC step
		// this value does not take care of curve, smooth start...(because those are only for assistance)
		ui8_tx_buffer[12] = (uint8_t)(ui16_adc_pedal_torque_delta_display & 0xff);
		ui8_tx_buffer[13] = (uint8_t)(ui16_adc_pedal_torque_delta_display >> 8);
		// debug new torque 
		// here just to test that the target current is correct (there is a bug somewhere)
		//ui8_tx_buffer[12] = adc_assist_current_lut[ui16_adc_pedal_torque_delta_no_boost];
		//ui8_tx_buffer[13] = 0 ;
		//if (ui16_adc_pedal_torque_delta_no_boost > 160){ // overwrite the value provide by the LUT
		//	ui8_tx_buffer[12] = 1; // use a dummy value to detect the case
		//	ui8_tx_buffer[13] = 1;  
		//}
		
		// PAS cadence
		ui8_tx_buffer[14] = ui8_pedal_cadence_RPM;
		
		// PWM duty_cycle
		// convert duty-cycle to 0 - 100 %
		ui16_temp = (uint16_t) (ui16_g_duty_cycle >> 8); // avoid exceeding max in next line
		ui16_temp = (ui16_temp * 100) / ui8_pwm_duty_cycle_max;
		ui8_tx_buffer[15] = (uint8_t) ui16_temp;
		
		// motor speed in ERPS 
		ui8_tx_buffer[16] = (uint8_t) (ui16_motor_speed_erps & 0xff);
		ui8_tx_buffer[17] = (uint8_t) (ui16_motor_speed_erps >> 8);
		
		// Controller data can be displayed as FOC angle on the display
		// The type of data to display is selected in "torque angle adj" parameter in "Torque" menu on display (range = 0...40)
		// Display converts the type of data value using an array and transmits the converted value in configuration frame buffer[52]
		// Controller retreive the original type of data value 0...40 and store it in ui8_mon_id_for_foc
		// Now we have to take care that the display applies a ratio *14/10 on each received value prior to display it
		// So we have to convert the value before sending to get nearly the expected value on the display
		// therefore the displayed value can differ by 1 from the controller value. This does not allow to transmit the error flags data.
		ui8_tx_buffer[18] = get_monitor_value_for_foc(ui8_mon_id_for_foc); // FOC (already scaled)

		// system state
		// a soft current protection is shown with the existing overcurrent flag, only while it limits the duty (ui8_m_system_state itself is not changed)
		ui8_tx_buffer[19] = ui8_m_system_state | (systick_current_limit_active() ? ERROR_BATTERY_OVERCURRENT : 0);

		// Controller data can be displayed as "motor current" on main screen from display
		// The type of data to display is selected in "coaster brake ADC" parameter in "Torque" menu on display (range = 5...40)
		// Display transmits the selected data type value in configuration frame buffer[81]
		// Controller retreive the type of data value 5...40 and store it in ui8_mon_id_for_motor_current
		// Now we have to take care that the display applies a ratio *2 on each received value and display 1 decimal (so 50 in buffer becomes 10.0)
		// So we have to convert the value before sending to get the most meaningfull value on the display
		// See curent_protection for more détails on conversion and data types
		// initially it was "motor_current_x5" -------- Reused to transmit a second selected field (see also tx_buffer[18] for the other)
		ui8_tx_buffer[20] = get_monitor_value_for_motor_current(ui8_mon_id_for_motor_current); // Motor current (already scaled)
		

		// wheel_speed_sensor_tick_counter
		ui8_tx_buffer[21] = (uint8_t) (ui32_wheel_speed_sensor_ticks_total & 0xff);
		ui8_tx_buffer[22] = (uint8_t) ((ui32_wheel_speed_sensor_ticks_total >> 8) & 0xff);
		ui8_tx_buffer[23] = (uint8_t) ((ui32_wheel_speed_sensor_ticks_total >> 16) & 0xff);

		// pedal torque delta ; mstrens 
		//mstrens : it is used in OSF to calculate the assistance in all mode (except cadence) taking care of normalized scale, curve and boost
		// transmitted to display only as information on display
		// in 860C display, it is named ui16_adc_pedal_torque_delta_boost
		ui8_tx_buffer[24] = (uint8_t) (ui16_adc_pedal_torque_delta & 0xff);
		ui8_tx_buffer[25] = (uint8_t) (ui16_adc_pedal_torque_delta >> 8);
		// debug new torque
		// just to debug 
		//ui8_tx_buffer[24] =  ui8_adc_pedal_torque_offset_error;
		//ui8_tx_buffer[25] = 0;

		// first 8 bits of adc_motor_current
		//ui8_tx_buffer[26] = (uint8_t) (ui16_adc_battery_current & 0xff);
		ui8_tx_buffer[26] = ui8_adc_battery_current_filtered;
	  
		ui8_len += 24;
		break;

	  // set configurations
	  case COMM_FRAME_TYPE_CONFIGURATIONS:
		// disable the motor to avoid a quick of the motor while configurations are changed
		// disable the motor, lets hope this is safe to do here, in this way
		// the motor should be enabled again on the ebike_control_motor()
		motor_disable_pwm();
		ui8_motor_enabled = 0;
		ui8_m_system_state |= ERROR_NOT_INIT;
		ui8_m_motor_init_state = MOTOR_INIT_STATE_INIT_START_DELAY;
		ui8_m_motor_init_status = MOTOR_INIT_STATUS_GOT_CONFIG;

		// battery low voltage cut-off x10
		ui16_battery_low_voltage_cut_off_x10 = (((uint16_t) ui8_rx_buffer[4]) << 8) + ((uint16_t) ui8_rx_buffer[3]);

		// set low voltage cutoff (10 bit)
		ui16_adc_voltage_cut_off = (ui16_battery_low_voltage_cut_off_x10 * 100U) / BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
		
		// set low voltage shutdown (10 bit)
		ui16_adc_voltage_shutdown = ui16_adc_voltage_cut_off - DIFFERENCE_CUT_OFF_SHUTDOWN_10_BIT;
		
		// wheel perimeter
		ui16_wheel_perimeter = (((uint16_t) ui8_rx_buffer[6]) << 8) + ((uint16_t) ui8_rx_buffer[5]);

		// battery max current
		//ebike_app_set_battery_max_current(ui8_rx_buffer[7]);
		ui8_battery_current_max = ui8_rx_buffer[7];
		update_current_limits(); // the battery limit has changed

		ui8_temp = ui8_rx_buffer[8];
		ui8_startup_boost_enabled = ui8_temp & 1;
		ui8_startup_boost_at_zero = (ui8_temp & 2) >> 1;
		ui8_smooth_start_enabled = (ui8_temp & 4) >> 2;
		ui8_torque_sensor_calibration_enabled = (ui8_temp & 8) >> 3;
		ui8_assist_with_error_enabled = (ui8_temp & 16) >> 4;
		ui8_assist_without_pedal_rotation_enabled = (ui8_temp & 32) >> 5;
		uint8_t ui8_motor_type = (ui8_temp & 64) >> 6;
		ui8_eMTB_based_on_power = (ui8_temp & 128) >> 7;
		
		//ui8_motor_inductance_x1048576
		// motor inductance & cruise pid parameter
		/* mstrens not used anymore due to optimised lead angle
		if (ui8_motor_type == 0) {
			// 48 V motor
			ui8_foc_angle_multiplicator = FOC_ANGLE_MULTIPLIER; // mstrens : for TSDZ8, we do not take care of the motor type
		}
		else {
			// 36 V motor
			ui8_foc_angle_multiplicator = FOC_ANGLE_MULTIPLIER; // mstrens : for TSDZ8, we do not take care of the motor type
		}
		*/
		// startup boost //  not used anymore because power mode use the same code as torque mode
		//ui16_startup_boost_factor_array[0] = (uint16_t) ui8_rx_buffer[10] << 1;
		ui8_startup_boost_cadence_step = ui8_rx_buffer[11]; // not used currently

		//for (ui8_i = 1; ui8_i < 120; ui8_i++) {
		//	//ui16_temp = (ui16_startup_boost_factor_array[ui8_i - 1] * (uint16_t)ui8_startup_boost_cadence_step) >> 8;
		//	//ui16_startup_boost_factor_array[ui8_i] = ui16_startup_boost_factor_array[ui8_i - 1] - ui16_temp;	
		//	uint32_t ui32_temp = (((uint32_t) ui16_startup_boost_factor_array[ui8_i - 1]) << 8)
		//		- ((uint32_t)(ui16_startup_boost_factor_array[ui8_i - 1]) * (uint32_t)ui8_startup_boost_cadence_step);
		//	ui16_startup_boost_factor_array[ui8_i] = ui32_temp >> 8;
		//}

		// motor over temperature min value limit and throttle min
		//ui8_motor_temperature_min_value_to_limit = ui8_rx_buffer[12]; // temperature not supported in this version
		ui8_throttle_min = ui8_rx_buffer[12]; // added by mstrens
		// motor over temperature max value limit and throttle max
		//ui8_motor_temperature_max_value_to_limit = ui8_rx_buffer[13]; // temperature not supported in this version
		ui8_throttle_max = ui8_rx_buffer[13]; // added by mstrens
		
		// motor acceleration adjustment
		uint8_t ui8_motor_acceleration_adjustment = ui8_rx_buffer[14];
	  
		// set duty cycle ramp up inverse step default
		ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8((uint8_t)ui8_motor_acceleration_adjustment,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT, // 194
                (uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN);    // 24
		
		// received target speed for cruise
		//ui16_wheel_speed_target_received_x10 = (uint16_t) (ui8_rx_buffer[15] * 10);
		// motor deceleration adjustment
		uint8_t ui8_motor_deceleration_adjustment = ui8_rx_buffer[15];
	  
		// set duty cycle ramp down inverse step default
		ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8((uint8_t)ui8_motor_deceleration_adjustment,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT, // 73
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);    // 9
		
		// Torque ADC offset adjustment (0 / 34)
		ui8_adc_pedal_torque_offset_adj = ui8_rx_buffer[50]; // mstrens : reuse for checks at power on and avoid assistance when adc torque is lower than this value
		
		// Torque ADC range adjustment (0 / 40)
		//ui8_adc_pedal_torque_range_adj = ui8_rx_buffer[51]; // original code
		ui8_pedal_torque_knee_adc_percent = ui8_rx_buffer[51] ; // mstrens reused ui8_adc_pedal_torque_range_adj
		
		// Torque ADC angle adjustment on display side : 41 values in an array
		// here reused to select a data fiels to transmit in buffer[18] and to display as "FOC" in "terminal" screen
		// to get a value in range 0...40, index in array must first be retrieved
		ui8_mon_id_for_foc =   get_torque_angle_index(ui8_rx_buffer[52]);
		
		// end of mstrens change
		
		// Parameters for torque ADC offset adjustment
		//ui8_adc_torque_calibration_offset = ui8_rx_buffer[53]; // mstrens - not used anymore
		//ui8_adc_torque_middle_offset_adj = ui8_rx_buffer[54]; // mstrens - not used anymore
		
		// Torque ADC delta adjustment // mstrens - not used anymore
		//ui8_adc_pedal_torque_delta_adj = (ui8_adc_torque_middle_offset_adj * 2) - ui8_adc_torque_calibration_offset - ui8_adc_pedal_torque_offset_adj;
		
		// Smooth start counter set
		ui8_temp = ui8_rx_buffer[55];
		ui8_smooth_start_counter_set = map_ui8((uint8_t)ui8_temp,
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) 255,
                (uint8_t) SMOOTH_START_RAMP_MIN);
		
		// overcurrent check delay 
		ui8_battery_overcurrent_delay = ui8_rx_buffer[57];
		
		// for old display version
		uint8_t ui8_display_eeprom_version = ui8_rx_buffer[56];
		if (ui8_display_eeprom_version < 0x50) {
			ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
			ui8_battery_overcurrent_delay = 2; // * 25ms
		}
		
		// pedal torque adc offset min, max, for check calibration
		ui16_adc_pedal_torque_offset_set = (((uint16_t) ui8_rx_buffer[77]) << 8) + ((uint16_t) ui8_rx_buffer[76]);
		ui16_adc_pedal_torque_offset_min = ui16_adc_pedal_torque_offset_set - ADC_TORQUE_SENSOR_OFFSET_THRESHOLD;
		ui16_adc_pedal_torque_offset_max = ui16_adc_pedal_torque_offset_set + ui8_adc_pedal_torque_offset_adj; // mstrens :  in new logic offset_init may not exceed offset_set

		// pedal torque range (Right ADC8 - Right ADC1, weight=max); it is used to calculate ADC max (adding the offset)
		ui16_adc_pedal_torque_range = (((uint16_t) ui8_rx_buffer[79]) << 8) + ((uint16_t) ui8_rx_buffer[78]);
		// a range of 0 (corrupted configuration) is rejected later (range < 50 => ui8_pedal_torque_parameters_error); here we only avoid a division by 0:
		// in that case the previous value is kept (this variable is not used elsewhere)
		if (ui16_adc_pedal_torque_range > 0U) {
			ui16_adc_pedal_torque_range_ingrease_x100 = (ADC_TORQUE_SENSOR_RANGE_TARGET * 50) / ui16_adc_pedal_torque_range; //  / 2 * 100
		}
		
		// pedal torque range target max
		//ui16_adc_pedal_torque_range_target_max = (ADC_TORQUE_SENSOR_RANGE_TARGET_MIN
		//	* (100 + ui8_adc_pedal_torque_range_adj)) / 100;

		ui8_temp = ui8_rx_buffer[80];
		//uint8_t ui8_pedal_cadence_fast_stop = ui8_temp & 1; // not used
		ui8_field_weakening_feature_enabled = (ui8_temp & 2) >> 1;
		ui8_coaster_brake_enabled = (ui8_temp & 4) >> 2;
		// free for future use

		// if coast brake enabled, smooth srart min/default
		if (ui8_coaster_brake_enabled) {
			if (ui8_smooth_start_counter_set < SMOOTH_START_RAMP_DEFAULT) {
				ui8_smooth_start_counter_set = SMOOTH_START_RAMP_DEFAULT;
			}
		}
		ui8_smooth_start_counter_set_temp = ui8_smooth_start_counter_set;
		
		// coast brake threshold parameter on display (range 5...40).
		// here reused to select a data fiels to transmit in buffer[20] and to display as "motor current" in main screen
		ui8_mon_id_for_motor_current = ui8_rx_buffer[81]; 
		
		//ui8_m_adc_lights_current_offset = (uint16_t) ui8_rx_buffer[82];
		// lights configuration
		ui8_lights_configuration = ui8_rx_buffer[82];
	  
		// torque sensor filter value
		//m_config_vars.ui8_torque_sensor_filter = ui8_rx_buffer[83];
		// torque sensor adc step (default 67) calibration disabled
		// torque sensor adc step (default 34) calibration enabled
		ui8_pedal_torque_per_10_bit_ADC_step_x100 = ui8_rx_buffer[83];

		// torque sensor ADC threshold
		if (ui8_assist_without_pedal_rotation_enabled) {
			ui8_assist_without_pedal_rotation_threshold = ui8_rx_buffer[84];
			if (ui8_assist_without_pedal_rotation_threshold > 100)
				{ ui8_assist_without_pedal_rotation_threshold = 100; }
		}
		else {
			ui8_assist_without_pedal_rotation_threshold = 0;
		}
		pedal_torque_update_linearisation_parameters(); // update all parameters used to linearise and normalise ADC torque value.
		decode_assist_parameter(ui8_riding_mode_parameter,0); // 0 is the lut used for all assist mode
		decode_assist_parameter(ui8_hybrid_torque_parameter,1); // 1 is the lut with POWER used for hybrid assist mode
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
	for (ui8_i = 0; ui8_i < ui8_len; ui8_i++) {
		crc16(ui8_tx_buffer[ui8_i], &ui16_crc_tx);
	}
	ui8_tx_buffer[ui8_len] = (uint8_t) (ui16_crc_tx & 0xff);
	ui8_tx_buffer[ui8_len + 1] = (uint8_t) (ui16_crc_tx >> 8) & 0xff;

	ui8_m_tx_buffer_index = 0;
	// start transmition
	// send the buffer on uart
	if ((30 - XMC_USIC_CH_TXFIFO_GetLevel(CYBSP_DEBUG_UART_HW) ) >= (ui8_len + 2)){ // check if there is enough free space in Txfifo
		for(uint8_t i = 0; i < (ui8_len + 2); i++)  {
			XMC_USIC_CH_TXFIFO_PutData(CYBSP_DEBUG_UART_HW, (uint16_t) ui8_tx_buffer[i]);
			//XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW , ui8_tx_buffer[i]);
		}
	}	 

	// get ready to get next package
	ui8_received_package_flag = 0;
}



/*
// ********************* init  used only in VLCD5 version *****************************
void ebike_app_init(void)
{
	swd_log_init(); // the log area is not in .bss/.data : clear it once after power on
 
	// minimum value for these displays
	if ((m_config.enable_vlcd6) || (m_config.enablec850) ){//#if ENABLE_VLCD6 || ENABLE_850C
		if (ui8_delay_display_function < 70) {
			ui8_delay_display_function = 70;
		}
	}
	
	// set low voltage cutoff (16 bit) ; 39V => 390*100/87= 448adcfor 48V battery
	ui16_adc_voltage_cut_off = ((uint32_t) m_configuration_variables.ui16_battery_low_voltage_cut_off_x10 * 100U) /
		 BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000;
	
	// check if assist without pedal rotation threshold is valid (safety)
	if (ui8_assist_without_pedal_rotation_threshold > 100) {
		ui8_assist_without_pedal_rotation_threshold = 100;
	}
	// set duty cycle ramp up inverse step default
	ui8_duty_cycle_ramp_up_inverse_step_default = map_ui8((uint8_t) m_config.motor_acceleration, //35
				(uint8_t) 0,
				(uint8_t) 100,
				(uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT, //194
				(uint8_t) PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_MIN); //24
	
	// set duty cycle ramp down inverse step default
	ui8_duty_cycle_ramp_down_inverse_step_default = map_ui8((uint8_t) m_config.motor_deceleration, // 35
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT,    // 73
                (uint8_t) PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_MIN);       // 9
	
	// Smooth start counter set ; counter is e.g. about 160
	ui8_smooth_start_counter_set = map_ui8((uint8_t) m_config.smooth_start_set_percent, //35
				(uint8_t) 0,
                (uint8_t) 100,
                (uint8_t) 255,
                (uint8_t) SMOOTH_START_RAMP_MIN);                             //30
	
	// set pedal torque per 10_bit DC_step x100 advanced (calibrated) or default(not calibrated)
	ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_DEFAULT] = m_config.pedal_torque_per_10_bit_adc_step_x100; // PEDAL_TORQUE_PER_10_BIT_ADC_STEP_X100; // 67
	if (ui8_torque_sensor_calibrated) {
		ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_ADVANCED] = m_config.pedal_torque_per_10_bit_adc_step_adv_x100;//  PEDAL_TORQUE_PER_10_BIT_ADC_STEP_ADV_X100; //34
	}
	else {
		ui8_pedal_torque_per_10_bit_ADC_step_x100_array[TORQUE_STEP_ADVANCED] = m_config.pedal_torque_per_10_bit_adc_step_x100;//  PEDAL_TORQUE_PER_10_BIT_ADC_STEP_X100;
	}
	
	// parameters status on startup
	// set parameters on startup                         Currently m_configuration_variables are taken from eeprom.c (to be changed later on)
	ui8_display_function_status[0][OFF] = m_configuration_variables.ui8_set_parameter_enabled;
	// auto display data on startup
	ui8_display_function_status[1][OFF] = m_configuration_variables.ui8_auto_display_data_enabled;
	// street mode on startup
	ui8_display_function_status[0][ECO] = m_configuration_variables.ui8_street_mode_enabled;
	// startup boost on startup
	ui8_display_function_status[1][ECO] = m_configuration_variables.ui8_startup_boost_enabled;
	// torque sensor adv on startup
	ui8_display_function_status[2][ECO] = m_configuration_variables.ui8_torque_sensor_adv_enabled;
	// assist without pedal rotation on startup
	ui8_display_function_status[1][TURBO] = m_configuration_variables.ui8_assist_without_pedal_rotation_enabled;
	// system error enabled on startup
	ui8_display_function_status[2][TURBO] = m_configuration_variables.ui8_assist_with_error_enabled;
	// riding mode on startup
	ui8_display_riding_mode = m_configuration_variables.ui8_riding_mode;
	// lights configuration on startup
	ui8_display_lights_configuration = m_configuration_variables.ui8_lights_configuration;
	
	// percentage remaining battery capacity x10 at power on
	ui16_battery_SOC_percentage_x10 = ((uint16_t) m_configuration_variables.ui8_battery_SOC_percentage_8b) << 2;
		 
	// battery SOC checked at power on
	if (ui16_battery_SOC_percentage_x10) {
		// calculate watt-hours x10 at power on
		ui32_wh_x10_offset = ((uint32_t)(1000 - ui16_battery_SOC_percentage_x10) * ui16_actual_battery_capacity) / 100;
		
		ui8_battery_SOC_init_flag = 1;
	}

	// make startup boost array This array start with a high value and decrease gradually
	ui16_startup_boost_factor_array[0] = m_config.startup_boost_torque_factor; //  STARTUP_BOOST_TORQUE_FACTOR; //300
	uint8_t ui8_i;
	for (ui8_i = 1; ui8_i < 120; ui8_i++)
	{
		uint16_t ui16_temp = (ui16_startup_boost_factor_array[ui8_i - 1] * m_config.startup_boost_cadence_step) >> 8;//delta*20/256   Sbased on TARTUP_BOOST_CADENCE_STEP
		ui16_startup_boost_factor_array[ui8_i] = ui16_startup_boost_factor_array[ui8_i - 1] - ui16_temp;
	}
	
	// enable data displayed on startup
	//#if DATA_DISPLAY_ON_STARTUP
	if (m_config.data_display_on_startup) {
		ui8_display_data_enabled = 1;
	}	
	

	// calculate max adc battery current from the received battery current limit // 13*100/16 = 81
	ui8_adc_battery_current_max_temp_1 = (uint8_t)((uint16_t)(m_configuration_variables.ui8_battery_current_max * 100U) 
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100); //16 means 0,16A per adc step (so for TSDZ2 it was 13 * 100 /16 = 81 adc steps)

	// calculate the max adc battery power from the power limit received in offroad mode // 500 *100*1000/16
	ui32_adc_battery_power_max_x1000_array[OFFROAD_MODE] = (uint32_t)((uint32_t) m_config.target_max_battery_power * 100U * 1000U) //   TARGET_MAX_BATTERY_POWER
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100; //16 means 0,16A per adc step
	
	// calculate the max adc battery power from the received power limit in street mode
	ui32_adc_battery_power_max_x1000_array[STREET_MODE] = (uint32_t)((uint32_t) m_config.street_mode_power_limit * 100U * 1000U) //  STREET_MODE_POWER_LIMIT
		/ BATTERY_CURRENT_PER_10_BIT_ADC_STEP_X100; //16
	
	// set max motor phase current // used in motor.c to perform some checks // 
	uint16_t ui16_temp = ui8_adc_battery_current_max_temp_1 * ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;//187 (if 30A); temp = 81*187 = 15147
	ui8_adc_motor_phase_current_max = (uint8_t)(ui16_temp / ADC_10_BIT_BATTERY_CURRENT_MAX); //112 (if 18A) so 15147/112 = 135 for TSDZ2
	// limit max motor phase current if higher than configured hardware limit (safety)
	if (ui8_adc_motor_phase_current_max > ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX) { //187
		ui8_adc_motor_phase_current_max = ADC_10_BIT_MOTOR_PHASE_CURRENT_MAX;  //187
	}
}
*/
