#include "main.h"
#include "cybsp.h"
#include "cy_utils.h"
#include "motor.h"
#include "ebike_app.h"
#include "common.h"
#include "adc.h"
#include <math.h>
#include "systick.h"

#include "cy_retarget_io.h"
//#include "cy_utils.h"
#if(uCPROBE_GUI_OSCILLOSCOPE == MY_ENABLED)
#include "ProbeScope/probe_scope.h"
#endif

volatile uint32_t ui32_ms_counter = 0;

// cadence sensor
//#define NO_PAS_REF 5
volatile uint16_t ui16_cadence_sensor_ticks = 0;

// wheel speed sensor
volatile uint16_t ui16_wheel_speed_sensor_ticks = 0;
volatile uint32_t ui32_wheel_speed_sensor_ticks_total = 0;


// new wheel and cadence variables
// =============== VARIABLES PARTAGÉES =============== 
volatile uint32_t ui32_pwm_ticks = 0;          // compteur soft 19kHz
volatile uint32_t ui32_cadence_last_ticks[6] = {0};   // timestamps pédalage (codes 0..5)
volatile uint32_t ui32_wheel_last_pwm_ticks = 0; // dernier front roue (ui32_pwm_ticks)
volatile uint16_t ui16_cadence_reverse_ref_counter = 0; // count reverse PAS (to update ttorque sensor offset)

uint8_t lead_angle_multiplicator = 64;

// battery current variables

// ADC Values
volatile uint16_t ui16_adc_voltage = 0;

//Torque added by mstrens
volatile uint16_t ui16_adc_torque_filtered = 0 ; // filtered adc torque

// brakes
volatile uint8_t ui8_brake_state = 0;


// battery soc
volatile uint8_t ui8_battery_SOC_saved_flag = 0;
volatile uint8_t ui8_battery_SOC_reset_flag = 0;

// to manage torque sensor using the logic of mspider in https://github.com/TSDZ2-ESP32/TSDZ2-Smart-EBike
volatile uint8_t ui8_pas_active = 0;
    // 1 = valid forward PAS sequence detected and not yet stopped
    // 0 = no active PAS sequence (startup, timeout or confirmed reverse)
volatile uint16_t ui16_torque_event_adc; // saved value of raw adc (filtered in sytick) to be used in 40Hz loop
volatile uint8_t ui8_torque_event_seq; // used by 40Hz loop to detect that new torque_event_adc value is available (comparing with previous counter value)

volatile uint16_t ui16_adc_torque_offset_auto = 0;
volatile uint8_t ui8_torque_offset_auto_ready = 0;

volatile uint8_t ui8_controller_duty_cycle_ramp_up_inverse_step = PWM_DUTY_CYCLE_RAMP_UP_INVERSE_STEP_DEFAULT; // 194
volatile uint8_t ui8_controller_duty_cycle_ramp_down_inverse_step = PWM_DUTY_CYCLE_RAMP_DOWN_INVERSE_STEP_DEFAULT; // 73

// voltage check
volatile uint16_t ui16_adc_voltage_cut_off = 300*100/BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000; // 30Volt default value =  300*100/87 in TSDZ2

volatile uint8_t ui8_controller_adc_battery_current_target = 0;
volatile uint16_t ui16_g_duty_cycle = 0;
volatile uint8_t ui8_controller_duty_cycle_target = 0;

// Field weakening permission: set by ebike_app.c (every 25 ms), used by update_field_weakening() in this file (200 Hz)
volatile uint8_t ui8_field_weakening_enabled = 0;


//uint16_t ui16_debug_fw_cnt= 0;
//int8_t i8_debug_idx_ref = -2;
//uint32_t ui32_debug_delta_ticks = 0;

volatile uint32_t debug_rpm = 0;
volatile uint32_t debug_erps = 0;

static void mon_update_1khz(void);           // road monitor
  

// this function is called in systick ISR (at 1kHz) 
// it calculates wheel and cadence ticks using the data collected at 19 kHz; so ticks are at PWM frequency
// conversion to rpm is done is ebike.app
void SysTick_Handler(void) {
    
    // --- Wheel --- 
    static uint32_t ui32_prev_wheel_pwm_tick = 0;
    static uint32_t ui32_last_wheel_ms = 0;
    // --- cadence ---
    #define CADENCE_REVERSE_DEBOUNCE 3   // consecutive reverse codes before believing a real backward rotation
    static int8_t i8_prev_cadence_index = -1;      // -1 = pas encore de référence
    static uint8_t ui8_cadence_reverse_cnt = 0;    // consecutive reverse quadrature codes (dither rejection)
    static uint32_t ui32_prev_cadence_tick = 0;
    static uint32_t ui32_last_cadence_ms = 0;
    static uint32_t ui32_prev_cadence_tick_max = 0;          // pour détecter un vrai nouveau front
    static uint8_t ui8_pas_counter = 0; // counter to detect a full pedal rotation (after 20 valid transitions)

    #define TORQUE_OFFSET_REVERSE_DEBOUNCE  3U
    #define TORQUE_OFFSET_REVERSE_SAMPLES   20U
    static uint16_t ui16_prev_reverse_ref_counter = 0;
    static uint8_t ui8_reverse_ref_cnt = 0;
    static uint8_t ui8_torque_offset_sample_cnt = 0;
    static uint32_t ui32_torque_offset_sample_sum = 0;


    uint8_t ui8_new_valid_pas_event = 0; // inside systick says if a valid transition occured.

//  ========= only for documentation if we have to use pwm ticks
//static inline uint32_t read_ui32_pwm_ticks_atomic(void) {
//    uint32_t a,b;
//    do { a = ui32_pwm_ticks; b = ui32_pwm_ticks; } while (a != b);
//    return a;
//}
    ui32_ms_counter++;  // used to detect timeout
    // --------- 1) cadence ---------
    // Cherche l'index (0..4) ayant le timestamp le plus grand
    uint8_t ui8_cadence_idx_max = 0;
    uint32_t ui32_cadence_tick_snapshot[6];

    uint16_t ui16_reverse_ref_counter_snapshot = ui16_cadence_reverse_ref_counter;// Capture dcounter before the timestamps

    // Atomically capture all cadence timestamps
    //uint32_t primask = __get_PRIMASK();
    //__disable_irq();
    ui32_cadence_tick_snapshot[0] = ui32_cadence_last_ticks[0];
    ui32_cadence_tick_snapshot[1] = ui32_cadence_last_ticks[1];
    ui32_cadence_tick_snapshot[2] = ui32_cadence_last_ticks[2];
    ui32_cadence_tick_snapshot[3] = ui32_cadence_last_ticks[3];
    ui32_cadence_tick_snapshot[4] = ui32_cadence_last_ticks[4];
    ui32_cadence_tick_snapshot[5] = ui32_cadence_last_ticks[5];
    //__set_PRIMASK(primask);

    // Process snapshot (no longer needs protection)
    uint32_t ui32_cadence_tick_max = ui32_cadence_tick_snapshot[0];
    for (uint8_t i = 1; i <= 4; ++i) {
        uint32_t t = ui32_cadence_tick_snapshot[i];
        if ((int32_t)(t - ui32_cadence_tick_max) > 0) { ui32_cadence_tick_max = t; ui8_cadence_idx_max = i; }
    }
    
    // Check if latest event for unvalid PAS (index 5) is more recent than latest event from index 0...4
    uint8_t ui8_cadence_latest_idx = ui8_cadence_idx_max;
    if ((int32_t)(ui32_cadence_tick_snapshot[5] - ui32_cadence_tick_max) > 0) {
        ui8_cadence_latest_idx = 5;
    }

    // Check if a new cadence event occured
    if (ui32_cadence_tick_max != ui32_prev_cadence_tick_max) {
        ui32_prev_cadence_tick_max = ui32_cadence_tick_max;
        if (ui8_cadence_idx_max == 4) { // --- reverse transition seen ---
            // DEBOUNCE spurious reverses: a single reverse quadrature code is almost always detent-edge
            // dither, not real backward pedalling. Zeroing cadence AND wiping the rotation-average torque
            // buffer on ONE reverse made cadence glitch to 0 for ~300 ms while
            // pedalling FORWARD at speed (the quadrature dithers at a detent edge), which fed the
            // per-stroke dead-spot torque zeros and forced long debounces everywhere downstream. Require
            // several consecutive reverses; any interleaved forward transition resets the count. Genuine
            // backward rotation produces a run of reverse codes and still trips it (a few transitions later,
            // which is harmless).
            if (ui8_cadence_reverse_cnt < 255) ui8_cadence_reverse_cnt++;
            if (ui8_cadence_reverse_cnt >= CADENCE_REVERSE_DEBOUNCE) { // believed real backward rotation
                ui16_cadence_sensor_ticks = 0; // reset value used in ebike_app.c
                i8_prev_cadence_index = -1;
                ui8_pas_active = 0;
            }
            // else: ignore this isolated reverse - keep cadence and the torque buffer intact
        } else { // --- forward cadence (codes 0..3) ---
            ui8_cadence_reverse_cnt = 0; // a forward transition clears the reverse debounce
            //ui16_debug_fw_cnt++;
            if (i8_prev_cadence_index < 0) {   // Premier front après arrêt → initialise seulement
                i8_prev_cadence_index = (int8_t)ui8_cadence_idx_max;
                //i8_debug_idx_ref = i8_prev_cadence_index;
                ui32_prev_cadence_tick = ui32_cadence_tick_max;
                ui8_pas_counter = 0; // mstrens :  reset the counter for full rotation used to detect a full rotation for torque (spider)
            } else { // On a déjà une référence
                uint32_t ui32_curr_cadence_tick = ui32_cadence_tick_snapshot[i8_prev_cadence_index]; 
                // if tick for same index is different, then calculate elapsed ticks
                if (ui32_curr_cadence_tick != ui32_prev_cadence_tick) {
                    uint32_t ui32_cadence_delta_ticks = ui32_curr_cadence_tick  - ui32_prev_cadence_tick;
                    //ui32_debug_delta_ticks = ui32_cadence_delta_ticks ; 
                    ui16_cadence_sensor_ticks = (uint16_t) ui32_cadence_delta_ticks;
                    ui32_prev_cadence_tick =  ui32_curr_cadence_tick;
                    
                    ui8_pas_active = 1; // there is a valid transition (state)
                    ui8_pas_counter++; // mstrens : increment the counter when the transition is valid
                    ui8_new_valid_pas_event = 1; // this is an event to inform 40Hz loop that there is a torque value to add to buffer


                } else {
                    // when max timestamp changed (but not yet the timestamp of reference transition)
                    //  set the cadence to 7 RPM for immediate start if it was 0
                    if (ui16_cadence_sensor_ticks == 0) ui16_cadence_sensor_ticks = CADENCE_TICKS_STARTUP; // 7619
                }
            }
        }
        ui32_last_cadence_ms = ui32_ms_counter;
    }

    // cadence TIMEOUTS --------- 
    if ((ui32_ms_counter - ui32_last_cadence_ms) > (ui16_cadence_ticks_count_min_speed_adj)) { // adj =4270 at 4km/h ... 341 at 40 km/h
        if (i8_prev_cadence_index >= 0) {
            ui16_cadence_sensor_ticks = 0; // reset cadence
            i8_prev_cadence_index = -1;
            ui32_prev_cadence_tick = 0;
            ui8_pas_counter = 0; // mstrens :  reset the counter for full rotation
            ui8_pas_active = 0;  // no valid pas transition
        }
    }
    
    // --------- 2) Wheel ---------
    uint32_t ui32_wheel_pwm_tick = ui32_wheel_last_pwm_ticks; // single aligned 32-bit read is atomic on Cortex-M0
    if (ui32_wheel_pwm_tick != ui32_prev_wheel_pwm_tick) {
        uint32_t ui32_wheel_delta_ticks;
        if (ui32_prev_wheel_pwm_tick == 0) {
            ui32_wheel_delta_ticks = 0; // first ticks after a stop
        } else {
            ui32_wheel_delta_ticks = (ui32_wheel_pwm_tick - ui32_prev_wheel_pwm_tick);
        }
        ui32_prev_wheel_pwm_tick = ui32_wheel_pwm_tick; // save for next comparison
        ui32_last_wheel_ms = ui32_ms_counter;           // used to detect when wheel stopped (time out)
        if (ui32_wheel_delta_ticks > 0) {
            //if (ui32_wheel_delta_ticks > 600) { // 600 at 19Khz => 2000mm/1000000(km) * 19000kHz/600 * 3600sec = 228 km/h
            if (ui32_wheel_delta_ticks > 1800) { // 1800 at 19Khz => 2000mm/1000000(km) * 19000kHz/1800 * 3600sec = 75 km/h
            
                // set the value used in ebike_app.c to wheel speed when speed is not to high
                ui16_wheel_speed_sensor_ticks = ui32_wheel_delta_ticks ; // ticks are based on PWM frequency
                ++ui32_wheel_speed_sensor_ticks_total; // used only in 860C version to calculate the distance in 860c
            } else {
                // nothing :  discard the value and keep previous speed
            }    
        }
    }

    // wheel TIMEOUTS --------- 
    if ((ui32_ms_counter - ui32_last_wheel_ms) > (WHEEL_SPEED_SENSOR_TICKS_COUNTER_MIN/19)) {
        ui16_wheel_speed_sensor_ticks = 0; // reset wheel speed
        ui32_prev_wheel_pwm_tick = 0;
    }

    //      3)  get raw adc torque sensor (in 10 bits) and filter
    uint16_t ui16_adc_torque_raw   = (XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_TORQUE_RESULT_REG ) & 0xFFF) >> 2; // torque gr0 ch7 result 7 in bg p2.2
    //filter it (3 X previous + 1 X new)
    uint16_t ui16_adc_torque_new_filtered = ( ui16_adc_torque_raw + (ui16_adc_torque_filtered<<1) + ui16_adc_torque_filtered) >> 2;
    if (ui16_adc_torque_new_filtered == ui16_adc_torque_filtered){ // code to ensure it reaches the limits
        if ( ui16_adc_torque_new_filtered < ui16_adc_torque_raw) 
            ui16_adc_torque_new_filtered++; 
        else if (ui16_adc_torque_new_filtered > ui16_adc_torque_raw) 
            ui16_adc_torque_new_filtered--;
    }
    ui16_adc_torque_filtered = ui16_adc_torque_new_filtered;
    
    // --------- Automatic torque offset calibration during reverse pedalling ---------
    uint16_t ui16_reverse_ref_delta =     ui16_reverse_ref_counter_snapshot - ui16_prev_reverse_ref_counter;
    ui16_prev_reverse_ref_counter = ui16_reverse_ref_counter_snapshot;
    // A forward or invalid transition interrupts reverse pedalling.
    if (ui8_cadence_latest_idx != 4) {
        ui8_reverse_ref_cnt = 0;
        ui8_torque_offset_sample_cnt = 0;
        ui32_torque_offset_sample_sum = 0;
    } else if (ui16_reverse_ref_delta != 0) {
        // If more than one reference event was missed, restart the debounce.
        if (ui16_reverse_ref_delta > 1) {
            ui8_reverse_ref_cnt = 0;
            ui8_torque_offset_sample_cnt = 0;
            ui32_torque_offset_sample_sum = 0;
        }
        // Confirm reverse rotation.
        if (ui8_reverse_ref_cnt < TORQUE_OFFSET_REVERSE_DEBOUNCE) {
            ui8_reverse_ref_cnt++;
        }
        // Start collecting samples after reverse rotation is confirmed.
        if ((ui8_reverse_ref_cnt >= TORQUE_OFFSET_REVERSE_DEBOUNCE) && (ui8_torque_offset_sample_cnt < TORQUE_OFFSET_REVERSE_SAMPLES) &&
                !ui8_torque_offset_auto_ready) {
            ui32_torque_offset_sample_sum += ui16_adc_torque_filtered;
            ui8_torque_offset_sample_cnt++;
            // One complete set of 20 angular positions has been collected.
            if (ui8_torque_offset_sample_cnt >= TORQUE_OFFSET_REVERSE_SAMPLES) {
                ui16_adc_torque_offset_auto = (uint16_t)((ui32_torque_offset_sample_sum + TORQUE_OFFSET_REVERSE_SAMPLES / 2U) /
                        TORQUE_OFFSET_REVERSE_SAMPLES);
                ui8_torque_offset_auto_ready = 1;
                // restart from scratch: allows a new calibration if the flag is cleared later
                ui8_torque_offset_sample_cnt = 0;
                ui32_torque_offset_sample_sum = 0;
#define DEBUG_TORQUE_OFFSET_REVERSE (0)     // to debug reverse pedaling
                #if DEBUG_TORQUE_OFFSET_REVERSE == (1)
                    if (ui16_adc_torque_offset_auto < 255) {
                        ui8_mon_debug_in_foc = (uint8_t) ui16_adc_torque_offset_auto;
                    } else{
                        ui8_mon_debug_in_foc = 255;
                    }
                #endif                
                
            }
        }
    }

    if (ui8_new_valid_pas_event) {                 // save the curent value when a pas transition occured.
        ui16_torque_event_adc = ui16_adc_torque_filtered;
        ui8_torque_event_seq++;
    }
    //      4) get the voltage 
     //ui16_adc_voltage  = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , 4 ) & 0x0FFF) >> 2; // battery gr1 ch6 result 4
    // changed to take care of infineon VADC init (result in reg 6)
    ui16_adc_voltage = (XMC_VADC_GROUP_GetResult(vadc_0_group_1_HW , VADC_VDC_RESULT_REG ) & 0x0FFF) >> 2; // battery gr1 ch6 result 6

    //     6) get brake state-
    ui8_brake_state = XMC_GPIO_GetInput(IN_BRAKE_PORT, IN_BRAKE_PIN) == 0; // Low level means that brake is on
        
    /*  Has been commented for testing PLL; 
    // this code is not used anymore because lead angle is now calculated based on rpm and then automatically optimised based on ID, IE currents
    //     5) get lead angle 
    static uint32_t ui32_foc_angle_accum = 0; // use more bits for better accuracy in IIR
    // update foc_angle and adc_motor_phase_current
        // foc_angle is added to the position given by hall sensor + interpolation )
        
//            if (ui8_foc_flag) { // is set on 1 when rotor is at 150° so once per electric rotation
				//uint16_t ui16_adc_foc_angle_current = ((uint16_t)(ui8_adc_battery_current_filtered ) + (ui16_adc_motor_phase_current )) >> 1;
                // mstrens : added 128 for better rounding
                //ui8_foc_flag = ((ui16_adc_foc_angle_current * ui8_foc_angle_multiplicator) + 128) >> 8 ; // multiplier = 39 for 48V tsdz2, 
                // foc based on current
                //uint16_t ui8_foc = ((uint16_t) ui8_adc_battery_current_filtered * (uint16_t) ui8_foc_angle_multiplicator)  ; // multiplier = 39 for 48V tsdz2, 
                // foc based on velocity
                // ratio RPM to velocity is 4,474; so for 1000 rpm => velocity = 4474
                // with multiplicator = 64  ,  foc = 4474 * 64 / 256 => foc = about 1120 = about 4 ° in Q8_8
            uint32_t ui32_foc = ((ui32_hall_velocity_q8_8X1024 * (uint32_t) lead_angle_multiplicator )>>8) ; 
            // * 64 >> 8 = 64/256 
            
            // max = 23 *100 / 16 * 40 = 22
            if (ui32_foc > (25 * 256)) // limit in Q8_8
                ui32_foc = (25 * 256);
            // filtre iir convergent
            ui32_foc_angle_accum = ui32_foc_angle_accum - (ui32_foc_angle_accum >> 4) + (ui32_foc);
            ui16_g_foc_angle_q8_8 = (uint16_t)(ui32_foc_angle_accum >> 4);
        } else { // duty cycle = 0
            ui16_adc_motor_phase_current = 0;
            ui32_foc_angle_accum = 0; // reset accumulator (used for accuracy)
            ui16_g_foc_angle_q8_8 = 0;             
        }
    */
    static uint16_t tick_5ms = 5;
    tick_5ms--;
    if (tick_5ms == 0) {
        update_lead_angle(); // called at 200Hz
        tick_5ms = 5;
    }
    systick_security_checks(); // this must be before update_duty_cycle() because it can change the way duty cycle is calculated
    update_duty_cycle();    // apply ramp up/down on duty cycle   
    mon_update_1khz();           // update road monitor data managed at 1kHz
  
    debug_rpm = pll_get_rpm();
    debug_erps = pll_get_erps();
    
    
} // end systick_handler


// ---------------------------------------------------
// constant and formats for lead angle 
// ---------------------------------------------------
#define Q30_SCALE           (1UL << 30)
#define DEG_TO_Q8_8(x)      ((uint16_t)((x) * (65536.0f / 360.0f) + 0.5f))
#define HALL_VELOCITY_RATIO          (4.474f)      // ratio between RPM and hall velocity_q8_8x1024

#define LEAD_STEP_MIN_DEGREE  (0.01)       // finer steps near optimum (was 0.02)
#define LEAD_STEP_MAX_DEGREE  (0.08)       // reduced slew rate: 16°/s vs 70°/s (was 0.35)
#define MAX_LEAD_CORR_DEGREE  (10)          // correction range ±7° (was ±4°, originally ±10°); set to 0 for first debuging

#define LOW_SPEED_RPM        (200)       // below this speed, lead angle is set on 0
#define SPEED_FILTER_A_Q15   (30000)  // coeff IIR vitesse (α≈0.9)
#define SPEED_FILTER_B_Q15   (32768 - SPEED_FILTER_A_Q15)

#define IDABS_DEFAULT        (40)        // reduced from 100 to allow correction to converge closer to true optimum (~2° offset vs ~5°)
#define K_REL_Q15            (983)       // 0.03 * 32768 (3%) — reduced from 5% to allow tighter convergence under load
#define HYST_FACTOR_Q15      (29491)     // 0.9 en Q15

#define LEAD_ANGLE_Q8_8_PER_ADC_STEP (17) // = 750 / 45 = 17 : Test showed that for a speed of about 2500 RPM,
                 // lead angle should varies by about 3° = 750 q8_8 units for a delta of 45 ADC steps
                 //                           45 = between 10 and 55 ADC current 10 bits

// Id and Iq are summed on ID_IQ_COUNTER values in the PWM interrupt and divided here with a shift (a division in SysTick is avoided on purpose)
#define ID_IQ_LOG2 (6)   // 2^6 = 64 = ID_IQ_COUNTER
_Static_assert((1 << ID_IQ_LOG2) == ID_IQ_COUNTER, "ID_IQ_LOG2 must match ID_IQ_COUNTER: the average of Id and Iq would be wrong");

// Field weakening via lead angle extension (controlled by display FW toggle)
// All the field weakening (FW) logic is in update_field_weakening() below. ebike_app.c only gives the permission (ui8_field_weakening_enabled).
#define FW_LEAD_MAX_DEGREE      6      // max FW offset in degrees (safety only: the real limit is the Id limit below); 0 = FW disabled (to test the lead correction alone) ; 6 is a first value to test the FW. Can also be changed at run time with ui16_fw_lead_max_q8_8 (1092 = 6 degrees)
#define FW_LEAD_STEP_DEGREE     0.05   // ramp rate per 200Hz tick (10 deg/s) when the FW increases or decreases because of the duty
#define FW_LEAD_STEP_FAST_DEGREE 0.15  // ramp down rate per tick (30 deg/s) when the permission is lost (never in one step)
#define FW_ID_MAX_COUNTS        200    // max reactive current in FW (counts of 12 bits ADC, about 0.04 A each at the phase shunt, so about 8 A): to be tuned with ucProbe (ui16_fw_id_max_15b)
#define FW_ID_FILTER_SHIFT      3      // IIR on Id for this limit: tau = 5 ms x 2^3 = 40 ms
#define FW_ERPS_PER_VOLT        4.4f   // FW only above this speed (erps per volt of battery) so that a saturated duty at low speed (current or torque limit) does not start the FW
#define FW_RESUME_TICKS         20     // the lead correction restarts only 100 ms after the end of the FW (Id is still settling)
#define LEAD_TOTAL_MAX_DEGREE   35     // absolute max total lead angle

#define FW_LEAD_MAX_Q8_8    ((int32_t)((FW_LEAD_MAX_DEGREE * 65536L) / 360))
#define FW_LEAD_STEP_Q8_8   ((int32_t)(FW_LEAD_STEP_DEGREE * (65536.0f / 360.0f) + 0.5f))
#define FW_LEAD_STEP_FAST_Q8_8 ((int32_t)(FW_LEAD_STEP_FAST_DEGREE * (65536.0f / 360.0f) + 0.5f))
// Absolute duty threshold (hardware voltage limit), independent of the software ui8_pwm_duty_cycle_max
#define FW_DUTY_SAT        250 // duty units (0..255) // the duty is considered saturated when it above this max
#define FW_DUTY_SAT_Q8     ((uint16_t) (FW_DUTY_SAT << 8))

#define FW_DUTY_HYST 3   // neutral band (duty units) below the saturation threshold
// hall velocity (rpm x 4.474 = erps x 67.1) per ADC voltage step (87 mV), x 256
#define FW_VEL_PER_ADC_Q8   ((uint32_t)(FW_ERPS_PER_VOLT * (BATTERY_VOLTAGE_PER_10_BIT_ADC_STEP_X1000 / 1000.0f) * 15.0f * HALL_VELOCITY_RATIO * 256.0f + 0.5f))
#define LEAD_TOTAL_MAX_Q8_8 ((uint16_t)((LEAD_TOTAL_MAX_DEGREE * 65536L) / 360))

#define MAX_LEAD_CORR_Q8_8  ((uint16_t)((MAX_LEAD_CORR_DEGREE << 16)/360))  // apply on corection
#define LEAD_STEP_MIN_Q8_8  ((uint16_t)(LEAD_STEP_MIN_DEGREE * (65536.0f / 360.0f) + 0.5f)) // apply on total   
#define LEAD_STEP_MAX_Q8_8  ((uint16_t)(LEAD_STEP_MAX_DEGREE * (65536.0f / 360.0f) + 0.5f)) // apply on total

// ---------------------------------------------------
// Tables de base (utilisateur)
// ---------------------------------------------------
// Derived from: angle(RPM) = 0.464 × arctan(0.000297 × RPM)
// See lead_angle_curve.md for curve fitting details
const uint16_t speed_tab[] = {0,     500,  1000, 2000, 3000, 4000, 4700, 5500};
#define SPEED_TAB_SIZE (sizeof(speed_tab) / sizeof(speed_tab[0]))
                              // RPM:  0     500   1000  2000   3000   4000   4700   5500
const float lead_base_deg[] = {0.0f, 4.0f, 8.0f, 14.0f, 19.0f, 23.0f, 25.0f, 27.0f};

// ---------------------------------------------------
// Tables internes générées au premier passage
// ---------------------------------------------------
static uint16_t velocity_tab[SPEED_TAB_SIZE];
static uint16_t lead_base_q8_8[SPEED_TAB_SIZE];
static uint32_t inv_delta_velocity_q30[SPEED_TAB_SIZE - 1];
static uint32_t hall_low_speed_threshold = 0;
static uint8_t tables_initialized = 0;

// ---------------------------------------------------
// Variables dynamiques
// ---------------------------------------------------

static int32_t  i32_pll_velocity_filt_q8_8X1024 = 0;
static int16_t __attribute__((unused)) i16_adc_battery_current_for_lead_base = 0; // only used with LEAD_BASE_NEW = 0
// Deadband adaptatif
static int32_t last_deadband = 0;
uint16_t ui16_lead_base_rpm_q8_8 = 0;
uint16_t ui16_lead_base_current_q8_8 = 0;
uint16_t ui16_lead_base_total_q8_8 = 0; 
uint16_t ui16_lead_corr_q8_8 = 0;
static int32_t  lead_corr_q8_8 = 0;
static int32_t  fw_lead_offset_q8_8 = 0; // field weakening lead angle offset
static uint8_t  fw_freeze_ticks = 0;     // the lead correction stays frozen while the FW is active and for FW_RESUME_TICKS after
static int32_t  i32_id_fw_q4 = 0;        // filtered Id for the FW limit (15 bits units x 16)
volatile uint8_t ui8_fw_reset_request = 0; // set to 1 by motor.c (ISR 0, motor_just_starting): the FW state restarts from 0 (consumed in update_field_weakening)
volatile uint16_t ui16_fw_lead_max_q8_8   = FW_LEAD_MAX_Q8_8;      // max FW offset (units of 360/65536 degree)
volatile uint16_t ui16_fw_id_max_15b      = FW_ID_MAX_COUNTS * 8;  // max reactive current in FW (15 bits units = counts x 8)
volatile uint16_t ui16_fw_vel_per_adc_q8  = FW_VEL_PER_ADC_Q8;     // minimum speed for the FW, per ADC step of the battery voltage
uint16_t ui16_lead_total_q8_8 = 0;

// ---- test aids (change them with ucProbe) ----
// to restore after debug to 1 to enable lead automatic correction
volatile uint8_t ui8_lead_corr_enable = 1;          // 0 = automatic lead correction disabled (the correction is forced to 0)
volatile int16_t i16_lead_manual_offset_x10 = 0;    // manual lead offset in 0.1 degree, added to the total lead (to sweep the lead at steady speed); keep 0 in normal use

// ---------------------------------------------------
// New model of the lead base, fitted on measurements at 36 V and 48 V (no load and under load, chain in place):
//     lead_base = A0 * min(1, rpm / LEAD_A0_KNEE_RPM)  +  G * erps * Vbat  +  K * max(Iq - IQ0, 0)
//     A0 = 7.73 deg ; G = 0.00071 deg/(erps.V) ; K = 0.0296 deg per count of Iq ; IQ0 = 15 counts
// Fit: 32 points, 34 to 49 V, 74 to 266 erps, Iq up to 292 counts, residual standard deviation 0.34 deg.
// Not measured: below 74 erps (about 1100 rpm), so A0 is ramped from 0 at standstill (the former table gave 8 deg at 1000 rpm).
// The automatic correction (Id) removes the rest. Set LEAD_BASE_NEW to 0 to get back the former table (speed) + Idc term.
// Iq (counts) = Iq of 15 bits units / 8 = sf_iq_x10 / 10 ; Iq is a better variable than Idc (Idc = about 0.03 x duty x Iq).
// ---------------------------------------------------
#define LEAD_BASE_NEW            (1)
#define LEAD_A0_KNEE_RPM         (1000)
#define LEAD_A0_KNEE_VEL         ((uint32_t)(LEAD_A0_KNEE_RPM * HALL_VELOCITY_RATIO + 0.5f))  // hall velocity unit = rpm x 4.474
#define LEAD_IQ_FILTER_SHIFT     (4)   // IIR on Iq at each new measurement (about every 5 ms): tau = 5 ms x 2^shift = 80 ms (the noise on Iq is sigma = 28 counts)
#define LEAD_VBAT_FILTER_SHIFT   (4)   // IIR on the battery voltage at 200 Hz: tau = 80 ms
volatile uint16_t ui16_lead_a0_q8_8   = 1408;  // A0 = 7.73 deg x 65536 / 360
volatile uint16_t ui16_lead_g_q19     = 88;    // G : units (65536/360 deg) per (hall velocity x ADC step of 87 mV), x 2^19 ; 88 = 0.00071 x 0.087 / (4.474 x 15) x 182.044 x 2^19 (keep < 2000)
volatile uint16_t ui16_lead_kiq_q8    = 172;   // K : 0.0296 deg per count = 0.6732 units per unit of 15 bits, x 256
volatile uint16_t ui16_lead_iq0_15b   = 120;   // IQ0 = 15 counts x 8 (chain friction at no load)
static int32_t i32_iq_base_q4   = 0;           // filtered Iq (15 bits units x 16)
static int32_t i32_vbat_base_q4 = 0;           // filtered battery voltage (ADC steps x 16)

// ---------------------------------------------------
// Fonctions utilitaires
// ---------------------------------------------------
uint8_t debug_tab_index = 0; 
uint16_t debug_velocity_tab = 0;
uint16_t debug_lead_base_q8_8 = 0;

static void init_lead_tables(void)
{
    for (uint8_t i = 0; i < SPEED_TAB_SIZE; i++) {
        velocity_tab[i] = (uint16_t)(speed_tab[i] * HALL_VELOCITY_RATIO + 0.5f);
        lead_base_q8_8[i] = DEG_TO_Q8_8(lead_base_deg[i]);
    }

    for (uint8_t i = 0; i < SPEED_TAB_SIZE - 1; i++) {
        uint32_t delta = (uint32_t)(velocity_tab[i + 1] - velocity_tab[i]);
        if (delta == 0) delta = 1;
        inv_delta_velocity_q30[i] = Q30_SCALE / delta;
    }
    hall_low_speed_threshold = (uint32_t)(LOW_SPEED_RPM * HALL_VELOCITY_RATIO + 0.5f);

    tables_initialized = 1;
}

static uint16_t __attribute__((unused)) interpolate_lead_base_from_hall_velocity(uint16_t hall_vel)
{
    if (hall_vel <= velocity_tab[0])
        return lead_base_q8_8[0];
    if (hall_vel >= velocity_tab[SPEED_TAB_SIZE - 1])
        return lead_base_q8_8[SPEED_TAB_SIZE - 1];

    uint8_t idx = 0;
    while (hall_vel > velocity_tab[idx + 1])
        idx++;

    uint32_t delta_hall_vel = hall_vel - velocity_tab[idx];
    uint32_t t_q15 = (delta_hall_vel * inv_delta_velocity_q30[idx])>>15; // >>15 because number can be to big
    uint32_t delta_angle = (uint32_t)(lead_base_q8_8[idx + 1] - lead_base_q8_8[idx]);
    uint32_t interp = (uint32_t)lead_base_q8_8[idx] + ((t_q15 * delta_angle) >> 15); // >>15 is the remaining part of inv_...q30

    return (uint16_t)interp;
}


static inline int32_t clamp32(int32_t val, int32_t min, int32_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

static uint32_t sf_isqrt(uint32_t v)        // integer square root (no floating point)
{
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= res + bit) { v -= res + bit; res = (res >> 1) + bit; }
        else res >>= 1;
        bit >>= 2;
    }
    return res;
}

// atan(num/den) in 0.1 degree, num >= 0, den > 0; result 0..900 (error about 0.3 degree at worst)
static int32_t sf_atan_deg_x10(uint32_t num, uint32_t den)
{
    uint32_t x;
    int32_t invert = 0;
    if (num > den) { uint32_t t = num; num = den; den = t; invert = 1; }
    x = (num * 1024u) / den;                                    // 0..1024 = ratio in Q10
    uint32_t t = (x * (1024u - x)) >> 10;                       // x(1-x) in Q10
    uint32_t poly = 143565u + ((38912u * x) >> 10);             // (140.2 + 38 x) in Q10
    int32_t a = (int32_t) ((450u * x) >> 10) + (int32_t) ((t * poly) >> 20);   // 45 x + x(1-x)(14.02 + 3.8 x) in degree x 10
    return invert ? (900 - a) : a;
}


// ---------------------------------------------------
// Slow filters and derived values for ucProbe (tests, procedure steps 3 to 7)
// Computed at 200 Hz in update_lead_angle() (never in an ADC/PWM interrupt).
// All values are integers; the suffix gives the unit: x10 = 0.1 unit, x100 = 0.01 unit, x1000 = 0.001 unit.
// "counts" = ADC 12 bits counts. Set DEBUG_SLOW_FILTERS to 0 to remove all this in normal use.
// Group of variables in ucProbe: all names start with sf_
// ---------------------------------------------------

#define DEBUG_SLOW_FILTERS (0)
#if (DEBUG_SLOW_FILTERS == (1))

extern volatile uint32_t ui32_Imag2_filt;                       // motor.c
extern volatile int32_t debug_id;                               // motor.c (Id averaged on 64 values, 15 bits units)
extern volatile int32_t debug_iq;                               // motor.c
extern volatile int32_t debug_id_var_q7;                        // motor.c (variance of raw Id x 128, counts^2)
extern volatile int32_t debug_iq_var_q7;                        // motor.c
extern volatile int32_t debug_Iuvw;                             // motor.c (Iu+Iv+Iw, 15 bits units)
extern uint32_t ui32_adc_battery_current_15b;                   // motor.c (Idc, 15 bits units: 1 unit = 0.005 A)


// ---- settings (change them with ucProbe) ----
volatile uint8_t  sf_filter_shift = 10;      // IIR time constant = 5 ms * 2^shift (7 -> 0.64 s, 8 -> 1.3 s, 10 -> 5 s); allowed 1..10; settling time = about 3 time constants
volatile uint8_t  sf_reset = 0;             // write 1 to restart the filters from the present values (e.g. just after a change of lead offset, cordic offset, duty...)
volatile int16_t  sf_idc_offset_15b = 0;    // Idc zero offset subtracted before filtering (15 bits units, 1 unit = 0.005 A); 0 = none

// ---- filtered currents (Park frame) ----
volatile int32_t sf_id_x10 = 0;             // filtered Id (counts x10); Id < 0 = lead too large (field weakening side), Id > 0 = lead too small
volatile int32_t sf_iq_x10 = 0;             // filtered Iq (counts x10)
volatile int32_t sf_imean_x10 = 0;          // sqrt(Id_f² + Iq_f²) = amplitude of the fundamental current (counts x10); free of the noise and of the ripple (it averages to 0)
volatile int32_t sf_imag_x10 = 0;           // sqrt(filtered |I|²) (counts x10); includes the 5.4 kHz tone and the ripple
volatile int32_t sf_imag_over_imean_x100 = 0; // sf_imag / sf_imean x 100 : 100 = no noise or ripple; grows with the noise/ripple
volatile int32_t sf_id_over_iq_x1000 = 0;   // Id_f / Iq_f x 1000 (0 when Iq_f < 2 counts)
volatile int32_t sf_psi_x10 = 0;            // angle of the current vector ahead of the q axis = atan(-Id_f/Iq_f) in 0.1 degree (>0 when Id < 0); 0 when Iq_f < 2 counts
// ---- battery side ----
volatile int32_t sf_idc_x100 = 0;           // filtered Idc in 0.01 A (after the offset)
volatile int32_t sf_duty_x1000 = 0;         // D = duty / 256 x 1000 (duty 100% = 256)
volatile int32_t sf_lead_x10 = 0;           // total lead angle in 0.1 degree (includes the manual offset)
volatile int32_t sf_phi_x10 = 0;            // sf_lead - sf_psi in 0.1 degree: indicative angle between voltage and current (assumes that the Park angle and the PWM angle have the same reference)
// ---- ratio counts / ampere of the phase current (step 4); 0 when Idc < SF_IDC_MIN_X100 ----
volatile int32_t sf_r_x10 = 0;              // r = Imean x 0.75 x m / Idc with m = 1.1 x D (counts per A x 10), no correction
volatile int32_t sf_r_cos_x10 = 0;          // same x cos(lead)
volatile int32_t sf_r_dt_x10 = 0;           // same x cos(lead) and with m reduced by the dead time (matters at low duty)
// ---- noise indicators to compare settings at the same speed and load (exclude rank, cordic offset, park compensation) ----
volatile int32_t sf_id_sigma_x10 = 0;       // filtered standard deviation of raw Id (counts x10)
volatile int32_t sf_iq_sigma_x10 = 0;       // same for Iq
volatile int32_t sf_phase_sum_rms_x10 = 0;  // rms of Iu+Iv+Iw (counts x10)

volatile uint8_t sf_hold = 0;               // write 1 to freeze all sf_* together (coherent reading in ucProbe), 0 to resume
volatile int32_t sf_lead_base_x10 = 0;      // lead from the table (speed + current) in 0.1 degree
volatile int32_t sf_lead_corr_x10 = 0;      // automatic lead correction in 0.1 degree (signed)
volatile int32_t sf_erps_x10 = 0;           // filtered erps x 10
volatile int32_t sf_psi_inst_min_x10 = 0;   // min of the instantaneous psi (64-sample average, not filtered) since sf_reset, 0.1 degree
volatile int32_t sf_psi_inst_max_x10 = 0;   // max of the same
volatile int32_t sf_lead_inst_min_x10 = 0;  // min of the total lead (instantaneous, 0.1 degree) since sf_reset: shows the hunting of the regulator
volatile int32_t sf_lead_inst_max_x10 = 0;
volatile int32_t sf_lead_corr_min_x10 = 0;  // min of the automatic lead correction (instantaneous, 0.1 degree) since sf_reset
volatile int32_t sf_lead_corr_max_x10 = 0;  // max of the same: +-70 = saturated at MAX_LEAD_CORR_DEGREE = 7

volatile int32_t sf_phase_sum_mean_x10;   // moyenne signée de Iu+Iv+Iw, en unités ADC x 10

volatile int32_t sf_iu_sigma_x10, sf_iv_sigma_x10, sf_iw_sigma_x10;   // écart-type par phase, comptes x 10
volatile int32_t sf_iu_mean_x10,  sf_iv_mean_x10,  sf_iw_mean_x10;    // moyenne par phase, comptes x 10


#define SF_MIN_IQ_X10        20             // below 2 counts of Iq the angle and the ratio Id/Iq are not computed
#define SF_IDC_MIN_X100      30             // below 0.3 A the ratio counts/A is not computed
#define SF_M_PER_D_X1000     1100           // fundamental of the PWM table (923.8) / 840 = 1.0998 : m = 1.1 x D (m = peak phase voltage / (Vdc/2))
#define SF_DEADTIME_TICKS    120            // dead time in ticks of 15.6 ns (cycfg_peripherals.c)
// loss of m due to the dead time: (4/pi) x 2 x dead_time / PWM_period = 8/pi x 120 / 3360 = 0.091 (x1000 = 91); 2546 = 8000/pi
#define SF_DEADTIME_LOSS_X1000 ((int32_t)((2546L * SF_DEADTIME_TICKS + PWM_COUNTER_MAX) / (2L * PWM_COUNTER_MAX)))

// cos(angle) x 1000 for 0, 5, 10, ... 45 degrees
static const uint16_t sf_cos_x1000[10] = {1000, 996, 985, 966, 940, 906, 866, 819, 766, 707};

static int32_t sf_sigma_x10(int32_t acc2_q4, int32_t acc1_q4)
{
    int32_t var_q4 = acc2_q4 - ((acc1_q4 * acc1_q4) >> 4);   // comptes² x 16
    if (var_q4 < 0) var_q4 = 0;
    return (int32_t) sf_isqrt(((uint32_t) var_q4 * 25u) >> 2);
}

static void update_slow_filters(void)
{
    if (sf_hold != 0) return;                                  // frozen: all sf_* keep the values of the last call

    static uint8_t initialized = 0;
    static int32_t acc_id_q8 = 0, acc_iq_q8 = 0;               // 15 bits units x 256
    static int32_t acc_imag2_q4 = 0;                           // counts² x 16
    static int32_t acc_idc_q8 = 0;                             // 15 bits units x 256
    static int32_t acc_idvar = 0, acc_iqvar = 0;               // counts² x 128
    static int32_t acc_sum2_q4 = 0;                            // counts² x 16
    static int32_t acc_u_q4 = 0, acc_v_q4 = 0, acc_w_q4 = 0;           // comptes x 16
    static int32_t acc_u2_q4 = 0, acc_v2_q4 = 0, acc_w2_q4 = 0;        // comptes² x 16

    static int32_t acc_sum_q4 = 0;                             // counts x 16 (somme signée)

    static int32_t acc_erps_q8 = 0;                            // erps x 256

    // ---- inputs (each one is read once) ----
    int32_t i32_id15 = debug_id;
    int32_t i32_iq15 = debug_iq;
    uint32_t ui32_imag2 = ui32_Imag2_filt;
    if (ui32_imag2 > 0x00FFFFFFu) ui32_imag2 = 0x00FFFFFFu;    // avoid overflows after x 16
    int32_t i32_imag2 = (int32_t) ui32_imag2;
    int32_t i32_idc15 = (int32_t) ui32_adc_battery_current_15b - (int32_t) sf_idc_offset_15b;
    if (i32_idc15 < 0) i32_idc15 = 0;
    int32_t i32_idvar = debug_id_var_q7;
    int32_t i32_iqvar = debug_iq_var_q7;
    if (i32_idvar < 0) i32_idvar = 0;
    if (i32_iqvar < 0) i32_iqvar = 0;
    int32_t i32_sum = debug_Iuvw / 8;                          // counts
    int32_t i32_sum2 = i32_sum * i32_sum;
    int32_t i32_u = debug_Iu / 8, i32_v = debug_Iv / 8, i32_w = debug_Iw / 8;   // comptes

    uint32_t ui32_duty16 = ui16_g_duty_cycle;                  // Q8.8, 100% = 65536
    uint32_t ui32_lead16 = ui16_lead_total_q8_8;               // 360 degrees = 65536

    uint8_t ui8_sh = sf_filter_shift;
    if (ui8_sh < 1) ui8_sh = 1;
    if (ui8_sh > 10) ui8_sh = 10;
    int32_t i32_rnd = (int32_t) 1 << (ui8_sh - 1);             // rounding to nearest (removes the downward bias of >> )
    int32_t i32_erps = (int32_t) debug_erps;
    
    // ---- IIR filters ----
    if ((initialized == 0) || (sf_reset != 0)) {               // start from the present values
        acc_id_q8 = i32_id15 * 256;
        acc_iq_q8 = i32_iq15 * 256;
        acc_imag2_q4 = i32_imag2 * 16;
        acc_idc_q8 = i32_idc15 * 256;
        acc_idvar = i32_idvar;
        acc_iqvar = i32_iqvar;
        acc_sum2_q4 = i32_sum2 * 16;
        acc_u_q4 = i32_u * 16;  acc_v_q4 = i32_v * 16;  acc_w_q4 = i32_w * 16;
        acc_u2_q4 = i32_u * i32_u * 16;  acc_v2_q4 = i32_v * i32_v * 16;  acc_w2_q4 = i32_w * i32_w * 16;

        acc_sum_q4 = i32_sum * 16;

        acc_erps_q8 = i32_erps * 256;
        sf_psi_inst_min_x10 = 9999;                            // show 9999 / -9999 until the first sample
        sf_psi_inst_max_x10 = -9999;
        sf_lead_inst_min_x10 = 9999;
        sf_lead_inst_max_x10 = -9999;
        sf_lead_corr_min_x10 = 9999;
        sf_lead_corr_max_x10 = -9999;
                
        initialized = 1;
        sf_reset = 0;
    } else {
        acc_id_q8 += (((i32_id15 * 256) - acc_id_q8) + i32_rnd) >> ui8_sh;
        acc_iq_q8 += (((i32_iq15 * 256) - acc_iq_q8) + i32_rnd) >> ui8_sh;
        acc_imag2_q4 += (((i32_imag2 * 16) - acc_imag2_q4) + i32_rnd) >> ui8_sh;
        acc_idc_q8 += (((i32_idc15 * 256) - acc_idc_q8) + i32_rnd) >> ui8_sh;
        acc_idvar += ((i32_idvar - acc_idvar) + i32_rnd) >> ui8_sh;
        acc_iqvar += ((i32_iqvar - acc_iqvar) + i32_rnd) >> ui8_sh;
        acc_sum2_q4 += (((i32_sum2 * 16) - acc_sum2_q4) + i32_rnd) >> ui8_sh;
        acc_u_q4 += (((i32_u * 16) - acc_u_q4) + i32_rnd) >> ui8_sh;
        acc_v_q4 += (((i32_v * 16) - acc_v_q4) + i32_rnd) >> ui8_sh;
        acc_w_q4 += (((i32_w * 16) - acc_w_q4) + i32_rnd) >> ui8_sh;
        acc_u2_q4 += (((i32_u * i32_u * 16) - acc_u2_q4) + i32_rnd) >> ui8_sh;
        acc_v2_q4 += (((i32_v * i32_v * 16) - acc_v2_q4) + i32_rnd) >> ui8_sh;
        acc_w2_q4 += (((i32_w * i32_w * 16) - acc_w2_q4) + i32_rnd) >> ui8_sh;

        acc_sum_q4 += (((i32_sum * 16) - acc_sum_q4) + i32_rnd) >> ui8_sh;

        acc_erps_q8 += (((i32_erps * 256) - acc_erps_q8) + i32_rnd) >> ui8_sh;
    }

    // ---- filtered currents ----
    sf_id_x10 = (acc_id_q8 * 5) >> 10;                         // 15 bits -> counts x 10 : x 10 / 8 / 256
    sf_iq_x10 = (acc_iq_q8 * 5) >> 10;
    int32_t i32_id = sf_id_x10;
    int32_t i32_iq = sf_iq_x10;
    uint32_t ui32_imean = sf_isqrt((uint32_t) (i32_id * i32_id) + (uint32_t) (i32_iq * i32_iq));
    sf_imean_x10 = (int32_t) ui32_imean;
    sf_imag_x10 = (int32_t) sf_isqrt(((uint32_t) (acc_imag2_q4 >> 4)) * 100u);
    sf_imag_over_imean_x100 = (ui32_imean > 0) ? (int32_t) (((uint32_t) sf_imag_x10 * 100u) / ui32_imean) : 0;

    if (i32_iq >= SF_MIN_IQ_X10) {
        uint32_t ui32_abs_id = (uint32_t) ((i32_id < 0) ? -i32_id : i32_id);
        int32_t i32_psi = sf_atan_deg_x10(ui32_abs_id, (uint32_t) i32_iq);
        sf_id_over_iq_x1000 = (i32_id * 1000) / i32_iq;
        sf_psi_x10 = (i32_id > 0) ? -i32_psi : i32_psi;        // > 0 when Id < 0
    } else {
        sf_id_over_iq_x1000 = 0;
        sf_psi_x10 = 0;
    }

    // ---- battery side ----
    sf_idc_x100 = acc_idc_q8 >> 9;                             // 15 bits units (0.005 A) x 256 -> 0.01 A
    sf_duty_x1000 = (int32_t) ((ui32_duty16 * 1000u) >> 16);
    int32_t i32_m_x1000 = (int32_t) ((ui32_duty16 * (uint32_t) SF_M_PER_D_X1000) >> 16);
    sf_lead_x10 = (int32_t) ((ui32_lead16 * 225u) >> 12);      // x 3600 / 65536
    if (sf_lead_x10 < sf_lead_inst_min_x10) sf_lead_inst_min_x10 = sf_lead_x10;
    if (sf_lead_x10 > sf_lead_inst_max_x10) sf_lead_inst_max_x10 = sf_lead_x10;
    if (sf_lead_corr_x10 < sf_lead_corr_min_x10) sf_lead_corr_min_x10 = sf_lead_corr_x10;
    if (sf_lead_corr_x10 > sf_lead_corr_max_x10) sf_lead_corr_max_x10 = sf_lead_corr_x10;
    sf_phi_x10 = sf_lead_x10 - sf_psi_x10;

    // cos(lead), linear interpolation in the table (0..45 degrees)
    int32_t i32_lead_x10 = sf_lead_x10;
    if (i32_lead_x10 < 0) i32_lead_x10 = 0;
    if (i32_lead_x10 > 449) i32_lead_x10 = 449;
    int32_t i32_idx = i32_lead_x10 / 50;
    int32_t i32_frac = i32_lead_x10 % 50;
    int32_t i32_cos_x1000 = (int32_t) sf_cos_x1000[i32_idx]
        + (((int32_t) sf_cos_x1000[i32_idx + 1] - (int32_t) sf_cos_x1000[i32_idx]) * i32_frac) / 50;

    // ---- ratio counts / A : r = Imean x 0.75 x m / Idc  (Idc = 0.75 x m x I x cos(phi) for a sinusoidal drive, no loss) ----
    uint32_t ui32_idc = (uint32_t) sf_idc_x100;
    if ((ui32_idc >= SF_IDC_MIN_X100) && (ui32_imean > 0)) {
        // r x 10 = imean_x10 x m_x1000 x 3 / (40 x idc_x100)
        uint32_t ui32_r = (ui32_imean * (uint32_t) i32_m_x1000 * 3u + 20u * ui32_idc) / (40u * ui32_idc);
        sf_r_x10 = (int32_t) ui32_r;
        sf_r_cos_x10 = (int32_t) ((ui32_r * (uint32_t) i32_cos_x1000 + 500u) / 1000u);
        int32_t i32_m_dt_x1000 = i32_m_x1000 - SF_DEADTIME_LOSS_X1000;
        if (i32_m_dt_x1000 > 0) {
            uint32_t ui32_r_dt = (ui32_imean * (uint32_t) i32_m_dt_x1000 * 3u + 20u * ui32_idc) / (40u * ui32_idc);
            sf_r_dt_x10 = (int32_t) ((ui32_r_dt * (uint32_t) i32_cos_x1000 + 500u) / 1000u);
        } else {
            sf_r_dt_x10 = 0;
        }
    } else {
        sf_r_x10 = 0;
        sf_r_cos_x10 = 0;
        sf_r_dt_x10 = 0;
    }

    // ---- noise indicators ----
    sf_id_sigma_x10 = (int32_t) sf_isqrt(((uint32_t) (acc_idvar >> 7)) * 100u);
    sf_iq_sigma_x10 = (int32_t) sf_isqrt(((uint32_t) (acc_iqvar >> 7)) * 100u);
    sf_phase_sum_rms_x10 = (int32_t) sf_isqrt(((uint32_t) (acc_sum2_q4 >> 4)) * 100u);
    sf_iu_sigma_x10 = sf_sigma_x10(acc_u2_q4, acc_u_q4);
    sf_iv_sigma_x10 = sf_sigma_x10(acc_v2_q4, acc_v_q4);
    sf_iw_sigma_x10 = sf_sigma_x10(acc_w2_q4, acc_w_q4);
    sf_iu_mean_x10 = (acc_u_q4 * 10) >> 4;
    sf_iv_mean_x10 = (acc_v_q4 * 10) >> 4;
    sf_iw_mean_x10 = (acc_w_q4 * 10) >> 4;
    sf_phase_sum_mean_x10 = (acc_sum_q4 * 10) >> 4;
    sf_lead_base_x10 = (int32_t) (((uint32_t) ui16_lead_base_total_q8_8 * 225u) >> 12);
    sf_lead_corr_x10 = (lead_corr_q8_8 * 225) >> 12;           // signed (arithmetic shift)
    sf_erps_x10 = (acc_erps_q8 * 10) >> 8;

    // ---- instantaneous psi (64-sample average, same scale as the filtered values) : real amplitude of the lead regulator oscillation ----
    int32_t i32_id_i = (i32_id15 * 5) >> 2;                    // 15 bits -> counts x10
    int32_t i32_iq_i = (i32_iq15 * 5) >> 2;
    if (i32_iq_i >= SF_MIN_IQ_X10) {
        uint32_t ui32_abs_id_i = (uint32_t) ((i32_id_i < 0) ? -i32_id_i : i32_id_i);
        int32_t i32_psi_i = sf_atan_deg_x10(ui32_abs_id_i, (uint32_t) i32_iq_i);
        if (i32_id_i > 0) i32_psi_i = -i32_psi_i;              // > 0 when Id < 0
        if (i32_psi_i < sf_psi_inst_min_x10) sf_psi_inst_min_x10 = i32_psi_i;
        if (i32_psi_i > sf_psi_inst_max_x10) sf_psi_inst_max_x10 = i32_psi_i;
    }
}
#endif // DEBUG_SLOW_FILTERS

static bool fault_current_rms = false;
static bool fault_Idc_slow = false;
// phase current regulation: square of the peak amplitude (ADC counts², as ui32_Imag2_reg); can be lowered in uc_probe for testing
volatile uint32_t ui32_imag2_regul_max = CURRENT_REG2;
extern volatile int32_t debug_id, debug_iq;

// ---------------- road monitor: values sent to the display (see current_protection.h) ----------------
// min/max are reset when the light state changes (ui8_mon_reset_request set by ebike_app.c) and during the first PROTECTION_START_DELAY_MS.
// Who updates what (to keep the 1 kHz part as short as possible):
//  - ISR1 (19 kHz)        : ui32_Imag2_max and ui32_mon_idc_max_15b (motor.c)
//  - systick 1 kHz        : the values that are updated or compared at 1 kHz (Imag2_reg, Imag2_filt, filtered battery current, duty)
//  - update_lead_angle 200 Hz : only what is computed at 200 Hz (lead angles, psi)
//  - systick_security_checks  : the 2 soft flags (only when the protection is active)
//  - get_monitor_value_for_motor_current())  : the other flags are derived from the maxima and from the fatal flags (nothing to do in systick)
// Angles are kept in the internal units: lead = 360/65536 degree; psi = 0.1 degree.
 
#define MON_PSI_IQ_MIN_15B  400          // psi is recorded only above about 2 A of Iq (50 counts x 8)
#define MON_NONE            9999          // "no sample yet" (above any possible min and max)
#define MON_FLAG_SOFT_PHASE 8            // bit 3 (set in systick_security_checks)
#define MON_FLAG_SOFT_BATT  16            // bit 4 (set in systick_security_checks)
// the percentages refer to the FULL nominal values (40 A phase, 21 A battery), not scaled by CPROT_TEST_SCALE_PERCENT
extern volatile uint32_t ui32_Imag2_filt, ui32_Imag2_reg, ui32_Imag2_max, ui32_mon_idc_max_15b; // motor.c
volatile uint8_t ui8_mon_reset_request = 0;
static uint32_t mon_imag2_reg_max, mon_imag2_filt_max;
static uint8_t  mon_idc_filt_max, mon_flags;
static uint16_t mon_duty_max;

static int32_t  mon_lead_base_max, mon_lead_total_max, mon_fw_max;                 // lead units (360/65536 degree)
static int32_t  mon_corr_min = MON_NONE, mon_corr_max = -MON_NONE;                 // lead units
static int32_t  mon_psi_min_x10 = MON_NONE, mon_psi_max_x10 = -MON_NONE;           // 0.1 degree

static void mon_reset(void)
{
    ui8_mon_reset_request = 0;
    ui32_Imag2_max = 0; ui32_mon_idc_max_15b = 0;         // written by ISR1 too: a single store, the worst case is one old peak kept (harmless)
    mon_imag2_reg_max = 0; mon_imag2_filt_max = 0;
    mon_idc_filt_max = 0; mon_duty_max = 0; mon_flags = 0;
    mon_lead_base_max = 0; mon_lead_total_max = 0; mon_fw_max = 0;
    mon_corr_min = MON_NONE; mon_corr_max = -MON_NONE;
    mon_psi_min_x10 = MON_NONE; mon_psi_max_x10 = -MON_NONE;
}

// called at 200 Hz by update_lead_angle() when a new Id/Iq measurement is available
static void mon_psi(int32_t i32_id15, int32_t i32_iq15)
{ 
    if (i32_iq15 < MON_PSI_IQ_MIN_15B) return;
    int32_t psi = sf_atan_deg_x10((uint32_t) abs(i32_id15), (uint32_t) i32_iq15);
    if (i32_id15 > 0) psi = -psi;                      // > 0 when Id < 0
    if (psi < mon_psi_min_x10) mon_psi_min_x10 = psi;
    if (psi > mon_psi_max_x10) mon_psi_max_x10 = psi;
}


// called at 200 Hz by update_lead_angle() (lead angles); ui8_speed_ok = 1 when the lead correction is allowed (speed above the threshold)
static void mon_update_200hz(uint8_t ui8_speed_ok)
{
    if ((int32_t) ui16_lead_base_total_q8_8 > mon_lead_base_max) mon_lead_base_max = ui16_lead_base_total_q8_8;
    if ((int32_t) ui16_lead_total_q8_8 > mon_lead_total_max) mon_lead_total_max = ui16_lead_total_q8_8;
    if (fw_lead_offset_q8_8 > mon_fw_max) mon_fw_max = fw_lead_offset_q8_8;
    if (ui8_speed_ok) {                                     // below the threshold the correction is forced to 0: not a measurement
        if (lead_corr_q8_8 < mon_corr_min) mon_corr_min = lead_corr_q8_8;
        if (lead_corr_q8_8 > mon_corr_max) mon_corr_max = lead_corr_q8_8;
    }
}
 
// +++++++++++  code to provide the fields to monitor  +++++++++++++++++++++
// Seuil précalculé pour le flag bit 1 (21.0 A / 0.16 A = 131.25 -> 131)
#define MON_IDC_NOMINAL_STEPS ((100u * CPROT_HW_BATT_CURRENT_MAX_FULL_X10) / 160u)

// update the min and max data that are managed at 1 kz; others are managed in ISR1 (19kHz) or in update_lead_angle() at 200Hz
// the reset also clears 2 variables written by ISR1 (single 32-bit stores): the worst case is that one old peak survives the reset (harmless)
static void mon_update_1khz(void)   // 1 kHz - Optimisé Cortex-M0
{
    if ((ui8_mon_reset_request != 0) || (ui32_ms_counter <= PROTECTION_START_DELAY_MS)) {
        mon_reset();
        return;
    }

    uint8_t ui8_idc = ui8_adc_battery_current_filtered;
    uint32_t u32_reg = ui32_Imag2_reg;
    uint32_t u32_filt = ui32_Imag2_filt;
    uint16_t u16_duty = ui16_g_duty_cycle;

    if (u32_reg > mon_imag2_reg_max)   mon_imag2_reg_max = u32_reg;
    if (u32_filt > mon_imag2_filt_max) mon_imag2_filt_max = u32_filt;
    if (ui8_idc > mon_idc_filt_max)    mon_idc_filt_max = ui8_idc;
    if (u16_duty > mon_duty_max)       mon_duty_max = u16_duty;
}


static int32_t mon_abs_max(int32_t mn, int32_t mx) { return (-mn > mx) ? -mn : mx; }

// Q8.8 (65536 = 360°) -> 0.1 degree rounded to nearest (3600 / 65536 = 225 / 4096)
static int32_t mon_q8_8_to_deg_x10(int32_t val_q8_8) {
    return (val_q8_8 * 225 + ((val_q8_8 >= 0) ? 2048 : -2048)) / 4096;
}

#define MON_X_OUT_OF_RANGE  0xFFFFu

// Note (1): positive angles 0.0..50.0 deg -> X = degree * 10 (0..500), else MON_X_OUT_OF_RANGE
static uint16_t mon_x_pos_angle(int32_t deg_x10) {
    if ((deg_x10 < 0) || (deg_x10 > 500)) return MON_X_OUT_OF_RANGE;
    return (uint16_t)deg_x10;
}

// Note (2): signed angles -9.9..+9.9 deg -> X = deg*10 (0..99) or 100+abs(deg*10) (101..199), else MON_X_OUT_OF_RANGE
static uint16_t mon_x_signed_angle(int32_t deg_x10) {
    if ((deg_x10 >= 100) || (deg_x10 <= -100)) return MON_X_OUT_OF_RANGE;
    if (deg_x10 >= 0) return (uint16_t)deg_x10;
    return (uint16_t)(100 - deg_x10);
}

// Field 1 (FOC) shows integer degrees: a negative angle that rounds to 0 (-0.1..-0.4) is sent as 0.
// Otherwise -0.1/-0.2 would be shown as 9 (X = 101/102), like +9.x. From -0.5 on, X >= 105 is always shown as 11 or more.
static uint16_t mon_x_signed_angle_f1(int32_t deg_x10) {
    if ((deg_x10 < 0) && (deg_x10 > -5)) deg_x10 = 0;
    return mon_x_signed_angle(deg_x10);
}

// CPROT_PHASE_NOMINAL_FULL_COUNTS (1000 counts = 40 A) is defined in current_protection.h
// Note (3): percentages (saturated at 510 % so X/2 <= 255) 
// Facteur multiplicatif précalculé en Q16 pour convertir i_counts en % (x 100 * 65536 / counts_nom)
#define MON_PHASE_PCT_MUL_Q16             ((100UL * 65536UL + (CPROT_PHASE_NOMINAL_FULL_COUNTS / 2UL)) / CPROT_PHASE_NOMINAL_FULL_COUNTS)

// Facteur multiplicatif précalculé en Q16 pour convertir idc_15b en % (x 5 * 65536 / batt_max_x10)
#define MON_IDC_PCT_MUL_Q16               ((5UL * 65536UL + (CPROT_HW_BATT_CURRENT_MAX_FULL_X10 / 2UL)) / CPROT_HW_BATT_CURRENT_MAX_FULL_X10)

// % courant phase arrondi au plus proche (1 seule multiplication + shift)
static uint16_t mon_x_phase_pct(uint32_t imag2) {
    uint32_t i_counts = sf_isqrt(imag2);
    uint32_t pct = (i_counts * MON_PHASE_PCT_MUL_Q16 + 32768u) >> 16;
    return (pct > 510u) ? 510u : (uint16_t)pct;
}

// % courant batterie arrondi au plus proche (1 seule multiplication + shift)
static uint16_t mon_x_idc_pct(uint32_t idc15) {
    uint32_t pct = (idc15 * MON_IDC_PCT_MUL_Q16 + 32768u) >> 16;
    return (pct > 510u) ? 510u : (uint16_t)pct;
}

// Note (4): Error flags (bits 1..6)
static uint8_t mon_get_error_flags(void) {
    uint8_t f = mon_flags;                                                                  // bits 3 & 4 (8 & 16)
    if (mon_imag2_reg_max > ui32_imag2_regul_max) f |= 2;                                   // bit 1: regulation phase
    if (mon_idc_filt_max > MON_IDC_NOMINAL_STEPS) f |= 4;                                   // bit 2: filtered batt > 21 A
    if (fault_idc_fast || fault_comparator
            || (ui8_current_protection_code == CPROT_FATAL_BATT_OVERCURRENT)) f |= 32;      // bit 5: fatal battery
    if (fault_phase_current_peak) f |= 64;                                                  // bit 6: fatal phase
    return f;
}

// current latched with the error code, in % of the nominal (phase or battery according to the code)
static uint16_t mon_x_error_current(void) {
    switch (ui8_current_protection_code) {
        case CPROT_FATAL_PHASE_PEAK:
        case CPROT_FATAL_PHASE_CRITICAL:
        case CPROT_SOFT_PHASE_RMS:       return mon_x_phase_pct(ui32_error_current_raw);
        case CPROT_FATAL_BATT_OVERCURRENT:
        case CPROT_FATAL_IDC_FAST:
        case CPROT_SOFT_IDC_SLOW:        return mon_x_idc_pct(ui32_error_current_raw);
        default:                         return MON_X_OUT_OF_RANGE;   // no code, or comparator (no measurement)
    }
}

// Helper for (X * 10 + 9) / 14 saturated to 182 (182 * 14 / 10 = 254 is the largest value the display can show in a byte)
static uint8_t mon_scale_10_14(uint16_t x) {
    uint32_t v = ((uint32_t)x * 10u + 9u) / 14u;
    return (v > 182u) ? 182u : (uint8_t)v;
}

// Field 1 -> buffer[18] ("FOC" on 860C, selected via torque angle adj)
uint8_t get_monitor_value_for_foc(uint8_t id) {
    uint8_t no_corr = (mon_corr_max == -MON_NONE);
    uint8_t no_psi  = (mon_psi_max_x10 == -MON_NONE);
    uint16_t x;

    switch (id) {
        // Note (1): (X + 9) / 14, or 182 if out of range
        case MON_LEAD_BASE:         x = mon_x_pos_angle(mon_q8_8_to_deg_x10((int32_t)ui16_lead_base_total_q8_8)); break;
        case MON_LEAD_FW:           x = mon_x_pos_angle(mon_q8_8_to_deg_x10(fw_lead_offset_q8_8)); break;
        case MON_LEAD_TOTAL:        x = mon_x_pos_angle(mon_q8_8_to_deg_x10((int32_t)ui16_lead_total_q8_8)); break;
        case MON_LEAD_BASE_MAX:     x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_lead_base_max)); break;
        case MON_LEAD_FW_MAX:       x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_fw_max)); break;
        case MON_LEAD_TOTAL_MAX:    x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_lead_total_max)); break;

        // Note (2): (X + 9) / 14, or 182 if out of range / no sample
        case MON_LEAD_CORR:         x = mon_x_signed_angle_f1(mon_q8_8_to_deg_x10(lead_corr_q8_8)); break;
        case MON_LEAD_CORR_MIN:     x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_signed_angle_f1(mon_q8_8_to_deg_x10(mon_corr_min)); break;
        case MON_LEAD_CORR_MAX:     x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_signed_angle_f1(mon_q8_8_to_deg_x10(mon_corr_max)); break;
        case MON_LEAD_CORR_ABS_MAX: x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_abs_max(mon_corr_min, mon_corr_max))); break;
        case MON_PSI_MIN:           x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_signed_angle_f1(mon_psi_min_x10); break;
        case MON_PSI_MAX:           x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_signed_angle_f1(mon_psi_max_x10); break;
        case MON_PSI_ABS_MAX:       x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_pos_angle(mon_abs_max(mon_psi_min_x10, mon_psi_max_x10)); break;

        // Note (3): (X * 10 + 9) / 14
        case MON_DUTY_MAX:          return mon_scale_10_14((uint16_t)(((uint32_t)mon_duty_max * 100u + 32768u) >> 16));
        case MON_IMAG2_MAX:         return mon_scale_10_14(mon_x_phase_pct(ui32_Imag2_max));
        case MON_IMAG2_REG_MAX:     return mon_scale_10_14(mon_x_phase_pct(mon_imag2_reg_max));
        case MON_IMAG2_FILT_MAX:    return mon_scale_10_14(mon_x_phase_pct(mon_imag2_filt_max));
        case MON_IDC_MAX:           return mon_scale_10_14(mon_x_idc_pct(ui32_mon_idc_max_15b));
        case MON_IDC_FILT_MAX:      return mon_scale_10_14(mon_x_idc_pct((uint32_t)mon_idc_filt_max << 5));

        // Note (4) & (5)
        case MON_ERROR_FLAGS:       return 182; // always (255 * 10 + 9) / 14 -> displays 254
        case MON_ERROR_CODE:        return mon_scale_10_14(ui8_current_protection_code);

        case MON_ERROR_CURRENT:
            x = mon_x_error_current();
            return (x == MON_X_OUT_OF_RANGE) ? 182 : mon_scale_10_14(x);
        case MON_DEBUG:           return mon_scale_10_14(ui8_mon_debug_in_foc);

        default:                    return 182; // unknown id
    }

    // Common return for Note (1) and Note (2) angles
    if (x == MON_X_OUT_OF_RANGE) return 182;
    return (uint8_t)((x + 9u) / 14u);
}

// Field 2 -> buffer[20] ("Motor current" on 860C, selected via coaster brake ADC)
uint8_t get_monitor_value_for_motor_current(uint8_t id) {
    uint8_t no_corr = (mon_corr_max == -MON_NONE);
    uint8_t no_psi  = (mon_psi_max_x10 == -MON_NONE);
    uint16_t x;

    switch (id) {
        // Note (1)
        case MON_LEAD_BASE:         x = mon_x_pos_angle(mon_q8_8_to_deg_x10((int32_t)ui16_lead_base_total_q8_8)); break;
        case MON_LEAD_FW:           x = mon_x_pos_angle(mon_q8_8_to_deg_x10(fw_lead_offset_q8_8)); break;
        case MON_LEAD_TOTAL:        x = mon_x_pos_angle(mon_q8_8_to_deg_x10((int32_t)ui16_lead_total_q8_8)); break;
        case MON_LEAD_BASE_MAX:     x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_lead_base_max)); break;
        case MON_LEAD_FW_MAX:       x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_fw_max)); break;
        case MON_LEAD_TOTAL_MAX:    x = mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_lead_total_max)); break;

        // Note (2)
        case MON_LEAD_CORR:         x = mon_x_signed_angle(mon_q8_8_to_deg_x10(lead_corr_q8_8)); break;
        case MON_LEAD_CORR_MIN:     x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_signed_angle(mon_q8_8_to_deg_x10(mon_corr_min)); break;
        case MON_LEAD_CORR_MAX:     x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_signed_angle(mon_q8_8_to_deg_x10(mon_corr_max)); break;
        case MON_LEAD_CORR_ABS_MAX: x = no_corr ? MON_X_OUT_OF_RANGE : mon_x_pos_angle(mon_q8_8_to_deg_x10(mon_abs_max(mon_corr_min, mon_corr_max))); break;
        case MON_PSI_MIN:           x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_signed_angle(mon_psi_min_x10); break;
        case MON_PSI_MAX:           x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_signed_angle(mon_psi_max_x10); break;
        case MON_PSI_ABS_MAX:       x = no_psi  ? MON_X_OUT_OF_RANGE : mon_x_pos_angle(mon_abs_max(mon_psi_min_x10, mon_psi_max_x10)); break;

        // Note (3): X / 2 (integer division as in your table, e.g., 123/2 = 61)
        case MON_DUTY_MAX:          return (uint8_t)(((uint32_t)mon_duty_max * 50u + 32768u) >> 16); // best rounding
        case MON_IMAG2_MAX:         return (uint8_t)(mon_x_phase_pct(ui32_Imag2_max) / 2u);
        case MON_IMAG2_REG_MAX:     return (uint8_t)(mon_x_phase_pct(mon_imag2_reg_max) / 2u);
        case MON_IMAG2_FILT_MAX:    return (uint8_t)(mon_x_phase_pct(mon_imag2_filt_max) / 2u);
        case MON_IDC_MAX:           return (uint8_t)(mon_x_idc_pct(ui32_mon_idc_max_15b) / 2u);
        case MON_IDC_FILT_MAX:      return (uint8_t)(mon_x_idc_pct((uint32_t)mon_idc_filt_max << 5) / 2u);

        // Note (4) & (5): X / 2
        case MON_ERROR_FLAGS:       return mon_get_error_flags() / 2u;
        case MON_ERROR_CODE:        return ui8_current_protection_code / 2u;

        case MON_ERROR_CURRENT:
            x = mon_x_error_current();
            return (x == MON_X_OUT_OF_RANGE) ? 255 : (uint8_t)(x / 2u);
        case MON_DEBUG:           return ui8_mon_debug_in_motor_current / 2u;

        default:                    return 255; // unknown id
    }

    // Common return for Note (1) and Note (2) angles: X / 2, or 255 if out of range
    if (x == MON_X_OUT_OF_RANGE) return 255;
    return (uint8_t)(x / 2u);
}



// ---------------------------------------------------
// ---------------------------------------------------
// Field weakening (FW): extra lead angle to keep the PWM just below saturation. Called at 200 Hz from update_lead_angle().
//  - permission: ui8_field_weakening_enabled (ebike_app.c: FW option of the display, current below target, no throttle, with a release delay)
//  - it goes up (10 deg/s) only if the duty is saturated (close to ui8_pwm_duty_cycle_max) AND the speed is high enough for a voltage limit (erps per volt of battery)
//  - it goes down if the duty is no longer saturated, or if the reactive current (Id) exceeds its limit
//  - when the permission is lost it goes down quickly but never in one step
//  - the automatic lead correction is frozen while the FW is active (and a little after), see update_lead_angle()
// ---------------------------------------------------
static void update_field_weakening(uint32_t ui32_vel, uint32_t ui32_vbat_adc)
{
    int32_t i32_fw = fw_lead_offset_q8_8;
    int32_t i32_max = (int32_t) ui16_fw_lead_max_q8_8;
    int32_t i32_id_f = i32_id_fw_q4 >> 4;                        // filtered Id (15 bits units), negative in FW
    uint16_t ui16_duty_q8 = ui16_g_duty_cycle;                   // full resolution (duty x 256)
    //uint16_t ui16_duty_max_q8 = (uint16_t) (((uint16_t) ui8_pwm_duty_cycle_max) << 8); 
    uint32_t ui32_vel_min = (ui32_vbat_adc * (uint32_t) ui16_fw_vel_per_adc_q8) >> 8;

    if (ui8_fw_reset_request != 0) {                             // the motor has just (re)started: no FW offset and no old Id
        ui8_fw_reset_request = 0;
        i32_fw = 0;
        fw_freeze_ticks = 0;
        i32_id_fw_q4 = 0;
        i32_id_f = 0;
    }

    if (ui8_field_weakening_enabled == 0) {
        i32_fw -= FW_LEAD_STEP_FAST_Q8_8;                        // permission lost: leave progressively
    } else if ((-i32_id_f) > (int32_t) ui16_fw_id_max_15b) {
        i32_fw -= FW_LEAD_STEP_Q8_8;                             // too much reactive current: reduce
    } else if (ui32_vel < ui32_vel_min) {
        i32_fw -= FW_LEAD_STEP_Q8_8;                             // speed too low: the voltage is not the limit
    } else if (ui16_duty_q8 >= FW_DUTY_SAT_Q8) {
        i32_fw += FW_LEAD_STEP_Q8_8;                             // duty saturated: increase
    } else if (ui16_duty_q8 < (FW_DUTY_SAT_Q8 - (FW_DUTY_HYST << 8))) {
        i32_fw -= FW_LEAD_STEP_Q8_8;                             // duty clearly below the target: reduce
    } 
                                                                // else: neutral band, hold
    fw_lead_offset_q8_8 = clamp32(i32_fw, 0, i32_max);

    if (fw_lead_offset_q8_8 > 0)
        fw_freeze_ticks = FW_RESUME_TICKS;
    else if (fw_freeze_ticks > 0)
        fw_freeze_ticks--;
}

// call in Boucle systick 1kHz but process is really done only at 200Hz (so there is enough time to get the sum of 64 measures done in ISR1 ) 
// ---------------------------------------------------
void update_lead_angle(void)
{
    
    if (!tables_initialized) init_lead_tables();
    
    // to debug filling the tab
    //debug_velocity_tab = velocity_tab[debug_tab_index];
    //debug_lead_base_q8_8 = lead_base_q8_8[debug_tab_index];
    
    // get PLL velocity
    uint32_t ui32_pll_velocity_q8_8X1024 = pll_get_velocity();

    // Filtrage Hall velocity (évite le jitter)
    i32_pll_velocity_filt_q8_8X1024 = filter_i32((int32_t) ui32_pll_velocity_q8_8X1024, i32_pll_velocity_filt_q8_8X1024 , 4);
    int32_t pll_velocity_used = i32_pll_velocity_filt_q8_8X1024;

    // ----------------------
    // Lead base interpolation based on pll velocity
    // ----------------------
    // hall velocity = rpm x 4.474 (max 5500 rpm = 24607) ; clamped so that the products below cannot overflow (used by the lead base and by the FW)
    uint32_t ui32_vel = (pll_velocity_used > 0) ? (uint32_t) pll_velocity_used : 0;
    if (ui32_vel > 30000u) ui32_vel = 30000u;

    // battery voltage (ADC steps of 87 mV), filtered here at 200 Hz (used by the lead base and by the FW)
    if (i32_vbat_base_q4 == 0)
        i32_vbat_base_q4 = ((int32_t) ui16_adc_voltage) << 4;
    else
        i32_vbat_base_q4 += ((((int32_t) ui16_adc_voltage) << 4) - i32_vbat_base_q4) >> LEAD_VBAT_FILTER_SHIFT;
    uint32_t ui32_vbat_adc = (uint32_t) ((i32_vbat_base_q4 + 8) >> 4);

#if (LEAD_BASE_NEW == 1)
    {
        // A0 (ramped at low speed) + G x erps x Vbat  -> ui16_lead_base_rpm_q8_8 (name kept for ucProbe)
        uint32_t ui32_v_lim = (ui32_vel < LEAD_A0_KNEE_VEL) ? ui32_vel : LEAD_A0_KNEE_VEL;
        uint32_t ui32_a0 = ((uint32_t) ui16_lead_a0_q8_8 * ui32_v_lim) / LEAD_A0_KNEE_VEL;
        uint32_t ui32_gv = ((((ui32_vel * ui32_vbat_adc) >> 4) * (uint32_t) ui16_lead_g_q19) >> 15);
        ui16_lead_base_rpm_q8_8 = (uint16_t) (ui32_a0 + ui32_gv);

        // K x max(Iq - IQ0, 0) -> ui16_lead_base_current_q8_8 (name kept for ucProbe) ; Iq is filtered where it is measured (below)
        int32_t i32_iq_excess = (i32_iq_base_q4 >> 4) - (int32_t) ui16_lead_iq0_15b;
        if (i32_iq_excess < 0) i32_iq_excess = 0;
        ui16_lead_base_current_q8_8 = (uint16_t) clamp32((i32_iq_excess * (int32_t) ui16_lead_kiq_q8) >> 8, 0, 65535);
    }
#else
    ui16_lead_base_rpm_q8_8 = interpolate_lead_base_from_hall_velocity((uint16_t)pll_velocity_used);
    // add more lead angle when current incease
    i16_adc_battery_current_for_lead_base = filter_i16((int16_t)ui8_adc_battery_current_filtered,i16_adc_battery_current_for_lead_base, 6);
    ui16_lead_base_current_q8_8 = (i16_adc_battery_current_for_lead_base * LEAD_ANGLE_Q8_8_PER_ADC_STEP); 
#endif
    ui16_lead_base_total_q8_8 = ui16_lead_base_rpm_q8_8 + ui16_lead_base_current_q8_8;
    if (ui16_lead_base_total_q8_8 > (25<<8))ui16_lead_base_total_q8_8 = (25<<8); // do not exceed 25*360 /256 = 35°

    // lead correction based on Id (taking care of Iq and speed)
    int32_t Id_effective = 0; // stays 0 (no correction step) when no new measurement is available
    int32_t abs_Iq = 1;       // used by the step computation below (only when Id_effective != 0)
        
    // Here we calculate Id and Iq filtered (based on process in ISR0 or ISR 1) that are used for optimisation of lead angle based on Id
    // No need to mask the interrupts: the PWM interrupt adds to the sums only while ui8_id_iq_counter is not 0 and this code runs only when it is 0.
    // The sums are cleared BEFORE the counter is reloaded (these variables are volatile so the stores stay in this order); the counter is written last.
    if ( ui8_id_iq_counter == 0 ){
        int32_t Id_filt = i32_id_sum >> ID_IQ_LOG2;
        int32_t Iq_filt = i32_iq_sum >> ID_IQ_LOG2;
        // only for debug
        debug_id = Id_filt;
        debug_iq = Iq_filt;
        if (((uint32_t) pll_velocity_used >= hall_low_speed_threshold) && (ui16_g_duty_cycle > 0)) mon_psi(Id_filt, Iq_filt); // update psi monitoring
        i32_id_fw_q4 += ((Id_filt << 4) - i32_id_fw_q4) >> FW_ID_FILTER_SHIFT;   // for the FW limit (new measurement only)
#if (LEAD_BASE_NEW == 1)
        // Iq for the lead base: light IIR (tau = 80 ms) only on a new measurement, which removes the noise but follows the load faster than the correction (16 deg/s max)
        i32_iq_base_q4 += ((Iq_filt << 4) - i32_iq_base_q4) >> LEAD_IQ_FILTER_SHIFT;
#endif
        i32_id_sum = 0;
        i32_iq_sum = 0;
        ui8_id_iq_counter = ID_IQ_COUNTER; // 64 Reset counter (must stay the last write: it restarts the accumulation in the PWM interrupt)

        // Adaptive deadband and hysteresis: updated only with a real new measurement
        int32_t abs_Id = (Id_filt < 0) ? -Id_filt : Id_filt;
        abs_Iq = (Iq_filt < 0) ? -Iq_filt : Iq_filt;
        if (abs_Iq < 1) abs_Iq = 1; // protection
        int32_t Trel = (abs_Iq * K_REL_Q15) >> 15; // = 5% of Iq
        int32_t T = (Trel > IDABS_DEFAULT) ? Trel : IDABS_DEFAULT;
        int32_t T_low = (last_deadband == 0) ? T : ((last_deadband * HYST_FACTOR_Q15) >> 15);
        if (T > last_deadband)
            last_deadband = T;
        else if (abs_Id < T_low)
            last_deadband = T;
        Id_effective = (abs_Id < last_deadband) ? 0 : Id_filt;
    }
    
    // Reset du correctif si vitesse trop basse
    if ((pll_velocity_used < hall_low_speed_threshold) || (ui8_lead_corr_enable == 0)) {
        lead_corr_q8_8 = 0;
    } else if ((Id_effective != 0) && (fw_lead_offset_q8_8 == 0) && (fw_freeze_ticks == 0)) { // the correction is frozen while FW applies (Id < 0 is wanted) and for FW_RESUME_TICKS after
        // Step adaptatif proportionnel à |Id/Iq|
        int32_t step_q15 = ( (abs(Id_effective) << 15) / abs_Iq ); // Q15 ratio
        if (step_q15 > (1 << 15)) step_q15 = (1 << 15); // ratio |Id/Iq| capped at 1.0 (avoid int32 overflow; step is clamped to max anyway)
        int32_t step = (step_q15 * LEAD_STEP_MAX_Q8_8) >> 15;
        step = clamp32(step, LEAD_STEP_MIN_Q8_8, LEAD_STEP_MAX_Q8_8); // limit step per iteration between 0,02° and 0,35°
        if (Id_effective > 0)
            lead_corr_q8_8 += step;
        else
            lead_corr_q8_8 -= step;
        // clamp correction 
        lead_corr_q8_8 = clamp32(lead_corr_q8_8, -MAX_LEAD_CORR_Q8_8, MAX_LEAD_CORR_Q8_8); // max = -7° + 7°
    }
    
    ui16_lead_corr_q8_8 = (uint16_t) lead_corr_q8_8;
    
    // Calcul total en signé (la correction peut être négative) ; clamp final après ajout du FW
    int32_t i32_lead_total_q8_8 = (int32_t)ui16_lead_base_total_q8_8 + lead_corr_q8_8;

    // Field weakening: all the logic (permission, limits, ramps) is in update_field_weakening()
    update_field_weakening(ui32_vel, ui32_vbat_adc);

    // Add FW offset and the manual offset (test) to total, with absolute cap (and never below 0)
    i32_lead_total_q8_8 += fw_lead_offset_q8_8;
    i32_lead_total_q8_8 += (((int32_t) i16_lead_manual_offset_x10) * 4660) >> 8; // 0.1 degree -> units of 360/65536 degree (4660/256 = 65536/3600); no division
    ui16_lead_total_q8_8 = (uint16_t) clamp32(i32_lead_total_q8_8, 0, (int32_t) LEAD_TOTAL_MAX_Q8_8);

   // road monitor (200 Hz): same speed condition as the reset of the correction above
    mon_update_200hz((uint8_t) !((pll_velocity_used < hall_low_speed_threshold) || (ui8_lead_corr_enable == 0)));

    #if (DEBUG_SLOW_FILTERS == (1))
    update_slow_filters();   // slow filters and derived values for ucProbe (tests)
    #endif

}


// security checks in systick
// Timer / persistance 
static uint16_t t_current_rms_persist = 0;
static uint16_t t_idc_slow_persist = 0;
// Timer anti ramp up (avoid ramp up when soft error occured for some ms)
static uint16_t t_ramp_up_delay = 0; // compteur en ticks de SysTick (1 tick = 1 ms par exemple)
static bool duty_limit_active = false;

// soft threshold of the battery current (15 bits): computed in ebike_app.c from the battery limit given by the display (same in street and off-road)
volatile uint16_t ui16_idc_slow_warn_15b = CPROT_IDC_SLOW_WARN_HW_15B;

// Soft protections: the code is latched for the display (ui8_tx_buffer[18]) but never replaces a fatal one (see current_protection.h).
// The interrupts are masked during the test and the write because the fatal codes are written from interrupts.
static void cprot_report_soft(uint8_t ui8_code, uint32_t ui32_current_raw)
{
    uint32_t ui32_primask = __get_PRIMASK();
    __disable_irq();
    if ((ui8_current_protection_code == CPROT_NONE) || (ui8_current_protection_code > CPROT_FATAL_LAST)) {
        ui32_error_current_raw = ui32_current_raw;
        ui8_current_protection_code = ui8_code;
    }
    __set_PRIMASK(ui32_primask);
}

void systick_security_checks(void){
    duty_limit_active = false; // reset the general flag
 
    // --- Current vector protection (sans sqrt) ---
    // ui32_Imag2_filt = IIR of alpha² + beta² = square of the peak amplitude of the phase currents
    // (replaces the 3 phase RMS checks and the motor RMS check; same threshold as the former motor RMS check)
    if(ui32_Imag2_filt > CURRENT_RMS_WARN2) {
        t_current_rms_persist++;
        if(t_current_rms_persist > 100) {
            t_current_rms_persist--;
            if (!fault_current_rms) cprot_report_soft(CPROT_SOFT_PHASE_RMS, ui32_Imag2_filt); // only at the beginning of the protection
            fault_current_rms = true;
            mon_flags |= MON_FLAG_SOFT_PHASE;   // road monitor
            duty_limit_active = true;
            t_ramp_up_delay = RAMP_UP_DELAY_TICKS; // bloque le ramp-up
        }
    } else t_current_rms_persist = 0;

    // Idc slow
    // ui8_adc_battery_current_filtered is in TSDZ2 units (0..255) while ui16_idc_slow_warn_15b is in 15 bits (<<5)
    if( (((uint16_t) ui8_adc_battery_current_filtered) << 5) > ui16_idc_slow_warn_15b) {
        t_idc_slow_persist++;
        if(t_idc_slow_persist > 100){
            t_idc_slow_persist--;
            if (!fault_Idc_slow) cprot_report_soft(CPROT_SOFT_IDC_SLOW, (uint32_t)ui8_adc_battery_current_filtered << 5); // only at the beginning of the protection
            fault_Idc_slow = true;
            mon_flags |= MON_FLAG_SOFT_BATT;    // road monitor
            duty_limit_active = true;
            t_ramp_up_delay = RAMP_UP_DELAY_TICKS; // bloque le ramp-up
        }
    } else t_idc_slow_persist = 0;

    // --- décrémente le timer anti-ramp-up si actif ---
    if(t_ramp_up_delay > 0) {
        t_ramp_up_delay--;
        if (t_ramp_up_delay == 0){ //reset the reasons
            fault_current_rms = false;
            fault_Idc_slow = false;
            duty_limit_active = false;         
        }
    }    
}


        /****************************************************************************/
// PWM duty_cycle controller:
// - limit battery undervolt
// - limit battery max current
// - limit motor max phase current
// - limit motor max ERPS
// - ramp up/down PWM duty_cycle and/or field weakening angle value

// check if to decrease, increase or maintain duty cycle
//note:
// ui8_adc_battery_current_filtered is calculated just here above
// phase current: measured with Iu, Iv, Iw (ui32_Imag2_reg), see current_protection.h


// every 25ms ebike_app_controller fills
//  - ui8_controller_adc_battery_current_target
//  - ui8_controller_duty_cycle_target // is usually filled with 255 (= 100%)
//  - ui8_controller_duty_cycle_ramp_up_inverse_step
//  - ui8_controller_duty_cycle_ramp_down_inverse_step
// Furthermore,  when ebyke_app_controller start pwm, g_duty_cycle is set to PWM_DUTY_CYCLE_STARTUP (after that ISR0 put it to 0)

uint8_t ui8_controller_duty_cycle_ramp_down_inverse_step_prev= 0;
uint8_t ui8_controller_duty_cycle_ramp_up_inverse_step_prev= 0;
uint16_t ui16_controller_duty_cycle_ramp_up_step= 0;
uint16_t ui16_controller_duty_cycle_ramp_down_step= 0;

uint32_t debug_duty_limit_active_cnt = 0;

// 1 while a soft current protection limits the duty (shown to the display with the overcurrent flag, see ebike_app.c)
uint8_t systick_current_limit_active(void) {
    return (fault_current_rms || fault_Idc_slow) ? 1 : 0;
}

// Short brake (gear shift sensor): the PWM stays active and the torque is removed by regulating Iq close to 0
#define SHIFT_BRAKE_MAX_MS       1000   // longer brake: ebike_app.c disables the PWM
#define SHIFT_HOLD_MS            50     // after release, wait until ebike_app.c (25 ms) restores the targets
#define SHIFT_RECOVERY_MS        600    // duration of the soft ramp up after release
#define SHIFT_RAMP_UP_STEP       25     // Q8.8 per ms (about 0.1 duty unit per ms)
#define SHIFT_RAMP_DOWN_STEP     128    // Q8.8 per ms (0.5 duty unit per ms)
#define SHIFT_IQ_DEADBAND        200    // units of debug_iq (to calibrate)

extern volatile int32_t debug_iq;       // motor.c (signed, > 0 = motor torque: to be checked)
extern volatile uint8_t ui8_motor_enabled;       // ebike_app.c
volatile uint8_t ui8_brake_long = 0;

// return 1 when the duty cycle is managed here
static uint8_t shift_brake_control(void) {
    static uint16_t ui16_brake_ms = 0;
    static uint16_t ui16_release_ms = SHIFT_RECOVERY_MS;
    static uint16_t ui16_duty_start = 0;

    if (ui8_brake_state) {
        if (ui16_brake_ms == 0) ui16_duty_start = ui16_g_duty_cycle;
        if (ui16_brake_ms < SHIFT_BRAKE_MAX_MS) ui16_brake_ms++;
        else ui8_brake_long = 1;
        ui16_release_ms = SHIFT_RECOVERY_MS;
        if (!ui8_motor_enabled) return 0;
        // the duty stays between 50% and 100% of its value when the brake started
        int32_t i32_iq = debug_iq;
        if ((i32_iq > SHIFT_IQ_DEADBAND) && (ui16_g_duty_cycle >= (ui16_duty_start >> 1) + SHIFT_RAMP_DOWN_STEP)) {
            ui16_g_duty_cycle -= SHIFT_RAMP_DOWN_STEP;
        } else if ((i32_iq < -SHIFT_IQ_DEADBAND) && ((uint32_t) ui16_g_duty_cycle + SHIFT_RAMP_DOWN_STEP <= ui16_duty_start)) {
            ui16_g_duty_cycle += SHIFT_RAMP_DOWN_STEP;
        }
        return 1;
    }
    if (ui16_brake_ms) { // brake just released
        if (ui8_motor_enabled) ui16_release_ms = 0;
        ui16_brake_ms = 0;
        ui8_brake_long = 0;
    }
    if (ui16_release_ms < SHIFT_RECOVERY_MS) {
        ui16_release_ms++;
        if (ui16_release_ms <= SHIFT_HOLD_MS) return 1;
        // slow ramp up; ramp down and protections remain the normal ones
        if (ui16_controller_duty_cycle_ramp_up_step > SHIFT_RAMP_UP_STEP) {
            ui16_controller_duty_cycle_ramp_up_step = SHIFT_RAMP_UP_STEP;
            ui8_controller_duty_cycle_ramp_up_inverse_step_prev = 0; // recompute at the next tick
        }
    }
    return 0;
}

#define PHASE_OVER_RAMP_DOWN_STEP   256    // Q8.8 per ms (1 duty unit per ms): minimum ramp down when the phase current is too high
void update_duty_cycle(void){   // called by systick at 1 kHz
    // update ramp steps when they change
    if (ui8_controller_duty_cycle_ramp_up_inverse_step_prev != ui8_controller_duty_cycle_ramp_up_inverse_step) {
        if (ui8_controller_duty_cycle_ramp_up_inverse_step == 0) ui8_controller_duty_cycle_ramp_up_inverse_step = 10;  // éviter division par zéro
        ui16_controller_duty_cycle_ramp_up_step = ((((uint32_t)PWM_CYCLES_SECOND)/1000) << 8) / ui8_controller_duty_cycle_ramp_up_inverse_step;
        ui8_controller_duty_cycle_ramp_up_inverse_step_prev = ui8_controller_duty_cycle_ramp_up_inverse_step;
    }
    
    if (ui8_controller_duty_cycle_ramp_down_inverse_step_prev != ui8_controller_duty_cycle_ramp_down_inverse_step) {
        if (ui8_controller_duty_cycle_ramp_down_inverse_step == 0) ui8_controller_duty_cycle_ramp_down_inverse_step = 10;  // éviter division par zéro
        ui16_controller_duty_cycle_ramp_down_step = ((((uint32_t)PWM_CYCLES_SECOND)/1000) << 8) / ui8_controller_duty_cycle_ramp_down_inverse_step;
        ui8_controller_duty_cycle_ramp_down_inverse_step_prev = ui8_controller_duty_cycle_ramp_down_inverse_step;
    }

    // --- Application duty en fonction protection ---
    if(fault_phase_current_peak || fault_idc_fast || fault_comparator) {
        ui16_g_duty_cycle = 0;
        return;
    }
    
    // always called: it counts the brake duration, even during a soft protection
    uint8_t ui8_shift_active = shift_brake_control();

    if(duty_limit_active) {
        // reduce duty_cycle by about 1/64, and at least by 1: when duty < 64, (duty >> 6) is 0 and the duty would never reach 0
        if (ui16_g_duty_cycle > 0) ui16_g_duty_cycle -= (ui16_g_duty_cycle >> 6) + 1;
        debug_duty_limit_active_cnt++;
        return;
    } 

    if (ui8_shift_active) return; // short brake (gear shift): the duty cycle is already managed

    // normal duty_cycle regulation
    uint8_t ui8_phase_over = (ui32_Imag2_reg > ui32_imag2_regul_max);
    if ((ui8_controller_duty_cycle_target < (ui16_g_duty_cycle >> 8))                     // requested duty cycle is lower than actual
            || ((ui8_controller_duty_cycle_target == 0) && (ui16_g_duty_cycle > 0))  // target 0: go down to exactly 0
            || (ui8_controller_adc_battery_current_target < ui8_adc_battery_current_filtered)  // requested current is lower than actual
            || ui8_phase_over                                        // motor phase current is too high
            //      || (ui16_hall_counter_total < (HALL_COUNTER_FREQ / MOTOR_OVER_SPEED_ERPS))        // Erps is to high
            || (ui16_adc_voltage < ui16_adc_voltage_cut_off)                                  // voltage is to low
            || (ui8_brake_state)                                                              // brake is ON
            ) {                                                           
        // ramp down the duty cycle (the field weakening is handled in update_lead_angle())
        uint16_t ui16_step = ui16_controller_duty_cycle_ramp_down_step;
        if (ui8_phase_over && (ui16_step < PHASE_OVER_RAMP_DOWN_STEP)) ui16_step = PHASE_OVER_RAMP_DOWN_STEP;
        if (ui16_g_duty_cycle > ui16_step) {
            ui16_g_duty_cycle -= ui16_step;    
        } else {
            ui16_g_duty_cycle = 0;
        }
    } else if(t_ramp_up_delay == 0) { // ramp up but only if not delayed due to a security check
        if ((ui8_controller_duty_cycle_target > (ui16_g_duty_cycle >> 8))                     // requested duty cycle is higher than actual
                && (ui8_controller_adc_battery_current_target > ui8_adc_battery_current_filtered)) { //Requested current is higher than actual
            uint32_t temp_duty = ui16_g_duty_cycle + ui16_controller_duty_cycle_ramp_up_step;
            // increment duty cycle
            if (temp_duty < (PWM_DUTY_CYCLE_STARTUP << 8)) {
                temp_duty = PWM_DUTY_CYCLE_STARTUP << 8;
            }	
            else if (temp_duty > ((uint32_t)ui8_pwm_duty_cycle_max << 8)) {
                temp_duty = ((uint32_t)ui8_pwm_duty_cycle_max << 8);
            }
            ui16_g_duty_cycle = temp_duty;
        }
    }    
}