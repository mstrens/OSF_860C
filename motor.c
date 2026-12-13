
/*
 * TongSheng TSDZ2 motor controller firmware
 *
 * Copyright (C) Casainho, Leon, MSpider65 2020.
 *
 * Released under the GPL License, Version 3
 */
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

#define RPM_FOR_MOTOR_STOP        100UL    // par exemple 100 tr/min


// **************  to test slow rotation without using the hall sensor and so discover pattern sequence
// just to test rotation at a low speed and low power to verify the the hall sequence is OK
#define SPEED_COUNTER_MAX 19000 /360  // one electrical rotation per sec ; so 1 mecanical rotation takes 4 sec ; so 15 rpm
#define DUTY_CYCLE_TEST 30// 256 = 100% ; 40 gives a current = 1A from ADC on pin 2.8 with a 12V battery
#define ANGLE_INIT 0
// end of those test parameters

// ---------------- DEFINE for PLL ---------------- 
//#define DEBUG_PLL

#define NB_SECTORS      6
#define MOTOR_POLE_PAIRS          4UL      // nombre de paires de pôles moteur

#define PWM_HZ          19000u
#define PLL_HZ          1000u
#define HALL_TIMEOUT_MS (50U)  // millis sec

/* timeout exprimé en nombre de ticks PWM (arrondi vers le haut) */
#define HALL_TIMEOUT_TICKS   ( (uint32_t)(((uint32_t)HALL_TIMEOUT_MS * (uint32_t)PWM_HZ + 999UL) / 1000UL) )


#define HALLS_PER_ELEC_REV 6
#define HALLS_PER_MECH_REV (HALLS_PER_ELEC_REV * MOTOR_POLE_PAIRS)

#define KP_Q11   (500)     // 160 >> 11 => environ 0,1 ; 1000= environ 50%;  1<<11 =  2048 ; 500 = environ 25%
#define KI_Q11   (50)      // 16 >> 11 =>  environ 0,01

#define DEG_TO_Q8_8(d) ((int32_t)((d) * 65536 / 360))
#define HALL_OFFSET_DEG (30)
#define HALL_OFFSET_Q8_8 ( (uint16_t)DEG_TO_Q8_8(HALL_OFFSET_DEG) )

#define SNAP_THRESHOLD_Q8_8   DEG_TO_Q8_8(40)
#define BLEND_THRESHOLD_DEG   (5)
#define SPEED_FRAC_BITS       (16)
#define MAX_ANGLE_BETWEEN_HALL_Q8_24 (uint32_t)((DEG_TO_Q8_8(70)) << SPEED_FRAC_BITS)
#define INTEGRATOR_MAX_Q8_19  (1500 << 11) // we shift by 11 to multiply by 2048 because KI is in Q11
#define INTEGRATOR_MIN_Q8_19  (-1500 << 11)
#define MAX_SPEED_Q8_24  (400000 * 256)

#define MIN_SPEED_Q8_16  (0)
#define PWM_TICK_US     (1000000u / PWM_HZ)

// Nouveau defines pour smoothing
#define SMOOTHING_LIMIT_DEG 20
#define SMOOTHING_LIMIT_Q8_8 DEG_TO_Q8_8(SMOOTHING_LIMIT_DEG)
#define SMOOTHING_BITS 3  // split part exceeding the limit ; 
                          // use a shift to avoid division; here shift = 3 because at 6000rpm, there is about 8 pwm cycles per transition

#define RPM_LOW_SPEED   (300)   // below this speed, at each hall front, rotor position = hall centered (+ no interpolation)
                                // just above, at each hall front, rotor position = hall (+ interpolation based only on previous sector speed
#define RPM_START_PLL_SPEED   (500)   // above this speed, at each front position, rotor position is partly corrected (bend) when hall is in advance more than a threshold
                                    // interpolation is done with speed pll correction 
#define RPM_MAX_SPEED   (6000)  // above high, rotor position is not corrected at each front

#define RPM_MIN_SPEED_TO_CALIBRATE_HALL (500) // calibrate hall sensor only when this speed has been reached

/* convert RPM -> dt_us threshold between successive Hall transitions (microseconds) */
#define RPM_TO_DT_US(rpm)   ( (uint32_t)(60000000UL / ((uint32_t)(rpm) * (uint32_t)HALLS_PER_MECH_REV)) )

#define DT_US_LOW_SPEED        RPM_TO_DT_US(RPM_LOW_SPEED)
#define DT_US_START_PLL_SPEED  RPM_TO_DT_US(RPM_START_PLL_SPEED)
#define DT_US_TO_CALIBRATE     RPM_TO_DT_US(RPM_MIN_SPEED_TO_CALIBRATE_HALL)
#define DT_US_MAX_SPEED        RPM_TO_DT_US(RPM_MAX_SPEED)
#define US_PER_PWM_Q0_7       ((uint32_t)((1000000UL * 128UL + (PWM_HZ/2)) / PWM_HZ)) // 128 = (1<<7) to avoid overflow

#define FACTOR_INV_DT_US_Q0_16       ((uint32_t)((1000000ULL * 65536ULL) / 19000ULL)) // 3449263 (fit in 32 bits)


// ++++++++++++ DEFINE for clarck and park (optimising lead angle based on Id) // some are used only if cordic is used
#define SQRT3                                       (1.732050807569F)       /* √3 */
#define DIV_SQRT3                                   (591)                  /* ((int16_t)((1/SQRT3) * (1<<SCALE_SQRT3))) */
#define DIV_SQRT3_Q14                               (9459U)
#define SCALE_DIV_3                                 (14U)                   /* For 1/3 scaling. */
#define DIV_3                                       (5461U)                 /* ((int16_t)((1/3) * (1<<SCALE_DIV_3))) */

#define DEGREE_90                                   (4194304U << 8U)        /* 90° angle (0 ~ 2^23 represent electrical angle 0° ~ 180° in CORDIC) */
#define DEGREE_X                                    (DEGREE_90 * 1U)        /* X = 0°, 90°, 180°, or 270° */
#define DEGREE_SHIFT                                (652448U << 8U)         /* 14° angle shift */

#define CORDIC_VECTORING_MODE                       (0x62)                  /* CORDIC: Circular Vectoring Mode (default). MPS: Divide by 2 (default).*/
#define CORDIC_ROTATION_MODE                        (0x6A)                  /*  CORDIC: Circular Rotation Mode. MPS: Divide by 2 (default).*/
#define CORDIC_SHIFT                                (14U)             /* 8 ~ 16. Shift for CORDIC input / output registers, whose [7:0] are 0x00. Normally no need change.*/

// pattern sequence for hall sensor is 1,3,2,6,4, 5
// with full use of posif possibilities, this table should be read with expected pattern and so upload in shadow register for the next expected
// when current pattern is 1 and expected = 3 , the sadow register should be prepare for the next transition with current = 3 and exp=6 
// in current version, it is used only to detect if a transition is valid in irq0
const uint8_t expected_pattern_table[8] = {
    3, // 0 should not happen
    3, // after 1 => 3 
    6, // after 2 => 6
    2, // after 3 => 2
    5, // after 4 => 5
    1, // after 5 => 1
    4, // after 6 => 4
    1 // 7 should not happen 
};
// === Mapping des états Hall vers secteurs === Sequence is 1, 3, 2, 6, 4, 5 
//                                                 for sect 0, 1, 2, 3, 4, 5
const int8_t hall_to_sector[8] = {
    0, 0, 2, 1, 4, 5, 3, 0 // when hall pattern is invalid (0 or 7) we use sector 0 to avoid further checs
};

// table has to be updated if PWM frequency change !!!!!!!!!!!!!!
// table generated with sin(x) + 1/6*sin(3*x) scaled to -800/+800 to avoid being to close of the limits (-840/+840 for 19 kHz)
// first value in the table is for x = 90° (to be similar to TSDZ2)
static const int16_t i16_LUT_SINUS[256] = {
    770,770,770,771,772,773,775,776,778,780,782,784,786,789,791,793,
    795,796,798,799,800,800,800,799,798,796,794,791,787,782,776,770,
    762,754,744,733,722,709,695,680,664,647,629,609,589,567,544,521,
    496,470,443,416,387,358,328,297,266,234,201,168,135,102,68,34,
    0,-34,-68,-102,-135,-168,-201,-234,-266,-297,-328,-358,-387,-416,-443,-470,
    -496,-521,-544,-567,-589,-609,-629,-647,-664,-680,-695,-709,-722,-733,-744,-754,
    -762,-770,-776,-782,-787,-791,-794,-796,-798,-799,-800,-800,-800,-799,-798,-796,
    -795,-793,-791,-789,-786,-784,-782,-780,-778,-776,-775,-773,-772,-771,-770,-770,
    -770,-770,-770,-771,-772,-773,-775,-776,-778,-780,-782,-784,-786,-789,-791,-793,
    -795,-796,-798,-799,-800,-800,-800,-799,-798,-796,-794,-791,-787,-782,-776,-770,
    -762,-754,-744,-733,-722,-709,-695,-680,-664,-647,-629,-609,-589,-567,-544,-521,
    -496,-470,-443,-416,-387,-358,-328,-297,-266,-234,-201,-168,-135,-102,-68,-34,
    0,34,68,102,135,168,201,234,266,297,328,358,387,416,443,470,
    496,521,544,567,589,609,629,647,664,680,695,709,722,733,744,754,
    762,770,776,782,787,791,794,796,798,799,800,800,800,799,798,796,
    795,793,791,789,786,784,782,780,778,776,775,773,772,771,770,770
};

/*
// table generated with sin(x) scaled to -800/+800 to avoid being to close of the limits (-840/+840 for 19 kHz)
// first value in the table is for x = 90° (to be similar to TSDZ2)
static const int16_t i16_LUT_SINUS[256] = {
    800,800,799,798,796,794,791,788,785,781,776,771,766,760,753,746,
    739,731,723,715,706,696,686,676,665,654,643,631,618,606,593,579,
    566,552,537,523,508,492,477,461,444,428,411,394,377,360,342,324,
    306,288,270,251,232,213,194,175,156,137,117,98,78,59,39,20,
    0,-20,-39,-59,-78,-98,-117,-137,-156,-175,-194,-213,-232,-251,-270,-288,
    -306,-324,-342,-360,-377,-394,-411,-428,-444,-461,-477,-492,-508,-523,-537,-552,
    -566,-579,-593,-606,-618,-631,-643,-654,-665,-676,-686,-696,-706,-715,-723,-731,
    -739,-746,-753,-760,-766,-771,-776,-781,-785,-788,-791,-794,-796,-798,-799,-800,
    -800,-800,-799,-798,-796,-794,-791,-788,-785,-781,-776,-771,-766,-760,-753,-746,
    -739,-731,-723,-715,-706,-696,-686,-676,-665,-654,-643,-631,-618,-606,-593,-579,
    -566,-552,-537,-523,-508,-492,-477,-461,-444,-428,-411,-394,-377,-360,-342,-324,
    -306,-288,-270,-251,-232,-213,-194,-175,-156,-137,-117,-98,-78,-59,-39,-20,
    0,20,39,59,78,98,117,137,156,175,194,213,232,251,270,288,
    306,324,342,360,377,394,411,428,444,461,477,492,508,523,537,552,
    566,579,593,606,618,631,643,654,665,676,686,696,706,715,723,731,
    739,746,753,760,766,771,776,781,785,788,791,794,796,798,799,800
};
*/

// this table says which phases are best read by ADC to have a larger window at mid point
// 1 = phase U and V ; 2 = phase U and W ; 3 = phase V and W
// this table is specific for lut sinus with sin(x) + 1/6 sin(3x)
static const uint8_t ui8_LUT_SECTOR_CASE[256] = {
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
    1,1,1,1,1,1,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,
    2,2,2,2,2,2,2,2,2,2,2,2,2,2,2,2
};

uint16_t ui16_base_sector_q8_8[NB_SECTORS]   = { // values are ovewritten at the end of hall calibration
    24<<8,  // 1 -> 24 * 360 / 256 degré
    66<<8,  // 3 -> 66 * 360 / 256 degré
    107<<8, // 2 -> 107 * 360 / 256 degré
    152<<8, // 6 -> 152 * 360 / 256 degré    
    195<<8, // 4 -> 195 * 360 / 256 degré
    235<<8, // 5 -> 235 * 360 / 256 degré
};
uint16_t ui16_sector_angle_q8_8[NB_SECTORS] = {  // values are ovewritten at the end of hall calibration
    (66-24)<<8,  // 1 -> 24 * 360 / 256 degré
    (107-66)<<8, // 2 -> 107 * 360 / 256 degré
    (152-107)<<8,  // 3 -> 66 * 360 / 256 degré
    (195-152)<<8, // 4 -> 195 * 360 / 256 degré
    (235-195)<<8, // 5 -> 235 * 360 / 256 degré
    (24+256-235)<<8, // 6 -> 152 * 360 / 256 degré
};


// ---- diagnostic du couplage entre PWM capteur de couple (50 kHz) et VADC (19 kHz) ----
#define DEBUG_TORQUE_PHASE (0) // 1 = capture la phase du timer couple au démarrage PWM; 0 = désactivé
#if (DEBUG_TORQUE_PHASE == (1))
volatile uint16_t debug_torque_phase_at_start = 0; // valeur du timer PWM_TORQUE_TIMER_HW (0..1279) juste avant GSC80
#endif

// use in hall irq to capture pattern and timestamp
typedef union __attribute__((aligned(4))) {
    struct {
        uint16_t ticks;     // timestamp (16 bits)
        uint8_t  pattern;   // hall pattern (3 bits utiles)
        uint8_t  flags;     // réservé (ex: sens, erreur, etc.)
    };
    uint32_t raw;           // accès 32 bits atomique
} hall_sample_t;
volatile hall_sample_t hall_irq_sample;   // mis à jour dans ISR HALL
// A new Hall event is detected with a sequence number stored in the byte 'flags' of the same 32 bits word as the timestamp and the pattern:
// - the POSIF irq increments ui8_hall_seq_irq and writes the whole word in one atomic 32 bits store;
// - ISR0 reads the word once (atomic) and compares its sequence number with the last one it processed (ui8_hall_seq_isr0).
// Each variable is written by one single interrupt only, so there is no flag to clear and no race (the former boolean flag could lose an event if the Hall irq
// occured between the reading of the sample and the clearing of the flag in ISR0). The cost in the interrupts is lower than with the flag.
static uint8_t ui8_hall_seq_irq = 0;   // written only by POSIF0_0_IRQHandler
static uint8_t ui8_hall_seq_isr0 = 0;  // written only by CCU80_0_IRQHandler (ISR0)
volatile uint16_t debug_hall_events_missed = 0; // number of Hall events overwritten before ISR0 could process them (should stay 0)

// Hall positions in Q8.8
// Position rotorique in Q8.8 et vitesse en Q16.16
typedef int32_t q16_16_t; // (signed) (16 bits for decimal, 16bits for unit, 1 unit = 360/256 = 1.4°)
/* Q8.8 typedefs */
typedef int16_t q8_8_t;     // valeur signée Q8.8 (−128..+127.996) si on veut signed
typedef uint16_t uq8_8_t;   // valeur non signée Q8.8 (0..255.996) pour index / LUT

// for hall position (pattern , sector, angle 
uint8_t ui8_curr_hall_pattern = 0;
uq8_8_t ui16_curr_base_angle_q8_8 = 0;  // position of hall at the begin of the current sector
uint16_t ui16_prev_base_angle_q8_8 = 0;          // position of hall at the begin of previous sector (valid only after a  second transition and if seq is OK)
uint8_t ui8_curr_sector = 0; //
uint8_t ui8_prev_sector = 0; 
volatile uint8_t ui8_hall_sensors_state = 0; // name used by ebike_app.c to identify ui8_curr_hall_pattern; added here for compatibility
uint16_t hall_pattern_error_counter = 0; // to debug only
bool motor_just_starting = true;    // is also set on true each time motor is enabled
bool valid_prev_hall_ticks = false; // is also set on false each time motor is enabled


    

uint8_t hall_reference_angle = 0 ; // !! Is not in Q8_8 but only in uint8 ;This value is initialised in ebike_app.c with DEFAULT_HALL_REFERENCE_ANGLE and m_config.global_offset_angle 
// Hall offset for current Hall state; This offset is added in the interpolation process (so based also on the erps)
// the value is in ticks = usec ; we need  about 60 usec : 
//     55usec = delay between measuring at begin of ISR0 and applying PWM change at end of PWM cycle;
//     There is also some delay in hall sensor but it is probably included in hall calibration process
// based on the regression tests, there should probably be a correction of about 2 depending it is a rising or a falling edge of hall pattern
// still this should have only a small impact
//uint8_t ui8_hall_counter_offset = 60;  !! currently not used in PLL interpol !!!!!!!!!!!!!

// to calculate Id and optimise lead angle
uint16_t ui16_angle_for_id_prev_q8_8; // rotor angle (no lead) estimated at the ADC sampling instant (PWM mid point); set in ISR0, used by Park in ISR1
// Compensation added to this angle, in 1/16 of a PWM angle step (8 = half a step, 16 = one step, negative allowed); change it with ucProbe.
// Default 0: the PLL angle published in ISR0 already looks ahead by about half a PWM period on average (hall events are handled up to one PWM period late).
// To tune: at 2 speeds (e.g. 150 and 350 erps) the best cordic_offset must not depend on speed.
volatile int16_t i16_park_comp_x16 = 0;

// ---- Phases used for the Clarke transform: only 2 of the 3 ADC phase currents are used ----
// The ADC samples at the peak of the center aligned counter (PWM mid point). For a phase with compare value CR, the usable window
// around the peak is about (PWM_COUNTER_MAX - CR) - dead time: the phase with the HIGHEST CR has the shortest window (none at high duty).
// ISR0 flags this phase for the next cycle and ISR1 computes alpha/beta from the 2 other ones (Iu + Iv + Iw = 0).
// Which phase is excluded can be changed on the fly with ucProbe (ui8_adc_exclude_rank) to find the best choice:
//   0 = phase with the HIGHEST CR (default), 1 = phase with the LOWEST CR, 2 = phase with the MIDDLE CR.
// Compare debug_id_var_q7 / debug_iq_var_q7 at high duty for the 3 values: the best one has the lowest noise.
// When the best rank is known, this can be simplified back to a fixed choice.
#define ADC_EXCLUDE_RANK_DEFAULT  (0)
volatile uint8_t ui8_adc_exclude_rank = ADC_EXCLUDE_RANK_DEFAULT;
volatile uint8_t ui8_adc_phase_excluded = 0; // phase NOT used by ISR1 for the current sample: 1 = U, 2 = V, 3 (or 0) = W
volatile uint16_t ADC_Bias_Iu = 1 << 11; // ADC is 12 bits, 0 = mid point 
volatile uint16_t ADC_Bias_Iv = 1 << 11; // ADC is 12 bits, 0 = mid point 
volatile uint16_t ADC_Bias_Iw = 1 << 11; // ADC is 12 bits, 0 = mid point 

// used in systick to optimise lead angle based on average Id, Iq
volatile int32_t i32_id_sum = 0;     // accumulate Id to use an average in systick based on 64 values
volatile int32_t i32_iq_sum = 0;     // idem for Iq
volatile uint8_t ui8_id_iq_counter = ID_IQ_COUNTER; // 64 ; used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 19000/200 = 95 measurements

// to debug or used with cordic
int16_t I_u; // to check current in each phase
int16_t I_v;
int16_t I_w;
int16_t I_t;



// for current calculation
uint32_t ui32_adc_battery_current_15b = 0; // value from adc
volatile uint8_t ui8_adc_battery_current_filtered = 0; // current in adc10 bits units (= IIR on about 32 PWM cycles)

// IIR on the battery current (alpha = 1/32); 5 extra bits to avoid truncation errors
static int32_t i32_adc_battery_current_iir_q5 = 0;

// for security checks ; shared with systick.c
// IIR of |I|² = alpha² + beta² (Clarke), in ADC 12 bits counts²; |I| = peak amplitude of the phase currents
volatile uint32_t ui32_Imag2_filt = 0;
volatile uint32_t ui32_Imag2_reg = 0; // shorter filter, for the duty regulation

// For security checks : Flags fault shared with ebike.c
volatile bool fault_phase_current_peak = false;
volatile bool fault_idc_fast = false;
volatile uint32_t ui32_mon_idc_max_15b = 0; // road monitor: peak of Idc, reset in systick.c
volatile bool fault_comparator = false; // set by the VADC comparator interrupt (battery current above the hardware limit); never cleared

// check which permutation are valid
uint8_t debug_permutation = 0; // this field was used to test (with ucProbe) different permutation of I1,I2,I3 with IU, Iv,IW
                            // using this requires to uncomment some lines in ISR1

// to debug time spent in irq0 and irq1
volatile uint16_t debug_time_ccu8_irq0 = 0;

uint16_t irq0_min = 0xFFFF;
uint16_t irq0_max = 0;
uint16_t irq1_min = 0xFFFF;
uint16_t irq1_max = 0;

volatile int32_t debug_id = 0;
volatile int32_t debug_iq = 0;
volatile int32_t debug_I1 = 0;
volatile int32_t debug_I2 = 0;
volatile int32_t debug_I3 = 0;
int32_t volatile debug_Iu;
int32_t volatile debug_Iv;
int32_t volatile debug_Iw;
int32_t volatile debug_Iuvw;
volatile int32_t debug_id_var_q7 = 0; // noise of the raw Id = variance in ADC counts² x 128 (divide by 128); used to compare settings (see DEBUG_PHASE_CURRENTS)
volatile uint32_t ui32_Imag2_max = 0; // peak of |I|² (alpha² + beta², ADC counts² 12 bits) seen in irq1 since it was reset; write 0 with ucProbe to reset; peak phase current in counts = sqrt(value); includes the 5.4 kHz parasitic tone (about 26 counts) (see DEBUG_PHASE_CURRENTS)
volatile int32_t debug_iq_var_q7 = 0; // same for Iq

// ---- noise diagnostics of the raw ADC results (see the test procedure, step 1) ----
#define DEBUG_NOISE_CAPTURE (0) // 1 = 256-sample capture of the raw ADC results, analysed in main (2 KB of RAM, a few cycles in irq1 only while capturing); set to 0 in normal use
#if (DEBUG_NOISE_CAPTURE == (1))
#define CAP_LEN 256 // must stay 256 (the >> 4 and >> 20 below assume it)
volatile uint8_t debug_cap_state = 0;        // ucProbe: write 1 to arm; 2 = capturing in irq1, 3 = captured and analysed by main (about 0.2 s), 4 = results ready and buffer replayed in loop in debug_rep_word (write 1 again to repeat)
volatile int16_t debug_cap_buf[4][CAP_LEN];  // raw ADC results (12 bits): [0] = I1 (Iu), [1] = I2 (Iv), [2] = I3 (Iw), [3] = Idc; one sample per PWM period (256 samples = 13.4 ms)
volatile int32_t debug_cap_mean_q8[4];       // mean of each channel in ADC counts x 256 (= the bias of the channel)
volatile int32_t debug_cap_cov_x16[10];      // covariance matrix in counts² x 16, order: 11 12 13 14 22 23 24 33 34 44 (1 = I1, 2 = I2, 3 = I3, 4 = Idc); sigma = sqrt(cov_x16 / 16)
volatile int32_t debug_cap_var_sum_x16;      // variance of I1 + I2 + I3 in counts² x 16 (if the 3 noises were independent it would be 11 + 22 + 33)
volatile int32_t debug_cap_ac1_x16[4];       // lag-1 autocovariance of each channel (counts² x 16): about equal to the variance = slow noise, about 0 = white noise, negative = fast noise
extern volatile uint32_t ui32_ms_counter;     // 1 kHz counter incremented in the SysTick handler (systick.c)
volatile uint16_t debug_cap_replay_ms = 250; // replay period in msec: one sample is published every debug_cap_replay_ms; 0 = no replay
volatile uint32_t debug_rep_word;            // replay: ONE 32 bits word (read atomically by ucProbe) = index (bits 0-7) | dev1 (8-15) | dev2 (16-23) | dev3 (24-31), dev = signed 8 bits = raw I1, I2, I3 - round(debug_cap_mean_q8 / 256)

// Analysis of the capture, called by main (via capture_3_phase_current_offset) at each pass while debug_cap_state == 3.
// It is cut in small steps (CAP_STEP samples per call, about 0.1 msec, no 64 bit multiplication except one per sample) so that main is never blocked
// and the stack usage stays tiny (all the working variables are static). At the end debug_cap_state = 4.
#define CAP_STEP 32
static uint8_t ui8_ana_pass = 0;      // 0 = means, 1 = covariances
static uint16_t ui16_ana_i = 0;
static int32_t i32_ana_sum[4];
static int32_t i32_ana_dp[4];
static int64_t i64_ana_cov[10];
static int64_t i64_ana_ac[4];
static int64_t i64_ana_vs;

static void debug_noise_analyze_reset(void) { // clears a partial analysis (when a new capture is armed before the end of the previous analysis)
    if ((ui8_ana_pass != 0) || (ui16_ana_i != 0)) {
        ui8_ana_pass = 0; ui16_ana_i = 0; i64_ana_vs = 0;
        for (uint8_t c = 0; c < 4; c++) { i32_ana_sum[c] = 0; i32_ana_dp[c] = 0; i64_ana_ac[c] = 0; }
        for (uint8_t k = 0; k < 10; k++) i64_ana_cov[k] = 0;
    }
}

static void debug_noise_analyze_step(void) {
    static const uint8_t pa[10] = {0, 0, 0, 0, 1, 1, 1, 2, 2, 3};
    static const uint8_t pb[10] = {0, 1, 2, 3, 1, 2, 3, 2, 3, 3};
    for (uint8_t n = 0; n < CAP_STEP; n++) {
        if (ui8_ana_pass == 0) {
            for (uint8_t c = 0; c < 4; c++) i32_ana_sum[c] += debug_cap_buf[c][ui16_ana_i];
        } else {
            int32_t d[4];
            for (uint8_t c = 0; c < 4; c++) {
                int32_t v = (((int32_t) debug_cap_buf[c][ui16_ana_i] << 8) - debug_cap_mean_q8[c]) >> 4; // deviation in counts x 16
                if (v > 16383) v = 16383; else if (v < -16383) v = -16383; // +/- 1023 counts max, so that the products fit in 32 bits
                d[c] = v;
            }
            for (uint8_t k = 0; k < 10; k++) i64_ana_cov[k] += d[pa[k]] * d[pb[k]]; // 32 bits product (max 2.7e8) added to a 64 bits accumulator
            int32_t ds = d[0] + d[1] + d[2];
            i64_ana_vs += (int64_t) ds * ds;
            if (ui16_ana_i > 0) { for (uint8_t c = 0; c < 4; c++) i64_ana_ac[c] += d[c] * i32_ana_dp[c]; }
            for (uint8_t c = 0; c < 4; c++) i32_ana_dp[c] = d[c];
        }
        if (++ui16_ana_i >= CAP_LEN) {
            ui16_ana_i = 0;
            if (ui8_ana_pass == 0) {
                for (uint8_t c = 0; c < 4; c++) { debug_cap_mean_q8[c] = i32_ana_sum[c]; i32_ana_sum[c] = 0; } // sum of 256 samples = mean x 256
                ui8_ana_pass = 1;
            } else {
                // sums of (counts x 16)² = counts² x 256 x CAP_LEN ; we want counts² x 16 => >> 12
                for (uint8_t k = 0; k < 10; k++) { debug_cap_cov_x16[k] = (int32_t) (i64_ana_cov[k] >> 12); i64_ana_cov[k] = 0; }
                for (uint8_t c = 0; c < 4; c++) { debug_cap_ac1_x16[c] = (int32_t) (i64_ana_ac[c] >> 12); i64_ana_ac[c] = 0; i32_ana_dp[c] = 0; }
                debug_cap_var_sum_x16 = (int32_t) (i64_ana_vs >> 12);
                i64_ana_vs = 0;
                ui8_ana_pass = 0;
                debug_cap_state = 4;
                return;
            }
        }
    }
}

// Replay of the capture for a slow logger (ucProbe): when the results are ready (state 4) the samples are published one by one, in a loop, one every debug_cap_replay_ms.
// A single 32 bits word is published (a logger reads the variables one after the other, so values spread over several variables are not coherent).
// The buffer does not change while the state is 4, so the loops give the same values: the holes of one loop can be filled by the next one and the duplicates removed with the index.
// Decoding: raw Ik = ((debug_cap_mean_q8[k-1] + 128) >> 8) + (int8_t) (debug_rep_word >> (8 * k)), k = 1..3
static void debug_cap_replay_step(void) {
    static uint32_t ui32_next_ms = 0;
    static uint16_t ui16_rep = 0;
    uint16_t ui16_period = debug_cap_replay_ms;
    if (ui16_period == 0) return;
    uint32_t ui32_now = ui32_ms_counter;
    if ((int32_t) (ui32_now - ui32_next_ms) < 0) return;
    ui32_next_ms = ui32_now + ui16_period;
    uint32_t ui32_word = ui16_rep;
    for (uint8_t c = 0; c < 3; c++) {
        int32_t i32_dev = (int32_t) debug_cap_buf[c][ui16_rep] - ((debug_cap_mean_q8[c] + 128) >> 8);
        if (i32_dev > 127) i32_dev = 127; else if (i32_dev < -128) i32_dev = -128;
        ui32_word |= ((uint32_t) i32_dev & 0xFFU) << (8U * (c + 1U));
    }
    debug_rep_word = ui32_word;
    if (++ui16_rep >= CAP_LEN) ui16_rep = 0;
}
#endif



int32_t volatile debug_Ialpha;
int32_t volatile debug_Ibeta;
int32_t volatile debug_angle;
int32_t volatile debug_va ; // to debug
int32_t volatile debug_vb ; // to debug
int32_t volatile debug_vc ;  // to debug
uint8_t cordic_offset =158;
int32_t debug_id_accum = 0;
int32_t debug_iq_accum = 0;
uint8_t debug_id_filter = 6;
int32_t volatile debug_foc = 0; 
int32_t debug_cordic_angle = 0;
int32_t debug_cordic_offset = 0;   
int32_t debug_raw_id = 0;
int32_t debug_raw_iq = 0;
int32_t debug_i32_Iu1 = 0;
int32_t debug_i32_Iv1 = 0;
int32_t debug_i32_Iw1 = 0;
int32_t debug_i_avg = 0;


// to debug isr 
volatile uint32_t debug_isr1_timer_start = 0;
volatile uint32_t debug_isr1_timer_end = 0;
volatile uint32_t debug_isr0_timer_start = 0;
volatile uint32_t debug_isr0_timer_end = 0;

//to check that adc conversion has been done when reading
volatile uint32_t ui32_adc_conversion_gr0 = 0;  
volatile uint32_t ui32_adc_conversion_gr1 = 0;


//+++++++++++++++  for cadence (and torque when spider logic is used)
// new wheel and cadence variables : moved to systick.c
// =============== VARIABLES PARTAGÉES =============== 
//volatile uint32_t ui32_pwm_ticks = 0;          // compteur soft 19kHz
//volatile uint32_t ui32_cadence_last_ticks[6] = {0};   // timestamps pédalage (codes 0..5)
//volatile uint32_t ui32_wheel_last_pwm_ticks = 0; // dernier front roue (ui32_pwm_ticks)

/****************************************************************************/
/*
    * - New pedal start/stop detection Algorithm (by MSpider65) -
    *
    * Pedal start/stop detection uses both transitions of both PAS sensors
    * ui8_temp stores the PAS1 and PAS2 state: bit0=PAS1,  bit1=PAS2
    * Pedal forward ui8_temp sequence is: 0x01 -> 0x00 -> 0x02 -> 0x03 -> 0x01
    * After a stop, the first forward transition is taken as reference transition
    * Following forward transition sets the cadence to 7RPM for immediate startup
    * Then, starting from the second reference transition, the cadence is calculated based on counter value
    * All transitions are a reference for the stop detection counter (4 time faster stop detection):
    */


//  -------- TABLE DE TRANSITION QUADRATURE 16→CODE -------------
//   index = (prev<<2) | curr
//   prev,curr ∈ [0..3] → 16 combinaisons possibles
//   mapping :
//     reverse : 00->01 (1), 01->11 (7), 11->10 (14), 10->00 (8)  ; table filled with 4
//     forward : 00->10 (2), 10->11 (11), 11->01 (13), 01->00 (4) ; table filled with 0...3
//     no-change / invalid : autres cas                           ; table filled with 5
const uint8_t ui8_cadence_transpose[16] = {
    /*0*/ 5,  /*1*/ 4,  /*2*/ 0,  /*3*/ 5,
    /*4*/ 3,  /*5*/ 5,  /*6*/ 5,  /*7*/ 4,
    /*8*/ 4,  /*9*/ 5,  /*10*/5,  /*11*/1,
    /*12*/5,  /*13*/2,  /*14*/4,  /*15*/5
};


        
// this function has to be called in ISR0 or ISR1 (at 19kHz) to collect the data that are processed in a systick irq at 1kHz
static inline __attribute__((always_inline))  void collect_wheel_cadence_data(){
    static uint8_t ui8_prev_cadence_state = 0;   // 2 bits combinés prev A/B
    static uint8_t ui8_prev_wheel_state = 0;
        
    ui32_pwm_ticks++; // incrément soft timer 32 bits
    // --- wheel sensor ---
    uint8_t ui8_wheel_state = (uint8_t) XMC_GPIO_GetInput(IN_SPEED_PORT, IN_SPEED_PIN);
    if (!ui8_prev_wheel_state && ui8_wheel_state) {
        ui32_wheel_last_pwm_ticks = ui32_pwm_ticks; // rising edge
    }
    ui8_prev_wheel_state = ui8_wheel_state;

    // --- cadence sensor  (2 bits) ---
    uint8_t ui8_cadence_state = (uint8_t) (XMC_GPIO_GetInput(IN_PAS1_PORT, IN_PAS1_PIN ) | 
                                    ( XMC_GPIO_GetInput(IN_PAS2_PORT, IN_PAS2_PIN ) <<1 ));
    if ( ui8_cadence_state != ui8_prev_cadence_state) {
        uint8_t ui8_cadence_idx = ((ui8_prev_cadence_state << 2) | ui8_cadence_state) & 0x0F;
        uint8_t ui8_cadence_code = ui8_cadence_transpose[ui8_cadence_idx];
        ui32_cadence_last_ticks[ui8_cadence_code] = ui32_pwm_ticks; // enregistre l’instant du code
        if (ui8_cadence_idx == 1U) { // Only one of the 4 backward transitions is counted
            ui16_cadence_reverse_ref_counter++;
        }
        ui8_prev_cadence_state = ui8_cadence_state;
    }    
}

// used to calculate hall angles based of linear regression of all ticks intervals
// are filled in irq0 and transmitted in ebike_app.c using segger_rtt_print 
#if ( GENERATE_DATA_FOR_REGRESSION_ANGLES == (1) )
uint16_t ticks_intervals[8]; // ticks intervals between 2 pattern changes;
uint8_t ticks_intervals_status; // 0 =  new data can be written; 1 data being written; 2 all data written, must be transmitted
#endif



/*
inline __attribute__((always_inline)) uint32_t filtering_function(uint32_t ui32_temp_15b , uint32_t ui32_filtered_15b , uint32_t alpha){
    uint32_t ui32_temp_new = ui32_temp_15b * (16U - alpha);
    uint32_t ui32_temp_old =  ui32_filtered_15b * alpha;
    uint32_t ui32_filtered_value = ((ui32_temp_new + ui32_temp_old + (8)) >> 4);                    
    if (ui32_filtered_value == ui32_filtered_15b) {
        if (ui32_filtered_value < ui32_temp_15b)
            ui32_filtered_value++;
        else if (ui32_filtered_value > ui32_temp_15b)
            ui32_filtered_value--;
    }
    return ui32_filtered_value ;                  
}
*/


void VADC0_G0_0_IRQHandler() {  // VADC is configured to compare the total current (12bits) with "1000" and generate an irq
    XMC_VADC_GROUP_ChannelClearEvent(VADC_G0, VADC_I4_CHANNEL); // acquitte l'événement du canal Idc
    // A flag is used instead of a read-modify-write of ui8_m_system_state in an interrupt (an update could be lost or could overwrite a bit set
    // at the same time in ebike_app.c). ebike_app.c sets ERROR_BATTERY_OVERCURRENT from this flag and does not restart the motor while it is set.
    ui8_current_protection_code = CPROT_FATAL_COMPARATOR; // code for the display (one byte: atomic)
    fault_comparator = true;
    // disable the motor
    ui8_motor_enabled = 0;
    motor_disable_pwm();
}

// Lecture atomique et rapide des Halls
__STATIC_INLINE uint8_t read_hall_pattern(void)
{
    // Supposons que HALL0, HALL1, HALL2 sont sur le même port
    uint32_t portval = IN_HALL0_PORT->IN;  // lecture unique du port
    // Extraction et positionnement exact des bits
    uint8_t pattern = 0;
    pattern |= (uint8_t)((portval >> IN_HALL0_PIN) & 1);      // Hall0 -> bit 0
    pattern |= (uint8_t)((portval >> IN_HALL1_PIN) & 1) << 1; // Hall1 -> bit 1
    pattern |= (uint8_t)((portval >> IN_HALL2_PIN) & 1) << 2; // Hall2 -> bit 2
    return pattern;
}

// ---- diagnostic of the latency of the Hall irq (read only: it does not change the behavior; costs about 20 cycles in the Hall irq) ----
// The timer HALL_SPEED_TIMER is configured in capture mode on event 0. If this event is the Hall change, the capture registers hold the exact time of the event.
// Latency = (time read by software in the irq) - (hardware captured time) : irq entry + the time the interrupts were masked (e.g. by a division) + higher priority irq.
// Use with ucProbe: look at debug_hall_cap_cv[0..3] and debug_hall_latency_* ; if the latency is large (about a Hall sector) or random,
// change debug_hall_cap_index (0..3) to the register that follows the software time stamp, or the event 0 is not the Hall event.
#define DEBUG_HALL_LATENCY (0) // 1 = measure the latency; set to 0 in normal use
#if (DEBUG_HALL_LATENCY == (1))
volatile uint8_t debug_hall_cap_index = 1;        // capture register compared with the software time stamp (0..3); tests showed that it is register at index 1 that is used for capture
volatile uint16_t debug_hall_cap_cv[4];           // raw capture registers (16 bits) read at the last Hall event
volatile uint16_t debug_hall_latency_last_us = 0; // last latency in usec (timer ticks are 1 usec)
volatile uint16_t debug_hall_latency_max_us = 0;  // maximum latency since the last reset: write 0 with ucProbe to reset
volatile uint32_t debug_hall_latency_bins[4];     // number of events with a latency of 0-1, 2-3, 4-7, 8 or more usec (the last bin also receives a wrong capture register)
#endif

#define HALL_CAPTURE_INDEX (1U) // capture register that holds the timer value at the last Hall edge (validated by DEBUG_HALL_LATENCY)
// this irq callback occurs when posif detects a new pattern 
__RAM_FUNC void POSIF0_0_IRQHandler(){
    hall_sample_t s;

    //s.ticks   =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW); // Capture time stamp 
    s.ticks   = (uint16_t) XMC_CCU4_SLICE_GetCaptureRegisterValue(HALL_SPEED_TIMER_HW, HALL_CAPTURE_INDEX); // hardware time stamp of the edge 
    s.pattern = read_hall_pattern() ;// capture hall pattern
    s.flags   = ++ui8_hall_seq_irq; // sequence number: ISR0 detects a new event when it differs from the last one it processed
    // Écriture atomique unique sur 32 bits
    hall_irq_sample.raw = s.raw;
    #if (DEBUG_HALL_LATENCY == (1))
     {   // after the publication of the sample, so that the diagnostic never delays the data used by ISR0
         uint16_t ui16_now = (uint16_t) XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW);
         uint16_t ui16_latency = (uint16_t) (ui16_now - s.ticks); // now = ISR entry latency + publication time
         debug_hall_latency_last_us = ui16_latency;
         if (ui16_latency > debug_hall_latency_max_us) debug_hall_latency_max_us = ui16_latency;
         debug_hall_latency_bins[(ui16_latency < 2U) ? 0U : ((ui16_latency < 4U) ? 1U : ((ui16_latency < 8U) ? 2U : 3U))]++;
     } 
    #endif
//    #if (DEBUG_HALL_LATENCY == (1))
//    {   // after the publication of the sample, so that the diagnostic never delays the data used by ISR0
//        for (uint8_t ui8_i = 0; ui8_i < 4; ui8_i++) debug_hall_cap_cv[ui8_i] = (uint16_t) XMC_CCU4_SLICE_GetCaptureRegisterValue(HALL_SPEED_TIMER_HW, ui8_i);
//        uint16_t ui16_latency = (uint16_t) (s.ticks - debug_hall_cap_cv[debug_hall_cap_index & 3U]);
//        debug_hall_latency_last_us = ui16_latency;
//        if (ui16_latency > debug_hall_latency_max_us) debug_hall_latency_max_us = ui16_latency;
//        debug_hall_latency_bins[(ui16_latency < 2U) ? 0U : ((ui16_latency < 4U) ? 1U : ((ui16_latency < 8U) ? 2U : 3U))]++;
//    }
//    #endif
}

// +++++++++++++    to calibrate ++++++++++++++++
uint8_t hall_calib_state = HALL_TO_CALIBRATE;
uint32_t hall_cal_sum[6];
uint16_t hall_cal_count[6];
uint16_t hall_cal_total_count;

// to debug
uint16_t base_angle_0;
uint16_t base_angle_1;
uint16_t base_angle_2;
uint16_t base_angle_3;
uint16_t base_angle_4;
uint16_t base_angle_5;
uint16_t sector_angle_0;
uint16_t sector_angle_1;
uint16_t sector_angle_2;
uint16_t sector_angle_3;
uint16_t sector_angle_4;
uint16_t sector_angle_5;

// function to call in main loop or every 25msec
void hall_calibrate(){
    if (hall_calib_state == HALL_MEASURED){
        uint32_t avg_duration[6];
        uint32_t total_duration = 0;
        uint16_t sector_angle[6] ; // angle in q8.8 (65356=360°) in this sector (begin with this index)
        uint16_t base_angle[6];    // angle at the begin of the sector

        // --- Moyenne par secteur ---
        for (int i = 0; i < 6; i++) {
            if (hall_cal_count[i] == 0) avg_duration[i] = 1; // éviter div0
            else avg_duration[i] = hall_cal_sum[i] / hall_cal_count[i];
            total_duration += avg_duration[i];
        }
    
        if (total_duration == 0) {
            hall_calib_state = HALL_CALIBRATION_ERROR; // sécurité
            return;
        }    
        // --- Calcul des angles Q16 (0..65536 = 360°) ---
        int32_t offset =  24<<8;
        uint32_t accum_angle = (uint32_t) offset; // 24 to match current tabel ; 32 bits because the sum reaches 65536 + offset (it overflowed in an int16_t; the casts to uint16_t hid it)
        for (int i = 0; i < 6; i++) {
            // sector_angle[i] proportionnel à avg_duration[i] / total_duration
            sector_angle[i] = (uint16_t)((avg_duration[i] * 65536u) / total_duration);
            base_angle[i] = (uint16_t)accum_angle;
            accum_angle += sector_angle[i];
        }
        // --- Corriger le dernier secteur pour compenser arrondi ---
        if (accum_angle != (65536u + (uint32_t) offset))  {
            uint32_t diff = 65536u + (uint32_t) offset - accum_angle; // lost by the integer divisions (0 to 5)
            sector_angle[5] = (uint16_t)((uint32_t) sector_angle[5] + diff);
        }
        // fast copy in table used by iSR
        for (int i = 0; i < 6; i++) {
            ui16_sector_angle_q8_8[i] = sector_angle[i];
            ui16_base_sector_q8_8[i] = base_angle[i];
        }
        hall_calib_state = HALL_CALIBRATED;
        
        // to debug
        base_angle_0 = (base_angle[0] + 128) >> 8;
        base_angle_1 = (base_angle[1] + 128) >> 8;
        base_angle_2 = (base_angle[2] + 128) >> 8;
        base_angle_3 = (base_angle[3] + 128) >> 8;
        base_angle_4 = (base_angle[4] + 128) >> 8;
        base_angle_5 = (base_angle[5] + 128) >> 8;
        sector_angle_0 = sector_angle[0];
        sector_angle_1 = sector_angle[1];
        sector_angle_2 = sector_angle[2];
        sector_angle_3 = sector_angle[3];
        sector_angle_4 = sector_angle[4];
        sector_angle_5 = sector_angle[5];
    }
}
// ++++++++++++++ end for calibrate ++++++++++++++


// =========  filtrage sans reliquat du au calcul en entier =========
//int32_t diff = omega_mech - i32_omega_est X256;
//int32_t delta = diff >> OMEGA_ALPHA_SHIFT;
//if (delta == 0 && diff != 0)  delta = (diff > 0) ? 1 : -1;
//i32_omega_est X256 += delta;


void capture_3_phase_current_offset(){  // called by main
    // when motor is not running since 50 msec (based on ui8_motor_enabled) we update the ADC bias for Iu, iv, iW
    #define ADC_BIAS_SHIFT (9)
    #define SHIFT_BIAS_CURRENT_LPF 8
    #define LPF_ROUND (1UL << (SHIFT_BIAS_CURRENT_LPF - 1))
    #define BIAS_ROUND (1UL << (ADC_BIAS_SHIFT - 1))


    static uint32_t ui32_ADC_Bias_Iu = 1<<(11+ADC_BIAS_SHIFT); // variable are shifted to increase accuracy
    static uint32_t ui32_ADC_Bias_Iv = 1<<(11+ADC_BIAS_SHIFT);
    static uint32_t ui32_ADC_Bias_Iw = 1<<(11+ADC_BIAS_SHIFT);
    #if (DEBUG_NOISE_CAPTURE == (1))
    if (debug_cap_state == 3) debug_noise_analyze_step(); else if (debug_cap_state == 4) debug_cap_replay_step(); else debug_noise_analyze_reset(); // capture done in irq1: the means and covariances are computed here in small steps (not in the irq)
    #endif
    // first when motor is not running, update adc bias
    // (but not during BIAS_CAPTURE_DELAY_MS after the motor was disabled: the currents of the windings are still decaying)
    #define BIAS_CAPTURE_DELAY_MS 50
    static uint32_t ui32_last_motor_enabled_ms = 0;
    if (ui8_motor_enabled != 0) ui32_last_motor_enabled_ms = ui32_ms_counter;
    if ((ui8_motor_enabled == 0) && ((ui32_ms_counter - ui32_last_motor_enabled_ms) >= BIAS_CAPTURE_DELAY_MS)) {
            //ADC sequences - Iw -> Iv -> Iu  = default sequence set in ISR0
            //    VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            //    VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL); 
            // tests on Id Iq shows that Iu=I1, Iv= I2, Iw=I3 for this setting of alias !!!!!
        // I1, I2, I3 = results of the 1st, 2nd and 3rd conversion (alias set in adc.c; the alias switch in ISR0 is commented out).
        // With the names of the alias macros the 1st conversion is IW, the 2nd IV and the 3rd IU (see the 'default' case of the old alias switch in ISR0),
        // BUT tests on Id/Iq showed that the firmware must use Iu = I1, Iv = I2, Iw = I3 (permutation 0, with cordic_offset = 158; see ISR1).
        // So these names are the firmware convention, not the physical names: do NOT rename or reorder them without testing Id/Iq again and recalculating cordic_offset.
        uint32_t I1 = VADC_I1_GROUP->RESD[VADC_I1_RESULT_REG]&0x0FFF; // used as Iu
        uint32_t I2 = VADC_I2_GROUP->RESD[VADC_I2_RESULT_REG]&0x0FFF; // used as Iv
        uint32_t I3 = VADC_I3_GROUP->RESD[VADC_I3_RESULT_REG]&0x0FFF; // used as Iw
        debug_I1 = I1; debug_I2 = I2; debug_I3 = I3;   
        // apply filter
        uint32_t Iu = I1 << ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iu = ((ui32_ADC_Bias_Iu * ((1UL << SHIFT_BIAS_CURRENT_LPF) - 1UL)) + Iu + LPF_ROUND) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iu = (uint16_t)((ui32_ADC_Bias_Iu + BIAS_ROUND) >> ADC_BIAS_SHIFT);
        uint32_t Iv = I2 <<ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iv = ((ui32_ADC_Bias_Iv * ((1UL << SHIFT_BIAS_CURRENT_LPF) - 1UL)) + Iv + LPF_ROUND) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iv = (uint16_t)((ui32_ADC_Bias_Iv + BIAS_ROUND) >> ADC_BIAS_SHIFT);
        uint32_t Iw = I3 << ADC_BIAS_SHIFT;
        ui32_ADC_Bias_Iw = ((ui32_ADC_Bias_Iw * ((1UL << SHIFT_BIAS_CURRENT_LPF) - 1UL)) + Iw + LPF_ROUND) >> SHIFT_BIAS_CURRENT_LPF;
        ADC_Bias_Iw = (uint16_t)((ui32_ADC_Bias_Iw + BIAS_ROUND) >> ADC_BIAS_SHIFT);
    }
}

// ++++++++++++   for park transfom when sinus table is used +++++++++++++++++
#define SIN_TABLE_SIZE      256
#define ANGLE_TO_INDEX_SHIFT 8  // 16 bits Q8.8 → 8 bits d'index (256)

__attribute__((aligned(4), section(".rodata"))) const int16_t sin_table[SIN_TABLE_SIZE] = {
    0,804,1608,2411,3212,4011,4808,5602,6393,7180,7962,8740,9512,10279,11039,11793,
12540,13279,14010,14733,15447,16151,16846,17531,18205,18868,19520,20160,20788,21403,22006,22595,
23170,23732,24279,24812,25330,25833,26320,26791,27246,27684,28106,28511,28899,29269,29622,29957,
30274,30572,30853,31114,31357,31581,31786,31972,32138,32286,32413,32522,32610,32679,32729,32758,
32767,32758,32729,32679,32610,32522,32413,32286,32138,31972,31786,31581,31357,31114,30853,30572,
30274,29957,29622,29269,28899,28511,28106,27684,27246,26791,26320,25833,25330,24812,24279,23732,
23170,22595,22006,21403,20788,20160,19520,18868,18205,17531,16846,16151,15447,14733,14010,13279,
12540,11793,11039,10279,9512,8740,7962,7180,6393,5602,4808,4011,3212,2411,1608,804,
0,-804,-1608,-2411,-3212,-4011,-4808,-5602,-6393,-7180,-7962,-8740,-9512,-10279,-11039,-11793,
-12540,-13279,-14010,-14733,-15447,-16151,-16846,-17531,-18205,-18868,-19520,-20160,-20788,-21403,-22006,-22595,
-23170,-23732,-24279,-24812,-25330,-25833,-26320,-26791,-27246,-27684,-28106,-28511,-28899,-29269,-29622,-29957,
-30274,-30572,-30853,-31114,-31357,-31581,-31786,-31972,-32138,-32286,-32413,-32522,-32610,-32679,-32729,-32758,
-32768,-32758,-32729,-32679,-32610,-32522,-32413,-32286,-32138,-31972,-31786,-31581,-31357,-31114,-30853,-30572,
-30274,-29957,-29622,-29269,-28899,-28511,-28106,-27684,-27246,-26791,-26320,-25833,-25330,-24812,-24279,-23732,
-23170,-22595,-22006,-21403,-20788,-20160,-19520,-18868,-18205,-17531,-16846,-16151,-15447,-14733,-14010,-13279,
-12540,-11793,-11039,-10279,-9512,-8740,-7962,-7180,-6393,-5602,-4808,-4011,-3212,-2411,-1608,-804
};

// Multiplication Q15
__RAM_FUNC static __attribute__((always_inline)) inline int16_t mult_q15(int16_t a, int16_t b)
{
    int32_t temp = (int32_t)a * (int32_t)b;
    temp += 0x4000;  // arrondi
    return (int16_t)(temp >> 15);
}

__RAM_FUNC static __attribute__((always_inline)) inline void park_transform_q15(int16_t Ialpha, int16_t Ibeta, uint16_t angle_q8_8,
                        int16_t *Id, int16_t *Iq)
{
    // Index dans la table
    uint16_t index = (angle_q8_8 >> ANGLE_TO_INDEX_SHIFT) & (SIN_TABLE_SIZE - 1);
    uint16_t cos_index = (index + (SIN_TABLE_SIZE / 4)) & (SIN_TABLE_SIZE - 1);

    int16_t sin_t = sin_table[index];
    int16_t cos_t = sin_table[cos_index];

    // Park transform
    int16_t Id_tmp = mult_q15(Ialpha, cos_t) + mult_q15(Ibeta, sin_t);
    int16_t Iq_tmp = mult_q15(Ibeta, cos_t) - mult_q15(Ialpha, sin_t);

    *Id = Id_tmp;
    *Iq = Iq_tmp;
}

// ---------------- PLL states and variables (used by ISR0 and by the pll functions below) ----------------
typedef enum { PLL_STATE_FREE=0, PLL_STATE_SMOOTHING, PLL_STATE_FREEZE } pll_state_e;


typedef struct {
    uint32_t ui32_phase_acc_q8_24;
    uint32_t ui32_phase_acc_max_q8_24;
    uint32_t ui32_pll_step_q8_24; // step to add at each PWM (include pll correction or not depending on the case); there is a test to avoid negative value
    uint32_t ui32_hall_step_q8_24; // step to add at each PWM based only on the speed on previous sector
    int32_t  i32_integrator_q8_19;
    uint32_t pwm_counter;          // compteur global PWM only for pll purpose (timeout of hall)
    uint32_t ui32_last_hall_pwm_count;  // compteur capturé au dernier front hall

    uint16_t ui16_last_hall_phase_q8_8;
    
    // smoothing variables
    pll_state_e pll_state;
    uint32_t ui32_smoothing_step_q8_24;
    uint32_t ui32_smoothing_remaining_q8_24;
    uint32_t ui32_catchup_remaining_q8_24;

    uint8_t  hall_transition_count; // to detect we got at lest 2 transitions to calculate the speed
} pll_state_t;

// used variable (3 pll functions + ISR0 reads the PLL step for the Park angle)
pll_state_t pll;
/* ---------------- Volatile / ISR shared ---------------- */
uint16_t g_pll_phase_q8_8 = 0; // is best position

// for field weakening (used in systick.c)
extern volatile uint8_t ui8_fw_reset_request;   

volatile uint32_t debug_us_2_fronts = 0;
volatile uint32_t debug_angle_2_fronts = 0;
// ************************************** begin of IRQ *************************
// *************** irq 0 of ccu8   
//   it takes between 5 and 18 usec (so less than 26 usec)
__RAM_FUNC void CCU80_0_IRQHandler(void)
{
    // to debug
    #define DEBUG_IRQO_TIME (0) // 1 = calculate the time spent in irq0

    static uint16_t ui16_prev_hall_ticks = 0;
    static uint8_t ui8_prev_hall_pattern = 0;
    static uint8_t ui8_adc_phase_excluded_next = 0; // computed in this ISR0 from the new PWM compare values; becomes active one PWM cycle later
    
    // to set flux position
    uint16_t ui16_angle_no_ref_no_lead_q8_8;
    uint16_t ui16_angle_no_lead_q8_8;  // angle based on Hall or hybrid with ref angle but no lead angle
    //uint16_t ui16_hall_angle_no_ref_no_lead_q8_8;
    
    uint8_t ui8_curr_hall_pattern_local = ui8_curr_hall_pattern;   // local copy just for faster processing
    
    // read irq data before reading current time stamp (to be sure that time now follow the ISR timestamp)
    hall_sample_t hall_isr_sample_local;
    hall_isr_sample_local.raw = hall_irq_sample.raw;// Lecture atomique (32 bits): timestamp, pattern and sequence number are consistent
    bool hall_event_pending_local = (hall_isr_sample_local.flags != ui8_hall_seq_isr0);
        
    // The currents sampled in this PWM cycle (ADC at mid point) were produced by the compare values loaded at the last valley,
    // i.e. computed in the previous ISR0. So the phase to exclude in ISR1 is the one flagged by the previous ISR0.
    ui8_adc_phase_excluded = ui8_adc_phase_excluded_next;

    #if (DEBUG_IRQO_TIME == (1))
    // get now timestamp
    uint16_t ui16_curr_ISR0_ticks = (uint16_t) (XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) ); // in usec because timer runs at 1 Mhz
    
    debug_isr0_timer_start = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
    //uint16_t curr_ticks = (uint16_t)(XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW));
    //uint8_t curr_pattern = ui8_curr_hall_pattern;
    //hall_sample_t hs_local = hall_irq_sample;     // lecture atomique

    if (motor_just_starting) {  // is true at first run and at each motor_enable
        motor_just_starting = false;
        ui16_g_duty_cycle = 0;
        ui8_fw_reset_request = 1; // field weakening: restart from 0 (done in systick.c)
        if (pll.ui32_hall_step_q8_24 == 0) { // speed unknown or null: (re)initialise; otherwise the PLL keeps tracking the rotor
            valid_prev_hall_ticks = false;
            ui8_curr_hall_pattern_local = read_hall_pattern();
            ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];               // get current sector
            ui16_curr_base_angle_q8_8 =  ui16_base_sector_q8_8[ui8_curr_sector] ;  // get current base angle
            ui8_prev_sector = (ui8_curr_sector>0) ? ui8_curr_sector-1 : 5;        // get previous sector
            ui8_prev_hall_pattern = ui8_curr_hall_pattern_local;
            ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
            pll_init(); // on initialise all PLL structure sur base de ui16_curr_base_angle_q8_8
        }
    }

    if (hall_event_pending_local) { // a new hall pattern occured (sequence number changed in hall ISR)
        uint8_t ui8_hall_events = (uint8_t) (hall_isr_sample_local.flags - ui8_hall_seq_isr0); // 1 normally
        if (ui8_hall_events > 1) debug_hall_events_missed += (uint16_t) (ui8_hall_events - 1); // only possible with 2 Hall events within one PWM period (glitch)
        ui8_hall_seq_isr0 = hall_isr_sample_local.flags;
        // ignore invalid patterns (0 or 7) and irq without a change of pattern (glitch on one input)
        if ((hall_isr_sample_local.pattern == 0) || (hall_isr_sample_local.pattern == 7)
                || (hall_isr_sample_local.pattern == ui8_prev_hall_pattern)) {
            hall_pattern_error_counter++;
            hall_event_pending_local = false;
        }
    }

    if (hall_event_pending_local) {
        // split hall ISR data (pattern & timestamp)
        uint16_t ui16_curr_hall_ticks = hall_isr_sample_local.ticks; // Extraction from ISR
        ui8_curr_hall_pattern_local = hall_isr_sample_local.pattern;  

        ui8_curr_sector = hall_to_sector[ui8_curr_hall_pattern_local];               // get current sector
        ui16_curr_base_angle_q8_8 =  ui16_base_sector_q8_8[ui8_curr_sector] ;  // get current base angle
        // get previous sector
        ui8_prev_sector = (ui8_curr_sector>0) ? ui8_curr_sector-1 : 5;
        //ui16_prev_base_angle_q8_8 = ui16_base_sector_q8_8[ui8_prev_sector];  // get base of previous sector
        
        // Vérification de séquence
        bool seq_ok = (ui8_curr_hall_pattern_local == expected_pattern_table[ui8_prev_hall_pattern]);

        // Calculate time and angle interval only when previous timestamp is valid and sequence is valid
        uint16_t ui16_us_between_2_hall_fronts = 0;
        uint16_t ui16_angle_between_2_hall_fronts = 0;
        if (valid_prev_hall_ticks && seq_ok) {
            ui16_us_between_2_hall_fronts = ui16_curr_hall_ticks - ui16_prev_hall_ticks;
            if (ui16_us_between_2_hall_fronts == 0) ui16_us_between_2_hall_fronts = 1; // avoid division by 0
            ui16_angle_between_2_hall_fronts = ui16_curr_base_angle_q8_8 - ui16_prev_base_angle_q8_8;
        }
        // call even when sequence is wrong or when no valid_ui16_prev_hall_ticks
        pll_on_hall_event(ui16_us_between_2_hall_fronts, (uint16_t) ui16_curr_base_angle_q8_8, ui16_angle_between_2_hall_fronts, seq_ok);       // gère phase, speed, timeout
        ui16_prev_hall_ticks = ui16_curr_hall_ticks;
        ui8_prev_hall_pattern = ui8_curr_hall_pattern_local;  // used to check the sequence
        ui16_prev_base_angle_q8_8 = ui16_curr_base_angle_q8_8;
        valid_prev_hall_ticks = true; // flag that says that we have a valid ticks
        
        // for debug
        debug_us_2_fronts = ui16_us_between_2_hall_fronts;
        debug_angle_2_fronts = (((uint32_t)ui16_angle_between_2_hall_fronts) * 360 ) >> 16;
        // check if hall calibration is required
        // speed is reliable only after 10 valid transitions without timeout (so no wrap of the 16 bits timer) and with a measured duration
        bool calib_speed_ok = (pll.hall_transition_count >= 10) && (ui16_us_between_2_hall_fronts != 0)
                              && (ui16_us_between_2_hall_fronts < DT_US_TO_CALIBRATE); // vitesse > 500 rpm
        if (!calib_speed_ok) {
            if (hall_calib_state == HALL_CALIBRATING) hall_calib_state = HALL_TO_CALIBRATE;
        } else if (hall_calib_state == HALL_TO_CALIBRATE) {
            hall_calib_state = HALL_CALIBRATING;
            hall_cal_total_count = 6*200;
            for(uint8_t i=0;i<6;i++) { hall_cal_sum[i]=0; hall_cal_count[i]=0; }
        } else if (hall_calib_state == HALL_CALIBRATING) {
            hall_cal_sum[ui8_prev_sector] += ui16_us_between_2_hall_fronts;
            hall_cal_count[ui8_prev_sector]++;
            hall_cal_total_count--;
            if (hall_cal_total_count == 0) hall_calib_state = HALL_MEASURED;
        }

    } // end of new hall front registerd in hall ISR

    ui8_curr_hall_pattern = ui8_curr_hall_pattern_local;
    
    // ---- incrémentation phase par step même si erreur séquence ----
    pll_on_pwm_tick();

    // ---- publication angle FOC/SVM ----
    ui16_angle_no_ref_no_lead_q8_8 = pll_get_angle_q8_8();
    ui16_angle_no_lead_q8_8 = ui16_angle_no_ref_no_lead_q8_8 + ((uint16_t)hall_reference_angle<<8);
    // Angle for Park (Id/Iq) in ISR1: rotor angle (without lead) at the ADC sampling instant (PWM mid point = half a PWM period after ISR0).
    // The PLL angle already looks ahead by about half a PWM period on average, so the default compensation is 0 (see i16_park_comp_x16).
    // pll.ui32_pll_step_q8_24 >> 16 = one PWM angle step in Q8.8 ; * comp / 16 = the compensation
    ui16_angle_for_id_prev_q8_8 = ui16_angle_no_lead_q8_8 + (uint16_t)(((int32_t)(pll.ui32_pll_step_q8_24 >> 16) * (int32_t) i16_park_comp_x16) / 16);
    // add lead angle
//    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (uint16_t)(ui8_g_foc_angle<<8);
    // here ui16_g_foc_angle_q8_8 is just based on hall velocity and a multiplicator (see systick).
    //ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + (ui16_g_foc_angle_q8_8);
    // here we use the lead angle based on a table on velocity and a correction to set Id around 0 
    uint16_t ui16_SVM_table_index_q8_8 = ui16_angle_no_lead_q8_8 + ui16_lead_total_q8_8;
    uint8_t ui8_lut_index = (uint8_t)(ui16_SVM_table_index_q8_8 >> 8);

    /*
    if (ui8_motor_enabled) {
        ui8_measured_phases = ui8_LUT_SECTOR_CASE[ui8_lut_index];
    } else {
        // take care that this must be the same sequence as used to calibrate the ADC offset (done when motor is not enabled)
        ui8_measured_phases = 3; // use default config for bias when motor is off
    }
    */
    
    /*
    // in case 1, use phase u and v, 2 = phase u and w ,  3 = phase v and w
    switch (ui8_measured_phases){
        case 1:
            //ADC sequences - Iu -> Iv -> Iw 
            VADC_G1->ALIAS = (((uint32_t)VADC_IW_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL);
        break;
        case 2:
            //ADC sequences - Iw -> Iu -> Iv 
            VADC_G1->ALIAS = (((uint32_t)VADC_IV_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IU_G0_CHANNEL);
        break;
        default:
            //ADC sequences - Iw -> Iv -> Iu
            VADC_G1->ALIAS = (((uint32_t)VADC_IU_G1_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IW_G1_CHANNEL);
            VADC_G0->ALIAS = (((uint32_t)VADC_IDC_CHANNEL << VADC_G_ALIAS_ALIAS1_Pos) | VADC_IV_G0_CHANNEL); 
        break;
    }
    */
    
    // fill the PWM parameters; 
    uint16_t temp_duty_cycle = (ui16_g_duty_cycle + 0x80) >> 8; // rounding
    uint8_t ui8_lut_index_A = (ui8_lut_index + 171) & 0xFF; // -120° = 256*2/3 ≈ 171
    int16_t svm_A = i16_LUT_SINUS[ui8_lut_index_A];
    uint32_t ui32_cr_U = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_A * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256;
    PHASE_U_TIMER_HW->CR1S = ui32_cr_U;
    
    uint8_t ui8_lut_index_B = ui8_lut_index ;
    int16_t svm_B = i16_LUT_SINUS[ui8_lut_index_B];    
    uint32_t ui32_cr_V = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_B * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256
    PHASE_V_TIMER_HW->CR1S = ui32_cr_V;
    
    uint8_t ui8_lut_index_C = (ui8_lut_index + 85) & 0xFF; // + 120°
    int16_t svm_C = i16_LUT_SINUS[ui8_lut_index_C];
    uint32_t ui32_cr_W = (uint32_t) (MIDDLE_SVM_TABLE + (( svm_C * temp_duty_cycle)>>8)); // >>8 because duty_cycle 100% is 256  
    PHASE_W_TIMER_HW->CR1S = ui32_cr_W;

    // Flag the phase to exclude from the Clarke transform in ISR1 (see ui8_adc_exclude_rank): 1 = U, 2 = V, 3 = W
    uint8_t ui8_imax = 1; // index of the phase with the highest CR
    uint8_t ui8_imin = 1; // index of the phase with the lowest CR
    uint32_t ui32_cmax = ui32_cr_U;
    uint32_t ui32_cmin = ui32_cr_U;
    if (ui32_cr_V > ui32_cmax) { ui32_cmax = ui32_cr_V; ui8_imax = 2; }
    if (ui32_cr_W > ui32_cmax) { ui32_cmax = ui32_cr_W; ui8_imax = 3; }
    if (ui32_cr_V < ui32_cmin) { ui32_cmin = ui32_cr_V; ui8_imin = 2; }
    if (ui32_cr_W < ui32_cmin) { ui32_cmin = ui32_cr_W; ui8_imin = 3; }
    uint8_t ui8_excluded = ui8_imax;                              // rank 0 (default): highest CR
    if (ui8_adc_exclude_rank == 1) ui8_excluded = ui8_imin;       // rank 1: lowest CR
    else if (ui8_adc_exclude_rank == 2) ui8_excluded = 6 - ui8_imax - ui8_imin; // rank 2: middle CR (1+2+3 = 6)
    if (ui8_excluded > 3) ui8_excluded = 3; // only when 2 CR are equal (duty 0)
    ui8_adc_phase_excluded_next = ui8_excluded;

    // updload of the shadow registers of PWM timers is done in ISR1 after the mid point
    

    #if (DEBUG_IRQO_TIME == (1))
    debug_isr0_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    if (hall_calib_state == HALL_CALIBRATED) {  // we measure only when hall are calibrated to get more realistic values
        uint16_t temp  = XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW) ;
        temp = temp - ui16_curr_ISR0_ticks;
        if (irq0_min > temp) irq0_min = temp; // store the in enlapsed time in the irq
        if (irq0_max < temp) irq0_max = temp; // store the max enlapsed time in the irq
    }
    #endif

    
    #if (uCPROBE_GUI_OSCILLOSCOPE == MY_ENABLED)
    //I_u = XMC_VADC_GROUP_GetResult(VADC_I1_GROUP , VADC_I1_RESULT_REG ) & 0x0FFF;
    //I_w = XMC_VADC_GROUP_GetResult(VADC_I3_GROUP , VADC_I3_RESULT_REG ) & 0x0FFF;
    //I_v = XMC_VADC_GROUP_GetResult(VADC_I2_GROUP , VADC_I2_RESULT_REG ) & 0x0FFF;
    
    // ProbeScope_Sampling must be called to update data displayed on PC in graph
    // if we do not require a high refresh rate, this could be set in another loop 
    ProbeScope_Sampling(); // this is here in a interrupt that run fast
    #endif

} // end of CCU80_0_IRQHandler

// ************* irq handler ******************************
#define DEBUG_IRQ1_TIME (0) // 1 = calculate time spent in irq1
#define DEBUG_PHASE_CURRENTS (0) // 1 = update debug_Iu/Iv/Iw/Iuvw and the noise of Id/Iq (costs a few usec in irq1); set to 0 in normal use

// for debug
volatile uint32_t dbg_g0_q0r0_live; // for debug only
volatile uint32_t dbg_vadc_state ;
volatile uint32_t dbg_g0_synctr ;
volatile uint32_t dbg_g1_synctr ;
volatile uint32_t dbg_g0_qsr0   ;
volatile uint32_t dbg_g0_arbcfg ;
volatile uint32_t dbg_g1_arbcfg ;


__RAM_FUNC void CCU80_1_IRQHandler(){ // called when ccu8 Slice 3 reaches 1300 counting DOWN (= about 5 usec after mid point = adc conversion)
// the time spent here is measured with DEBUG_IRQ1_TIME (irq1_min/irq1_max); it must end before the next ISR0 (end of PWM cycle)
    #if (DEBUG_IRQ1_TIME == (1))
    uint16_t start_ticks  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW); // to debug max time in this ISR in usec (timer runs at 1MHZ)
    #endif

    // collect wheel and cadence ticks to further process in 1 msec irq
    collect_wheel_cadence_data();

    // Enable shadow transfer for slice 0,1,2 for CCU80 Kernel
    ccu8_0_HW->GCSS = ((uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_0 |
                       (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_1 |
                       (uint32_t)XMC_CCU8_SHADOW_TRANSFER_SLICE_2 );

    // ---- 1) phase currents (ADC 12 bits; synchronous conversions done at the PWM mid point) ----
//    uint16_t I1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG]&0X0FFF; // first conversion = G1 ch 0
//    uint16_t I2 = VADC_I2_GROUP->RES[VADC_I2_RESULT_REG]&0X0FFF; // second conversion = G0 ch 0
//    uint16_t I3 = VADC_I3_GROUP->RES[VADC_I3_RESULT_REG]&0X0FFF; // third conversion = G1 ch 1
    uint32_t r1 = VADC_I1_GROUP->RES[VADC_I1_RESULT_REG];
    uint32_t r2 = VADC_I2_GROUP->RES[VADC_I2_RESULT_REG];
    uint32_t r3 = VADC_I3_GROUP->RES[VADC_I3_RESULT_REG];
    uint16_t I1 = r1 & 0X0FFF; // first conversion = G1 ch 0
    uint16_t I2 = r2 & 0X0FFF; // second conversion = G0 ch 0
    uint16_t I3 = r3 & 0X0FFF; // third conversion = G1 ch 1

    // Permutation 0: Iu = I1, Iv = I2, Iw = I3 (this requires cordic_offset = 158; other permutations need another offset)
    // minus the bias (12 bits), then x8 to get 15 bits (the common mode error does not matter: Clarke removes it)
    int32_t i32_Iu = ((int32_t)I1 - (int32_t)ADC_Bias_Iu) * 8;
    int32_t i32_Iv = ((int32_t)I2 - (int32_t)ADC_Bias_Iv) * 8;
    int32_t i32_Iw = ((int32_t)I3 - (int32_t)ADC_Bias_Iw) * 8;

    #if (DEBUG_PHASE_CURRENTS == (1))
    // for debugging
    debug_Iu = i32_Iu; debug_Iv = i32_Iv; debug_Iw = i32_Iw;
    debug_Iuvw = i32_Iu + i32_Iv + i32_Iw;   // unités 15 bits : diviser par 8 pour des comptes
    #endif

    // ---- 2) battery current (Idc) ----
    // TSDZ8: 1 ADC step (12 bits) = 0.04 A; TSDZ2 units (0.16 A per step) = ADC 12 bits >> 2 = 15 bits >> 5
    uint32_t ui32_temp_adc_battery_current_15b = (XMC_VADC_GROUP_GetResult(vadc_0_group_0_HW , VADC_I4_RESULT_REG ) & 0xFFFF) << 3; // 12 -> 15 bits
    ui32_adc_battery_current_15b = ui32_temp_adc_battery_current_15b;
    if (ui32_adc_battery_current_15b > ui32_mon_idc_max_15b) ui32_mon_idc_max_15b = ui32_adc_battery_current_15b; // road monitor
    i32_adc_battery_current_iir_q5 += (((int32_t) ui32_temp_adc_battery_current_15b << 5) - i32_adc_battery_current_iir_q5) >> 5; // IIR, alpha = 1/32
    uint32_t ui32_adc_battery_current_15b_filtered = (uint32_t) i32_adc_battery_current_iir_q5 >> 5;
    if (ui32_adc_battery_current_15b_filtered > (255 << 5)) { // clamp for safety ; << 5 because in TSDZ2 current is in ADC10 bits and max is 255
        ui32_adc_battery_current_15b_filtered = 255 << 5;
    }
    ui8_adc_battery_current_filtered = ui32_adc_battery_current_15b_filtered >> 5;

    // ---- 3) Clarke transform using only 2 phases (the phase excluded in ISR0 is rebuilt: Iu + Iv + Iw = 0) ----
    int32_t i32_alpha;
    int32_t i32_beta;
    switch (ui8_adc_phase_excluded) {
        case 1:  // U excluded (Iu = -(Iv + Iw))
            i32_alpha = -(i32_Iv + i32_Iw);
            i32_beta  = ((i32_Iv - i32_Iw) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;
            break;
        case 2:  // V excluded (Iv = -(Iu + Iw))
            i32_alpha = i32_Iu;
            i32_beta  = -(((i32_Iu + 2 * i32_Iw) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3);
            break;
        default: // W excluded (Iw = -(Iu + Iv))
            i32_alpha = i32_Iu;
            i32_beta  = ((i32_Iu + 2 * i32_Iv) * (int32_t) DIV_SQRT3_Q14) >> SCALE_DIV_3;
            break;
    }

    // ---- 4) security checks ----
    // |I|² in ADC counts² (12 bits units to avoid overflow). |I| is the peak amplitude of the phase currents and is never smaller
    // than the largest phase current, so one threshold covers the 3 phases (and there is no ripple at the electrical frequency).
    int32_t i32_alpha_12b = i32_alpha >> 3;
    int32_t i32_beta_12b  = i32_beta >> 3;
    uint32_t ui32_Imag2 = (uint32_t) (i32_alpha_12b * i32_alpha_12b + i32_beta_12b * i32_beta_12b);
    if (ui32_Imag2 > ui32_Imag2_max) ui32_Imag2_max = ui32_Imag2; // peak hold for ucProbe (to measure e.g. the braking current when the PWM is active at duty 0)
    
    #ifndef DISABLE_PHASE_CURRENT_PEAK_PROTECTION
     // Peak protection (the delay avoids a false trip before the first ADC conversions / bias are available)
    static uint8_t ui8_phase_peak_persist = 0;
    if (ui32_ms_counter > PROTECTION_START_DELAY_MS) {
        if (ui32_Imag2 > CURRENT_PEAK_CRITICAL2) {
            ui8_phase_peak_persist = CURRENT_PEAK_PERSIST_CYCLES; // // immediate trip above the critical level
        } else if (ui32_Imag2 > CURRENT_PEAK_TRIP2) {
            if (ui8_phase_peak_persist < CURRENT_PEAK_PERSIST_CYCLES) ui8_phase_peak_persist++;
        } else if (ui8_phase_peak_persist > 0) {
            ui8_phase_peak_persist--;
        }

        if (ui8_phase_peak_persist >= CURRENT_PEAK_PERSIST_CYCLES) {
            if (!fault_phase_current_peak) { // code for the display, only the first time
                ui32_error_current_raw = ui32_Imag2;
                ui8_current_protection_code = (ui32_Imag2 > CURRENT_PEAK_CRITICAL2) ? CPROT_FATAL_PHASE_CRITICAL : CPROT_FATAL_PHASE_PEAK;
            }
            fault_phase_current_peak = true;
            motor_disable_pwm();
            ui8_motor_enabled = 0;
        }
     }
     #endif
   
    #ifndef DISABLE_IDC_FAST_PROTECTION
    // Idc fast protection: one sample of the battery current above the limit
    if ((ui32_ms_counter > PROTECTION_START_DELAY_MS) && (ui32_adc_battery_current_15b > IDC_FAST_TRIP)) {
        if (!fault_idc_fast) { // code for the display, only the first time
            ui32_error_current_raw = ui32_adc_battery_current_15b;
            ui8_current_protection_code = CPROT_FATAL_IDC_FAST;
        }
        fault_idc_fast = true;
        motor_disable_pwm();
        ui8_motor_enabled = 0;
    }
    #endif

    // IIR on |I|² for the slow protection done in systick (alpha = 1/2^PHASE_RMS_ALPHA)
    ui32_Imag2_filt += ((int32_t) ui32_Imag2 - (int32_t) ui32_Imag2_filt) >> PHASE_RMS_ALPHA;
    ui32_Imag2_reg += ((int32_t) ui32_Imag2 - (int32_t) ui32_Imag2_reg) >> PHASE_REG_ALPHA;

    // ---- 5) Park transform (Id, Iq) ----
    // take care to use cordic_offset according to the used permutation (here 128 to be *256 for Q8_8)
    uint16_t ui16_angle = ui16_angle_for_id_prev_q8_8 + (((uint16_t)cordic_offset) <<8);
    int16_t i16_id;
    int16_t i16_iq;
    park_transform_q15((int16_t) i32_alpha, (int16_t) i32_beta, ui16_angle, &i16_id, &i16_iq);
    if (ui8_id_iq_counter){ // used to filter id & iq ; pwm at 19kHz and systick at 200Hz => 19000/200 = 95 measurements; here we take 64 measurements
        i32_id_sum += i16_id;
        i32_iq_sum += i16_iq;
        ui8_id_iq_counter--;
    }
    
    // for debugging
    debug_angle = (int32_t) ui16_angle_for_id_prev_q8_8 ;
    debug_raw_id = i16_id; debug_raw_iq = i16_iq; // in 15 bits
    #if (DEBUG_PHASE_CURRENTS == (1))
    // noise of the raw Id/Iq: IIR (1/256) on the mean and IIR (1/128) on the squared deviation (counts² x 128 to keep the small values)
    // to compare settings (ui8_adc_exclude_rank, angle compensation, cordic_offset) at the same speed and load
    static int32_t i32_id_mean_q8 = 0;
    static int32_t i32_iq_mean_q8 = 0;
    i32_id_mean_q8 += (((int32_t) i16_id * 256) - i32_id_mean_q8) >> 8;
    i32_iq_mean_q8 += (((int32_t) i16_iq * 256) - i32_iq_mean_q8) >> 8;
    int32_t i32_dev_id = ((int32_t) i16_id - (i32_id_mean_q8 >> 8)) >> 3; // 12 bits units
    int32_t i32_dev_iq = ((int32_t) i16_iq - (i32_iq_mean_q8 >> 8)) >> 3;
    int32_t i32_d2_id = i32_dev_id * i32_dev_id;
    int32_t i32_d2_iq = i32_dev_iq * i32_dev_iq;
    if (i32_d2_id > (1 << 23)) i32_d2_id = 1 << 23; // clamp (huge deviations only) to avoid an overflow in the * 128
    if (i32_d2_iq > (1 << 23)) i32_d2_iq = 1 << 23;
    debug_id_var_q7 += ((i32_d2_id * 128) - debug_id_var_q7) >> 7;
    debug_iq_var_q7 += ((i32_d2_iq * 128) - debug_iq_var_q7) >> 7;
    #endif

    #if (DEBUG_NOISE_CAPTURE == (1))
    if (debug_cap_state != 0) {   // capture of 256 raw ADC results (the analysis is done in main, see debug_noise_analyze)
        static uint16_t ui16_cap_idx;
        if (debug_cap_state == 1) { ui16_cap_idx = 0; debug_cap_state = 2; }
        if (debug_cap_state == 2) {
            debug_cap_buf[0][ui16_cap_idx] = (int16_t) I1;
            debug_cap_buf[1][ui16_cap_idx] = (int16_t) I2;
            debug_cap_buf[2][ui16_cap_idx] = (int16_t) I3;
            debug_cap_buf[3][ui16_cap_idx] = (int16_t) (ui32_temp_adc_battery_current_15b >> 3); // Idc, 12 bits
            if (++ui16_cap_idx >= CAP_LEN) debug_cap_state = 3;
        }
    }
    #endif

    #if (DEBUG_IRQ1_TIME == (1))
    uint16_t temp1  =  XMC_CCU4_SLICE_GetTimerValue(HALL_SPEED_TIMER_HW); // runs at 1MHz
    temp1 = temp1 - start_ticks;
    if (irq1_min > temp1) irq1_min = temp1; // store the min enlapsed time in the irq
    if (irq1_max < temp1) irq1_max = temp1; // store the max enlapsed time in the irq
    debug_isr1_timer_end = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    #endif
}  // end of CCU8_1_IRQ


// ADC measures are nosy due to a 20V pulse of 2,5usec from torque sensor.
// this noise can be reduced when the CCU8 timers (including slice 3 for VADC) start in some timer windows.
// this solution avoid to stop the torque sensor timer and/or to change his frequency
// Plage calme validée expérimentalement (0..1279 ticks) : 1200..1240 correspond au plateau sf_phase_sum ~ 85-100
#define TORQUE_SYNC_MIN_TICKS   (1200U)
#define TORQUE_SYNC_MAX_TICKS   (1240U)

volatile uint32_t debug_pwm_start_retry_cnt = 0; // compteur pour vérifier si le retry de démarrage CCU8 est utilisé
uint16_t torque_sync_min_ticks = TORQUE_SYNC_MIN_TICKS ;
uint16_t torque_sync_max_ticks = TORQUE_SYNC_MAX_TICKS ;


void motor_enable_pwm(void) { //set posif with current position & restart the timers
    motor_just_starting = true;
    // for debugging count the number of restart
    static volatile uint8_t debug_motor_enable_cnt = 0;
    static volatile uint8_t debug_motor_sync_fail_cnt = 0;
    
    debug_motor_enable_cnt++;
    vadc_flush_and_reload_queues();       // IRQ actives : sa durée n'a pas d'importance
    
    // first wait during count down, in a window not too far from 0 (short masked time) but with margin
    uint32_t ui32_pre_timeout = 2000U;
    uint16_t ui16_p1 = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    uint16_t ui16_p2;
    do {
        ui16_p2 = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
        if ((ui16_p2 < ui16_p1) && (ui16_p2 >= 100U) && (ui16_p2 <= 250U)) {
            break;
        }
        ui16_p1 = ui16_p2;
    } while (--ui32_pre_timeout > 0U);

    uint32_t primask = __get_PRIMASK();
    __disable_irq();                      // synchro + GSC80 sans interruption
    uint32_t ui32_sync_timeout = 150U;    // about 1.5 PWM period (~100 iterations per period)
    uint16_t ui16_t1 = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
    uint16_t ui16_t2;
    do {
        ui16_t2 = XMC_CCU8_SLICE_GetTimerValue(PWM_IRQ_TIMER_HW);
        // counting UP just after the valley: the ONE match (ISR0) of this period has already occurred, so no ISR0 is lost
        if ((ui16_t2 <= 80U) && (ui16_t2 > ui16_t1)) {
                break;
        }
        ui16_t1 = ui16_t2;
    } while (--ui32_sync_timeout > 0U);
    
    if (ui32_sync_timeout == 0U) {        // démarrage non synchronisé
        debug_motor_sync_fail_cnt++;
    }
       // a protection interrupt may have occurred since the check done in ebike_app.c
    if (fault_phase_current_peak || fault_idc_fast || fault_comparator) {
        ui8_motor_enabled = 0;
        __set_PRIMASK(primask);
        return;
    }
       
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    __set_PRIMASK(primask);

    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0)){ // to be sure it is running
              // never restart timers that a protection interrupt has just stopped
        primask = __get_PRIMASK();
        __disable_irq();
        if (!(fault_phase_current_peak || fault_idc_fast || fault_comparator)) {
            XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
            XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
        }
        __set_PRIMASK(primask);
        retry_start_counter--;
    }
}

/*
#define DEBUG_VADC_QUEUE (1) // should be always 1 if this reduce the noise.
void motor_enable_pwm(void) { //set posif with current position & restart the timers
    motor_just_starting = true;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    #if (DEBUG_VADC_QUEUE == (1))
    // 1) Vider les files G0 et G1 et annuler toute conversion en attente (FLUSH + CEV)
    VADC_G1->QMR0 = (VADC_G1->QMR0 & ~VADC_G_QMR0_ENGT_Msk) | VADC_G_QMR0_FLUSH_Msk | VADC_G_QMR0_CEV_Msk;
    VADC_G0->QMR0 = (VADC_G0->QMR0 & ~VADC_G_QMR0_ENGT_Msk) | VADC_G_QMR0_FLUSH_Msk | VADC_G_QMR0_CEV_Msk;

    // 2) Recharger les 3 entrées de la file esclave G0 (I2=ch0, I4=ch1, Torque=ch7)
    // IMPORTANT : ne PAS activer ENGT sur G0 car G0 est esclave synchrone de G1
    VADC_G0->QINR0 = (0U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G0->QINR0 = (1U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G0->QINR0 = (7U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;

    // 3) Recharger les 4 entrées de la file maître G1 (I1=ch0 avec EXT, I3=ch1, Pot=ch7, Vdc=ch6)
    VADC_G1->QINR0 = (0U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk | VADC_G_QINR0_EXTR_Msk;
    VADC_G1->QINR0 = (1U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G1->QINR0 = (7U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G1->QINR0 = (6U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;

    // 4) Réactiver le gating UNIQUEMENT sur le maître G1 (jamais sur l'esclave G0)
    VADC_G1->QMR0 |= (1U << VADC_G_QMR0_ENGT_Pos);
    #endif

    // 5) Démarrage synchrone des 4 timers CCU80 (le 1er trigger SR3 arrivera 26 us plus tard)
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);

    __set_PRIMASK(primask);

    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0U)) {
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
        retry_start_counter--;
    }
}
*/

/*
void motor_enable_pwm(void) { //set posif with current position & restart the timers
    motor_just_starting = true;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    #if (DEBUG_VADC_QUEUE == (1))
    // 1) Vider les files G0 et G1 et annuler toute conversion en attente (FLUSH + CEV)
    VADC_G1->QMR0 = (VADC_G1->QMR0 & ~VADC_G_QMR0_ENGT_Msk) | VADC_G_QMR0_FLUSH_Msk | VADC_G_QMR0_CEV_Msk;
    VADC_G0->QMR0 = (VADC_G0->QMR0 & ~VADC_G_QMR0_ENGT_Msk) | VADC_G_QMR0_FLUSH_Msk | VADC_G_QMR0_CEV_Msk;

    // 2) Recharger les 3 entrées de la file esclave G0 (I2=ch0, I4=ch1, Torque=ch7)
    VADC_G0->QINR0 = (0U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G0->QINR0 = (1U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G0->QINR0 = (7U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;

    // 3) Recharger les 4 entrées de la file maître G1 (I1=ch0 avec EXT, I3=ch1, Pot=ch7, Vdc=ch6)
    VADC_G1->QINR0 = (0U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk | VADC_G_QINR0_EXTR_Msk;
    VADC_G1->QINR0 = (1U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G1->QINR0 = (7U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;
    VADC_G1->QINR0 = (6U << VADC_G_QINR0_REQCHNR_Pos) | VADC_G_QINR0_RF_Msk;

    // 4) Réactiver le gating des deux files (ENGT = 1 : conversion autorisée sur trigger)
    VADC_G0->QMR0 |= (1U << VADC_G_QMR0_ENGT_Pos);
    VADC_G1->QMR0 |= (1U << VADC_G_QMR0_ENGT_Pos);
    #endif

    // 5) Démarrage synchrone des 4 timers CCU80 (le 1er trigger SR3 arrivera 26 us plus tard)
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);

    __set_PRIMASK(primask);

    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0U)) {
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
        retry_start_counter--;
    }
}
*/


/* test avec resynchronisation que ne donne pas de résulat
void motor_enable_pwm(void) { //set posif with current position & restart the timers
    motor_just_starting = true;

    // 1) Attente non bloquante pour les IRQ (~20 us max) jusqu'à entrer dans la fenêtre calme
    uint32_t timeout = 2000U;
    static uint16_t torque_ticks;
    do {
        torque_ticks = XMC_CCU4_SLICE_GetTimerValue(PWM_TORQUE_TIMER_HW);
    } while (((torque_ticks < torque_sync_min_ticks) || (torque_ticks > torque_sync_max_ticks)) && (--timeout > 0U));

    // 2) Masquage des IRQ uniquement pour l'instant critique du déclenchement (< 0.5 us)
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    torque_ticks = XMC_CCU4_SLICE_GetTimerValue(PWM_TORQUE_TIMER_HW);
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    __set_PRIMASK(primask);

    #if (DEBUG_TORQUE_PHASE == (1))
    debug_torque_phase_at_start = torque_ticks;
    #endif

    // 3) Vérification du démarrage des slices CCU80 avec compteur de diagnostic
    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0U)) {
        debug_pwm_start_retry_cnt++;
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
        retry_start_counter--;
    }
}
*/

/* ancien code dans lequel il n'y avait pas de synchronisation du redémarrage des timers CCU8 avec le timer du capteur de couple
void motor_enable_pwm(void) { //set posif with current position & restart the timers
    motor_just_starting = true;

    #if (DEBUG_TORQUE_PHASE == (1))
    // Capture atomique de la phase du timer couple juste avant le front GSC80 (qui remet les 4 CCU8 à 0)
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    debug_torque_phase_at_start = XMC_CCU4_SLICE_GetTimerValue(PWM_TORQUE_TIMER_HW);
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    __set_PRIMASK(primask);
    #else
    // Enable Global Start Control CCU80 in a synchronized way
    XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
    XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    #endif

    uint32_t retry_start_counter = 10;
    while ((!XMC_CCU8_SLICE_IsTimerRunning(PHASE_U_TIMER_HW)) && (retry_start_counter > 0)){ // to be sure it is running
        XMC_SCU_SetCcuTriggerHigh(SCU_GENERAL_CCUCON_GSC80_Msk);
        XMC_SCU_SetCcuTriggerLow(SCU_GENERAL_CCUCON_GSC80_Msk);
    }
}
*/

void motor_disable_pwm(void) {
    // we stop and clear the 3 timers that control motor PWM
    XMC_CCU8_SLICE_StopClearTimer(PHASE_U_TIMER_HW);
    XMC_CCU8_SLICE_StopClearTimer(PHASE_V_TIMER_HW);
    XMC_CCU8_SLICE_StopClearTimer(PHASE_W_TIMER_HW);
    // slice CCU8_3 is not stopped becauses it is required to manage some tasks (speed, torque,...) 
    // Note: if we want to use slice 1 to manage a VADC trigger based on the channel 2 compare value, we should not stop the timer.
    //       we should then set all PWM gpio on Thri-state; this is still perhaps less secure
    // currently, when PWM timers are stopped, levels are set to passive LOW  
}

void get_curr_hall_pattern(){  // use to initialise at power on and in motor_enable()
    ui8_curr_hall_pattern = read_hall_pattern();
}


// ----------- here code used to manage pll ----------------
// ---------------- PLL states ----------------
// (the PLL states, the structure 'pll' and g_pll_phase_q8_8 are defined before ISR0 because ISR0 reads the PLL step)



// ++++++++++ for debug ++++++++++++++++++++
uint32_t debug_phase_hall_acc_q8_24;
volatile int32_t debug_pll_angle = 0; // value of PLL (even when speed is to low for pll)
volatile int32_t debug_hall_angle= 0; // value on hall (interpolate only when there is enough transitions)
volatile uint32_t debug_dt_us_is_0_cnt = 0;
volatile uint32_t debug_pll_step = 0;
volatile uint32_t debug_hall_step = 0;  
volatile uint8_t debug_pll_case = 0;
volatile uint8_t debug_pll_phase_acc = 0;
volatile int32_t debug_pll_phase_error = 0;
volatile int32_t debug_p_term = 0;
volatile int32_t debug_i_term = 0;
volatile int32_t debug_angle_correction = 0;

volatile uint8_t debug_pll_phase_acc_max = 0;                
volatile uint32_t debug_pll_timeout_cnt = 0;
volatile uint32_t debug_case_smoothing = 0;
volatile uint32_t debug_case_freezing = 0;


/* ---------------- Helpers ---------------- */
//static inline int32_t i32_abs(int32_t v) { return (v < 0) ? -v : v; }

__RAM_FUNC static __attribute__((always_inline)) inline int32_t phase_diff_q8_8(uint16_t target, uint16_t current)
{
    int32_t d = (int32_t)target - (int32_t)current;
    if (d >  32767) d -= 65536;
    if (d < -32768) d += 65536;
    return d;
}

/* ---------------- Init ---------------- */
void pll_init(void)
{
    // se baser sur le secteur courant et la base angle déjà préparés
    uint16_t init_phase_q8_8 = ui16_curr_base_angle_q8_8 + HALL_OFFSET_Q8_8; // centre of the sector
    pll.ui32_phase_acc_q8_24 = ((uint32_t)init_phase_q8_8) << SPEED_FRAC_BITS;
    pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24 ;
    pll.ui32_pll_step_q8_24 = 0;
    pll.ui32_hall_step_q8_24 = 0;
    pll.i32_integrator_q8_19 = 0;
    pll.ui16_last_hall_phase_q8_8 = ui16_curr_base_angle_q8_8; // the offset is added at timeout
    pll.hall_transition_count = 0;
    pll.pwm_counter = 0;
    pll.ui32_last_hall_pwm_count = 0;
    
    pll.pll_state = PLL_STATE_FREE;
    pll.ui32_smoothing_remaining_q8_24 = 0;
    pll.ui32_smoothing_step_q8_24 = 0;
    pll.ui32_catchup_remaining_q8_24 = 0;
}


/* ---------------- PWM tick integration (always called every PWM) ---------------- */
// called at each PWM cycle
// check for timeout (more than 50 msec since previous front -  check done in PWM ticks)
// When case = smoothing, apply smoothing step as long as needed, apply also pll step; when done switch to FREE
// When case =  freeze, do not apply pll step up to having catched all the catchup. ; when done, swtich to FREE
// When case = free, apply pll step (can be 0 or measured step depending on the way it has been filled at hall front)
// So, in most case position is interpolated but it can also be frozzen.
// clamp to a max value (usualy nex hall position + some margin e.g. 70° because hall interval is normally 60°)
// avoid moving position backward (pll step must be positive and in case on big error we freeze)
// Store position in Q8.8 in g_pll_phase_q8_8 used for updating PWM timers
__RAM_FUNC __attribute__((always_inline)) inline void pll_on_pwm_tick(void)
{
    pll.pwm_counter++;

    // Timeout handling
    if ((pll.pwm_counter - pll.ui32_last_hall_pwm_count) > HALL_TIMEOUT_TICKS) { // when time out occured
        uint16_t hall_center_q8_8 = pll.ui16_last_hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.ui32_hall_step_q8_24 = 0; // speed = 0 (rpm, erps, velocity are derived from it)
        pll.i32_integrator_q8_19 = 0; // Q19 because ki is in Q11 (so it is q8 /q11)
        pll.hall_transition_count = 0;  // reset count
        // IMPORTANT: remettre la référence pour éviter rebouclage immédiat
        pll.ui32_last_hall_pwm_count = pll.pwm_counter;
        pll.pll_state = PLL_STATE_FREE;
        pll.ui32_smoothing_remaining_q8_24 = 0;
        pll.ui32_smoothing_step_q8_24 = 0;
        pll.ui32_catchup_remaining_q8_24 = 0;
        #ifdef DEBUG_PLL
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24 ;
        debug_pll_timeout_cnt++;
        #endif
        return;
    }
    
    
    uint32_t step_q8_24 = pll.ui32_pll_step_q8_24 ; 

    switch(pll.pll_state) {
        case PLL_STATE_FREE:
            
            break;
        case PLL_STATE_SMOOTHING:
            step_q8_24 += pll.ui32_smoothing_step_q8_24; // add smoothing to pll step
            if (pll.ui32_smoothing_remaining_q8_24 > pll.ui32_smoothing_step_q8_24) {
                pll.ui32_smoothing_remaining_q8_24 -= pll.ui32_smoothing_step_q8_24;
            } else {
                pll.pll_state = PLL_STATE_FREE;
            }
            break;
        case  PLL_STATE_FREEZE : 
            step_q8_24 = 0;              // avoid any increase
            // continue when catchup is not done
            if (pll.ui32_catchup_remaining_q8_24 > pll.ui32_pll_step_q8_24) {
                pll.ui32_catchup_remaining_q8_24 -= pll.ui32_pll_step_q8_24;
            } else {
                pll.pll_state = PLL_STATE_FREE;
            }
        break;    
    }

    // Protection contre overflow avant clamp
    uint32_t space_q8_24 = pll.ui32_phase_acc_max_q8_24 - pll.ui32_phase_acc_q8_24;

    uint32_t new_angle;
    if (step_q8_24 >= space_q8_24) {
        // Empêcher un overflow : saturer directement
        new_angle = pll.ui32_phase_acc_max_q8_24;
    } else {
        // Pas de risque d'overflow : addition normale
        new_angle = pll.ui32_phase_acc_q8_24 + step_q8_24;
    }

    pll.ui32_phase_acc_q8_24 = new_angle; // already limited to the max here above
    
    g_pll_phase_q8_8 = pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS;

    #ifdef DEBUG_PLL
   // apply step on hall for debug (comparison haal/pll)
    debug_phase_hall_acc_q8_24 += pll.ui32_hall_step_q8_24; // automatic wrap
    debug_hall_angle = (uint16_t)(debug_phase_hall_acc_q8_24 >> SPEED_FRAC_BITS);

    debug_pll_angle = (uint16_t)(pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS);
    #endif
}

        
// ---------------- Hall event from ISR PWM (dt_us already computed) ---------------- 
// called when a hall front occurs, update phase_acc, speed to be used by ISR0; (keep also integrator for pll)
// apply different rules:
// when sequence is wrong, discard (keep phase and speed)
// When low number of transitions (at start) , position = hall centerd and speed = 0, case = FREE
// when speed is low, use hall position centered + speed = 0, case = FREE
// when speed is lower than start pwm, use hall position + speed from previous sector, case = FREE
// above this speed use PLL logic
//       if phase error exceed a limit (hall in advance on estimated and so we must increase furthermore the phase):
//             split the error in 2 parts : part exceeding the limit is handle by smooting, the limit part is handled by PLL)
//       if phase error is lower than limit, new pll step is calculated on the whole error but
//             exceeding part will be managed by freezing (no change of phase as long as the exceeding part has not been consumed by pll_step)
//       When error is within the limits, PLL is used based on the whole error

__RAM_FUNC __attribute__((always_inline)) inline void pll_on_hall_event(uint16_t dt_us, uint16_t hall_phase_q8_8, uint16_t ui16_angle_between_2_hall_fronts_q8_8,bool seq_ok)
{
    // calculate measured speed based on previous sector using math.div
    if (dt_us < DT_US_MAX_SPEED) { 
        dt_us = DT_US_MAX_SPEED; 
        #ifdef DEBUG_PLL
        debug_dt_us_is_0_cnt++;
        #endif
    } // avoid overflow in some multiplication
    // start division; result will be in Q24
    /* Unsigned division is selected */
    #define MATH_DIVCON_USIGN_Pos                 (2UL)                     /*!< MATH DIVCON: USIGN (Bit 2)                                  */
    #define XMC_MATH_UNSIGNED_DIVISION                    ((uint32_t) 1 << MATH_DIVCON_USIGN_Pos)
    MATH->DIVCON = XMC_MATH_UNSIGNED_DIVISION;
    MATH->DVD    = (uint32_t)FACTOR_INV_DT_US_Q0_16;
    // Prevent division by zero - clamp to minimum safe value
    uint32_t dt_us_safe = (dt_us == 0) ? 1 : dt_us;
    MATH->DVS    = dt_us_safe;
    
    //pll.prev_hall_phase_q8_8 = pll.ui16_last_hall_phase_q8_8;
    pll.ui16_last_hall_phase_q8_8 = hall_phase_q8_8;

    // --- update pwm counter to avoid timeout
    pll.ui32_last_hall_pwm_count = pll.pwm_counter;

    if (!seq_ok) { // reverse rotation, bounce or missed front: restart from the sector centre with speed unknown
        uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.ui32_hall_step_q8_24 = 0;
        pll.i32_integrator_q8_19 = 0;
        pll.hall_transition_count = 0;
        pll.pll_state = PLL_STATE_FREE;
        return;
    }

    // when speed is unknow, phase is aligned on hall + 30° and speed is set on 0 (no interpolation)
    if (pll.hall_transition_count < 10) {
        uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8;
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.i32_integrator_q8_19 = 0;
        pll.hall_transition_count++;
        pll.ui32_hall_step_q8_24 = 0;
 
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24; // to debug
        debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
        debug_pll_case = 0;
        #endif
        return;
    }
 
    // here we perform some calculation waiting for the result of the math.div
    // at low speed, we do not have to wait for division result
    if (dt_us > DT_US_LOW_SPEED) { // very low speed  = use only hall position (centered)
        uint16_t hall_center_q8_8 = hall_phase_q8_8 + HALL_OFFSET_Q8_8; 
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_center_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = 0;
        pll.i32_integrator_q8_19 = 0;
        pll.ui32_hall_step_q8_24 = 0; // discard iterpolation
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_pll_case = 1;
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24; // to debug
        debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
        #endif
        return;
    }

    // calculate phase error before having the result of division
    int32_t phase_est_q8_8 = (int32_t)(pll.ui32_phase_acc_q8_24 >> SPEED_FRAC_BITS);
    int32_t e_q8_8 = phase_diff_q8_8(hall_phase_q8_8, (uint16_t)phase_est_q8_8);
    #ifdef DEBUG_PLL
    debug_pll_phase_error = e_q8_8;
    #endif

    int32_t max_error_q8_8 = SMOOTHING_LIMIT_Q8_8;

    // Determine smoothing / freeze / free
    if (e_q8_8 > max_error_q8_8) {
        // hall ahead → apply smoothing
        pll.ui32_smoothing_remaining_q8_24 = (e_q8_8 - max_error_q8_8) << SPEED_FRAC_BITS;
        e_q8_8 = max_error_q8_8; // limit the part being used for pll because remaining is taken by smoothing
        pll.ui32_smoothing_step_q8_24 = pll.ui32_smoothing_remaining_q8_24 >> SMOOTHING_BITS; // split on 8 pwm cycle
        pll.pll_state = PLL_STATE_SMOOTHING;
        #ifdef DEBUG_PLL
        debug_pll_case = 3;
        debug_case_smoothing++;
        #endif
    } else if (e_q8_8 < -max_error_q8_8) {
        // hall behind → freeze PLL

        pll.ui32_catchup_remaining_q8_24 = (-e_q8_8 - max_error_q8_8) << SPEED_FRAC_BITS;
        pll.pll_state = PLL_STATE_FREEZE;
        #ifdef DEBUG_PLL
        debug_pll_case = 4;
        debug_case_freezing++;
        #endif
    } else {
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_pll_case = 5;
        #endif
    }

    //  next line (commented) gives normal code if we should not take care to increase precision of cumulative I term
    //int32_t p_term_q8_8 = (e_q8_8 * (int32_t) KP_Q11) >> 11; // Si KP = 160 => 160/2048 = environ 0,1:
    int32_t p_term_q8_19 = (e_q8_8 * (int32_t) KP_Q11) ; // here we keep the value *2048 for better accuracy in the sum

    //int32_t i_delta_q8_8 = (e_q8_8 * (int32_t) KI_Q11) >> 11;  // si Ki = 16 = > 16/2048 = environ 0,01
    int32_t i_delta_q8_19 = (e_q8_8 * (int32_t) KI_Q11) ;  // here we keep the value *2048 for better accuracy in the sum

    pll.i32_integrator_q8_19 += i_delta_q8_19;  // here we still have extended precision
    // clamp integrator 
    if (pll.i32_integrator_q8_19 > INTEGRATOR_MAX_Q8_19) pll.i32_integrator_q8_19 = INTEGRATOR_MAX_Q8_19;
    else if (pll.i32_integrator_q8_19 < INTEGRATOR_MIN_Q8_19) pll.i32_integrator_q8_19 = INTEGRATOR_MIN_Q8_19;

    // calculate angle correction in the same units as angle between 2 fronts (so q8.8)
    int32_t i32_angle_correction_q8_8 = (p_term_q8_19 + pll.i32_integrator_q8_19) >> 11; // angle correction is now in q8.8 = same units as angle interval


    // get result of division
    // the divider needs about 32 clocks: normally the result is already ready here, the bounded wait is just a safety
    #ifndef MATH_DIVST_BSY_Msk
    #define MATH_DIVST_BSY_Msk (1UL)
    #endif
    for (uint8_t ui8_wait = 0; ((MATH->DIVST & MATH_DIVST_BSY_Msk) != 0U) && (ui8_wait < 64U); ui8_wait++) { }
    uint32_t inverse_dt_us_q16 = ((uint32_t) MATH->QUOT);
    uint32_t ui32_hall_step_q8_24 = ((uint32_t) ui16_angle_between_2_hall_fronts_q8_8) * inverse_dt_us_q16 ; // q24 to keep precision during cumul at low speed
    
    // clamp step ; !!! this is not 100% required
    if (ui32_hall_step_q8_24 > MAX_SPEED_Q8_24) ui32_hall_step_q8_24 = MAX_SPEED_Q8_24; // step when speed is more than 6000 rpm
    
    pll.ui32_hall_step_q8_24 = ui32_hall_step_q8_24; // used to provide RPM, ERPS and Velocity; could be avoided if using pll_step
    #ifdef DEBUG_PLL
    debug_hall_step = ui32_hall_step_q8_24 >> SPEED_FRAC_BITS;
    #endif

    if (dt_us > DT_US_START_PLL_SPEED) { // speed is less than required for PLL: use hall position with interpolation based on last sector speed
        pll.ui32_phase_acc_q8_24 = ((uint32_t)hall_phase_q8_8) << SPEED_FRAC_BITS;
        pll.ui32_phase_acc_max_q8_24 = pll.ui32_phase_acc_q8_24 + MAX_ANGLE_BETWEEN_HALL_Q8_24;
        pll.ui32_pll_step_q8_24 = ui32_hall_step_q8_24; 
        pll.i32_integrator_q8_19 = 0;
        pll.pll_state = PLL_STATE_FREE;
        #ifdef DEBUG_PLL
        debug_pll_case = 2;
        debug_phase_hall_acc_q8_24 = pll.ui32_phase_acc_q8_24;
        debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
        #endif
        return;
    } 

    // from here we can apply PLL (but perhaps with smooting or freezing)
    // total angle = ui16_angle_between_2_hall_fronts_q8_8 + angle_correction_q8_8; only if > 0
    int32_t i32_total_angle_q8_8 = (int32_t)ui16_angle_between_2_hall_fronts_q8_8 + i32_angle_correction_q8_8;
    if (i32_total_angle_q8_8 < 0) i32_total_angle_q8_8 = 0; // avoid backward rotating
    // calculate total step (including pll correction)
    uint32_t ui32_pll_step_q8_24 = ((uint32_t) i32_total_angle_q8_8)  * inverse_dt_us_q16 ; // in Q24
    // clamp to max 
    if (ui32_pll_step_q8_24 > MAX_SPEED_Q8_24) {
        ui32_pll_step_q8_24 = MAX_SPEED_Q8_24; // step when speed is more than 6000 rpm
    }
    pll.ui32_pll_step_q8_24 = ui32_pll_step_q8_24;
    // we do not updateppl.ui32_phase_acc_q8_24 because we use PLL
    // max is referenced to the hall front (not to the estimated angle)
    uint32_t ui32_max_q8_24 = (((uint32_t)hall_phase_q8_8) << SPEED_FRAC_BITS) + MAX_ANGLE_BETWEEN_HALL_Q8_24;
    // if the estimated angle is already beyond this max (difference seen as more than 300 degrees), hold it
    if ((ui32_max_q8_24 - pll.ui32_phase_acc_q8_24) > ((uint32_t)DEG_TO_Q8_8(300) << SPEED_FRAC_BITS)) {
        ui32_max_q8_24 = pll.ui32_phase_acc_q8_24;
    }
    pll.ui32_phase_acc_max_q8_24 = ui32_max_q8_24;
    
    #ifdef DEBUG_PLL
    // for debug
    debug_phase_hall_acc_q8_24 = ((uint32_t)hall_phase_q8_8) << SPEED_FRAC_BITS; // to debug
    debug_p_term = p_term_q8_19 >> 11;
    debug_i_term = pll.i32_integrator_q8_19 >> 11;
    debug_pll_step = ui32_pll_step_q8_24 >> SPEED_FRAC_BITS; // in q8.8
    debug_angle_correction = i32_angle_correction_q8_8;
    debug_pll_phase_acc_max = pll.ui32_phase_acc_max_q8_24;
    #endif
}



/* ---------------- Accessors ---------------- */
inline uint16_t pll_get_angle_q8_8(void) { return g_pll_phase_q8_8; }

//  rpm 	erps	us/rotation	us/transition	step_q8_24  velocity_q8_8X1024  PWM/transition cadence
//  100	   7	     150000	        25000	   1507006           447               475,0        2,63
//  500	  33	      30000	         5000	   7535030          2237                95,0       13,15
// 3000	 200	       5000	          833	  45210182         13422                15,8       78,95
// 4700	 313	       3191	          532	  70829285         21027                10,1      123,68 
// 6000	 400	       2500	          417	  90420364         26844                 7,9      157,89

// ratio between cadence and rpm (when motor run and pedaling): rpm = 38 * cadence
// Ratios:  to convert, multiply by 
// step => rpm       0,00006635673344    = 4453  >> 26 (first >> 10 then * then >> 16)
// step => erps      0,000004423782229   = 1187  >> 28 (first >> 12 then * then >> 16)
// step => velocityQ8_8X104 0,000296875  = 4981 >> 24 (first >> 8 then * then >> 16)
// rpm => erps       0,06666667
// rpm  => velocity  4,473924267        = 
// rpm => step       15070
// erps => rpm       15
// erps => velocity  67
// erps => step      226051
// velocity => rpm   0,2235
// velocity => eprs  0,000004423782
// velocity => step  3368

// rpm
uint32_t pll_get_rpm(void){
    #define PLL_SPTEP_TO_RPM ((uint32_t)4453)                 
    return (((pll.ui32_hall_step_q8_24 >> 10) * PLL_SPTEP_TO_RPM) >> 16);
}

// erps = pll.speed_q8_24 >> 8  * 6 * PWM_HZ / (1<<24); Num exceed 1<<31, so we split 24 in 2 part 6 + 18
inline uint16_t pll_get_erps(void){
    #define PLL_STEP_TO_ERPS ((uint32_t)1187) 
    return (uint16_t)(( (pll.ui32_hall_step_q8_24 >> 12) * PLL_STEP_TO_ERPS) >> 16);
}

// velocity is in Q8.8 X1024
uint32_t pll_get_velocity(void){
    #define PLL_STEP_TO_VELOCITY ((uint32_t)4981) 
    return (uint32_t) (((pll.ui32_hall_step_q8_24 >> 8) * PLL_STEP_TO_VELOCITY) >> 16) ; // *4891 / 65536 = 0,076 to get velocity units
}


