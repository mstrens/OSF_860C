# Complete Configuration & Telemetry Mapping: 860C vs. VLCD5 (TSDZ8 OSF)

This document details all parameters exchanged between the displays (**860C** via UART and **VLCD5/VLCD6/XH18/EKD01** via Flash/EEPROM/UART) and the unified motor core (`ebike_app.c` through `display_interface.h`).

---

## 1. RX Configuration & Control Mapping (Display → Controller)

| 860C Frame | RX Byte(s) | Target Motor Variable (`display_interface.h`) | Used? | VLCD5 Equivalent Source | VLCD5 Default | Notes |
| :--- | :--- | :--- | :---: | :--- | :--- | :---: |
| **CONFIG** | `3..4` (u16) | `ui16_battery_low_voltage_cut_off_x10` | **Yes** | `m_config.battery_low_voltage_cut_off * 10` | `300` (30.0 V) | [1] |
| **CONFIG** | `5..6` (u16) | `ui16_wheel_perimeter` | **Yes** | `m_config.wheel_perimeter` | `2200` (mm) | |
| **CONFIG** | `7` (u8) | `ui8_battery_current_max` | **Yes** | `m_config.battery_current_max` | `18` (A) | |
| **CONFIG** | `8` (bit 0) | `ui8_startup_boost_enabled` | No | `m_configuration_variables.ui8_startup_boost_enabled` | `0` | [2] |
| **CONFIG** | `8` (bit 1) | `ui8_startup_boost_at_zero` | No | `m_config.startup_boost_at_zero` | `0` | [2] |
| **CONFIG** | `8` (bit 2) | `ui8_smooth_start_enabled` | **Yes** | `m_config.smooth_start_enabled` | `1` | |
| **CONFIG** | `8` (bit 3) | `ui8_torque_sensor_calibration_enabled` | **Yes** | `m_config.torque_sensor_calibrated` | `1` | [3] |
| **CONFIG** | `8` (bit 4) | `ui8_assist_with_error_enabled` | **Yes** | `m_configuration_variables.ui8_assist_with_error_enabled` | `0` | |
| **CONFIG** | `8` (bit 5) | `ui8_assist_without_pedal_rotation_enabled` | **Yes** | `m_configuration_variables.ui8_assist_without_pedal_rotation_enabled` | `0` | |
| **CONFIG** | `8` (bit 6) | *(local `ui8_motor_type`)* | No | `m_config.motor_type` | `0` | |
| **CONFIG** | `8` (bit 7) | `ui8_eMTB_based_on_power` | No | `m_config.emtb_based_on_power` | `1` | [4] |
| **CONFIG** | `10` (u8) | *(legacy `startup_boost_factor`)* | No | `m_config.startup_boost_torque_factor` | `250` | [2] |
| **CONFIG** | `11` (u8) | `ui8_startup_boost_cadence_step` | No | `m_config.startup_boost_cadence_step` | `25` | [2] |
| **CONFIG** | `12` (u8) | `ui8_throttle_min` | **Yes** | `m_config.adc_throttle_min_value` | `55` | [5] |
| **CONFIG** | `13` (u8) | `ui8_throttle_max` | **Yes** | `m_config.adc_throttle_max_value` | `176` | [5] |
| **CONFIG** | `14` (u8) | `ui8_duty_cycle_ramp_up_inverse_step_default` | **Yes** | `map_ui8(m_config.motor_acceleration, ...)` | `35` (%) | |
| **CONFIG** | `15` (u8) | `ui8_duty_cycle_ramp_down_inverse_step_default` | **Yes** | `map_ui8(m_config.motor_deceleration, ...)` | `35` (%) | |
| **CONFIG** | `50` (u8) | `ui8_adc_pedal_torque_offset_adj` | **Yes** | `m_config.pedal_torque_adc_offset_adj` | `6` | [6] |
| **CONFIG** | `51` (u8) | `ui8_pedal_torque_knee_adc_percent` | **Yes** | `m_config.pedal_torque_adc_range_adj` | `6` (%) | [7] |
| **CONFIG** | `52` (u8) | `ui8_mon_id_for_foc` | **Yes** | Not supported (`0`) | `0` | [8] |
| **CONFIG** | `53..54` (u8) | *(legacy calibration offsets)* | No | Unused | — | |
| **CONFIG** | `55` (u8) | `ui8_smooth_start_counter_set` | **Yes** | `map_ui8(m_config.smooth_start_set_percent, ...)` | `35` (%) | |
| **CONFIG** | `56` (u8) | *(860C EEPROM version)* | **Yes** | `VERSION_OF_M_CONFIGURATION_VARIABLES` | `0xAAEE` | |
| **CONFIG** | `57` (u8) | `ui8_battery_overcurrent_delay` | **Yes** | `m_config.overcurrent_delay` | `2` (×25ms) | |
| **CONFIG** | `76..77` (u16) | `ui16_adc_pedal_torque_offset_set` | **Yes** | `m_config.pedal_torque_adc_offset` | `160` | [9] |
| **CONFIG** | `78..79` (u16) | `ui16_adc_pedal_torque_range` | **Yes** | `m_config.pedal_torque_adc_max - m_config.pedal_torque_adc_offset` | `290` (`450-160`) | [9] |
| **CONFIG** | `80` (bit 1) | `ui8_field_weakening_feature_enabled` | **Yes** | `m_config.field_weakening_enabled` | `0` | |
| **CONFIG** | `80` (bit 2) | `ui8_coaster_brake_enabled` | **Yes** | `m_config.coaster_brake_enabled` | `0` | |
| **CONFIG** | `81` (u8) | `ui8_mon_id_for_motor_current` | **Yes** | Not supported (`0`) | `0` | [8] |
| **CONFIG** | `82` (u8) | `ui8_lights_configuration` | **Yes** | `m_configuration_variables.ui8_lights_configuration` | `0` | |
| **CONFIG** | `83` (u8) | `ui8_pedal_torque_per_10_bit_ADC_step_x100` | **Yes** | `m_config.pedal_torque_per_10_bit_adc_step_x100` (or `_adv_x100`) | `46` (or `34`) | [3], [9] |
| **CONFIG** | `84` (u8) | `ui8_assist_without_pedal_rotation_threshold` | **Yes** | `m_config.assistance_without_pedal_rotation_threshold` | `20` | |
| **PERIODIC** | `3` (u8) | `ui8_riding_mode_parameter` | **Yes** | `ui8_riding_mode_parameter_array[mode-1][level]` | `68..83` | [10] |
| **PERIODIC** | `4` (u8) | `ui8_hybrid_torque_parameter` | **Yes** | `ui8_riding_mode_parameter_array[TORQUE-1][level]` | `68..83` | [10] |
| **PERIODIC** | `5` (bit 0) | `ui8_lights_state` | **Yes** | VLCD5 Lights button (`ui8_rx_buffer[1] & 0x01`) | `0` | |
| **PERIODIC** | `5` (bit 1) | *(local `ui8_walk_assist`)* | **Yes** | VLCD5 Walk button (`ui8_rx_buffer[1] & 0x20`) | `0` | |
| **PERIODIC** | `5` (bit 2) | `ui8_assist_level_flag` | **Yes** | `ui8_assist_level != OFF` | `1` (ECO) | |
| **PERIODIC** | `5` (bit 3) | *(local `ui8_cruise_enabled`)* | **Yes** | `m_config.cruise_mode_enabled` & `street_mode_cruise_enabled` | `1` | |
| **PERIODIC** | `5` (bit 4) | `ui8_startup_assist_flag` | **Yes** | `m_config.startup_assist_enabled` + Walk button + Lights ON | `0` | |
| **PERIODIC** | `5` (bit 5) | `ui8_throttle_feature_enabled` | **Yes** | `m_config.throttle_mode != DISABLED` | `1` (mode `4`) | [11] |
| **PERIODIC** | `5` (bit 6) | `ui8_throttle_legal` | **Yes** | `ui8_throttle_mode_array[street]` (`PEDALING` / `6KM_H_AND_PEDALING`) | `0` | [11] |
| **PERIODIC** | `5` (bit 7) | `ui8_cruise_legal` | **Yes** | `!m_config.cruise_mode_walk_enabled` | `1` | |
| **PERIODIC** | `6` (u8) | `ui8_target_battery_max_power_div25` | **Yes** | `target_max_battery_power / 25` (or `street_mode_power_limit / 25`) | `20` (500 W) | [12] |
| **PERIODIC** | `7` (u8) | `ui8_walk_assist_parameter` | **Yes** | `m_config.walk_assist_level_1..4` | `30..45` | |
| **PERIODIC** | `8` (u8) | `ui8_riding_mode` | **Yes** | `m_configuration_variables.ui8_riding_mode` | `2` (TORQUE) | |
| **PERIODIC** | `9` (u8) | `ui8_wheel_speed_max` | **Yes** | `ui8_wheel_speed_max_array[street]` (or `6 km/h` in Walk/6kmh) | `25` (km/h) | |
| **PERIODIC** | `10` (u8) | `ui8_optional_ADC_function` | **Yes** | `THROTTLE_CONTROL` if `throttle_mode != 0` | `2` | |
| **PERIODIC** | `11` (u8) | `ui8_throttle_virtual` | **Yes** | Not supported (`0`) | `0` | |
| **None** | — | *(4 Assist Level Arrays)* | **Yes** | `m_config.power_assist_level_1..4` (`68, 73, 78, 83`)<br>`m_config.torque_assist_level_1..4` (`68, 73, 78, 83`)<br>`m_config.emtb_assist_level_1..4` (`66, 71, 76, 81`)<br>`m_config.cadence_assist_level_1..4` (`80, 100, 130, 160`)<br>`m_config.cruise_target_speed_level_1..4` (`15, 18, 21, 24`) | See left | [10], [13] |
| **None** | — | *(Battery & OEM Display Parameters)* | **Yes** | `m_config.battery_cells_number` (`10`), `target_max_battery_capacity` (`500`), `li_ion_cell_volts_*`, `display_data_1..6`, `delay_display_data_1..6` | See left | [14] |


---

## 2. TX Telemetry Mapping (Controller → Display)

| Data Field | Motor Core Variable (`display_interface.h`) | 860C TX (`COMM_FRAME_TYPE_PERIODIC`, 29 bytes) | VLCD5 / OEM TX (9 bytes) | Notes |
| :--- | :--- | :--- | :--- | :---: |
| **Battery Voltage** | `ui16_adc_battery_voltage_filtered`<br>`ui16_battery_voltage_filtered_x1000` | Byte `3` (low 8b) & Byte `4` bits `4..5` (high 2b) | Calculated internally for SOC bars; selectable in cyclic data (`index 2`) | [14] |
| **Battery Current** | `ui8_battery_current_filtered_x5`<br>`ui8_adc_battery_current_filtered` | Byte `5` (`Amps × 5`)<br>Byte `26` (filtered 10-bit ADC) | Byte `3` on 850C (`Amps × 10`); selectable in cyclic data (`index 3`) | |
| **Battery SOC / Bars** | `ui16_battery_voltage_filtered_x1000` & `ui8_battery_current_filtered_x5` | Computed by 860C display firmware | Byte `1` (battery bar mask `0x00..0x0C`) + Byte `2` bit `0` (undervoltage); cyclic data (`index 1` = SOC %, `index 10` = Wh) | [14] |
| **Wheel Speed** | `ui16_wheel_speed_x10` (0.1 km/h)<br>`ui32_wheel_speed_sensor_ticks_total` | Byte `6` (low 8b) & Byte `7` bits `0..2` (high 3b)<br>Bytes `21..23` (24-bit tick counter) | Bytes `6..7` (`ui16_oem_wheel_speed_time`, wheel rotation period in ms/2, or cyclic data value when `ui8_display_data_enabled == 1`) | [15] |
| **System Errors** | `ui8_m_system_state` (8-bit bitmask) | Byte `19` (bitmask + soft current limit flag) | Byte `5` (single mapped error code `c_ERROR_*` by priority, or menu function code `E02..E04`) | [16] |
| **Brake & Hall State** | `ui8_brake_state`, `ui8_hall_sensors_state` | Byte `8` (bit 0 = brake, bits `1..3` = hall, bit 4 = speed limit, bits `5..6` = voltage flags) | Byte `2` (`ui8_working_status`: bit 2 = working, bit 6 = motor active, bit 7 = wheel turning) | |
| **Throttle** | `ui16_adc_throttle`, `ui8_throttle_adc_in` | Byte `9` (raw 8b ADC), Byte `10` (mapped `0..255`) | Cyclic data (`index 5`, raw 8b ADC) | |
| **Pedal Torque (Raw & Human)** | `ui16_adc_torque_filtered`<br>`ui16_adc_pedal_torque_delta_display` | Byte `11` (low 8b) & Byte `7` bits `6..7` (high 2b)<br>Bytes `12..13` (denormalized delta for human power) | Byte `3` (`offset_init`) & Byte `4` (`adc_torque - offset_init`) on VLCD5; cyclic data (`index 6` = raw, `index 8` = human W, `index 9` = delta) | |
| **Pedal Torque (Assist)** | `ui16_adc_pedal_torque_delta` (`0..160`) | Bytes `24..25` | Cyclic data (`index 9`) | |
| **Pedal Cadence** | `ui8_pedal_cadence_RPM` | Byte `14` (RPM) | Cyclic data (`index 7`, RPM) | |
| **PWM Duty Cycle** | `ui16_g_duty_cycle` | Byte `15` (`0..100 %`) | Cyclic data (`index 12`, `0..100 %`) | |
| **Motor Speed** | `ui16_motor_speed_erps` | Bytes `16..17` (eRPS) | Cyclic data (`index 11`, eRPS) | |
| **Monitoring / FOC / Motor Current** | `get_monitor_value_for_foc()`<br>`get_monitor_value_for_motor_current()` | Byte `18` (FOC angle / monitor 1)<br>Byte `20` (Motor current / monitor 2) | Byte `4` on stock 850C/EKD01 (`Watts / 10`); cyclic data (`index 4` = battery W, `index 0` = MCU °C) | [8], [17] |


---

## 3. Footnotes & Conversion Rules

* **[1] Low-Voltage Cut-off**: Also computes `ui16_adc_voltage_cut_off` and `ui16_adc_voltage_shutdown` (`cut_off - 100` ADC steps, approx. 9 V below cut-off).
* **[2] Startup Boost**: Kept for UART frame and Flash structure compatibility, but `apply_startup_boost()` has been superseded by the `TORQUE_START` state machine (`update_pedal_torque_state()`), which automatically handles standing starts.
* **[3] Torque Sensor Calibration & ADC Step (`step` vs. `step_adv`)**: On VLCD5, if `torque_sensor_calibrated == 1`, the rider can toggle between `pedal_torque_per_10_bit_adc_step_x100` (`46`) and `pedal_torque_per_10_bit_adc_step_adv_x100` (`34`) via the hidden menu (**ECO** level, menu **3**). On 860C, the display directly sends the active step value in byte `83`.
* **[4] eMTB Mode**: `ui8_eMTB_based_on_power` is no longer used because eMTB mode now shares the unified `apply_torque_assist()` LUT algorithm.
* **[5] Throttle Limits**: On 860C, bytes `12` and `13` were historically used for motor temperature thresholds; they have been repurposed for min/max throttle ADC thresholds.
* **[6] Pedal Deadzone (`offset_adj`)**: In the unified motor core, this parameter is expressed in **normalized torque units (`0..160`, where 1 unit = 0.5 kg)** instead of raw ADC steps. A value of `6` corresponds to a **3 kg** activation threshold.
* **[7] Linearization Knee Point (`knee`)**: Byte `51` (formerly `adc_pedal_torque_range_adj` on 860C) and `m_config.pedal_torque_adc_range_adj` on VLCD5 define the percentage of the ADC range above the knee point between the two linear segments (e.g., `6` = 6 %).
* **[8] Real-Time Monitoring**: The 860C repurposes bytes `52` (torque angle) and `81` (coaster brake threshold) to select internal telemetry variables displayed in the *FOC* and *Motor Current* fields. On VLCD5, these IDs default to `0`.
* **[9] Two-Segment Linearization Constraints ($K_1 \le K_2$)**: When loading configuration (`pedal_torque_update_linearisation_parameters()`), the controller enforces:
  1. `100 <= offset <= 300` and `range >= 50` (with `offset + range <= 600`)
  2. `1 <= knee_percent <= 34`
  3. First-segment slope ($K_1$) must be less than or equal to second-segment slope ($K_2$). With `offset = 160`, `max = 450` (`range = 290`), `knee = 6`, and `step = 46`, we get $K_1 = 0.551 \le K_2 = 0.611$ (valid). If any check fails, `ui8_pedal_torque_parameters_error` becomes non-zero and pedal assist is disabled for safety.
* **[10] Assist Level Encoding (`0..249`)**: For **Power, Torque, eMTB, and Hybrid** modes, the parameter value encodes 3 settings:
  $$\text{Parameter} = 50 \times \text{CurrentGroup} + 5 \times \text{SaturationDigit} + \text{CurveIndex}$$
  * `CurrentGroup` (`0..4`): 20 %, 40 %, 60 %, 80 %, or 100 % of max current.
  * `SaturationDigit` (`0..9`): Pedal weight required to reach group max current (`0` = 88 kg ... `9` = 16 kg).
  * `CurveIndex` (`0..4`): `0` = Slow, `1` = Medium (Quadratic), `2` = High, `3` = Linear, `4` = Decreasing.
  * *Example*: `68` = Group `1` (40 % current) + Saturation `3` (40 kg) + Curve `3` (Linear).
* **[11] VLCD5 Throttle Modes**: The Java Configurator supports 5 modes (`0` = Disabled, `1` = Pedaling required, `2` = 6 km/h without pedaling only, `3` = 6 km/h without pedaling or unlimited while pedaling, `4` = Unconditional). `display_vlcd5.c` dynamically translates these states into `ui8_throttle_legal` and `ui8_wheel_speed_max`.
* **[12] Street / Offroad Power Limit**: On 860C, the display manages the Street/Offroad toggle and sends the active power limit in byte `6`. On VLCD5, `display_vlcd5.c` selects `street_mode_power_limit` or `target_max_battery_power` based on the Street mode state and divides it by `25`.
* **[13] 5th Assist Level Handling (VLCD5)**: The Java Configurator stores only 4 levels (`_1` to `_4`). When `assist_level_5_mode` is enabled (`1` = before ECO, `2` = after TURBO), the 5th level is computed by scaling the ECO or TURBO parameter by `assist_level_5_percent`.
* **[14] Battery SOC Calculation & Cyclic Data Display (VLCD5)**: On 860C, Wh integration and battery bar calculation are performed by the display. On VLCD5, they are computed by the controller (`display_vlcd5.c`) using cell voltage thresholds (`li_ion_cell_volts_*`) and battery capacity (`target_max_battery_capacity`) stored in Flash.
* **[15] OEM Wheel Speed Encoding (VLCD5)**: Bytes `6..7` send the wheel revolution time (`ui16_oem_wheel_speed_time`) in units of ms/2, scaled by the wheel diameter byte received from the display (`ui8_rx_buffer[3]`). When `ui8_display_data_enabled` is active, bytes `6..7` are temporarily overridden with `ui16_display_data_factor / value` so the OEM display renders the chosen metric on its speedometer digits.
* **[16] Error Bitmask vs. Single Error Code**: The unified motor core tracks faults as a bitmask in `ui8_m_system_state` (sent directly to 860C in byte `19`). For VLCD5/VLCD6/XH18/EKD01, `map_system_state_to_oem_fault()` converts the highest-priority active bit into the display-specific numeric fault code (`c_ERROR_*`), also checking Flash config version compatibility (`c_ERROR_MOTOR_CHECK`) and internal XMC1302 MCU temperature > 80 °C (`c_ERROR_OVERTEMPERATURE`).
* **[17] Power & Temperature Telemetry on OEM Displays (Byte 4 & Cyclic Data)**:
  * **TX Byte `4` (Stock 850C / EKD01 only)**: In the 9-byte OEM UART protocol, bytes `3` and `4` are display-dependent. On VLCD5 (`enable_vlcd5 == 1`), they carry torque sensor diagnostics (idle offset and delta). On stock 850C and EKD01 (`enable_850c == 1` or `enable_ekd01 == 1`), which feature a dedicated power field on their main screen, byte `4` transmits electrical battery power in **10 W steps** (`Watts / 10`, computed as `ui16_battery_power_filtered_x10 / 100`, e.g., `25` = `250 W`).
  * **Cyclic Data Display (`index 4` and `index 0`)**: Because displays like VLCD5 lack dedicated power or temperature fields, up to 6 metrics (`display_data_1..6` in Java Configurator) can be cycled sequentially on the speedometer digits (bytes `6..7`) when data display mode is active:
    * **`index 4` (Battery Power)**: Displays filtered electrical battery power in **Watts** (`ui16_battery_power_filtered_x10 / 10`).
    * **`index 0` (Internal MCU Temperature)**: Since the TSDZ8 lacks an external motor temperature sensor, this index has been repurposed to display the internal **XMC1302 microcontroller temperature in °C** (`ui8_temp_celcius`).

## 4. Unused / Legacy `m_config` Parameters (VLCD5 Flash Config)

The following fields are still read from Flash by `upload_m_config()` to maintain 100% binary compatibility with the existing Java Configurator `.ini` files, but are ignored by the unified TSDZ8 firmware:

| `m_config` Field | Legacy Purpose | Reason Ignored in Unified Core |
| :--- | :--- | :--- |
| `main_version` / `sub_version` | Configurator version check | `main_version` is still checked at boot/runtime (`c_ERROR_MOTOR_CHECK`); `sub_version` is informational only. |
| `global_offset_angle` | Manual Hall reference angle offset | Replaced by automatic Hall calibration (`hall_calibrate()` in `motor.c`). |
| `foc_angle_multiplier` | Static FOC lead angle multiplier | Replaced by dynamic speed/voltage/Iq lead model + Id observer (`update_lead_angle()` in `systick.c`). |
| `reserve_3` .. `reserve_8` | Reserved for future use | Unused. |
| `motor_type` / `motor_type_tsdz8` | 36V vs. 48V motor inductance selection | Lead angle and current protections are self-adapting / hardware-configured. |
| `startup_boost_torque_factor`<br>`startup_boost_cadence_step`<br>`startup_boost_on_startup`<br>`startup_boost_at_zero` | Legacy exponential startup boost | Replaced by the `TORQUE_START` standing-start state machine (`update_pedal_torque_state()`). |
| `motor_blocked_counter_threshold`<br>`motor_blocked_battery_current_threshold_x10`<br>`motor_blocked_erps_threshold` | Configurable motor blocked thresholds | Replaced by fixed TSDZ8-tuned constants in `ebike_app.c` (`10` cycles = 1.0 s, `3.0 A`, `10 eRPS`). |
| `enable_temperature_limit`<br>`motor_temperature_min_value_limit`<br>`motor_temperature_max_value_limit`<br>`enable_temperature_error_min_limit`<br>`temperature_sensor_type`<br>`brake_temperature_switch` | External motor temperature sensor (LM35/TMP36) | TSDZ8 has no external motor temp sensor; replaced by internal XMC1302 MCU temp check (`> 80 °C`). |
| `enable_odometer_compensation` | Compensates distance lost during cyclic data display | Disabled / removed in unified VLCD5 driver. |
| `street_mode_throttle_enabled`<br>`street_mode_throttle_legal` | Legacy street throttle flags | Superseded by `throttle_mode` and `street_mode_throttle_mode` (`0..4`). |
| `coaster_brake_enabled`<br>`coaster_brake_torque_threshold` | Coaster brake detection via torque sensor | Coaster brake logic is disabled on TSDZ8. |
| `pedal_torque_adc_angle_adj` | Legacy single-segment torque curve angle | Replaced by two-segment linearisation (`K1` / `K2` via `pedal_torque_adc_range_adj` knee). |
| `torque_sensor_estimated` | Sensorless torque estimation mode | TSDZ8 always uses the physical torque sensor. |
| `emtb_based_on_power` | Switch between torque-based and power-based eMTB | eMTB now uses the unified `apply_torque_assist()` LUT algorithm. |
| `pwm_freq` | PWM switching frequency selection | Fixed at `19 kHz` (`PWM_COUNTER_MAX = 1680`) in `main.h`. |
