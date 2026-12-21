# Open Source Firmware (OSF) for TongSheng TSDZ8 (Unified 860C / SW102 & VLCD5 / VLCD6 / XH18 / EKD01)

This repository is a unified firmware for the **TongSheng TSDZ8** mid-drive motor (based on the Infineon XMC1302 microcontroller), merging two forks of **mbrusa's** TSDZ2 Open Source Firmware:
* **860C / SW102 branch**: Based on [emmebrusa/TSDZ2-Smart-EBike-860C](https://github.com) (requires flashing custom mbrusa firmware on the 860C or SW102 display).
* **VLCD5 / OEM displays branch**: Based on [emmebrusa/TSDZ2-Smart-EBike-1](https://github.com) (works with stock **VLCD5, VLCD6, XH18, stock 850C, and EKD01** displays without modifying the display firmware, using `JavaConfigurator.jar` to flash preferences to the controller).

Both variants share the exact same unified motor control core (two-segment torque sensor linearisation, Spider crank-revolution torque averaging, standing-start state machine, unified 0..249 assist LUT curves, field weakening, hardware/software current protections, and SWD real-time logging).

### Expected Benefits over Stock TSDZ8 Firmware
* Full customization of torque response, power curves, speed/power limits, and riding modes (Power, Torque, Cadence, eMTB, Hybrid, Cruise, Walk).
* Extended telemetry and live diagnostic data on the display.
* Open-source, community-maintained motor control algorithm.

### Reference Links & Community
* Endless Sphere TSDZ2 OSF thread: [endless-sphere.com](https://endless-sphere.com)
* Endless Sphere TSDZ8 thread: [endless-sphere.com (TSDZ8)](https://endless-sphere.com)
* mbrusa Wikis: [860C Wiki](https://github.com) | [VLCD5/OEM Wiki](https://github.com)
* Issue tracker: [github.com](https://github.com)

> **IMPORTANT DISCLAIMER (BETA SOFTWARE):**
> * At this stage, this is a beta version and may contain bugs. **Try it at your own risk!**
> * Installing this firmware will void the warranty of your TSDZ8 mid-drive.
> * We are not responsible for any personal injuries, hardware damage, or accidents caused by the use of this firmware.
> * Consult your local laws and tailor your configuration accordingly.

[![](https://paypalobjects.com)](https://paypal.com)

---

## Overview of Required Steps

Depending on your display, follow the corresponding workflow:

| Step | 860C / SW102 Display | VLCD5 / VLCD6 / XH18 / EKD01 Display |
| :--- | :--- | :--- |
| **1** | Download / clone this repository | Download / clone this repository |
| **2** | Prepare a Segger J-Link adapter & cable | Prepare a Segger J-Link adapter & cable |
| **3** | Flash `OSF_TSDZ8_860C_Vxx_xx_xx.hex` to controller | Flash `OSF_TSDZ8_VLCD5_Vxx_xx_xx.hex` to controller |
| **4** | Flash mbrusa custom firmware onto the 860C / SW102 | Generate `TSDZ8_config.hex` via `JavaConfigurator.jar` and flash it to controller |
| **5** | Configure all parameters directly in the 860C menus | Fine-tune parameters via hidden display menus (`E02`/`E03`/`E04`) if enabled |

---

## 1. Download this Firmware

Download or clone this repository and unzip the archive to a local folder. Precompiled `.hex` files are provided in the release / `files_to_flash` folder.

---

## 2. Preparing J-Link (Hardware & Safety)

You need a **Segger J-Link** debug probe and a programming cable connected to the motor's speed sensor port (replacing the ST-Link used on TSDZ2):
* Kit & flashing guide: [ebikestuff.eu J-Link V9 guide](https://ebikestuff.eu) *(Note: Chinese J-Link V9 clones also work).*
* DIY cable: Cut a TSDZ2 speed sensor extension cord and wire it to the J-Link ribbon cable ([J-Link pinout](https://segger.com) / [Speed sensor pinout](https://empoweredpeople.co.uk)). Verify wire continuity with a multimeter as wire colors vary between suppliers:
  * `SWDIO` (TMS) → J-Link **pin 7** (red on some cables)
  * `SWCLK` (TCK) → J-Link **pin 9** (black on some cables)
  * `GND` → J-Link **pin 4** (orange on some cables)
  * `Vcc / VTRef` → J-Link **pin 1** (brown on some cables — **see critical warning below!**)
* **Tip:** Reconnect the male end of the cut extension cord so you can plug the speed sensor into it during testing without unplugging the J-Link cable every time.

> **CRITICAL HARDWARE WARNING — NEVER POWER WITH BATTERY AND J-LINK SIMULTANEOUSLY:**
> If the controller is powered by the **battery** AND simultaneously receives **3.3 V from J-Link (`VTRef` pin 1)**, the torque sensor driver transistor (**MOSFET Q7**) on the controller board will be **permanently destroyed**!
> * Chinese J-Link clones output 3.3 V on pin 1 by default.
> * **Always** either disconnect/switch OFF the battery while J-Link is connected, **or** disconnect pin 1 (`VTRef`) / remove the 3.3 V jumper inside the J-Link clone and verify `0 V` on pin 1 with a voltmeter. (Genuine Segger J-Link probes do not output 3.3 V by default).

---

## 3. Flashing the Controller Firmware

Follow the J-Flash instructions from [ebikestuff.eu](https://ebikestuff.eu):
* **For 860C / SW102:** Flash `OSF_TSDZ8_860C_Vxx_xx_xx.hex` (UART runs at **19,200 baud**).
* **For VLCD5 / VLCD6 / XH18 / EKD01:** Flash `OSF_TSDZ8_VLCD5_Vxx_xx_xx.hex` (UART runs at **9,600 baud**).

> **Important J-Flash Note (Especially for VLCD5):**
> Use **Target → Manual Programming → Program & Verify** rather than *Production Programming (F7)*, because *Production Programming* erases the entire chip by default. On VLCD5, the controller firmware and the configuration (`TSDZ8_config.hex`) reside in two separate Flash regions; erasing the whole chip when flashing one will wipe the other.

---

## 4. Display Setup & Configuration

### Option A: Using 860C or SW102 Display
The TSDZ8 controller uses the exact same display firmware developed by **mbrusa** for TSDZ2:
* **SW102 firmware:** [sw102-otaupdate-20.1C.5.zip](https://github.com)
* **860C firmware:** [releases/20.1C.5-1-860C](https://github.com)

Follow mbrusa's instructions to update the display, then configure your parameters on the display menus (see Section 5 below for TSDZ8-specific parameter rules).

### Option B: Using VLCD5 / VLCD6 / XH18 / EKD01 Display
No display firmware update is required. Instead, generate a configuration `.hex` file using the **`JavaConfigurator.jar`** included in this repository (do not use older TSDZ2 versions):
1. Ensure Java is installed on your PC and double-click `JavaConfigurator.jar`.
2. Select **`TSDZ8`** as Motor Type, adjust your settings, and click **`Compile HEX file`** to generate `files_to_flash/TSDZ8_config.hex`.
3. Flash `TSDZ8_config.hex` to the controller using J-Flash (*Manual Programming* so the main firmware is not erased).
4. **Main Version Check:** If a major firmware update changes `MAIN_CONFIGURATOR_VERSION`, you must regenerate and reflash `TSDZ8_config.hex` using the matching `JavaConfigurator.jar`; otherwise, the controller blocks the motor and displays **`E09`** (`E08` blinking on XH18).
5. You do **not** need to reflash the main firmware when changing preferences in `TSDZ8_config.hex`.
## 5. TSDZ8-Specific Parameter Rules (860C & Java Configurator)

While general usage follows mbrusa's TSDZ2 documentation, the TSDZ8 firmware uses a **two-segment torque sensor linearisation model**, a **crank-revolution torque averaging algorithm ("Spider logic")**, and **unified torque-to-current assist curves**. Several legacy TSDZ2 fields have been repurposed accordingly.

### 5.1 Torque Sensor Configuration & Calibration
The TSDZ8 torque sensor output is non-linear above a "knee" load (where sensitivity drops) and varies slightly across pedal angles.
* **Calibration (Recommended):** Apply known weights (e.g., 0 to 80 kg) to a horizontal crank arm and record the raw ADC value (shown on 860C *Technical* menu or VLCD5 cyclic data `index 6`). Enter these values into `Doc/torque_sensor_calibration_860C_en.html` to compute your exact parameters.
* **Uncalibrated / Typical TSDZ8 Starting Values:**
  * **Pedal torque ADC offset** (`m_config.pedal_torque_adc_offset`): Set to the **maximum raw ADC value observed over a full crank rotation with no weight on the pedals** (typically `150`–`200`).
    * *Important:* At power-on, keep your feet off the pedals for the first **3 seconds**. The firmware checks that the measured resting ADC stays between `(offset - 30)` and `(offset + offset_adj)`. If it is outside this range, **`ERR 02`** is triggered and the motor is blocked for safety.
  * **Pedal torque ADC max** (`m_config.pedal_torque_adc_max`): Raw ADC at ~80 kg load (typically `420`–`450`).
  * **Torque range adj / Knee %** (`m_config.pedal_torque_adc_range_adj`): Percentage of the ADC range above the knee point (valid range `1`–`34`, default **`6`** = 6 %).
  * **Torque ADC step** (`m_config.pedal_torque_per_10_bit_adc_step_x100`): Slope of the first linear segment (default **`46`**). On VLCD5, if *Torque sensor calibrated* is enabled, you can toggle between standard `step` (`46`) and `step_adv` (`34`) via the hidden display menu (**ECO** level → **E04**).
  * **Torque offset adj / Deadzone** (`m_config.pedal_torque_adc_offset_adj`): Pedal activation threshold expressed in **normalized torque units (`0..160`, where 1 unit = 0.5 kg)**—e.g., **`6`** = **3.0 kg** threshold before motor assist starts (increase to reduce ghost starts/consumption, decrease for instant sensitivity).
* **Constraints Enforced by Firmware:** `100 <= offset <= 300`, `range (max - offset) >= 50`, `offset + range <= 600`, `1 <= knee <= 34`, and first-segment slope $K_1 \le$ second-segment slope $K_2$. If any constraint is violated, pedal assist is disabled for safety.
* **Assist w/o pedal & Torque ADC threshold:** Enables assist when pressing the pedal at 0 RPM (threshold `0..100`, typical `10`–`20`). Keep disabled if brake sensors are not installed.
* **Repurposed Fields on 860C Only:**
  * **Coaster brake ADC** (`5..40`): Selects the telemetry ID displayed in **"Motor current"** on the main screen (see Section 7). *(Coaster brake is not supported on TSDZ8).*
  * **Torque angle adj** (`0..40`): Selects the telemetry ID displayed in **"FOC"** on the *Technical* screen (see Section 7).
### 5.2 Assist Modes & Assist Level Encoding (`0..249`) — IMPORTANT
Unlike TSDZ2 (where assist levels were simple linear multipliers), **Power, Torque, eMTB, and Hybrid** modes all use a unified pedal-torque-to-current Look-Up Table (LUT).
Each assist level value (`0..249`) encodes **three independent parameters** using the formula:

$$\text{Assist Value} = (50 \times \text{CurrentGroup}) + (5 \times \text{SaturationDigit}) + \text{CurveIndex}$$

1. **`CurrentGroup` (`0..4`) — Maximum motor current percentage:**
   * `0` = 20 % | `1` = 40 % | `2` = 60 % | `3` = 80 % | `4` = 100 %
2. **`SaturationDigit` (`0..9`) — Pedal weight required to reach `CurrentGroup` max current:**
   * `0` = 88 kg | `1` = 64 kg | `2` = 48 kg | `3` = 40 kg | `4` = 36 kg | `5` = 32 kg | `6` = 28 kg | `7` = 24 kg | `8` = 20 kg | `9` = 16 kg
3. **`CurveIndex` (`0..4`) — Progression profile:**
   * `0` = **Slow** (deep concave, very gentle at light pressure)
   * `1` = **Medium** (quadratic, eMTB-like)
   * `2` = **High** (mild concave)
   * `3` = **Linear** (proportional to pedal pressure)
   * `4` = **Decreasing** (convex, strong assist at light pressure, tapers near saturation)

* **Example:** For 60 % max current (`2`), saturating at 40 kg (`3`), with a Linear curve (`3`): $(2 \times 50) + (3 \times 5) + 3 = \mathbf{118}$.
* **VLCD5 Defaults:** Power & Torque levels 1..4 default to `68, 73, 78, 83`; eMTB levels 1..4 default to `66, 71, 76, 81`.
* **Visual Curve Generator:** Open `Doc/TSDZ8_Assist_curve_generator.html` (see `Doc/TSDZ8_Assist_curve_generator.md`) to preview and design your curves.
* **Key Notes:**
  * **Power Assist Mode** uses its own assist level table (`power_assist_level_*`) with the torque LUT (no longer multiplied by cadence).
  * **Hybrid Mode** dynamically delivers the **maximum** current requested by either the **Power** parameter or the **Torque** parameter at the active assist level (allowing, for example, a linear curve at low torque transitioning into a quadratic curve at high torque).
  * **Cadence Assist, Cruise, and Walk Assist** continue to use speed/cadence targets as in TSDZ2.
  * **Legacy Startup Boost** settings are superseded by the automatic `TORQUE_START` standing-start state machine; use **Smooth Start** if you want softer initial engagement.

### 5.3 Protections, Throttle & Temperature
* **Overcurrent Protections (SOFT vs. FATAL):**
  * User battery current and power limits (Street / Offroad) regulate target current smoothly.
  * Hardware/firmware safety protections use fixed TSDZ8 limits (see `current_protection.h`):
    * **SOFT overcurrent** (phase RMS or sustained battery current): Temporarily limits duty cycle for ~2 seconds and displays the overcurrent warning, then recovers automatically without requiring a power cycle.
    * **FATAL overcurrent** (instantaneous phase peak, fast battery trip, hardware comparator, or severe battery overcurrent): Immediately disables PWM and locks the motor until power off/on.
* **Throttle:** Configure min/max ADC limits (`adc_throttle_min_value` / `max_value`) with a small deadband margin above resting voltage. On 860C, set *Optional ADC* to *Throttle* (repurposed *Motor temperature* menu).
* **Temperature Sensor:** The TSDZ8 has no external motor thermistor. Internal **XMC1302 MCU die temperature** is monitored automatically (triggers `E06` on OEM displays above 80 °C). You may also wire an external thermal switch in parallel with the brake sensor if desired.

---

## 6. Developer Guide (Building from Source)

### 6.1 Toolchain Setup (ModusToolbox 3.3 + VS Code)
1. Install **Infineon ModusToolbox 3.3** and **Visual Studio Code** following steps 1.1–1.3 of the [Infineon VS Code User Guide](https://infineon.com).
   > **CRITICAL:** You **must** install **ModusToolbox version 3.3**. Several generated hardware initialization files (`cycfg_*`) were manually tailored for TSDZ8; opening the project in a different ModusToolbox version may silently regenerate them and break motor operation.
2. Place the repository inside a clean directory path without spaces.
3. Open **`modus-shell`**, navigate (`cd`) to the `OSF` folder, and run:
   ```bash
   make getlibs
   make vscode
4. Open VS Code → File → Open Workspace from File... → select TSDZ8.code-workspace.

6.2 Switching Between 860C and VLCD5 Builds

The codebase uses a unified motor core (ebike_app.c) and a display abstraction layer (display_interface.h) with two interchangeable drivers (display_860c.c and display_vlcd5.c):
• Open main.h and locate #define USE_TSDZ8_VLCD5_VERSION:
	• Commented out (//#define USE_TSDZ8_VLCD5_VERSION): Builds the 860C / SW102 firmware (UART at 19,200 baud).
	• Uncommented (#define USE_TSDZ8_VLCD5_VERSION): Builds the VLCD5 / VLCD6 / XH18 / EKD01 firmware (UART at 9,600 baud, includes config.c and eeprom.c).
• Run Terminal → Run Build Task in VS Code. The compiled .hex output (mtb-example-xmc-gpio-toggle.hex) is generated in build/tsdz8_for_GPIO_TEST/Debug/ (or build/last_config/).
---

## 7. Real-Time Data Monitoring & Diagnostics

For detailed parameter mapping between 860C frames and VLCD5 Flash/EEPROM fields, see `MAPPING_CONFIG_TSDZ8.md`.

### 7.1 On-Display Monitoring (860C)
Up to 2 live diagnostic metrics (IDs `5..27`) can be displayed simultaneously on the 860C:
* Set **Coaster brake ADC** (`5..40`) in *Torque* menu → displays in **"Motor current"** on the main screen (scaled by `×2`, i.e., `50` displays as `10.0`).
* Set **Torque angle adj** (`0..40`) in *Torque* menu → displays in **"FOC"** on the *Technical* screen (scaled by `×1.4`).
* **Resetting Min/Max & Soft Flags:** Toggle the lights ON/OFF (long press on `+`) to clear recorded peak values.

| Field | ID | Unit | Type | Meaning | Nominal Reference |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `MON_LEAD_BASE` | `5` | `100 + deg` | actual | Base FOC lead angle | |
| `MON_LEAD_CORR` | `6` | `100 + deg` | actual | Automatic Id lead angle correction | |
| `MON_LEAD_FW` | `7` | `100 + deg` | actual | Field weakening lead offset | |
| `MON_LEAD_TOTAL` | `8` | `100 + deg` | actual | Total FOC lead angle | |
| `MON_LEAD_BASE_MAX` | `9` | `100 + deg` | max | Max base lead angle | |
| `MON_LEAD_CORR_MIN` | `10` | `100 + deg` | min | Min lead angle correction | |
| `MON_LEAD_CORR_MAX` | `11` | `100 + deg` | max | Max lead angle correction | |
| `MON_LEAD_CORR_ABS_MAX` | `12` | `100 + deg` | abs max | Max absolute lead correction | |
| `MON_LEAD_FW_MAX` | `13` | `100 + deg` | max | Max field weakening offset | |
| `MON_LEAD_TOTAL_MAX` | `14` | `100 + deg` | max | Max total lead angle | |
| `MON_PSI_MIN` | `15` | `100 + deg` | min | Min current vector angle $\psi$ | |
| `MON_PSI_MAX` | `16` | `100 + deg` | max | Max current vector angle $\psi$ | |
| `MON_PSI_ABS_MAX` | `17` | `100 + deg` | abs max | Max absolute current angle $\psi$ | |
| `MON_DUTY_MAX` | `18` | `%` | max | Max PWM duty cycle | `100 %` (`65536`) |
| `MON_IMAG2_REG_MAX` | `19` | `%` | max | Max regulated phase current | `40 A` peak nominal |
| `MON_IMAG2_FILT_MAX` | `20` | `%` | max | Max filtered phase current | `40 A` peak nominal |
| `MON_IMAG2_MAX` | `21` | `%` | max | Max instantaneous phase current | `40 A` peak nominal |
| `MON_IDC_FILT_MAX` | `22` | `%` | max | Max filtered battery current | `21 A` nominal |
| `MON_IDC_MAX` | `23` | `%` | max | Max instantaneous battery current | `21 A` nominal |
| `MON_ERROR_FLAGS` | `24` | bitmask | latch | Active/latched protection flags (use *Motor current* field) | See table below |
| `MON_ERROR_CODE` | `25` | code | latch | Protection code (`current_protection.h`) | |
| `MON_ERROR_CURRENT` | `26` | `%` | latch | Current latched when protection tripped | `40 A` phase or `21 A` batt |
| `MON_DEBUG` | `27` | raw | live | Custom debug variables (`ui8_mon_debug_in_*`) | |

#### Bit Flags in `MON_ERROR_FLAGS` (ID 24)
| Bit | Mask | Condition | Meaning |
| :---: | :---: | :--- | :--- |
| **1** | `2` | `mon_imag2_reg_max > ui32_imag2_regul_max` | Phase current regulation reached |
| **2** | `4` | `mon_idc_filt_max > MON_IDC_NOMINAL_STEPS` | Filtered battery current > 21 A |
| **3** | `8` | `fault_current_rms` | Soft phase RMS overcurrent tripped |
| **4** | `16` | `fault_Idc_slow` | Soft battery slow overcurrent tripped |
| **5** | `32` | `fault_idc_fast \|\| fault_comparator \|\| CPROT_FATAL_BATT_OVERCURRENT` | Fatal battery overcurrent tripped |
| **6** | `64` | `fault_phase_current_peak` | Fatal phase peak overcurrent tripped |

### 7.2 High-Speed SWD Logger & uC/Probe
* **SWD Logger (`GENERATE_LOG_DATA == 1` in `main.h`):** Both 860C and VLCD5 builds continuously write a 48-byte coherent snapshot (`swd_log_t`) at fixed RAM address `0x20003F00` every 25 ms, allowing an external RP2040 SWD logger to record all motor and sensor telemetry without halting the CPU.
* **Infineon uC/Probe:** Connect J-Link via SWD (4000 kHz) and load `uc_probmonitoring.wspx` (pointing to `mtb-example-xmc-gpio-toggle.elf`) to inspect live variables, simulate wheel speed (`ui8_wheel_speed_simulate`), or run open-loop motor tests (`ui8_test_mode_flag`).
