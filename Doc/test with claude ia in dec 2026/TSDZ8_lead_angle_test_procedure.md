# TSDZ8 sinusoidal firmware: lead angle test and tuning procedure

Document date: 2026-12-06. Applies to the TSDZ8 firmware (XMC1404, ModusToolbox, VS Code on Windows) with
sinusoidal drive at about 19 kHz, Hall sensors followed by a PLL, Clarke/Park transforms and a slow
automatic correction of the lead angle based on Id (this is not a true FOC).

The goal of this document is to let a person who is not an expert reproduce every test that was used to
validate the automatic lead correction and to find the best formula for the **base lead angle**
(the starting value that the automatic correction then refines). It also explains how to return to a
production build.

> **Names to check.** This document uses the names found in the source files at the time of writing
> (`DEBUG_SLOW_FILTERS`, `MAX_LEAD_CORR_DEGREE`, `ui8_lead_corr_enable`, `i16_lead_manual_offset_x10`,
> `sf_*`, ...). If a name differs in your tree, search for it in `systick.c`, `motor.c`, `ebike_app.c`
> and the header files, and adapt the instructions.

---

## 0. Safety and good practice

- Run tests with the drive wheel in a **home trainer** or any set-up where the bike cannot move away.
  Keep a way to stop the motor immediately (brake sensor, power switch, battery connector reachable).
- A fixed duty cycle is **not** a speed or current limit: if the load disappears, the speed rises. Never
  leave the bike unattended while a test is running.
- Do not exceed the rated current of the controller, motor and battery. Watch the temperature of the
  motor and of the controller during long sweeps.
- Use a fully charged battery and write down its voltage at the beginning of every session (the result
  depends on `Vbat`).
- Test builds contain test code (`TESTING_MODE`, `DEBUG_*`, `sf_*`). **Never ship them** (see section 9).
- Change **one thing at a time** and write down every value (template in section 10).

---

## 1. Background for newcomers

### 1.1 Currents and the Park frame

The controller measures the three phase currents Iu, Iv and Iw. Clarke and Park transforms convert
them to two numbers in a frame that turns with the rotor:

- **Iq**: the part of the current that produces torque.
- **Id**: the part of the current that produces no torque. For this kind of motor the most efficient
  operation is at **Id = 0** (current aligned with the torque axis).

The angle of the current vector in this frame is called **psi**: `psi = atan(-Id / Iq)`.
`psi = 0` means `Id = 0`.

### 1.2 The lead angle

The PWM voltage vector is applied with an angle **ahead** of the rotor position. This advance is the
**lead angle**. The firmware computes it as:

```
lead_total = lead_base_rpm(erps) + lead_base_current(battery current)   [capped]
           + lead_corr            (automatic correction based on Id, limited to +-MAX_LEAD_CORR_DEGREE)
           + fw_lead_offset       (field weakening, 0 in all tests)
           + manual offset        (i16_lead_manual_offset_x10, test only)
```

- **Base lead**: a table of lead versus speed plus a term proportional to the battery current. This is
  what the second part of this procedure tries to improve.
- **Automatic correction**: runs at 200 Hz. When Id (averaged over 64 PWM periods) is outside a small
  dead band, the correction moves in small steps (0.02 to 0.35 degree per update) to bring Id back to 0.
  Id > 0 means the lead is too small, Id < 0 means it is too large. The correction is reset to 0 below
  the low speed threshold and is frozen while field weakening adds lead on purpose.
- **Dead band**: `max(3 % of Iq, 40)`, where `K_REL_Q15 = 983` (3 %) and `IDABS_DEFAULT = 40` (40 units of 15 bits, which is 5 ADC counts).

### 1.3 What was measured so far (36 V battery, home trainer)

- The automatic correction converges to `Id = 0` (psi within +-0.3 degree on average), whatever the
  starting manual offset (tested +-2 degrees). The final lead is repeatable within 0.3 to 0.6 degree.
- The lead that gives `Id = 0` is almost flat versus speed, about **14.5 to 15 degrees** from 66 to 179
  erps at roughly 2 to 3 A battery current. The old table, which rises from 0 to 27 degrees, was
  obtained with a regulation that was not working, so it should not be trusted.
- The dependence on the battery current is not yet known. This is what Step A measures.
- The lead is a very sensitive quantity: around `Id = 0`, 1 degree of lead changes psi by about
  6 to 13 degrees (about 10 as a rule of thumb). So an error of a few degrees on `cordic_offset`
  (which only shifts the measurement) causes an error of only a fraction of a degree on the lead.

### 1.4 Candidate formula for the base lead (to be validated)

With `Id = 0`, the voltage vector must compensate the inductive voltage drop, so
`sin(lead) = omega * L * Iq / V`. For small angles this gives:

```
lead_base = A0 + A1 * erps + K * erps * Iq / (D * Vbat)
```

- `A0`: constant offset (Hall position, delays), about 12 degrees in the tests so far.
- `A1 * erps`: small term for a fixed time delay (ADC, PWM, PLL).
- `K * erps * Iq / (D * Vbat)`: physical term (`D` = duty cycle from 0 to 1). `Vbat` in the denominator
  should make the formula valid for both 36 V and 48 V batteries. Only 36 V was tested by the author.

---

## 2. Equipment and preparation

- TSDZ8 controller with the test firmware, motor, battery (36 V or 48 V), and the bike in a home trainer.
- A programming/debug probe and **ucProbe** (Infineon) connected to the controller.
- Optional: a DC clamp or a bench power meter to cross-check the battery current.
- A way to change the load: trainer resistance, gear, partial hand braking of the rear wheel.
- A spreadsheet to record the points (template in section 10) and to fit the formula (section 8).

---

## 3. Units and conventions

| Quantity | Unit used in the firmware / ucProbe |
|---|---|
| Speed | `erps` = electrical revolutions per second. `rpm = erps x 15` (4 pole pairs) |
| Angles (internal) | Q8.8 where 65536 = 360 degrees, so 1 degree = 182.04 units |
| Angles (`sf_*_x10`) | tenths of degree (e.g. 148 = 14.8 degrees) |
| `sf_*_x10` currents | tenths of ADC counts (e.g. 1572 = 157.2 counts) |
| `debug_id`, `debug_iq` | 15-bit units: **1 ADC count = 8 units** |
| Battery current (15 bits) | 1 unit = 0.005 A (`ui32_adc_battery_current_15b`) |
| `sf_idc_x100` | hundredths of ampere (e.g. 235 = 2.35 A) |
| Duty cycle | `ui16_g_duty_cycle` in Q8.8, 100 % = 65536. `sf_duty_x1000` = D x 1000 |
| Duty in test mode | `ui8_duty_cycle_target_testing`, 0 to 255 (255 = 100 %) |
| Phase current scale | about 25 to 30 ADC counts per ampere (see `sf_r_x10`) |

Sign convention for psi: `sf_psi_x10 > 0` means `Id < 0`, i.e. the lead is **larger** than the value
that gives `Id = 0`. `sf_psi_x10 < 0` means the lead is smaller.

The ucProbe display refreshes about every 335 ms and the variables are not read at the same instant.
To obtain a coherent set of values use `sf_hold` (section 6).

---

## 4. Build configuration for each test

Where a name is a `#define`, you must recompile. Where it is a variable, you can change it with
ucProbe without recompiling (declare it `volatile` and add it to the ucProbe watch list).

| Setting | Production | Step 0 | Step 1 | Step 2 | Step 3 | Step A | Step B | Step C |
|---|---|---|---|---|---|---|---|---|
| `TESTING_MODE` (define) | **off** | on | on | on | on | on | on | on |
| `DEBUG_HALL_LATENCY` | 0 | **1** | 0 | 0 | 0 | 0 | 0 | 0 |
| `DEBUG_TORQUE_PHASE` | 0 | 0 | 1 (optional) | 0 | 0 | 0 | 0 | 0 |
| `DEBUG_NOISE_CAPTURE` | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `DEBUG_SLOW_FILTERS` | 0 | 0 | **1** | **1** | **1** | **1** | **1** | **1** |
| `MAX_LEAD_CORR_DEGREE` (define) | final choice (7 or 10) | 0 | 0 | 7 | 0 | 10 | 10 | 10 |
| `ui8_lead_corr_enable` (variable) | 1 | 0 | 0 | **1** | **0** | **1** | **0** | 1 |
| `ui8_field_weakening_enabled` | as wanted | 0 | 0 | **0** | 0 | 0 | 0 | 0 |
| `i16_lead_manual_offset_x10` | **0** | 0 | 0 | 0 | swept | 0 | swept | 0 |
| `cordic_offset` | 158 | 158 | 158 | 158 | adjusted | 158 | 158 | 158 |
| `i16_park_comp_x16` | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `ui8_adc_exclude_rank` | project default | default | default | default | default | default | default | 0 / 1 / 2 |

Notes:

- `ui8_lead_corr_enable = 0` also resets the correction to 0 (the lead is then the base plus the manual offset).
- Field weakening (FW) must be off during these tests, because it moves the lead on purpose. If the FW
  is driven by the display toggle, turn it off on the display (or force `ui8_field_weakening_enabled`
  to 0 in the test build).
- In `TESTING_MODE`, the PWM is cut as soon as the duty is 0 and both targets
  (`ui8_duty_cycle_target_testing` and `ui8_battery_current_target_testing`) are 0.
- `cordic_offset` and `i16_park_comp_x16` are best made `volatile` variables in the test build so that
  they can be changed from ucProbe. In production they are constants.

---

## 5. ucProbe set-up

### 5.1 Variables to make writable

| Variable | Type | Typical value | Use |
|---|---|---|---|
| `ui8_duty_cycle_target_testing` | uint8 | 0 to 255 | Duty in test mode |
| `ui8_battery_current_target_testing` | uint8 | see code | Current target in test mode (alternative to a fixed duty) |
| `sf_filter_shift` | uint8 | 7 (fast) to 10 (slow) | Filter time constant = 5 ms x 2^shift. 7 = 0.64 s, 8 = 1.3 s, 9 = 2.6 s, 10 = 5.1 s |
| `sf_reset` | uint8 | write 1 | Restart the filters and the min/max values from the present values |
| `sf_hold` | uint8 | write 1 / 0 | 1 = freeze all `sf_*` values (coherent reading), 0 = resume |
| `sf_idc_offset_15b` | int16 | 0 | Zero offset of the battery current (15-bit units), if the sensor has an offset |
| `i16_lead_manual_offset_x10` | int16 | 0 | Manual lead offset in tenths of degree (+20 = +2 degrees) |
| `ui8_lead_corr_enable` | uint8 | 0 or 1 | Enable or disable the automatic correction |
| `cordic_offset` | uint8/16 | 158 | Park angle offset (Step 3 only) |
| `i16_park_comp_x16` | int16 | 0 | Park angle compensation proportional to speed, in 1/16 of a PWM angle step (only if a clear speed trend is found) |
| `ui8_adc_exclude_rank` | uint8 | 0, 1, 2 | Which phase is excluded when the current is too high (Step C) |

### 5.2 Variables to display

Group 1, the main set (all frozen together by `sf_hold`):

| Variable | Meaning |
|---|---|
| `sf_erps_x10` | Filtered speed, erps x 10 (rpm = erps x 15) |
| `sf_duty_x1000` | Duty D x 1000 |
| `sf_idc_x100` | Battery current, 0.01 A |
| `sf_id_x10`, `sf_iq_x10` | Filtered Id and Iq, tenths of ADC counts |
| `sf_psi_x10` | `atan(-Id/Iq)`, tenths of degree (see sign convention) |
| `sf_id_over_iq_x1000` | Id / Iq x 1000 |
| `sf_imean_x10` | Amplitude of the fundamental current, sqrt(Id² + Iq²) |
| `sf_imag_x10` | Amplitude including noise and ripple; `sf_imag_over_imean_x100` = noise ratio (100 = no noise) |
| `sf_lead_x10` | Total lead, tenths of degree (includes manual offset) |
| `sf_lead_base_x10` | Base lead from the table and the current term |
| `sf_lead_corr_x10` | Automatic correction (signed); +-100 = saturated at 10 degrees |
| `sf_phi_x10` | `sf_lead - sf_psi`, indicative angle between voltage and current |
| `sf_r_x10`, `sf_r_cos_x10`, `sf_r_dt_x10` | Ratio ADC counts per ampere x 10 (0 if Idc < 0.3 A). The minimum of `sf_r_x10` versus lead is used as the efficiency reference |
| `sf_id_sigma_x10`, `sf_iq_sigma_x10` | Noise on raw Id and Iq (standard deviation, tenths of counts) |
| `sf_phase_sum_rms_x10` | RMS of Iu + Iv + Iw, tenths of counts (noise indicator) |
| `sf_psi_inst_min_x10`, `sf_psi_inst_max_x10` | Min and max of the instantaneous psi since the last `sf_reset` (mostly measurement noise) |

Group 2, if these variables exist in your build (min and max of the lead since `sf_reset`, to see whether the
regulator oscillates): `sf_lead_inst_min_x10`, `sf_lead_inst_max_x10`, `sf_lead_corr_min_x10`,
`sf_lead_corr_max_x10`. A spread of about 0.5 to 1 degree means the regulator is stable.

Group 3, live values that are not frozen by `sf_hold`: `debug_erps`, `debug_rpm`, `debug_id`, `debug_iq`,
`debug_Iuvw`, `lead_corr_q8_8`, `ui16_lead_total_q8_8`, `ui16_g_duty_cycle`.

Group 4, Step 0 only: `debug_hall_events_missed`, `debug_hall_latency_last_us`, `debug_hall_latency_max_us`,
`debug_hall_latency_bins[4]`, `irq0_max`, `irq1_max`. Step 1 only: `debug_torque_phase_at_start`.

---

## 6. Recipe for one measurement point

Use this recipe at every point of every step.

1. Set the test condition (duty or current target, load, manual offset...). Wait until the speed is stable.
2. Set `sf_filter_shift = 10` (or 9 for a faster session).
3. Write `sf_reset = 1`.
4. Wait **15 to 20 seconds** (about three time constants at shift 10; 8 to 10 s at shift 9).
   Do not change the load meanwhile.
5. Write `sf_hold = 1`. All `sf_*` values are now frozen together.
6. Read the values (ucProbe refreshes slowly, so wait a second) and write them in the data sheet.
7. Write `sf_hold = 0` before changing the condition.

Quality check of a point: `sf_psi_x10` close to 0 and `sf_lead_corr_x10` not at its limit mean the
regulator converged. If the correction is at its limit, the base lead is too far from the optimum
(raise `MAX_LEAD_CORR_DEGREE` or correct the base).

---

## 7. The test steps

### Step 0: check the Hall timing

Purpose: verify that the Hall capture and the interrupt timing are healthy.

1. Build with `DEBUG_HALL_LATENCY = 1` and `cordic_offset = 158`.
2. Run the motor at several speeds.
3. Check: `debug_hall_events_missed == 0`; `debug_hall_latency_max_us` is 1 to 2 microseconds (1 microsecond per timer tick, so 0 to 1 is only quantization); `irq0_max` and `irq1_max` are stable.
4. The Hall time stamp is read from the capture register (`HALL_CAPTURE_INDEX 1`), not from the running timer.
5. Set `DEBUG_HALL_LATENCY` back to 0 afterwards (it adds code to the Hall interrupt).

### Step 1: noise on Iu + Iv + Iw at restart (regression check)

Purpose: verify that the current noise is the same after every motor restart. This problem was solved
(the second ADC queue was removed); this step is kept to detect a regression.

1. Build with `DEBUG_SLOW_FILTERS = 1` (optionally `DEBUG_TORQUE_PHASE = 1`).
2. Stop and restart the motor at least 15 times (apply the brake, release it, the motor restarts).
3. After every restart note `sf_phase_sum_rms_x10`. It must be the same each time (the author measured
   about 222 +-3). Two or three distinct levels would mean the problem is back.
4. Also check the bias values `ADC_Bias_Iu/Iv/Iw`. They change slightly while the brake is applied, so
   it is better to note them once the motor is running (then they are fixed).

### Step 2: automatic lead correction

Purpose: verify that the regulator brings `Id` to 0 at several speeds.

Settings: `DEBUG_SLOW_FILTERS = 1`, `MAX_LEAD_CORR_DEGREE = 7` (or 10), `ui8_lead_corr_enable = 1`,
FW off, manual offset 0, `sf_filter_shift = 10`.

1. Choose a load that gives about 2 A battery current (it will not be exactly constant).
2. For each duty in 100, 140, 180 (and 220 last, see the note), apply the recipe of section 6.
3. Record `sf_erps_x10`, `sf_idc_x100`, `sf_id_x10`, `sf_iq_x10`, `sf_psi_x10`, `sf_lead_x10`,
   `sf_lead_base_x10`, `sf_lead_corr_x10` and `sf_r_x10`.

Expected: `sf_id_x10` within about +-10 (one count), `sf_psi_x10` within about +-5 (0.5 degree),
`sf_lead_x10` about 145 to 157, no saturation of `sf_lead_corr_x10`.

Optional repeatability test: at one duty, start once with `i16_lead_manual_offset_x10 = +30` and once with
`-30`. After the filters settle, `sf_lead_x10` must be almost the same (the regulator cancels the manual
offset), within 0.3 to 0.6 degree.

Note on duty 220 and above: the firmware may exclude one phase from the Clarke/Park computation when the
current window is short, so Id and Iq are noisier there. A poor result at 220 does not prove that the
regulator is wrong. These duties are studied in Step C.

### Step 3: `cordic_offset` (Park angle offset)

Purpose: calibrate the measurement of Id/Iq. `cordic_offset` only changes the measurement, not the PWM
angle, so it does not change the lead that is applied to the motor.

Settings: automatic correction **off** (`ui8_lead_corr_enable = 0`), FW off.

1. At a fixed duty and load, sweep `i16_lead_manual_offset_x10` (for example -50, -30, -10, 0, +10, +30, +50) and apply the recipe at each point.
2. Find the offset where `sf_r_x10`, `sf_imean_x10` and `sf_imag_x10` are minimal (the curve is flat, so use the middle of the flat zone).
3. At that offset read `sf_psi_x10`. If psi is not close to 0, change `cordic_offset`: **increasing** it **decreases** psi. One step is about 1.4 to 1.8 degrees of psi.
4. Repeat at a second speed (a duty that gives about 20 to 40 % more erps).
5. Keep one value for both speeds if the variation is within about +-5 degrees of psi. The value found was **158**: psi 0 at 73 erps and -2.6 degrees at 140 erps. Because of the sensitivity of the lead, a psi error of 5 degrees is worth only about 0.5 degree of lead.
6. Do not touch `i16_park_comp_x16` unless a clear trend of psi with speed appears.

### Step A: optimum lead versus battery current

Purpose: measure how the lead that gives `Id = 0` depends on the battery current. This is the key data for the
base formula. The home trainer limits the range: at duty 140 the current cannot go much above 2.3 A, at
duty 200 it can reach about 4 A.

Settings: correction **on**, `MAX_LEAD_CORR_DEGREE = 10`, FW off, manual offset 0.

1. Duty 140: three currents between about 1.3 and 2.3 A (lighter load for the low values).
2. Duty 200: four currents, about 1.5, 2.3, 3 and 4 A.
3. How to change the current: trainer resistance, gear, partial hand braking of the rear wheel
   (this also lowers the speed; the speed is recorded anyway), or the current target mode of `TESTING_MODE`
   (`ui8_battery_current_target_testing`), where the duty adjusts by itself.
4. At every point apply the recipe and record **`sf_erps_x10`, `sf_idc_x100`, `sf_duty_x1000`,
   `sf_iq_x10`**, `sf_id_x10`, `sf_psi_x10`, `sf_lead_x10`, `sf_lead_base_x10`, `sf_lead_corr_x10`,
   `sf_r_x10`, and the battery voltage.
5. If `sf_lead_corr_x10` reaches +-100 the point is saturated and cannot be used as an optimum.

The optimum lead of a point is `sf_lead_x10` (it is the total lead when `Id = 0`).

### Step B: efficiency versus lead (check that `Id = 0` is the optimum)

Purpose: confirm that the lead found by the regulator is the one that minimizes `sf_r_x10`.

Settings: correction **off** (`ui8_lead_corr_enable = 0`), the lead is now the base plus the manual offset.

1. Choose two operating points: duty 140 at about 2.3 A, and duty 200 at the highest current you can get.
2. At each point, first note the optimum lead found in Step A (`sf_lead_x10` with the correction on).
3. With the correction off, set the manual offset so that `sf_lead_x10` equals that optimum, then sweep
   it by -30, -20, -10, 0, +10, +20, +30 (relative to that value). Keep duty and load constant.
4. Record `sf_lead_x10`, `sf_r_x10`, `sf_imean_x10`, `sf_psi_x10` and `sf_id_x10` at every offset.
5. Expected: `sf_psi_x10` crosses 0 near the optimum lead and `sf_r_x10` is minimal nearby. In earlier
   tests too little lead cost more than too much (R rose by about 14 % at 3 degrees too little, about
   2 % at 4 degrees too much), so an error on the generous side is less costly.

### Step C: high duty (200 to 255)

Purpose: check the noise and the accuracy of Id/Iq when the current window is short and one phase is
excluded from the computation.

1. For duty 200, 220, 240 and 255, record `sf_id_sigma_x10`, `sf_iq_sigma_x10`, `sf_phase_sum_rms_x10`,
   `sf_r_x10`, `sf_iq_x10` and `sf_idc_x100`.
2. Repeat with `ui8_adc_exclude_rank` = 0, 1 and 2 at the same duty and load. Choose the value with the
   lowest noise and the most plausible `sf_iq_x10` (at duty 220 an Iq about 20 % lower than expected from
   the battery current was seen; this must be understood).
3. Check that the correction does not saturate.

### Step D: fit the base lead formula (see section 8)

---

## 8. Fitting the base lead formula

Collect from Steps A and 2: `erps`, `D = sf_duty_x1000 / 1000`, `Idc`, `Iq` (in amperes), `Vbat`, and the
optimum `lead = sf_lead_x10 / 10`.

1. Convert Iq to amperes with the counts-per-ampere ratio `r = sf_r_x10 / 10` (about 28 to 32):
   `Iq_A = (sf_iq_x10 / 10) / r`.
2. Compute `x = erps * Iq_A / (D * Vbat)` for every point.
3. Fit `lead = A0 + A1 * erps + K * x` by least squares in the spreadsheet (three parameters).
   First try `A1 = 0` and look at the residuals.
4. Check the result: the residual error on the optimum lead should be below about 1 degree.
5. Implementation notes for the firmware:
   - the formula is evaluated at 200 Hz in `update_lead_angle()` (SysTick, lowest priority); one division is acceptable there, never inside the PWM interrupts;
   - for angles below 10 degrees the small-angle form is enough, no arcsin or arctan is needed;
   - keep the cap on the base lead and the final total clamp;
   - the automatic correction stays active; after the change, `sf_lead_corr_x10` should settle close to 0
     (below 1 to 2 degrees) at every test point. If it does not, refit.
6. Validation: repeat Step 2 and Step A with the new formula. Then repeat on a 48 V battery if possible,
   because the dependence on `Vbat` was never measured by the author (36 V only). If the 48 V results
   disagree, adjust the `Vbat` dependence of the formula.

---

## 9. Returning to a production build

Go through this checklist and rebuild. Check each item in the code and in the generated build.

| Item | Production value |
|---|---|
| `TESTING_MODE` | **Disabled** (undefine or set to 0). The fixed duty and current target must not exist in production |
| `ui8_duty_cycle_target_testing`, `ui8_battery_current_target_testing` | Not used (code of test mode removed or compiled out) |
| `DEBUG_SLOW_FILTERS` | **0** (removes all `sf_*` code) |
| `DEBUG_HALL_LATENCY` | **0** |
| `DEBUG_TORQUE_PHASE` | **0** |
| `DEBUG_NOISE_CAPTURE` | **0** |
| `MAX_LEAD_CORR_DEGREE` | The validated value (7 or 10). 0 disables the correction |
| `ui8_lead_corr_enable` | 1 if the automatic correction is part of the release (initial value in the code, not a ucProbe value) |
| `i16_lead_manual_offset_x10` | **0**, ideally removed or compiled out |
| `ui8_field_weakening_enabled` | Back to its normal control (display toggle) |
| `cordic_offset` | Final value (158), as a constant |
| `i16_park_comp_x16` | 0, unless Step 3 showed a justified value |
| `ui8_adc_exclude_rank` | The value chosen in Step C |
| Lead base formula | The validated formula or table |
| ucProbe variable list | Not required in the release; remove the `volatile` test variables that were only added for the tests |

After the rebuild:

1. Compare the size of the firmware (flash and RAM) with the test build; it should be smaller.
2. Run the motor at several duties and check that it starts, runs and stops normally and that the brake and
   the display work.
3. Verify with a short ride (or the trainer) that the motor is quiet and that no fault is raised.
4. Archive the test build, the data sheets and this document together with the release.

---

## 10. Data sheet template

One row per measurement point (copy into a spreadsheet).

| Step | Date | Vbat (V) | Duty | Load | Manual offset | Corr on? | shift | erps x10 | Idc x100 | Iq x10 | Id x10 | psi x10 | lead x10 | base x10 | corr x10 | r x10 | Id sigma | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | | | | | | | | | | |

---

## 11. Troubleshooting

| Symptom | Likely cause and action |
|---|---|
| `sf_*` values keep changing | `sf_hold` is 0, or the filter is too fast: set `sf_filter_shift` to 10 and wait longer after `sf_reset` |
| Values do not agree with each other | They were read while `sf_hold = 0`. Freeze first |
| `sf_r_x10` is 0 | Battery current below 0.3 A: increase the load |
| `sf_psi_x10` is 0 and `sf_id_over_iq_x1000` is 0 | Iq below 2 counts: there is not enough current |
| `sf_lead_corr_x10` stuck at +-limit | Base lead too far from the optimum, or `MAX_LEAD_CORR_DEGREE` too small |
| Correction stays at 0 | `ui8_lead_corr_enable = 0`, speed below the low speed threshold, FW active, or Id inside the dead band |
| Lead differs from one start to the next | Check the manual offset and that FW is off; check that Step 1 is still healthy |
| Noise level changes at each restart | Step 1 regression: check the ADC configuration |
| `sf_psi_inst_min/max` very wide (+-7 to 13 degrees) | Mostly measurement noise from averaging only 64 values. Use the filtered `sf_psi_x10` for decisions |
| `irq0_max` or `irq1_max` too high | Too much code in the interrupts (debug code, divisions): check the `DEBUG_*` switches |

---

## 12. Glossary

- **Lead angle**: advance of the voltage vector relative to the rotor position.
- **Park transform**: converts the phase currents to Id and Iq in the rotor frame.
- **Id, Iq**: current components along the d axis (no torque) and the q axis (torque).
- **psi**: angle of the current vector, `atan(-Id/Iq)`.
- **erps**: electrical revolutions per second; `rpm = erps x 15` for 4 pole pairs.
- **Duty (D)**: fraction of the battery voltage applied by the PWM, 0 to 1.
- **FW**: field weakening, adds lead on purpose at very high duty to keep the PWM below saturation.
- **Dead band**: range of Id around 0 where the correction does not move.
- **IIR filter**: simple low-pass filter; time constant = 5 ms x 2^`sf_filter_shift`.
- **Q8.8**: fixed-point format with 8 integer bits and 8 fractional bits (angles: 65536 = 360 degrees).
- **ucProbe**: Infineon tool used to read and write variables while the firmware runs.
