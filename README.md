
This repository is a fork of this "mbrusa" project https://github.com/emmebrusa/TSDZ2-Smart-EBike-860C that was developed for TSDZ2 Tongsheng motor when used with a 860C or SW102 display.

The purpose here is to have a version that can be used on a TSDZ8 Tongsheng motor.


Note: this version requires that the 860C or SW102 display is reprogrammed with a special firmware. This firmware has also been developped by mbrusa for the TSDZ2. This TSDZ8 version uses exactly the same firmware as TSDZ2 on the 860C or SW102 display. So, to know how to install the firmware on 860c or SW102 and how to use it , please look at the mbrusa project mentionned here above. Please note that the firmware to upload on the 860C is different from the SW102.


For SW102, the firmware to be used is here: https://github.com/emmebrusa/Color_LCD_860C/blob/master/releases/v20.1C.5-860C/sw102-otaupdate-20.1C.5.zip


For 860C, the files to be used are here : https://github.com/emmebrusa/Color_LCD_860C/tree/master/releases/20.1C.5-1-860C


Changes of the controller firmware were required because TSDZ8 uses a different microprocessor (XMC1302).

This version is supposed to provide the same functionalities as the mbrusa TSDZ2 project above.


Compare to the TSDZ8 original firmware there are some expected benefits:
* The user can adapt many parameters to his preferences.
* The display can show more data (without having to change the display firmware) and allow you to make a few changes to the setup.

For more information on the TSDZ2 OSF version, you can: 
* look at Endless Sphere forum reference thread: [endless-sphere.com.](https://endless-sphere.com/forums/viewtopic.php?f=30&t=110682).
* see the [wiki](https://github.com/emmebrusa/TSDZ2-Smart-EBike-860C/wiki) from mbrusa

IMPORTANT : at this stage, this is just a beta version. There are probably some bugs.
Try it at your own risk!!!!


[![](https://www.paypalobjects.com/en_US/i/btn/btn_donateCC_LG.gif)](https://www.paypal.com/donate/?hosted_button_id=AD6HTLE53YDXW)


To use this firmware, you will have to:

* Donwload this firmware
* Use a Segger Jlink device and a cable (this device replace the Stlink used for TSDZ2)
* Flash the compiled firmware on the TSDZ8 controller
* Update the firmware running on the 860C display
* Fill your parameters using the display

If you have questions on this Tsdz8 project, you can ask on this forum:
https://endless-sphere.com/sphere/threads/new-tsdz8-pswpower.120798/page-12

If you find bugs, best is to open an issue in github : https://github.com/mstrens/OSF_860C


# 1.Download this firmware

Download or clone this repository. 
If you downloaded, unzip the archive where you want.

# 2.Preparing Jlink

You need a Segger Jlink device and a cable.
You can get it from here : https://ebikestuff.eu/en/content/18-tsdz8-firmware-update-using-j-link-jlink-v9-programming-kit

This link provides also a link to an archive with all the files for flashing. You can download and unzip it.

Note: I tested with a chinese jlink clone V9 from aliexpress and it worked too.

For the cable, you can also make your own cable with a speed sensor extension cord for TSDZ2 like this:https://fr.aliexpress.com/item/1005007479961045.html?spm=a2g0o.order_list.order_list_main.120.21ef5e5bFWfkqS&gatewayAdapt=glo2fra

I cut the extension cable and connect it directly to the Jlink flat cable based on:
- the diagram of Jlink connector : https://www.segger.com/products/debug-probes/j-link/technology/interface-description/
- the picture of speed cable connector : https://empoweredpeople.co.uk/2020/05/28/tongsheng-tsdz2-what-firmware-options-are-there/
In my case (be careful the colors may be different)
- red = SWDIO = TMS = pin 7 of Jlink
- black = SWCLK = TCK = pin 9 of Jlink
- brown = Vcc = VTRef = pin 1 of Jlink
- orange = Grnd = e.g. pin 4 of Jlink

It can also be useful to look at this link:  https://www.facebook.com/photo?fbid=7877850202251083&set=pcb.430249463263185.
It is safe to check that the extension cable you get uses the same colors for the same pins on the connector because some cables could use different colors/pin out.

Tip: After cutting the extension cord in 2 parts, I used the one with the female connector to connect to the motor (and to Jlink).
I also reconnected the wires from the part with the male connector. The advantage is that I can also connect the male connector to the speed sensor.  This avoid having to connect/disconnect the cable each time you flash the controller during the setup phase.


IMPORTANT POINT : 
If the controller is powered by the battery AND simultaneously by the Jlink device, there is a huge risk that it would be DAMAGED and unusable. Torque sensor driver could be destroyed. You would have to replace a mosfet transistor named Q7 on the controller board. Sill replacing it is not easy and require some skill.


By default Chinese clone Jlink (as the one provided by ebikestuff) usualy provides 3.3V on the Vref pin.
So take care to never power the motor with the battery when Jlink is connected.

For safety, I would recommend to avoid that Jlink provides the 3.3V. This can be achieved in 2 ways:
- if you make your own cable, just do not connect Vref from jlink to the cable
- if you use a cable where Vref is connected, you can (as far I tested) open the case of chinese Jlink device and remove a jumper. Then check with a voltmeter that the device does not provide anymore the 3.3V

Note : original Segger jlink devices does not provide 3.3V on Vref pin by default. Still it can provide the 3.3V if you send some command (see Segger doc if you want to enable it).


# 3.Flash the firmware

To flash, you can follow the instructions from here to know how to use Jlink: 
https://ebikestuff.eu/en/content/18-tsdz8-firmware-update-using-j-link-jlink-v9-programming-kit

The HEX file to upload is the one you downloaded from this github site at step 1.
It is named OSF_TSDZ8_860C_Vxx_xx_xx.hex where xx_xx_xx is a version number.

IMPORTANT NOTE: as said before, for flashing, the motor should not be powered by the battery AND simulterneously by the jlink device.
So you must OR disconnect the battery (or at least power it OFF) OR take care that your Jkink does not provide power on Vref pin to the controller.


# 4.Update the firmware running on the 860C display 

See the instructions on the mbrusa site (see links above)

# 5.Fill your parameters on the display

See the instructions on the mbrusa site (see links above) for general use.
Still, take care that some changes were made for TSDZ8 mainly, but not only, for torque sensor and for assist mode and assist levels.
Take care also that some labels does not always match the way TSDZ8 uses the fields (sorry for this confusion).

## 5.1 Torque menu:
For TSDZ8, the configuration of the torque sensor is totally different and some fields have been reused (misused).
* Assist w/o pedal: Enable to get motor assistance once you press the pedals even without rotating them. 
Recommended keeping disabled if you do not have brake sensors installed.
* Torque ADC threshold : ADC pedal push threshold, for immediate start without rotation. 
CAUTION: By enabling the BOOST function at the same time, the effect increases! This can 
cause greater transmission stress.Typical value = 10
* Coast brake : enable/disable : not used for TSDZ8
* Coast brake ADC : this field is "re-used" in order to let you select one data to be displayed. This data would be displayed in the  field named "Motor current" being part of the variables in the main 3 screens. 
* Torque angle adj : this field is also "re-used" in order to let you select one data to be displayed. This data would be displayed in the field named "FOC" on "Technical" menu.  
Those 2 last options can be useful to check overcurrent issues and Lead angle tuning. See developper section (below to know the possible codes and their meaning)


For other fields see below.

The torque sensor value does not grow regularly whith the weight applied on the pedal.
From a "knee" weight, the torque value trends to saturate (grows much slower).
To get best human power calculation and a linear response, torque sensor should be calibrated.
This supposes to apply different weights on the pedal (maintaining the pedal horizontally) and for each weight to note the raw ADC value (see display instruction about how to display this value on the "Technical" menu).
Best is to do it for each pedal (left and right) because values can differ for some TSDZ8.
Best is also to apply weights up to 80 Kg (if possible).
Then you can fill the measurement values in a tool named "torque_sensor_calibration_860C_en.html" provided in "Doc" folder in this repository.
This tool will calculate the parameters to be filled for the torque sensor in 860C display.

Still, for "Torque offset adj", this tool will propose a value 20. Please note that this is only a proposal. Tests made with différent motors show that some motors (not all) have quite different raw ADC values depending on the pedal position when no weight is applied on the pedal. Having no weight on the pedal, if in a pedal position, the torque sensor provides a value highier than the value set in "Torque ADC offset", there is a risk that the motor start running. It is safe to avoid that the motor starts running only when the torque sensor increases by more than a threshold. The field "Torque offset adj" is this threshold. You can adapt this value (in range 0...40) in some cases:
* If you have a high difference between the min and the max values of raw ADC for different pedal position with no weight applied, then you can increase the default 20 value to increase the security margin.
* On the opposite, if you have only a small difference between min and max, you can reduce the value
* If you want to avoid motor assistance when you press only lightly on the pedal you can increase the value. This will reduce the battery consumption.
* On the opposite, if you want to get motor assistance as soon as you press lightly on the pedal, you can reduce the value.


Note: if you can't (do not want) calibrate the torque sensor, you can try using values found on some other TSDZ8 motor : Calibration: Disabled ; Torque adc step = 46 ; Torque adc step adv = not used so doe snot matter ; Torque offset adj = 20 ; Torque range adj = 6 ; Torque angle adj = 20 ;  Torque adc max = 420. Still it is very important that you note the torque ADC with no weight for your motor and fill it in "Torque adc offset" because a wrong value can generate an ERR 02 that stops the motor.
In fact at power on, the user is supposed not pressing on the pedal during the first 3 seconds. The firmware reads the torque sensor and compares the value with ("Torque ADC offset" + "Torque offset adj") defined on the display. If the actual value is higher, there is a risk that the motor starts without pressing on the pedal. Therfore the error 02 is generated.  If the actual value is lower than ("Torque ADC offset" - 60), there is probably also something wrong and ERR 02 is also generated.
 
## 5.2 Assist mode and assist levels (IMPORTANT)

In TSDZ2 and previous TSDZ8 OSF version, the assistance you get is proportional to the level values (between 1 and 254) you fill for the assist mode.  Futhermore it depends on the assist mode (in torque assist, it is propotional to the pressure on the pedal, in eMTB mode to the square of the pressure, in power mode to the product of pressure and cadence). In this version, for those 3 assist modes, the assistance depends only on the pressure on the pedal (= torque) but the value you fill for the assist level offers you much more control on the way assistance is generated.


For TSDZ8, the value can still be between 0 and 249 (automatically limitted to 249 inside OSF) but it allows you to specify separately:
* The max current percentage (can be 0=20%, 1=40%, 2=60%, 3=80%, 4=100%) 
* The pedal weight where the max current is reached = saturation weight (can be 0=16, 1=20, 2=24, 3=28, 4=32, 5=36, 6=40, 7=48, 8=64, 9=88 kg)
* The curve to be applied to convert torque to current (can be 0=LOW, 1=Medium, 2=High, 3=Linear, 4=Decrease). This has a direct impact on the progressivity. "Low" means that the current is very very low for low weight and grow more and more up to reach max current percentage for the saturation weight (=concave curve). "Medium" is similar to Low but already closier to a linear curve. It is similar to eMTB (=quadratic). "High" is even closier to linear curve; "Linear" means that current is proportional to the pressure on the pedal (up to the maximum percentage). "Decrease" means that the current grows very fast low weight but grows much less when weight becomes close to the saturation weight (=convex curve).

The value to fill is (max current * 50 ) + (saturation weight * 5) + (curve).
E.g. For Max current 60% reached at 28 kg with a linear curve, level would be 2*50 + 3*5 + 3 = 118


Take care that a higher value does not always give more assistance for the same weight. In order to let you see the curves you get for each level, you can try the tool "TSDZ8_Assist_curve_generator.html" in the Doc folder. Please note that this tools also allows to redefine the profile of the 5 curves and the 10 saturation weights but then you have to adapt some code in the firmware and recompile yourself (see array variables "assist_curve_lut" and "assist_cmax_kg" in "ebike_app.c" file).
You can find some more details about the way to use this html tool in the file "TSDZ8_Assist_curve_generator.md" in the same Doc folder.

Notes:
* the power assist mode uses the assist levels you define for this mode but the assistance does not depend anymore on the cadence. In previous OSF versions(without curves), the assistance was proportional to the product of torque and cadence. Therefore, assistance was very low for low cadences and an option "startup boost" had been foreseen as work around. This option is not used anymore even if enabled in your setup. On the opposite, it could be that you have to enable the smooth start option to reduce the assistance at start up.

* You can use different curves in the same assist mode (e.g. linear on level 1 and Medium on level 2)
    
* The "Hybrid" assist mode combines the power and the torque assist modes in such a way that you get the maximum assistance of both (for the level being selected and the current pedal pressure). At any time, for the selected level (1,2,...9) OSF calculates the motor assistance that should be delivered using the parameters defined for power and for torque and OSF provides the highiest assitance. So, it is possible e.g. to get a linear curve at low torque and a quadratic curve at high torque (each having a different max current % at a different pedal weight). If you want to experiment this, I recommend using the tool "TSDZ8_Assist_curve_generator.html". It does not display the "combined" curve but you can easily imagine the result if you fill your power (e.g. 68) and torque (e.g. 121) parameters in 2 different levels (e.g. 8 and 9) and look at the "upper" part of the 2 curves. Then on your display, for the same assist level (E.G. level 1) fill the parameter from level 8 (e.g. 68) in power mode and the one from level 9 (e.g. 121) in torque mode. If you fill the same value in power and torque mode, you will get the same assistance in hybrid mode too. 


## 5.3 Others
* If you use throttle, you have  to set up the limits (min and max) provided by your sensor. In menu "Motor temperature" you have to declare that sensor is used for throttle and you have to fill the min and max values. To know them you have to use menu "Technical" and look at ADC throttle field. Note the min and max values when pressing throttle. For min, it is safe to enter a value that is slightly higher that what you read (to avoid unexpected start of the motor)


* In previous versions, security overcurrent checks were performed using the minimum of the battery current (defined in battery menu) and of the current based on a power (motor or street mode). Now, overcurrent checks are only performed on values hardcoded in the firmware and are based on the maximum values known for TSDZ8. The values defined in the display for the battery and in motor power and in street mode motor power limit are still used but only for current (= power) regulation and not anymore for security checks. If you get overcurrent issues, it is possible to see the know the reason because detailed codes and the different current measurements can be displayed in the field "motor current" (on main screen) or in FOC (in "technical" screen). For mor info about this, see below the developper section.

* There are 2 types of overcurrent errors:  SOFT and FATAL. Both are displayed on the bottom line of the display as "overcurrent" but while FATAL are permanent and require a power off/on to reset, the SOFT errors reduce automacally the assisatnce for 2 seconds and does not require a power off/on. When a soft error resume, it is still possible to look at the reason because the code and the max current values remains and can be retreived on the display (see monitoring section)

* Currently OSF for TSDZ8 does not support a temperature sensor reducing the power when temperature is too high. Still you can always insert an ON/OFF temperature switch on the brake cable/connector.

# IMPORTANT NOTES
* Installing this firmware will void your warranty of the TSDZ8 mid drive.
* We are not responsible for any personal injuries or accidents caused by use of this firmware.
* There is no guarantee of safety using this firmware, please use it at your own risk.
* We advise you to consult the laws of your country and tailor the motor configuration accordingly.
* Please be aware of your surroundings and maintain a safe riding style.


# 6 Developper

If you want, you can look at the software and modify it.

This software has been developped with 
 - Modus toolbox (from infineon): !!! it must be version 3.3 
 - Visual Studio Code (and some extensions).
Note: Segger Jlink is also used to flash the controller if you want to do it inside VS Code.

To install those firmwares, you have to follow the instructions provided in this link in the steps 1.1 and 1.2 (and 1.3 if you plan to use Jlink inside VS Code)
https://www.infineon.com/dgdl/Infineon-Visual-Studio-Code-user-guide-UserManual-v04_00-EN.pdf?fileId=8ac78c8c92416ca50192787be52923b2&redirId=248223

There is an important point of attention: I used some modus tool to generate the initialisation (config) files.
Those files may normally not be manually modified but still I had to do so.
The result is that you must install the version 3.3 (not another one) otherwise configuration files will be regenerated silently and the changes I made will will be lost. Then your compilation will succeed but the firmware will not run!!!!


This can be quite long but is not very difficult.
There is no need to follow the instructions in chapters 2 and after.

Note: on my side I still had an issue to use Jlink to directly flash/debug the firmware and I had to
- rename the Jlink folder to remove the version nr (so it becomes just "SEEGER")
- edit the .vscode/settings.json file in this project to adapt the paths to Segger tools

Still take care to put all the folders inside an empty folder in the case you would like to develop/compile your self. The m 

Then there are some more steps to perform:
- open "modus-shell"  (this tool is part of the programs that have been dowloaded with modus toolbox)
- in modus-shell, make the folder named "OSF" the current folder (use "cd" commands)
- then enter in modus-shell the command "make getlibs" ; this will copy several libs
- then enter in modus shell the command "make vscode" ; this will generate/update some files in .vscode folder

Normally you are now ready to use VS Code and to compile.

To compile the firmware:
* Open VS Code.
* In menu "File", select the option "Open Workspace from File..."
* Select a file named "TSDZ8.code-workspace" in folder "OSF".This should open all files.
* Select the menu "Terminal" and the option "Run Build Task"

Check if errors are generated. It is not abnormal to get quite many "Warnings" (but not "errors").
This step created a HEX file that can be flashed in the controller.
 
Note : it is also possible to flash the code directly from VS Code at the same time as you compile (e.g. to debug it) but this requires probably to modify some set up in .vscode/settings.json file in order to let VS Code knows the location of some Segger files (depend on the folder where you installed Segger Jlink).

Note: if you compile the firmware yourself, the generated hex file to upload is named "mtb-example-xmc-gpio-toggle.hex" and is present in
folder "test_gpio_in/build/tsdz8_for_GPIO_TEST/Debug" or in "test_gpio_in/build/last_config" (depending if you use the menu Run/start debugging or the menu Terminal/Run build task)


# 7 Data monitoring

To analyse potential/real issues, it is possible to get some data on the display. On top of the usual data (speed, power, current, ...) you can select up to 2 data from the list below. It requires to put, in the display, their Id (5...27) in field torque angle adj and/or coaster brake ADC (see section 5.2)


To get a data in Motor current, you must fill the data Id in coaster brake adc.
To get a data in FOC, you must fill the data Id in  torque angle adj.
Both are in the menu "Torque sensor"

If you got overcurrent error, you can e.g. use Id 25 and 26 to identify the reason and the current value (%) when error occured.
You can also further look at the max values of different types of current being measured.
You can reset most of those fields with a long press on "+" on the display (= light ON / OFF).

Here the list of field that can be transmitted 


| Field | Id | Unit | Type | Field meaning |  % based on |
| :--- | :---: | :---: | :---: | :--- | :--- |
| `MON_LEAD_BASE` | 5 | 100+° | actual | Lead base | |
| `MON_LEAD_CORR` | 6 | 100+° | actual | Lead correction | |
| `MON_LEAD_FW` | 7 | 100+° | actual | Lead FW | |
| `MON_LEAD_TOTAL` | 8 | 100+° | actual | Lead total | |
| `MON_LEAD_BASE_MAX` | 9 | 100+° | max | Lead base | |
| `MON_LEAD_CORR_MIN` | 10 | 100+° | min | Lead correction | |
| `MON_LEAD_CORR_MAX` | 11 | 100+° | max | Lead correction | | 
| `MON_LEAD_CORR_ABS_MAX` | 12 | 100+° | abs max | Lead correction | | 
| `MON_LEAD_FW_MAX` | 13 | 100+° | max | Lead FW | | 
| `MON_LEAD_TOTAL_MAX` | 14 | 100+° | max | Lead total | | 
| `MON_PSI_MIN` | 15 | 100+° | min | Current unprod./ prod | | 
| `MON_PSI_MAX` | 16 | 100+° | max | Current unprod./ prod | | 
| `MON_PSI_ABS_MAX` | 17 | 100+° | abs max | Current unprod./ prod | | 
| `MON_DUTY_MAX` | 18 | % | max | Pwm duty |  100 (= 100 %, i.e. 65536) |
| `MON_IMAG2_REG_MAX` | 19 | % | max | Phase curr. regulation |  Nominal phase current (40A)  |
| `MON_IMAG2_FILT_MAX` | 20 | % | max | Phase current filt. |  Nominal phase current (40A)  |
| `MON_IMAG2_MAX` | 21 | % | max | Phase current |  Nominal phase current (40A)  |
| `MON_IDC_FILT_MAX` | 22 | % | max | Batt. current filt. |  Nominal batt. current (21A)  |
| `MON_IDC_MAX` | 23 | % | max | Batt. current |  | Nominal batt. current (21A)  |
| `MON_ERROR_FLAGS` | 24 | binary | latch | see  file current protection.h | | 
| `MON_ERROR_CODE` | 25 | code | latch | see  file current protection.h | | 
| `MON_ERROR_CURRENT` | 26 | % | latch | phase current or battery current when error occured | | 
| `MON_DEBUG` | 27 | code | latch | see  file current protection.h | | 


*   Angles: all in degrees rounded to the nearest, with an offset of 100 (100 = 0 degree; psi, lead and correction). 255 = no sample since the reset (min/max of the correction and of psi only).
*   Percentages refer to the FULL nominal values (depends on the type of current : 40 A phase, 21 A battery)
*   Percentages are rounded to the nearest and saturated at 255. Min/max are reset when the lights are switched (long press on +) and during the first PROTECTION_START_DELAY_MS.
*   The lead correction is recorded only above the speed threshold (below it, it is forced to 0); psi only when Iq is above about 2 A.
*   To display the error flags (24) use only coaster brake ADC parameter
*   The meaning of values in MON_ERROR_CODE is documented in file current_protection.h
*   MON_ERROR_CURRENT captures (latch) the current associated to MON_ERROR_CODE. 
*   Using an Id outside the list will display 51.0 in motor current and 254 in FOC (= out of range).
*   MON_DEBUG : foressen for live debugging of 2 free fields without usinc uc scope tool: will display ui8_debug_in_foc in FOC (on technical screen) and ui8_mon_debug_in_motor_current in  "motor current" (on main screen)
*   Reset :  the max/min values and most of the error flags can be reset turning the light ON or OFF (long press on + with 860C display)


Note 1: Meaning of the bit flags in MON_ERRO_FLAGS 


| Bit | Test | Meaning |
| :---: | :--- | :--- |
| 0 | `if (mon_imag2_reg_max > ui32_imag2_regul_max) f \|= 1;` | regulation phase |
| 1 | `if ((uint32_t) mon_idc_filt_max * 160u > 100u * CPROT_HW_BATT_CURRENT_MAX_FULL_X10) f \|= 2;` | filtered battery current above the nominal 21 A (never set while `CPROT_TEST_SCALE_PERCENT` < 100) |
| 2 | `(fault_current_rms) mon_flags \|= 4;` | soft phase |
| 3 | `(fault_Idc_slow) mon_flags \|= 8;` | soft battery |
| 4 | `if (fault_idc_fast \|\| fault_comparator \|\| (ui8_current_protection_code == CPROT_FATAL_BATT_OVERCURRENT)) f \|= 16;` | fatal battery |
| 5 | `if (fault_phase_current_peak) f \|= 32;` | fatal phase |

This field can be usefull to see if several types of overcurrent occured.
