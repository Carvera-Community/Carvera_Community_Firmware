[unreleased]
- Enhancement: CAM probing helper macro. Optionally sets WCS from last probe operation using an offset. Optionally compares last probe operation against supplied values and errors if outside a supplied tolerance value. Can be run silently
- Enhancement: Added flex compensation version 2
- Enhancement: M469.6 X measures the 4th axis at a second X position and reports its yaw and pitch. S0 only reports, S1 writes the WCS Y and Z, S2 also writes the yaw as its R.
- Enhancement: M469.6 S3 also corrects the 4th axis pitch by adding a Z ramp along X to the leveling grid (new M376).
- Fixed: Fixed a bug that would lead to inconsistent positions after a powercycle and homing when using flex comp
- Changed: M6 takes the collet as K(diameter) instead of S(index), which "T3M6 S4" never passed to M6.
- Changed: Improve ATC limit switch checks
- Fixed: Probing cycles now remove leveling-grid compensation from the positions they read, as they already did with flex compensation active
- Enhancement: Feedhold now is near instant
- Fixed: Fixed a bug that would lead to inconsistent positions after a powercycle and homing when using flex comp
- Fixed: M480 commands (Makera probing routines) should now work

[2.3.1c]
- Fixed: Z1 and Z1 Pro power fan now follows the psu temperature. Previously it stayed off unless turned on manually.

[2.3.0c]
- Changed: The A axis now homes after Z, X, and Y have finished homing. Previously it was homed at the same time as Z/X/Y which risked crashes.
- Changed: The status response now includes Auto Ext. Out in field 8 on every machine
- Changed: M469.6 writes the measured 4th axis rotation centre Y and Z to the active work coordinate system instead of probing the 4th axis housing to set coordinate.rotation_offset_z.

[2.3.0c-RC2]
- Fixed: probe crash detection no longer stalls the machine
- Fixed: M469.6 moves the probe between contacts on arcs around the artifact. Previously would crash on the chuck of the CA1/Z1.
- Fixed: Moves of the A axis only no longer stop between blocks in the same direction, so continuous jogging and repeated A steps run smoothly
- Fixed: M118 and M118.1 now strip out any trailing new line chars
- Changed: Analog spindle uses spindle.max_pwm. Auto-tune only tests up to max_pwm. CA1, Z1 and Z1Pro use 0.9 in their config.

[2.3.0c-RC1]
- Enhancement: Analog spindle PWM has configurable top and bottom dead zones, offset, and scale. M959 sets or reports the map.
- Enhancement: M959.1 auto-tunes the analog spindle PWM map from RPM feedback, including the on, off, and shared spindle delays.
- Enhancement: M337 sets LED colour on the CA1 LED bar and also the C1 main button. Without R/U/B it reports the current colour. On CA1, I1–I5 select a single bar LED.
- Enhancement: M338 restores the LEDs to the current machine status colour
- Enhancement: Add support for Makera Z1 and Makera Z1 Pro.
- Enhancement: Add a tool to check or fix the code formatting according to Google C/C++ style guide.
- Enhancement: Add CMake support for better IDE integration
- Fixed: Suspending file playback no longer caused a stackoverflow crash
- Fixed: Prevent compressed file corruption during decompression.
- Fixed: Probing cycles stop when a probe move fails.
- Fixed: Arcs start at the current position after jogging, direct moves, and coordinate resets.
- Fixed: CMake builds include the merged SRAM allocator and Makera protocol sources and report the consolidated heap.
- Fixed: MD5 hashes for files other than config.txt in the SD card root were invalid
- Changed: Files without a pre-calculated MD5 hash on the SD card now get a MD5 generated on-the-fly when downloaded
- Changed: Aborting playback stops queued motion immediately before turning off the spindle.
- Removed: The spindle PWM value from the status response (? command)

[2.2.0c-RC3]
- Fixed: A-axis position tracking no longer lags the commanded angle when a move is smaller than one stepper step
- Fixed: Makera protocol realtime control commands were not immediately processed under certain conditions

[2.2.0c-RC2]
- Fixed: Makera commands received over Wi-Fi no longer block reception while an earlier command is running.
- Fixed: Added newline chars to the end of SimpleShell commands without them

[2.2.0c-RC1]
- Enhancement: AnalogSpindleControl now supports optional RPM feedback and Alarm pin functionality, same as PWMSpindleControl. Same configuration keys (spindle.feedback_pin, spindle.pulses_per_rev, spindle.acc_ratio, and spindle.control_smoothing, spindle.alarm_pin)
- Enhancement: Suspend/resume saves spindle state, stops the spindle on pause, and restores speed only if it was running. This functionality is enabled by default, but can be disabled via config key spindle_suspend_restore_enable.
- Enhancement: `debugmode` shell command to turn on/off firmware diagnostic tools that are continiously running 
- Enhancement: Added `debugmode slowticker` to output SlowTicker ISR duration stats once per second to console
- Enhancement: Added `debugmode cpuload` to output the % of time spent not in on_idle once per second to console
- Enhancement: Add O-codes support
- Enhancement: Added a new 4th axis self-calibration routine M469.6. This routine calibrates the 4th axis centreline in both Y and Z axis by probing a round object (such as chuck body) from multiple directions. This routine find the true zero point without being affected by runout or surface imperfections.
- Enhancement: Added improved PID Spindle control that increases performance of carvera C1 spindles. Setup requires following the guide on the documentation page
- Enhancement: Add endstops repeatability test (M575)
- Enhancement: Add SD card file integrity check. M576/M576.1 walks all files with stored MD5 hashes. M576.2 checks a single file or recursively checks a directory
- Enhancement: Support for turning On an external connected vacuum via M851/M852. Backported from Makera firmware
- Enhancement: Add option to auto-disable on-board wifi AP once machine is connected to external wifi (STA). By default this is turned on, to turn off type config-set sd wifi.ap_auto_disable false into the MDI
- Enhancement: Makera Probing commands M480.1-M480.10 have been added and call their community firmware equivalent. The inside probing routines are slightly different and start inside the corner instead of above it.  See https://carvera-community.gitbook.io/docs/firmware/supported-commands/mcodes for more information.
- Fixed: Corrected the Shrink A command G92.4 A0 S0. Now instead of compressing machine coordinates it compresses work coordinates. Backported from Makera firmware
- Fixed: Prevent incorrect current line reporting after a tool change
- Fixed: Increased max supported ssid length from 27 to 32 characters. Backported from Makera firmware.
- Fixed: any call to a variable out of range will now return a machine halt. 
- Fixed: M494.4 was mistakenly using H instead of E for height below the headstock to probe
- Fixed: Tool 9999 is a probe in the Makera specific probing commands. Added crash protection to tool 9999 in addition to tool 0 and tool >= 999990. These tool numbers should not be used for non-probes
- Fixed: inconsistent formatting on commands that respond with `ok`
- Fixed: If config is set to halt when the lid is opened, the machine will halt if any of the motion motors are moving, or the spindle is on. This change also allows manual changes if the cover is open, but will halt if the machine starts its calibration routine. refactored and signifigantly improved from makera code
- Changed: Machine can not run files if it has not been homed
- Changed: reduce PWM period in software spindle speed pwm. Change from Makera
- Changed: Increased Software based PWM frequency from 50hz to 100hz. Backported from Makera firmware.
- Changed: uplifted the makera communication protocol from their PRs. This should make it so that the community firmware works with makera studio at a basic level
- Changed: improved M118.1 P command return to give more information. M118.1 P#101 now returns #101 = (value), will also return #101+3 = (value)
- Changed: increased allowed gcode subcodes from 0-7 to 0-15
- Changed: conformed all error messages to the format ERROR: <message> for easier hooks in the controller
- Changed: M495 now retracts Z and clears the chuck in separate axis moves before approaching the work origin (new R flag for rotary jobs), and unwinds the 4th axis in work coordinates when returning to work origin, preventing collisions with the workpiece or fixture. Backported from Makera firmware

[2.1.0c]
- Fixed: Unused Variables removed
- Fixed: Removing unused code blocks in simpleshell
- Fixed: fixing type mismatch bug in wifiprovider that could lead to a memory overflow
- Fixed: Removed possible memory overflow with get_current machine position writing past mpos
- Fixed: Overly long strings in some zprobe print commands 
- Fixed: remove extra parameter in print string in ZProbe
- Fixed: Type mismatch in time command.
- Fixed: type mismatch in print string in decompress function in player.cpp
- Fixed: added // fall through to switch statements when it is intended to remove console error
- Fixed: initialize sane values in probe grid max delta calculation
- Fixed: writing past the end of a buffer in Drillingcycles::on_gcode_received
- Fixed: int declared as NAN in ATCHandler::fill_change_scripts, fixed by setting to -1 and updating code accordingly
- Fixed: comparison of integer expressions of different signedness
- Fixed: wait_us could run into issues if the value given is less than zero. Now ignores times less than 0
- Fixed: "!" is not filtered anymore when not at the beginning of the line. This enables configuration of inverted pins over the config-set command. (e.g. config-set sd atc.detector.detect_pin 0.21!^)
- Fixed: Manual toolchanges after starting a file on an atc machine should work correctly now
- Fixed: Changing to the laser on an air with an atc works now
- Fixed: Clamping the spindle rpm to the max rpm fixed
- Fixed: No LED change during run to prevent step losses (blinking leads to missing steps and can be clearly heard)
- Change: added -Slow parameter to windows powershell build script to improve readability of error logs as the cost of speed.
- Change: removed register specifiers in LPC1768 and mbded libraries used by the project. register has been depreciated for a long time and now falls back to being completely ignored. Looked for library updates first, they haven't been updated.
- Change: Ext out on the CA1 and extend on C1 will turn off on halt (can be reverted to previous behaviour with config-set sd switch.extendout.failsafe 1)
- Change: Reduced the default allocation size for the flex comp to 30 instead of 60 to reduce AHB memory usage
- Enhancement: New config setting "zprobe.three_axis_probe_tlo_correction" allows the user to correct for tlo measurement inaccuracies
- Enhancement: New "R" Parameter for M491 and M6 to repeat TLO measurement and find the lowest cutting edge on a facemill. The user has to rotate the face mill between cycles
- Enhancement: New "config-delete sd <key>" command that allows to delete a config setting from the config.txt. It's intended to be used when cleaning up the config.txt or when config keys got misspelled.
- Enhancement: New config setting "atc.detector.enable" allows to disable the tool laser sensor.
- Enhancement: M6 can take S1 - S6 as parameter to specify the collet that has to be installed. When doing an ATC toolchange, the machine will move to the manual toolchange position for the user to change the collet.
- Enhancement: Machine will send the parsed lines in addition to the currently executed line to visualize the lookahead buffer in the controller

[2.1.1c-RC1]
- Fixed: TLO not calibrated variable was not set to false by M493.3 H / Z. 
- Fixed: Switch to Laser Mode not dropping tool issue #264 

[2.1.0c-RC1]
- Enhancement: Move G0 at the configured default_seek_rate configured, defaulting to 3000mm/min, unless a Feed parameter is provided. This returns G0 being a rapid movement command.
- Enhancement: Tool setter sensor location can now be configured separately. Use config items coordinate.probe_mcs_x coordinate.probe_mcs_y and coordinate.probe_mcs_z. If unset, the original hardcoded values will be used.
- Enhancement: Tool TLO calibration MCode M491.1 can now be offset with parameters X/Y/Z. This enables probing of tools with off-centre cutting points.
- Enhancement: M493.4 now shows details about the current tool setter position config
- Enhancement: Added M889 to show current tool slot configuration. If no custom tool slots are defined it shows the current stock tool slot config.
- Enhancement: Added capability to configure custom tool slots up to 255. If any tool slots are defined the machine defaults are ignored. The X/Y/Z MCS centre position is defined per tool.
- Enhancement: Added M890 to add/redefine a new custom tool slot. Command immediately adds the slot to the running config and saves the running tool slot config to /sd/custom_tool_slots.txt. If this is the first custom tool added other stock location tools are saved. Parameters are T for tool number, X/Y/Z for MCS location. The Z parameter is optional, and if ommitted the Z value of the last tool slot is used.
- Enhancement: Added M891 to remove a tool slot defintion. Parameter is T for the tool slot to remove. This immediately removes the config from memory and file. If /sd/custom_tool_slots.txt doesn't exist it will be created and populated.
- Enhancement: Added the current spindle PWM value to the status response (? command)
- Enhancement: If flex compensation file is missing and autoload is active, new error informs user
- Enhancement: Changed the TLO system, so that the value now represents the stickout of the cutter from the spindle.
- Enhancement: Added G93 (Inverse Time Feed Mode) - Sets feed rate mode where F parameter specifies 1/min (inverse time). The feed rate is multiplied by move distance to calculate mm/min. Useful for maintaining consistent time per move regardless of distance.
- Enhancement: Added G94 (Feed Rate Per Minute Mode) - Sets feed rate mode to mm/min (default mode). The F parameter directly specifies feed rate in millimeters per minute.
- Enhancement: Added the calibration offset function to the M6 toolchange command too
- Enhancement: front button long press is now denoted by a flashing LED
- Enhancement: Added improved callbacks to the estop command that includes information on line triggered
- Enhancement: added $F S100 command to instantly override feed rate and $O S100 command to instantly override spindle speed
- Enhancement: added max_rpm value to the config file to prevent running the spindle past its rated maximum. Can be overridden like any other config variable with config-set sd spindle.max_rpm 13000. Defaults to 13000 on the air and 15000 on the C1
- Enhancement: faster communication over USB now available. The community controller will negotiage a faster speed at the normal speed. Both will revert to the slow speed on disconnect
- Enhancement: Full ATC support on Carvera AIR
- Enhancement: Manual toolchanges use toolchange popups on the controller
- Enhancement: M400 Wait for all moves to complete. Use before M-codes that must run only after all prior motion is finished
- Enhancement: Long press function will show remaining time until long press in a progress bar style. Colors are the same as the expected state (TOOL, RUN, SLEEP or IDLE)
- Enhancement: Added coordinate.reference_tool_mz to the config to specify the reference tool mz value. Defaults to -115.34 which is the same on C1 and CA1 with an empty collet
- Fixed: Remove artificial 30mm padding from A-axis by CCS86
- Fixed: Active measurement of flex compensation will be aborted if the machine goes to a halt
- Fixed: Restored the stock Makera probing laser behaviour if tool 0 is NOT the 3d probe
- Fixed: goto now skips to the specified line instead of the +1 of the specified line. Eg after goto 9 the next line played will be 9 and not 10.
- Fixed: If the repeat parameter (L) is greater than 1 on probe_boss (M462) or any M commands that use probe_boss(), an incorrect location is probed after the first on the cycle
- Fixed: The probe_doubleHit function can no longer disable the probe power if the 3d probe is active
- Fixed: small typo in line 2552 of atchandler.cpp, issue #218 in the community firmware
- Fixed: temperture overheat warnings now include info on if it is overheat, too cold, or undefined and most likely a wiring issue
- Fixed: Report line position using playing_lines so that the current line doesn't jump around in the Controller
- Fixed: Ensure that tool calibration runs again after being interrupted by e-stop
- Fixed: Variable #5044 was returning position in MCS, now is in WCS as documented
- Fixed: Probe laser on the AIR does turn off after the margin scan now
- Change: Inch Mode (G20) now raises a machine halt. This is because there are outstanding bugs preventing it's use.
- Change: Status query response now continues to contain playback details after playback has completed, and returns the play back state. The progress token format is now: |P:played_lines,percent_complete,elapsed_secs,is_playing|
- Change: In M469.5 use the C parameter as the probe/retract distance
- Change: Lowered the minimum radius of A axis speed compensation to 0.1 from 1 to allow compensation on small diameters
- Change: Fix Coordinated Speed Plateau: Added bi-directional logic to allow compound moves (Z+A or Y+A) to speed up if required to meet target surface speed.
- Change: disable rotary-feedrate centerline-distance compensation during G0 rapid positioning moves to allow G0 A# commands to work at full speed
- Change: there was a hardcoded max of 1800 on the A axis speed that has been removed. This value was overriding the config file max A axis speed
- Change: increased spindle speed and feed rate override values to 10-300% instead of 50-200% to match controller

[2.0.0c]
- Enhancement: The side depth parameter takes the probe tip diameter into account to precisely specify where the probe should make contact instead of where the end of the stylus will be
- Enhancement: Updated the flex compensation system (reprobing needed) to the latest tested version with improved calculations
- Fixed: When probing an angle with the L parameter > 1, it shows the results of each run instead of the average
- Fixed: M469.4 was probing where the 4th axis module ends and the chuck starts, now it probes 5mm back in X to ensure the 4th axis module body is probed.
- Fixed: M469.5 was probing top of 4th axis at chuck start not the indent of the harmonic drive. Now probe logic matches M495
- Fixed: When loading a grid, the Z coordinate should turn light blue now, indicating the leveling is active
- Change: Reduce the configured grid size from 50x50 to 20x20 to reduce allocated memory
- Change: Updated the flex compensation system (reprobing needed) to the latest tested version with improved calculations
- Change: ZProbe now uses the slow probe feedrate from the config file. M670 S<value> (mm/s) temporarily alters the slow probe feedrate
- Change: The side depth parameter takes the probe tip diameter into account to precisely specify where the probe should make contact instead of where the end of the stylus will be

[2.0.0c-RC2]
- Fixed: Scanning wifi scan no longer causes a machine crash
- Fixed: Probe crash detection would incorrectly trigger with stock ZProbe during TLO calibration 
- Fixed: Repeat boss probes would probe both X and Y axis even if only probe distance was provided to one.
- Fixed: Calibrate probe on anchor 2 would hit the bolt cutout
- Fixed: Change to probe tool using the controller would cause a halt

[2.0.0c-RC1]
- Enhancement: 3D Probe crash detection
- Enhancement: Setting "atc.skip_path_origin true" skips the initial travel to the path origin when starting a job 
- Enhancement: Step jogging now stops at the endstops with a ramp rather than going to a halt state
- Enhancement: "abort" command now also aborts ATC scripts and programs can be aborted at toolchanges
- Enhancement: Added M466.1 square probe mode to probe 4 points to quickly find all 4 heights and the heighest and lowest point
- Enhancement: All XYZ moves, that don't probe are done with the rapid rate to speed up the probing process
- Enhancement: Improved the probing output for the single probe double tap routine to show the work coordinates aswell
- Change: Deleted the "flex_x_size" setting because this is specified by the G33 command only
- Change: Changed the math for the flex compensation. Now also does the last compensation value if leaving measurement bounds

[2.0.0cPR130alpha]
- Enhancement: Continous Jog Mode
- Enhancement: 3D probe is now always powered on the Carvera AIR
- Enhancement: Added M465.1 and M465.2 to probe 4th axis stock
- Enhancement: Added a sag compensation for the Carvera AIR that compensates for rotational and gravitational sag of the x axis carriage
- Enhancement: Bed Leveling can be saved to the sd card and loaded after a reboot
- Enhancement: Margin scan, ZProbe and Bed Leveling can be done with the 3D Probe aswell
- Fixed: Machine crashes during probing cycles should be fixed

[1.0.11c]
- fixed issue with rotated WCS and arc movements
- fixed issue with probing bosses in the Y axis

[1.0.10c]
- Fixed: Firmware crashs associated with the LED bar problem fixed
- Fixed: issue with changing Z heights when changing WCS offset
- Added more verbose output to the print eeprom data
- Enhancement: Always visualize the outside corner after probing

[1.0.9c]
- Carvera AIR: Show the file progress with the LED bar (setting: main_button_led_progress) - disabled for now
- The last active WCS (G54 - G59) can be loaded when "load_last_wcs" is true

[1.0.8c_beta]
- New firmware version format. The base makera firmware no longer is part of the community version string.
- Fixed: After switching to the community firmware the offsets of G54 to G59 are now properly checked for corruption
- Includes the WCS rotation support

[1.0.3c1.0.7alpha1]
- Added WCS (Work Coordinate System) rotation support
- Alpha release - test thoroughly before production use
- G54-G59 coordinate system rotations are stored in EEPROM
- G59.1-G59.3 coordinate systems have temporary rotation storage
- G10 L20 R<angle in degrees> P0 rotates the current coordinate system
- G10 L20 R<angle in degrees> P3 rotates G56 regardless of current WCS (P1 is G54, P2 is G55...)
- Arc moves (G2/G3) now properly apply rotation transforms to I, J, K parameters
- Relative moves (G91) support rotation for both individual and combined X/Y movements
- Enhanced DP diagnostic command ("$#") displays rotation angle as 6th parameter in WCS display
- Enhanced M498 command displays rotation angle of stored work coordinate systems
- Probe system now considers WCS rotation: Probing sequences are run in the rotated coordinate system
[1.0.3c1.0.6]
- properly update to makera 1.0.3, something went wrong in 1.0.5 where not all the code came over
- update to save G55-59 to EEPROM so they save when the machine is powered off
- save value to variable #150 when config-set sd zprobe.probe_tip_diameter is run
[1.0.3c1.0.5]
- added support for touch probe on carvera air
- refactor of probing sequences code to combine repeated code
- added S2 parameter for M462, M464, M466 that also saves Z offset if an H parameter is given
- M466 added 3 axis simultanious move support for part inspections
- TLO probe calibration modification to increase accuracy
- Tools 999990-999999 are for 3 axis probes. Tools outside this range cannot be used for M46X commands
- added config setting config-set sd zprobe.tool_zero_is_3axis true allows the user to choose if tool 0 is also considered a 3 axis probe
- added config setting config-set sd zprobe.calibration_safety_margin 0.1, during calibration of probe TLO, max distance to move after calibrate pin but before probe pin detected

[1.0.2]
1. Carvera Support  the new 4th Axis Module (Harmonic Drive Version).
2. Bug fixing: Fix the command to query the MAC address of the machine.
3. Optimizing: Improve the stability of file transfer and reduce the problem of machine movement when uploading files abnormally.
4. Optimizing:Change external output to hardware PWM mode.
5. Optimizing:The command to query diagnostic information has been changed from the character '*' to 'diagnose'
6. Bug fixing: Fix the issue of incorrect 4-axis rotation angle in Inch mode

[1.0.1c1.0.3]
1. added front button manual tool change behavior
2. added multiple touchoffs to TLO calibration. M491 L5 will touch off 5 times and report. The default value for number of touchoffs is stored in the config as atc.num_atc_touchoff
3. updated to reflect carvera firmware release 1.0.1, fixing a bug with the 4th axis eeprom

[1.0.1c1.0.2 beta3]
1. fixing typo that caused tool 6 changes to fail by dropping the tool outside the atc


[1.0.1c1.0.1beta2]
1. rebase to makera fimware version 0.9.9, adds carvera air support

[1.0.1c1.0.1beta]
Note: this is beta software and should be used for testing purposes only until an official release is made. Unexpected bugs may arise.
This is a community supported version firmware. Should you run into any issues, direct them here and not toward makera.
1:Bug fixing: clarify ATC tool detection messages https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/12
2.Bug fixing: add error detection to TLO routine https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/10
3.Breaking Change: Diagnostic menu used * to communicate with the machine, breaking multiplication. As a result, the diagnostic menu will not work with the stock
controller. Use the community controller for the most up to date features. 
4.Feature:LinuxCNC/Faunic style math and variables. https://github.com/Carvera-Community/Carvera_Community_Firmware/pull/42
5.Feature: M491.1 H{} tool break test https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/9
6.Feature: M118 Print to MDI https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/14
7.Feature: Optional Stop Implementation https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/15
8.Feature: line by line execution mode https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/16
9.Helper Function: Pause Machine when not playing. (used with manual tool change implementation) https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/17
10.Feature: M493.3 H{} Z{} set tool length offset by value/current machine position with offset https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/18
11.Feature: Manual tool changes for T7-99 https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/19
12.Feature: 3 axis probing commands M460-465 https://github.com/Carvera-Community/Carvera_Community_Firmware/pull/43

[1.0.1]
1. Bug fixing:The issue of the machine not responding to Controller commands or main buttons after the motor alarm
2. Bug fixing: if the atc tool change operation laser detects a tool in the atc when there shouldn't be, or doesn't detect a tool when there should be it prints the same message to the MDI.
3. Optimizing: Add data feedback on tabletop exploration ： 'Max deviation between high and low'
4. Optimizing:when the feed rates in Gcode are not greater than zero, then will print Alarm info to the MDI
5. Optimizing: Add motor alarm detection during machine home operation
6. Firmware compatible with Carvera and Carvera Air

[1.0.0]
1. Optimizing: Add data feedback on tabletop exploration ： 'Max deviation between high and low'
2. Optimizing: Add motor alarm detection during machine home operation

[0.9.9]
Firmware compatible with Carvera and Carvera Air

[1.0.3]
1. Bug fixing: When the distance between the start and end points of an arc is less than 0.00025, the actual machining process results in a full circle instead of the intended arc.
2. Bug fixing: Resolved the issue where Carvera AIR triggers a manual alarm when the tool number exceeds 255.
3. Bug fixing: Addressed the issue where the Carvera AIR's lighting does not turn off during sleep mode.
4. Optimizing: Enhanced the check_4th command.
5. Optimizing: Improved the return path for Z-probe detection when configuring the hd 4th axis on Carvera.
6. Optimizing: Added a prompt that appears when performing tool calibration, tool change, or Z-probe if the machine has not been homed: "Machine has not been homed, Please home first!"

[1.0.2]
1. Carvera Support  the new 4th Axis Module (Harmonic Drive Version).
2. Bug fixing: Fix the command to query the MAC address of the machine.
3. Optimizing: Improve the stability of file transfer and reduce the problem of machine movement when uploading files abnormally.
4. Optimizing:Change external output to hardware PWM mode.
5. Optimizing:The command to query diagnostic information has been changed from the character '*' to 'diagnose'
6. Bug fixing: Fix the issue of incorrect 4-axis rotation angle in Inch mode

**NOTE: To ensure the compatibility of firmware and controller, it is recommended to upgrade both firmware and Controller.**

[1.0.1]
1. Bug fixing:The issue of the machine not responding to Controller commands or main buttons after the motor alarm
2. Bug fixing: if the atc tool change operation laser detects a tool in the atc when there shouldn't be, or doesn't detect a tool when there should be it prints the same message to the MDI.
3. Optimizing: Add data feedback on tabletop exploration ： 'Max deviation between high and low'
4. Optimizing:when the feed rates in Gcode are not greater than zero, then will print Alarm info to the MDI
5. Optimizing: Add motor alarm detection during machin

[1.0.0]
1. Optimizing: Add data feedback on tabletop exploration ： 'Max deviation between high and low'
2. Optimizing: Add motor alarm detection during machine home operation

[0.9.9]
Firmware compatible with Carvera and Carvera Air

[0.9.8]
1. Optimizing: Improve file transfer speed
2. Optimizing:  wifi Library file upgrade
3. Optimizing: Optimize the file system operation module to improve file read and write speed
4. Optimizing: File transfer adopts compressed file format
5. Optimizing:Improve the stability and reliability of the connection between the machine and the controller
6. Bug fixing:False alarm of soft limit when the machine is powered on
7. Bug fixing:False alarm of hard limit during machine operation
8. Bug fixing: Fix BUG where G0G90/G0G91/G1G90/G1G91 code does not execute
9. Bug fixing: Fixed the bug where the spindle speed occasionally displayed as 0 during the machining process
10. Optimizing:Add the function of "If the probe or tool setter has been triggered before tool calibration, an alarm window will pop up"
11. Optimizing:Add Main Button long press function selection in the configuration page。
12. Optimizing:Modify the automatic dust collection function to be disabled by default, and you can choose whether to enable automatic dust collection on the "Configure and Run" page

[0.9.7]
Bug Fixing: The laser clustering setting function has been withdrawn due to its potential to cause random crashes. (We will reintroduce this feature once we have resolved the issue and conducted a full test.)

[0.9.6]
1、Bug fixing：4th axis position is not accurate after large-angle continuous rotation.
2、Bug fixing：4th axis rotation direction is reversed, should follow the right-hand rule (Please check if you manually changed the post processor for the previous false, need to restore that after the upgrade).
3、Bug fixing： Moving wrongly after pause/resume in arc processing.
4、Bug Fixing： The first tool sometimes does not appear in the preview UI panel.
5、Bug Fixing： Incomplete display of the UI in the Android version.
6、Bug Fixing： The Android version cannot access local files.
7、Bug Fixing: Added a laser clustering setting to optimize laser offset issues when engraving at high resolution, particularly with Lightburn software. Note: This feature was withdrawn in version 0.9.7 due to its potential to cause random crashes.
8、Optimizing: Auto leveling, restricting the Z Probe to the 0,0 position from path origin, to ensure leveling accuracy.
9、Optimizing: The software limit switch can now be configured to be on or off, and the limit travel distance can be set.
10、Optimizing: XYZ Probe UI integrated into the Work Origin settings.
11、Optimizing: Adding support for multiple languages (now support English and Chinese).
12、Optimizing: Adding a display for the processing time of the previous task.
13、Optimizing: Input fields in the controller can now be switched with the Tab key.
14、Optimizing: Adding a width-changing feature for the MDI window in the controller.
15、Optimizing: Auto Leveling results can be visually observed on the Z-axis dropdown and a clearing function is provided.
16、Optimizing: Holding the main button for more than 3 seconds allows automatic repetition of the previous task, facilitating the repetitive execution of tasks.

[0.9.5]
Optimized the WiFi connection file transfer speed and stability.
Added software limit functions to reduce machine resets caused by the false triggering of limit switches.

[0.9.4]
Added the 'goto' function for resuming a job from a certain line.
Added the WiFi Access Point password setting and enable/disable function.

See the usage at: https://github.com/MakeraInc/CarveraFirmware/releases/tag/v0.9.4

[0.9.3]
Fixed the WiFi special character bug.
Fixed the identical WiFi SSID display problem.
Fixed the WiFi connectivity unstable problem.
Fixed the spindle stop earlier issue when doing a tool change.

[0.9.2]
Initial version.

[0.9.1]
Beta version.
