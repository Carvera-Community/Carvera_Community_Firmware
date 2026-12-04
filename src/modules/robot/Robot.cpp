/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl) with additions from Sungeun K. Jeon (https://github.com/chamnit/grbl)
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/

#include "libs/Module.h"
#include "libs/Kernel.h"

#include "Robot.h"
#include "CompensationPreprocessor.h"
#include "CompensationTypes.h"
#include "Planner.h"
#include "Conveyor.h"
#include "Pin.h"
#include "StepperMotor.h"
#include "Gcode.h"
#include "PublicDataRequest.h"
#include "PublicData.h"
#include "arm_solutions/BaseSolution.h"
#include "arm_solutions/CartesianSolution.h"
#ifndef CARTESIAN_ONLY
#include "arm_solutions/RotatableCartesianSolution.h"
#include "arm_solutions/LinearDeltaSolution.h"
#include "arm_solutions/RotaryDeltaSolution.h"
#include "arm_solutions/HBotSolution.h"
#include "arm_solutions/CoreXZSolution.h"
#include "arm_solutions/MorganSCARASolution.h"
#endif
#include "StepTicker.h"
#include "checksumm.h"
#include "utils.h"
#include "ConfigValue.h"
#include "libs/StreamOutput.h"
#include "StreamOutputPool.h"
#include "GcodeDispatch.h"
#include "ActuatorCoordinates.h"
#include "EndstopsPublicAccess.h"
#include "ATCHandlerPublicAccess.h"

#include "mbed.h" // for us_ticker_read()
#include "mri.h"

#include <fastmath.h>
#include <string>
#include <algorithm>

#define  default_seek_rate_checksum          CHECKSUM("default_seek_rate")
#define  default_feed_rate_checksum          CHECKSUM("default_feed_rate")
#define  mm_per_line_segment_checksum        CHECKSUM("mm_per_line_segment")
#define  delta_segments_per_second_checksum  CHECKSUM("delta_segments_per_second")
#define  mm_per_arc_segment_checksum         CHECKSUM("mm_per_arc_segment")
#define  mm_max_arc_error_checksum           CHECKSUM("mm_max_arc_error")
#define  arc_correction_checksum             CHECKSUM("arc_correction")
#define  x_axis_max_speed_checksum           CHECKSUM("x_axis_max_speed")
#define  y_axis_max_speed_checksum           CHECKSUM("y_axis_max_speed")
#define  z_axis_max_speed_checksum           CHECKSUM("z_axis_max_speed")
#define  segment_z_moves_checksum            CHECKSUM("segment_z_moves")
#define  save_g92_checksum                   CHECKSUM("save_g92")
#define  save_g54_checksum                   CHECKSUM("save_g54")
#define  set_g92_checksum                    CHECKSUM("set_g92")

// arm solutions
#define  arm_solution_checksum               CHECKSUM("arm_solution")
#define  cartesian_checksum                  CHECKSUM("cartesian")
#define  rotatable_cartesian_checksum        CHECKSUM("rotatable_cartesian")
#define  rostock_checksum                    CHECKSUM("rostock")
#define  linear_delta_checksum               CHECKSUM("linear_delta")
#define  rotary_delta_checksum               CHECKSUM("rotary_delta")
#define  delta_checksum                      CHECKSUM("delta")
#define  hbot_checksum                       CHECKSUM("hbot")
#define  corexy_checksum                     CHECKSUM("corexy")
#define  corexz_checksum                     CHECKSUM("corexz")
#define  kossel_checksum                     CHECKSUM("kossel")
#define  morgan_checksum                     CHECKSUM("morgan")

// new-style actuator stuff
#define  actuator_checksum                   CHEKCSUM("actuator")

#define  step_pin_checksum                   CHECKSUM("step_pin")
#define  dir_pin_checksum                    CHEKCSUM("dir_pin")
#define  en_pin_checksum                     CHECKSUM("en_pin")

#define  max_speed_checksum                  CHECKSUM("max_speed")
#define  acceleration_checksum               CHECKSUM("acceleration")
#define  z_acceleration_checksum             CHECKSUM("z_acceleration")

#define  alpha_checksum                      CHECKSUM("alpha")
#define  beta_checksum                       CHECKSUM("beta")
#define  gamma_checksum                      CHECKSUM("gamma")

#define laser_module_default_power_checksum     CHECKSUM("laser_module_default_power")
#define laser_module_maximum_s_value_checksum   CHECKSUM("laser_module_maximum_s_value")

#define laser_module_offset_x_checksum   CHECKSUM("laser_module_offset_x")
#define laser_module_offset_y_checksum   CHECKSUM("laser_module_offset_y")
#define laser_module_offset_z_checksum   CHECKSUM("laser_module_offset_z")


#define enable_checksum                    CHECKSUM("enable")
#define halt_checksum                      CHECKSUM("halt")
#define coordinate_checksum				   CHECKSUM("coordinate")
#define anchor1_x_checksum		           CHECKSUM("anchor1_x")
#define anchor1_y_checksum			       CHECKSUM("anchor1_y")

#define soft_endstop_checksum              CHECKSUM("soft_endstop")
#define xmin_checksum                      CHECKSUM("x_min")
#define ymin_checksum                      CHECKSUM("y_min")
#define zmin_checksum                      CHECKSUM("z_min")
#define rotary_y_min_checksum              CHECKSUM("rotary_y_min")

#define load_last_wcs_checksum             CHECKSUM("load_last_wcs")

#define PI 3.14159265358979323846F // force to be float, do not use M_PI

//#define DEBUG_PRINTF THEKERNEL->streams->printf
#define DEBUG_PRINTF(...)

// The Robot converts GCodes into actual movements, and then adds them to the Planner, which passes them to the Conveyor so they can be added to the queue
// It takes care of cutting arcs into segments, same thing for line that are too long

float ROUND_NEAR_HALF(float x) {
	//return roundf(x * 200.0) / 200.0;	2025.02.05
	return x;
}

Robot::Robot()
{
    this->inch_mode = false;
    this->absolute_mode = true;
    this->e_absolute_mode = true;
    this->inverse_time_mode = false;
    this->select_plane(X_AXIS, Y_AXIS, Z_AXIS);
    memset(this->machine_position, 0, sizeof machine_position);
    memset(this->compensated_machine_position, 0, sizeof compensated_machine_position);
    this->arm_solution = NULL;
    seconds_per_minute = 60.0F;
    this->compensationTransform = nullptr;
    this->get_e_scale_fnc= nullptr;
    this->wcs_offsets.fill(wcs_t(0.0F, 0.0F, 0.0F, 0.0F, 0.0F));
    this->g92_offset = wcs_t(0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    this->next_command_is_MCS = false;
    this->disable_segmentation= false;
    this->disable_arm_solution= false;
    this->n_motors= 0;
    memset(this->sin_r, 0, sizeof sin_r);
    memset(this->r, 0, sizeof r);
    
    // Initialize cutter compensation preprocessor
    this->compensation_preprocessor = new CompensationPreprocessor();
    this->comp_suspended = false;
    this->suspended_comp_type = CompensationType::NONE;
    this->suspended_comp_radius = 0.0f;
    this->comp_frozen_offset[0] = 0.0f;
    this->comp_frozen_offset[1] = 0.0f;
}

//Called when the module has just been loaded
void Robot::on_module_loaded()
{
    this->register_for_event(ON_GCODE_RECEIVED);
    this->register_for_event(ON_HALT);

    // Configuration
    this->load_config();

    // load tlo data from eeprom
    float tlo[3] = {0, 0, THEKERNEL->eeprom_data->TLO};
    this->loadToolOffset(tlo);
    this->tool_not_calibrated = THEKERNEL->eeprom_data->tool_not_calibrated;
    this->load_last_wcs = THEKERNEL->config->value(load_last_wcs_checksum)->as_bool(false);
    if (this->load_last_wcs)
    {
        this->current_wcs = THEKERNEL->eeprom_data->current_wcs;
    }
    else
    {
        this->current_wcs = 0;  
    }

    // init
    for (unsigned int i = 0; i < 9UL; i++){
        this->cos_r[i] = 1;
    }
   
    // load wcs data from eeprom
    for (int wcs_index = 0; wcs_index < 6; wcs_index++){
        wcs_offsets[wcs_index] = wcs_t(THEKERNEL->eeprom_data->WCScoord[wcs_index][0] , THEKERNEL->eeprom_data->WCScoord[wcs_index][1] , THEKERNEL->eeprom_data->WCScoord[wcs_index][2] , THEKERNEL->eeprom_data->WCScoord[wcs_index][3],0);
        this->r[wcs_index] = THEKERNEL->eeprom_data->WCSrotation[wcs_index];
        this->cos_r[wcs_index] = cos(this->r[wcs_index] * PI / 180.0);
        this->sin_r[wcs_index] = sin(this->r[wcs_index] * PI / 180.0);
    }
}

void Robot::on_halt(void* argument)
{
    // Purge all compensation runtime state on both halt entry and halt clear.
    // This prevents stale buffered moves/offsets from leaking across alarm recovery.
    (void)argument;
    compensation_preprocessor->clear();
    compensation_preprocessor->set_compensation(CompensationType::NONE, 0.0f);
    this->comp_suspended = false;
    this->suspended_comp_type = CompensationType::NONE;
    this->suspended_comp_radius = 0.0f;
    this->comp_frozen_offset[X_AXIS] = 0.0f;
    this->comp_frozen_offset[Y_AXIS] = 0.0f;
    this->next_command_is_MCS = false;
}

#define ACTUATOR_CHECKSUMS(X) {     \
    CHECKSUM(X "_step_pin"),        \
    CHECKSUM(X "_dir_pin"),         \
    CHECKSUM(X "_en_pin"),          \
    CHECKSUM(X "_steps_per_mm"),    \
    CHECKSUM(X "_max_rate"),        \
    CHECKSUM(X "_acceleration")     \
}

void Robot::load_config()
{
    // Check if config cache is available, if not return early to avoid crash
    if (!THEKERNEL->config->is_config_cache_loaded()) {
        return;
    }
    
    // Arm solutions are used to convert positions in millimeters into position in steps for each stepper motor.
    // While for a cartesian arm solution, this is a simple multiplication, in other, less simple cases, there is some serious math to be done.
    // To make adding those solution easier, they have their own, separate object.
    // Here we read the config to find out which arm solution to use
    if (this->arm_solution) delete this->arm_solution;
    int solution_checksum = get_checksum(THEKERNEL->config->value(arm_solution_checksum)->as_string("cartesian"));
    // Note checksums are not const expressions when in debug mode, so don't use switch
#ifndef CARTESIAN_ONLY
    if(solution_checksum == hbot_checksum || solution_checksum == corexy_checksum) {
        this->arm_solution = new HBotSolution(THEKERNEL->config);

    } else if(solution_checksum == corexz_checksum) {
        this->arm_solution = new CoreXZSolution(THEKERNEL->config);

    } else if(solution_checksum == rostock_checksum || solution_checksum == kossel_checksum || solution_checksum == delta_checksum || solution_checksum ==  linear_delta_checksum) {
        this->arm_solution = new LinearDeltaSolution(THEKERNEL->config);

    } else if(solution_checksum == rotatable_cartesian_checksum) {
        this->arm_solution = new RotatableCartesianSolution(THEKERNEL->config);

    } else if(solution_checksum == rotary_delta_checksum) {
        this->arm_solution = new RotaryDeltaSolution(THEKERNEL->config);

    } else if(solution_checksum == morgan_checksum) {
        this->arm_solution = new MorganSCARASolution(THEKERNEL->config);

    } else
#endif
    if(solution_checksum == cartesian_checksum) {
        this->arm_solution = new CartesianSolution(THEKERNEL->config);

    } else {
        this->arm_solution = new CartesianSolution(THEKERNEL->config);
    }

    this->feed_rate           = THEKERNEL->config->value(default_feed_rate_checksum   )->as_number( 1000.0F);
    this->seek_rate           = THEKERNEL->config->value(default_seek_rate_checksum   )->as_number( 3000.0F);
    this->mm_per_line_segment = THEKERNEL->config->value(mm_per_line_segment_checksum )->as_number(    5.0F);
    this->delta_segments_per_second = THEKERNEL->config->value(delta_segments_per_second_checksum )->as_number(0.0f   );
    this->mm_per_arc_segment  = THEKERNEL->config->value(mm_per_arc_segment_checksum  )->as_number(    0.0f);
    this->mm_max_arc_error    = THEKERNEL->config->value(mm_max_arc_error_checksum    )->as_number(   0.002f);
    this->arc_correction      = THEKERNEL->config->value(arc_correction_checksum      )->as_number(    5   );

    // in mm/sec but specified in config as mm/min
    this->max_speeds[X_AXIS]  = THEKERNEL->config->value(x_axis_max_speed_checksum    )->as_number(4000.0F) / 60.0F;
    this->max_speeds[Y_AXIS]  = THEKERNEL->config->value(y_axis_max_speed_checksum    )->as_number(4000.0F) / 60.0F;
    this->max_speeds[Z_AXIS]  = THEKERNEL->config->value(z_axis_max_speed_checksum    )->as_number(3000.0F) / 60.0F;
    this->max_speed           = THEKERNEL->config->value(max_speed_checksum           )->as_number(  -60.0F) / 60.0F;

    this->segment_z_moves     = THEKERNEL->config->value(segment_z_moves_checksum     )->as_bool(true);
    this->save_g92            = THEKERNEL->config->value(save_g92_checksum            )->as_bool(false);
    this->save_g54            = THEKERNEL->config->value(save_g54_checksum            )->as_bool(THEKERNEL->is_grbl_mode());
    string g92                = THEKERNEL->config->value(set_g92_checksum             )->as_string("");
    if(!g92.empty()) {
        // optional setting for a fixed G92 offset
        std::vector<float> t= parse_number_list(g92.c_str());
        if(t.size() == 3) {
            g92_offset = wcs_t(t[0], t[1], t[2], 0, 0);
        }
        else if(t.size() == 4) {
        	g92_offset = wcs_t(t[0], t[1], t[2], t[3], 0);
        }else if(t.size() == 5) {
        	g92_offset = wcs_t(t[0], t[1], t[2], t[3], t[4]);
        }
    }

    // default s value for laser
    this->s_value = THEKERNEL->config->value(laser_module_default_power_checksum)->as_number(1.0F)
    					* THEKERNEL->config->value(laser_module_maximum_s_value_checksum)->as_number(1.0f);

    // 2024
    /*
	this->s_values[0] = this->s_value;
	this->s_count = 1;
	*/

	this->laser_module_offset_x = THEKERNEL->config->value(laser_module_offset_x_checksum)->as_number(-38.0f) ;
	this->laser_module_offset_y = THEKERNEL->config->value(laser_module_offset_y_checksum)->as_number(5.0f) ;
	this->laser_module_offset_z = THEKERNEL->config->value(laser_module_offset_z_checksum)->as_number(-40.0f) ;


    // Make our Primary XYZ StepperMotors, and potentially A B C
    uint16_t const motor_checksums[][6] = {
        ACTUATOR_CHECKSUMS("alpha"), // X
        ACTUATOR_CHECKSUMS("beta"),  // Y
        ACTUATOR_CHECKSUMS("gamma"), // Z
        #if MAX_ROBOT_ACTUATORS > 3
        ACTUATOR_CHECKSUMS("delta"),   // A
        #if MAX_ROBOT_ACTUATORS > 4
        ACTUATOR_CHECKSUMS("epsilon"), // B
        #if MAX_ROBOT_ACTUATORS > 5
        ACTUATOR_CHECKSUMS("zeta")     // C
        #endif
        #endif
        #endif
    };

    // default acceleration setting, can be overriden with newer per axis settings
    this->default_acceleration= THEKERNEL->config->value(acceleration_checksum)->as_number(100.0F ); // Acceleration is in mm/s^2

    // make each motor
    for (size_t a = 0; a < MAX_ROBOT_ACTUATORS; a++) {
        Pin pins[3]; //step, dir, enable
        for (size_t i = 0; i < 3; i++) {
            pins[i].from_string(THEKERNEL->config->value(motor_checksums[a][i])->as_string("nc"))->as_output();
        }

        if(!pins[0].connected() || !pins[1].connected()) { // step and dir must be defined, but enable is optional
            if(a <= Z_AXIS) {
                THEKERNEL->streams->printf("FATAL: motor %c is not defined in config\n", 'X'+a);
                n_motors= a; // we only have this number of motors
                return;
            }
            break; // if any pin is not defined then the axis is not defined (and axis need to be defined in contiguous order)
        }

        StepperMotor *sm = new StepperMotor(pins[0], pins[1], pins[2]);
        // register this motor (NB This must be 0,1,2) of the actuators array
        uint8_t n= register_motor(sm);
        if(n != a) {
            // this is a fatal error
            THEKERNEL->streams->printf("FATAL: motor %d does not match index %d\n", n, a);
            return;
        }

        if((THEKERNEL->factory_set->FuncSetting & (1<<0)) && (a == 3))
		{
			uint16_t s = THEKERNEL->config->value(motor_checksums[a][4])->as_number(3000.0F);
			actuators[a]->set_max_rate( s/60.0F); // it is in mm/min and converted to mm/sec
        	float steps = THEKERNEL->config->value(motor_checksums[a][3])->as_number(a == 2 ? 2560.0F : 80.0F);
        	if(CARVERA == THEKERNEL->factory_set->MachineModel)
        	{
        		steps = steps * 16.666666;
        	}
        	actuators[a]->change_steps_per_mm(steps);
        }
        else
        {
        	actuators[a]->change_steps_per_mm(THEKERNEL->config->value(motor_checksums[a][3])->as_number(a == 2 ? 2560.0F : 80.0F));
        	actuators[a]->change_steps_per_mm(THEKERNEL->config->value(motor_checksums[a][3])->as_number(a == 2 ? 2560.0F : 80.0F));
        	actuators[a]->set_max_rate(THEKERNEL->config->value(motor_checksums[a][4])->as_number(3000.0F)/60.0F); // it is in mm/min and converted to mm/sec
        }
        actuators[a]->set_acceleration(THEKERNEL->config->value(motor_checksums[a][5])->as_number(NAN)); // mm/secs²
    }

    check_max_actuator_speeds(); // check the configs are sane

    // if we have not specified a z acceleration see if the legacy config was set
    if(isnan(actuators[Z_AXIS]->get_acceleration())) {
        float acc= THEKERNEL->config->value(z_acceleration_checksum)->as_number(NAN); // disabled by default
        if(!isnan(acc)) {
            actuators[Z_AXIS]->set_acceleration(acc);
        }
    }

    // initialise actuator positions to current cartesian position (X0 Y0 Z0)
    // so the first move can be correct if homing is not performed
    ActuatorCoordinates actuator_pos;
    arm_solution->cartesian_to_actuator(machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        actuators[i]->change_last_milestone(actuator_pos[i]);
    }

    #if MAX_ROBOT_ACTUATORS > 3
    // initialize any extra axis to machine position
    for (size_t i = A_AXIS; i < n_motors; i++) {
         actuators[i]->change_last_milestone(machine_position[i]);
    }
    #endif

    //this->clearToolOffset();

    soft_endstop_enabled= THEKERNEL->config->value(soft_endstop_checksum, enable_checksum)->as_bool(true);
    soft_endstop_halt = THEKERNEL->config->value(soft_endstop_checksum, halt_checksum)->as_bool(true);

    soft_endstop_max[X_AXIS]= -1;
    soft_endstop_max[Y_AXIS]= -1;
    soft_endstop_max[Z_AXIS]= -1;
    soft_endstop_min[X_AXIS] = THEKERNEL->config->value(soft_endstop_checksum, xmin_checksum)->as_number(-371.0F);
    soft_endstop_min[Y_AXIS] = THEKERNEL->config->value(soft_endstop_checksum, ymin_checksum)->as_number(-250.0F);
    soft_endstop_min[Z_AXIS] = THEKERNEL->config->value(soft_endstop_checksum, zmin_checksum)->as_number(-135.0F);
    rotary_clearance_y_min = THEKERNEL->config->value(
        soft_endstop_checksum, rotary_y_min_checksum)->as_number(NAN);
}

uint8_t Robot::register_motor(StepperMotor *motor)
{
    // register this motor with the step ticker
    THEKERNEL->step_ticker->register_motor(motor);
    if(n_motors >= k_max_actuators) {
        // this is a fatal error
        THEKERNEL->streams->printf("FATAL: too many motors, increase k_max_actuators\n");
#if MRI_ENABLE
        __debugbreak();
#endif
        return 0;
    }
    actuators.push_back(motor);
    motor->set_motor_id(n_motors);
    return n_motors++;
}

void  Robot::push_state()
{
    bool am = this->absolute_mode;
    bool em = this->e_absolute_mode;
    bool im = this->inch_mode;
    bool g123 = this->is_g123;
    bool itm = this->inverse_time_mode;
    saved_state_t s(this->feed_rate, this->seek_rate, am, em, im, g123, itm, current_wcs);
    state_stack.push(s);
}

void Robot::pop_state()
{
    if(!state_stack.empty()) {
        auto s = state_stack.top();
        state_stack.pop();
        this->feed_rate = std::get<0>(s);
        this->seek_rate = std::get<1>(s);
        this->absolute_mode = std::get<2>(s);
        this->e_absolute_mode = std::get<3>(s);
        this->inch_mode = std::get<4>(s);
        this->is_g123 = std::get<5>(s);
        this->inverse_time_mode = std::get<6>(s);
        this->current_wcs = std::get<7>(s);
    }
}

std::vector<Robot::wcs_t> Robot::get_wcs_state() const
{
    std::vector<wcs_t> v;
    v.push_back(wcs_t(current_wcs, MAX_WCS, 0, 0, 0));
    for(auto& i : wcs_offsets) {
        v.push_back(i);
    }
    v.push_back(g92_offset);
    v.push_back(tool_offset);
    return v;
}

void Robot::get_current_machine_position(float *pos) const
{
    // get real time current actuator position in mm
    ActuatorCoordinates current_position{
        actuators[X_AXIS]->get_current_position(),
        actuators[Y_AXIS]->get_current_position(),
        actuators[Z_AXIS]->get_current_position()
    };

    // get machine position from the actuator position using FK
    arm_solution->actuator_to_cartesian(current_position, pos);
}

void Robot::print_position(uint8_t subcode, std::string& res, bool ignore_extruders) const
{
    // M114.1 is a new way to do this (similar to how GRBL does it).
    // it returns the realtime position based on the current step position of the actuators.
    // this does require a FK to get a machine position from the actuator position
    // and then invert all the transforms to get a workspace position from machine position
    // M114 just does it the old way uses machine_position and does inverse transforms to get the requested position
    uint32_t n = 0;
    char buf[64];
    if(subcode == 0) { // M114 print WCS
        wcs_t pos= mcs2wcs(machine_position);
        n = snprintf(buf, sizeof(buf), "C: X:%1.4f Y:%1.4f Z:%1.4f", from_millimeters(std::get<X_AXIS>(pos)), from_millimeters(std::get<Y_AXIS>(pos)), from_millimeters(std::get<Z_AXIS>(pos)));

    } else if(subcode == 4) {
        // M114.4 print last milestone
        n = snprintf(buf, sizeof(buf), "MP: X:%1.4f Y:%1.4f Z:%1.4f", machine_position[X_AXIS], machine_position[Y_AXIS], machine_position[Z_AXIS]);

    } else if(subcode == 5) {
        // M114.5 print last machine position (which should be the same as M114.1 if axis are not moving and no level compensation)
        // will differ from LMS by the compensation at the current position otherwise
        n = snprintf(buf, sizeof(buf), "CMP: X:%1.4f Y:%1.4f Z:%1.4f", compensated_machine_position[X_AXIS], compensated_machine_position[Y_AXIS], compensated_machine_position[Z_AXIS]);

    } else {
        // get real time positions
        float mpos[3];
        get_current_machine_position(mpos);

        // current_position/mpos includes the compensation transform so we need to get the inverse to get actual position
        if(compensationTransform) compensationTransform(mpos, true, false); // get inverse compensation transform

        if(subcode == 1) { // M114.1 print realtime WCS
            wcs_t pos= mcs2wcs(mpos);
            n = snprintf(buf, sizeof(buf), "WCS: X:%1.4f Y:%1.4f Z:%1.4f", from_millimeters(std::get<X_AXIS>(pos)), from_millimeters(std::get<Y_AXIS>(pos)), from_millimeters(std::get<Z_AXIS>(pos)));

        } else if(subcode == 2) { // M114.2 print realtime Machine coordinate system
            n = snprintf(buf, sizeof(buf), "MCS: X:%1.4f Y:%1.4f Z:%1.4f", mpos[X_AXIS], mpos[Y_AXIS], mpos[Z_AXIS]);

        } else if(subcode == 3) { // M114.3 print realtime actuator position
            // get real time current actuator position in mm
            ActuatorCoordinates current_position{
                actuators[X_AXIS]->get_current_position(),
                actuators[Y_AXIS]->get_current_position(),
                actuators[Z_AXIS]->get_current_position()
            };
            n = snprintf(buf, sizeof(buf), "APOS: X:%1.4f Y:%1.4f Z:%1.4f", current_position[X_AXIS], current_position[Y_AXIS], current_position[Z_AXIS]);
        }
    }

    if(n > sizeof(buf)) n= sizeof(buf);
    res.append(buf, n);

    #if MAX_ROBOT_ACTUATORS > 3
    // deal with the ABC axis
    for (int i = A_AXIS; i < n_motors; ++i) {
        n= 0;
        if(ignore_extruders && actuators[i]->is_extruder()) continue; // don't show an extruder as that will be E
        if(subcode == 4) { // M114.4 print last milestone
            n= snprintf(buf, sizeof(buf), " %c:%1.4f", 'A'+i-A_AXIS, machine_position[i]);

        }else if(subcode == 2 || subcode == 3) { // M114.2/M114.3 print actuator position which is the same as machine position for ABC
            // current actuator position
            n= snprintf(buf, sizeof(buf), " %c:%1.4f", 'A'+i-A_AXIS, actuators[i]->get_current_position());
        }
        if(n > sizeof(buf)) n= sizeof(buf);
        if(n > 0) res.append(buf, n);
    }
    #endif
}

// converts current last milestone (machine position without compensation transform) to work coordinate system (inverse transform)
Robot::wcs_t Robot::mcs2selected_wcs(const wcs_t &pos, size_t n) const
{
    return std::make_tuple(
        this->cos_r[n] * (std::get<X_AXIS>(pos) - std::get<X_AXIS>(wcs_offsets[n])) + this->sin_r[n] * (std::get<Y_AXIS>(pos) - std::get<Y_AXIS>(wcs_offsets[n])) + std::get<X_AXIS>(g92_offset) - std::get<X_AXIS>(tool_offset),
        this->cos_r[n] * (std::get<Y_AXIS>(pos) - std::get<Y_AXIS>(wcs_offsets[n])) - this->sin_r[n] * (std::get<X_AXIS>(pos) - std::get<X_AXIS>(wcs_offsets[n])) + std::get<Y_AXIS>(g92_offset) - std::get<Y_AXIS>(tool_offset),
        std::get<Z_AXIS>(pos) - std::get<Z_AXIS>(wcs_offsets[n]) + std::get<Z_AXIS>(g92_offset) - std::get<Z_AXIS>(tool_offset),
        std::get<A_AXIS>(pos) - std::get<A_AXIS>(wcs_offsets[n]) + std::get<A_AXIS>(g92_offset) - std::get<A_AXIS>(tool_offset),
        std::get<B_AXIS>(pos) - std::get<B_AXIS>(wcs_offsets[n]) + std::get<B_AXIS>(g92_offset) - std::get<B_AXIS>(tool_offset)
    );
}

// converts a position in work coordinate system n to machine coordinate system (machine position)
Robot::wcs_t Robot::selected_wcs2mcs(const Robot::wcs_t& pos, size_t n) const
{
    return wcs2mcs_turned(pos, wcs_offsets[n], this->cos_r[n], this->sin_r[n]);
}

// the offset work coordinate system n needs with the given rotation (degrees) so that pos in that
// system is at the machine position mpos, as G10 L20 does
Robot::wcs_t Robot::wcs_offset_for(const wcs_t &pos, const wcs_t &mpos, size_t n, float rotation) const
{
    // the machine position of pos with a zero offset; the offset is the rest up to mpos
    wcs_t turned = wcs2mcs_turned(pos, wcs_t(0, 0, 0, 0, 0), cos(rotation * (PI / 180.0)), sin(rotation * (PI / 180.0)));
    return std::make_tuple(
        std::get<X_AXIS>(mpos) - std::get<X_AXIS>(turned),
        std::get<Y_AXIS>(mpos) - std::get<Y_AXIS>(turned),
        std::get<Z_AXIS>(mpos) - std::get<Z_AXIS>(turned),
        std::get<A_AXIS>(wcs_offsets[n]),
        std::get<B_AXIS>(wcs_offsets[n])
    );
}

// converts pos to the machine position for a work coordinate system with the given offset and rotation
Robot::wcs_t Robot::wcs2mcs_turned(const wcs_t &pos, const wcs_t &offset, float cos_r, float sin_r) const
{
    return std::make_tuple(
        std::get<X_AXIS>(offset) + cos_r * (std::get<X_AXIS>(pos) - std::get<X_AXIS>(g92_offset) + std::get<X_AXIS>(tool_offset)) - sin_r * (std::get<Y_AXIS>(pos) - std::get<Y_AXIS>(g92_offset) + std::get<Y_AXIS>(tool_offset)),
        std::get<Y_AXIS>(offset) + cos_r * (std::get<Y_AXIS>(pos) - std::get<Y_AXIS>(g92_offset) + std::get<Y_AXIS>(tool_offset)) + sin_r * (std::get<X_AXIS>(pos) - std::get<X_AXIS>(g92_offset) + std::get<X_AXIS>(tool_offset)),
        std::get<Z_AXIS>(pos) + std::get<Z_AXIS>(offset) - std::get<Z_AXIS>(g92_offset) + std::get<Z_AXIS>(tool_offset),
        std::get<A_AXIS>(pos) + std::get<A_AXIS>(offset) - std::get<A_AXIS>(g92_offset) + std::get<A_AXIS>(tool_offset),
        std::get<B_AXIS>(pos) + std::get<B_AXIS>(offset) - std::get<B_AXIS>(g92_offset) + std::get<B_AXIS>(tool_offset)
    );
}

// this does a sanity check that actuator speeds do not exceed steps rate capability
// we will override the actuator max_rate if the combination of max_rate and steps/sec exceeds base_stepping_frequency
void Robot::check_max_actuator_speeds()
{
    for (size_t i = 0; i < n_motors; i++) {
        if(actuators[i]->is_extruder()) continue; //extruders are not included in this check

        float step_freq = actuators[i]->get_max_rate() * actuators[i]->get_steps_per_mm();
        if (step_freq > THEKERNEL->base_stepping_frequency) {
            actuators[i]->set_max_rate(floorf(THEKERNEL->base_stepping_frequency / actuators[i]->get_steps_per_mm()));
            THEKERNEL->streams->printf("WARNING: actuator %d rate exceeds base_stepping_frequency * ..._steps_per_mm: %f, setting to %f\n", i, step_freq, actuators[i]->get_max_rate());
        }
    }
}

void Robot::set_wcs_by_mpos(float x, float y, float z, float a, float b, float r, int wcs)
{
    if(wcs == -1) {
        wcs = current_wcs;
    }
    if(isnan(x)){
        x = std::get<X_AXIS>(wcs_offsets[wcs]);
    }
    if(isnan(y)){
        y = std::get<Y_AXIS>(wcs_offsets[wcs]);
    }
    if(isnan(z)){
        z = std::get<Z_AXIS>(wcs_offsets[wcs]);
    }else{
        z = z - std::get<Z_AXIS>(tool_offset);
    }
    if(isnan(a)){
        a = std::get<A_AXIS>(wcs_offsets[wcs]);
    }
    if(isnan(b)){
        b = std::get<B_AXIS>(wcs_offsets[wcs]);
    }
    if(isnan(r)){
        r = this->r[wcs];
    }
    set_wcs_offset(wcs, Robot::wcs_t(x, y, z, a, b), r);
}

// sets the offset and the rotation of work coordinate system n and saves G54 to G59 to the EEPROM
void Robot::set_wcs_offset(size_t n, const wcs_t &offset, float rotation)
{
    this->r[n] = rotation;
    this->cos_r[n] = cos(rotation * (PI / 180.0));
    this->sin_r[n] = sin(rotation * (PI / 180.0));
    wcs_offsets[n] = offset;
    if (n <= 5) {
        THEKERNEL->eeprom_data->WCScoord[n][0] = std::get<X_AXIS>(offset);
        THEKERNEL->eeprom_data->WCScoord[n][1] = std::get<Y_AXIS>(offset);
        THEKERNEL->eeprom_data->WCScoord[n][2] = std::get<Z_AXIS>(offset);
        THEKERNEL->eeprom_data->WCScoord[n][3] = std::get<A_AXIS>(offset);
        THEKERNEL->eeprom_data->WCSrotation[n] = rotation;
        THEKERNEL->write_eeprom_data();
    }
}

//A GCode has been received
//See if the current Gcode line has some orders for us
void Robot::on_gcode_received(void *argument)
{
    Gcode *gcode = static_cast<Gcode *>(argument);

    // PHASE1: Simple pass-through mode - NO BUFFERING when compensation is OFF
    // This isolates the buffer testing to only when explicitly activated
    if (!compensation_preprocessor->is_active()) {
        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>PASSTHROUGH: %s (comp=OFF, no buffering)\n", gcode->get_command());
        process_buffered_command(gcode);
        return;
    }

    auto is_blocked_mcode_while_comp = [](int m) -> bool {
        switch (m) {
            case 3:   // spindle CW
            case 4:   // spindle CCW
            case 5:   // spindle stop
            case 6:   // tool change
            case 30:  // program end/reset state
                return true;
            default:
                return false;
        }
    };

    auto is_blocked_gcode_while_comp = [](int g) -> bool {
        switch (g) {
            case 10:  // WCS/offset write
            case 43:  // tool length offset apply
            case 49:  // tool length offset cancel
            case 53:  // machine coordinate mode
            case 92:  // local offset write
                return true;
            default:
                return false;
        }
    };

    auto clear_comp_state_for_halt = [this]() {
        // Avoid sticky compensation across $X unlock / next program after a guard halt.
        compensation_preprocessor->set_compensation(CompensationType::NONE, 0.0f);
        this->next_command_is_MCS = false;
    };

    // G53 is rewritten upstream into a G0/G1 plus next_command_is_MCS, so guard on
    // that flag as well to reliably reject machine-coordinate moves while comp is on.
    if (this->next_command_is_MCS && gcode->has_g && (gcode->g == 0 || gcode->g == 1 || gcode->g == 2 || gcode->g == 3)) {
        clear_comp_state_for_halt();
        THEKERNEL->streams->printf("ERROR: G53 is not supported while G41/G42 compensation is active. Issue G40 first.\n");
        THEKERNEL->set_halt_reason(MANUAL);
        THEKERNEL->call_event(ON_HALT, nullptr);
        return;
    }

    // As compensation behavior matures, command order will be reassembled explicitly.
    // For now, non-motion commands pass through unless explicitly blocked as unsafe
    // while compensation is active.
    if (!gcode->has_g || (gcode->g != 0 && gcode->g != 1 && gcode->g != 2 && gcode->g != 3)) {
        // Reject coordinate-system changes only when they would actually change active WCS.
        if (gcode->has_g && gcode->g >= 54 && gcode->g <= 59) {
            uint8_t requested_wcs = gcode->g - 54;
            if (gcode->g == 59 && gcode->subcode > 0) {
                requested_wcs += gcode->subcode;
                if (requested_wcs >= MAX_WCS) requested_wcs = MAX_WCS - 1;
            }
            if (requested_wcs != current_wcs) {
                THEKERNEL->streams->printf("ERROR: G5x work coordinate changes are not supported while G41/G42 compensation is active. Issue G40 first.\n");
                clear_comp_state_for_halt();
                THEKERNEL->set_halt_reason(MANUAL);
                THEKERNEL->call_event(ON_HALT, nullptr);
                return;
            }
        }

        // Reject absolute/relative mode changes only when they would alter active mode.
        if (gcode->has_g && gcode->g == 90 && !this->absolute_mode) {
            THEKERNEL->streams->printf("ERROR: G90 (absolute mode) is not supported while G41/G42 compensation is active. Issue G40 first.\n");
            clear_comp_state_for_halt();
            THEKERNEL->set_halt_reason(MANUAL);
            THEKERNEL->call_event(ON_HALT, nullptr);
            return;
        }
        if (gcode->has_g && gcode->g == 91 && this->absolute_mode) {
            THEKERNEL->streams->printf("ERROR: G91 (relative mode) is not supported while G41/G42 compensation is active. Issue G40 first.\n");
            clear_comp_state_for_halt();
            THEKERNEL->set_halt_reason(MANUAL);
            THEKERNEL->call_event(ON_HALT, nullptr);
            return;
        }

        // CRITICAL: G40/G41/G42 must NEVER be buffered - they control buffering itself.
        if (gcode->has_g && (gcode->g == 40 || gcode->g == 41 || gcode->g == 42)) {
            COMPENSATION_TRACE_PRINTF(gcode->stream, ">>BYPASS_BUFFER: G%d %s (compensation control command)\n",
                gcode->g, gcode->get_command());
            process_buffered_command(gcode);
            return;
        }

        if (gcode->has_g && gcode->g == 4) {
            // Preserve command order: execute buffered compensated motion first, then dwell.
            compensation_preprocessor->flush();
            while (compensation_preprocessor->get_buffer_count() > 0) {
                Gcode* flushed = compensation_preprocessor->get_compensated_gcode();
                if (flushed != nullptr) {
                    MOTION_MODE_T motion = NONE;
                    if (flushed->has_g && (flushed->g == 0 || flushed->g == 1)) {
                        motion = (flushed->g == 0) ? SEEK : LINEAR;
                    } else if (flushed->has_g && (flushed->g == 2 || flushed->g == 3)) {
                        motion = (flushed->g == 2) ? CW_ARC : CCW_ARC;
                    }
                    if (motion != NONE) process_move(flushed, motion);
                } else {
                    break;
                }
            }
            COMPENSATION_TRACE_PRINTF(gcode->stream, ">>BYPASS_BUFFER: %s (ordered dwell while comp=ON)\n", gcode->get_command());
            process_buffered_command(gcode);
            return;
        }

        if (gcode->has_m && is_blocked_mcode_while_comp(gcode->m)) {
            THEKERNEL->streams->printf("ERROR: M%d is not supported while G41/G42 compensation is active. Issue G40 first.\n", gcode->m);
            clear_comp_state_for_halt();
            THEKERNEL->set_halt_reason(MANUAL);
            THEKERNEL->call_event(ON_HALT, nullptr);
            return;
        }

        if (gcode->has_g && is_blocked_gcode_while_comp(gcode->g)) {
            THEKERNEL->streams->printf("ERROR: G%d is not supported while G41/G42 compensation is active. Issue G40 first.\n", gcode->g);
            clear_comp_state_for_halt();
            THEKERNEL->set_halt_reason(MANUAL);
            THEKERNEL->call_event(ON_HALT, nullptr);
            return;
        }

        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>BYPASS_BUFFER: %s (non-motion while comp=ON)\n", gcode->get_command());
        process_buffered_command(gcode);
        return;
    }

    // Motion-time check: R-format arcs cannot be compensated (no I/J offsets to transform).
    // G17 plane eligibility is validated at G41/G42 enable time.
    if (gcode->has_g && (gcode->g == 2 || gcode->g == 3) && gcode->has_letter('R')) {
        THEKERNEL->streams->printf("ERROR: R-format arc (G2/G3 R...) is not supported with G41/G42 compensation. Use I/J offsets instead. Compensation disabled.\n");
        compensation_preprocessor->set_compensation(CompensationType::NONE, 0.0f);
        THEKERNEL->set_halt_reason(MANUAL);
        THEKERNEL->call_event(ON_HALT, nullptr);
        return;
    }

    // Compensated path reconstruction models XY(Z) + IJ/F/S only.
    // Reject A-axis motion words while compensation is active to avoid silently
    // dropping non-modeled axis intent from buffered output.
    if (gcode->has_letter('A')) {
        THEKERNEL->streams->printf("ERROR: A-axis words are not supported with G41/G42 compensation. Issue G40 first.\n");
        clear_comp_state_for_halt();
        THEKERNEL->set_halt_reason(MANUAL);
        THEKERNEL->call_event(ON_HALT, nullptr);
        return;
    }
    
    // Buffer commands when compensation is ON
    COMPENSATION_TRACE_PRINTF(gcode->stream, ">>BUFFER: %s (count=%d, comp=%s)\n", 
        gcode->get_command(), 
        compensation_preprocessor->get_buffer_count(),
        compensation_preprocessor->is_active() ? "ON" : "OFF");
        
    Gcode* output = compensation_preprocessor->buffer_gcode(gcode);

    if (output != nullptr) {
        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>OUTPUT: %s (buffer_count=%d)\n",
            output->get_command(), compensation_preprocessor->get_buffer_count());

        process_buffered_command(output);
        // Pool-owned Gcode: recycled by CompensationPreprocessor; do NOT delete here.
    } else if (compensation_preprocessor->get_buffer_count() > 0) {
        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>BUFFERING: need more lookahead (count=%d)\n",
            compensation_preprocessor->get_buffer_count());
    }

    return;
}

// Process a command that has come out of the buffer (or bypassed due to buffer full)
void Robot::process_buffered_command(Gcode *gcode)
{
    if (gcode->has_g) {
        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>PROCESS_BUFFERED: G%d '%s'\n", gcode->g, gcode->get_command());
    } else {
        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>PROCESS_BUFFERED: no G-code '%s'\n", gcode->get_command());
    }

    enum MOTION_MODE_T motion_mode= NONE;

    if( gcode->has_g) {
        switch( gcode->g ) {
            case 0:  motion_mode = SEEK;    break;
            case 1:  motion_mode = LINEAR;  break;
            case 2:  motion_mode = CW_ARC;  break;
            case 3:  motion_mode = CCW_ARC; break;
            case 4: { // G4 Dwell
                uint32_t delay_ms = 0;
                if (gcode->has_letter('P')) {
                    if(THEKERNEL->is_grbl_mode()) {
                        // in grbl mode (and linuxcnc) P is decimal seconds
                        float f= gcode->get_value('P');
                        delay_ms= f * 1000.0F;

                    }else{
                        // in reprap P is milliseconds, they always have to be different!
                        delay_ms = gcode->get_int('P');
                    }
                }
                if (gcode->has_letter('S')) {
                    delay_ms += gcode->get_int('S') * 1000;
                }
                if (delay_ms > 0) {
                    // drain queue
                    THEKERNEL->conveyor->wait_for_idle();
                    // wait for specified time
                    uint32_t start = us_ticker_read(); // mbed call
                    while ((us_ticker_read() - start) < delay_ms * 1000) {
                        THEKERNEL->call_event(ON_IDLE, this);
                        if(THEKERNEL->is_halted()) return;
                    }
                }
            }
            break;

            case 10: // G10 L2 [L20] Pn Xn Yn Zn set WCS
                if(gcode->has_letter('L') && (gcode->get_int('L') == 2 || gcode->get_int('L') == 20) && gcode->has_letter('P')) {
                    size_t n = gcode->get_uint('P');
                    if(n == 0) n = current_wcs; // set current coordinate system
                    else --n;
                    if(n < MAX_WCS) {
                        //float delta_ref_mz = 0;
                        float x, y, z, a, b;
                        std::tie(x, y, z, a, b) = wcs_offsets[n];
                        wcs_t pos= mcs2selected_wcs(machine_position, n);
                        // notify atc module to change ref tool mcs if Z wcs offset is chaned
                        if (gcode->has_letter('Z') && gcode->get_int('L') == 20) {
                            if (tool_not_calibrated && (THEKERNEL->eeprom_data->TOOL == 0 || THEKERNEL->eeprom_data->TOOL >= 999990 || THEKERNEL->eeprom_data->TOOL == 9999 )){
                                THEKERNEL->streams->printf("ERROR: Probe not calibrated. Please calibrate probe before probing.\n");
                                THEKERNEL->call_event(ON_HALT, nullptr);
                                THEKERNEL->set_halt_reason(CALIBRATE_FAIL);
                                return;
                            }

                        }
                        if(gcode->has_letter('R')){
                            this->r[n] = gcode->get_value('R');
                            this->cos_r[n] = cos(this->r[n] * (PI / 180.0));
                            this->sin_r[n] = sin(this->r[n] * (PI / 180.0));
                        } 
                        if(gcode->get_int('L') == 20) {
                            // this makes the current machine position (less compensation transform) the offset
                            // get current position in WC

                            if((gcode->has_letter('X')) && (gcode->has_letter('Y'))){
                                x = machine_position[X_AXIS] - this->cos_r[n] * to_millimeters(gcode->get_value('X')) + this->sin_r[n] * to_millimeters(gcode->get_value('Y'));
                                y = machine_position[Y_AXIS] - this->cos_r[n] * to_millimeters(gcode->get_value('Y')) - this->sin_r[n] * to_millimeters(gcode->get_value('X'));
                                //x = std::get<X_AXIS>(machine_position) - this->cos_r[n] * to_millimeters(gcode->get_value('X')) + this->sin_r[n] * to_millimeters(gcode->get_value('Y'));
                                //y = std::get<Y_AXIS>(machine_position) - this->cos_r[n] * to_millimeters(gcode->get_value('Y')) - this->sin_r[n] * to_millimeters(gcode->get_value('X'));
                            }else if(gcode->has_letter('X')){
                                x = machine_position[X_AXIS] - this->cos_r[n] * to_millimeters(gcode->get_value('X')) + this->sin_r[n] * std::get<Y_AXIS>(pos);
                                y = machine_position[Y_AXIS] - this->cos_r[n] * std::get<Y_AXIS>(pos) - this->sin_r[n] * to_millimeters(gcode->get_value('X'));
                            }else if(gcode->has_letter('Y')){
                                x = machine_position[X_AXIS] - this->cos_r[n] * std::get<X_AXIS>(pos) + this->sin_r[n] * to_millimeters(gcode->get_value('Y'));
                                y = machine_position[Y_AXIS] - this->cos_r[n] * to_millimeters(gcode->get_value('Y')) - this->sin_r[n] * std::get<X_AXIS>(pos);
                            }
                            
                            if(gcode->has_letter('Z')) {
                                z = machine_position[Z_AXIS] - to_millimeters(gcode->get_value('Z')) - std::get<Z_AXIS>(tool_offset);
                            }
                            
                            if(gcode->has_letter('A')) {
                                //a -= to_millimeters(gcode->get_value('A')) - std::get<A_AXIS>(pos);
                                a -= gcode->get_value('A') - std::get<A_AXIS>(pos);
                            }
                            
                            if(gcode->has_letter('B')) {
                                //b -= to_millimeters(gcode->get_value('B')) - std::get<B_AXIS>(pos);
                                b -= gcode->get_value('B') - std::get<B_AXIS>(pos);
                            }

                        } else {
                            if(gcode->has_letter('X')) x = to_millimeters(gcode->get_value('X'));
                            if(gcode->has_letter('Y')) y = to_millimeters(gcode->get_value('Y'));
                            if(gcode->has_letter('Z')) z = to_millimeters(gcode->get_value('Z'));
                            //if(gcode->has_letter('A')) a = to_millimeters(gcode->get_value('A'));
                            //if(gcode->has_letter('B')) b = to_millimeters(gcode->get_value('B'));
                            if(gcode->has_letter('A')) a = gcode->get_value('A');
                            if(gcode->has_letter('B')) b = gcode->get_value('B');
                            /*
                            if(absolute_mode) {
                                // the value is the offset from machine zero
                                if(gcode->has_letter('X')) x = to_millimeters(gcode->get_value('X'));
                                if(gcode->has_letter('Y')) y = to_millimeters(gcode->get_value('Y'));
                                if(gcode->has_letter('Z')) z = to_millimeters(gcode->get_value('Z'));
                            }else{
                                if(gcode->has_letter('X')) x += to_millimeters(gcode->get_value('X'));
                                if(gcode->has_letter('Y')) y += to_millimeters(gcode->get_value('Y'));
                                if(gcode->has_letter('Z')) z += to_millimeters(gcode->get_value('Z'));
                            }*/
                        }
                        wcs_offsets[n] = wcs_t(x, y, z, a, b);
                        
                		// save wcs data to eeprom
                        if (n <= 5) {
                            THEKERNEL->eeprom_data->WCScoord[n][0] = x;
                            THEKERNEL->eeprom_data->WCScoord[n][1] = y;
                            THEKERNEL->eeprom_data->WCScoord[n][2] = z;
                            THEKERNEL->eeprom_data->WCScoord[n][3] = a;
                            THEKERNEL->eeprom_data->WCSrotation[n] = this->r[n];
                        }

                        // save eeprom data if the current WCS is 0-5
                        if (n <= 5) {
                            THEKERNEL->write_eeprom_data();
                        }
                    }
                }
                break;

            case 17:
                // If compensation was frozen by a G18/G19 plane switch, 
                // resume live solving here. This is NOT full mixed-plane
                // compensation — it just restores the live G17 solver after the switch.
                if (this->comp_suspended) {
                    // Re-seed preprocessor with (uncompensated) WCS position - frozen offset.
                    // Set_compensation() calls clear() (wiping the seed),
                    // but called before set_initial_position(), mirroring the G41/G42 enable order.
                    wcs_t wcs_pos = mcs2wcs(machine_position);
                    float wcs_position[3] = {
                        std::get<X_AXIS>(wcs_pos) - this->comp_frozen_offset[X_AXIS],
                        std::get<Y_AXIS>(wcs_pos) - this->comp_frozen_offset[Y_AXIS],
                        std::get<Z_AXIS>(wcs_pos)
                    };
                    compensation_preprocessor->set_compensation(this->suspended_comp_type, this->suspended_comp_radius);
                    compensation_preprocessor->set_initial_position(wcs_position);
                    this->comp_suspended = false;
                    this->comp_frozen_offset[X_AXIS] = 0.0f;
                    this->comp_frozen_offset[Y_AXIS] = 0.0f;
                    THEKERNEL->streams->printf("INFO: G41/G42 compensation resumed (G17 plane restored, radius=%.3fmm)\n",
                        this->suspended_comp_radius);
                }
                this->select_plane(X_AXIS, Y_AXIS, Z_AXIS);
                break;
            // Temporary until full G18/G19 compensation handling is implemented.
            // Both planes share this handler and freeze the XY offset instead.
            case 18:
            case 19: {
                // Drain compensated motion before changing plane. Buffered arcs still
                // belong to the plane that was active when they were queued.
                if (compensation_preprocessor->is_active()) {
                    // Freeze the current compensation offset and
                    // carry it as a fixed XY translation through the G18/G19 plane
                    // Live solving resumes on G17.
                    // Keeps offset constant during Z-dominant moves(lead ins);
                    this->suspended_comp_type   = compensation_preprocessor->get_comp_type();
                    this->suspended_comp_radius = compensation_preprocessor->get_comp_radius();
                    compensation_preprocessor->flush();
                    while (compensation_preprocessor->get_buffer_count() > 0) {
                        Gcode* flushed = compensation_preprocessor->get_compensated_gcode();
                        if (flushed != nullptr) {
                            MOTION_MODE_T motion = NONE;
                            if (flushed->has_g && (flushed->g == 0 || flushed->g == 1))
                                motion = (flushed->g == 0) ? SEEK : LINEAR;
                            else if (flushed->has_g && (flushed->g == 2 || flushed->g == 3))
                                motion = (flushed->g == 2) ? CW_ARC : CCW_ARC;
                            if (motion != NONE) process_move(flushed, motion);
                            // Pool-owned Gcode: recycled by CompensationPreprocessor; do NOT delete here.
                        } else break;
                    }
                    // Capture the frozen offset (last compensated XY minus last programmed XY, WCS).
                    float frozen[2] = { 0.0f, 0.0f };
                    compensation_preprocessor->get_current_offset_vector(frozen);
                    this->comp_frozen_offset[X_AXIS] = frozen[X_AXIS];
                    this->comp_frozen_offset[Y_AXIS] = frozen[Y_AXIS];
                    compensation_preprocessor->set_compensation(CompensationType::NONE, 0.0f);
                    this->comp_suspended = true;
                    THEKERNEL->streams->printf("INFO: G41/G42 compensation frozen for G%d plane "
                        "(offset carried as fixed translation; live compensation resumes on G17)\n", gcode->g);
                }
                if (gcode->g == 18) this->select_plane(X_AXIS, Z_AXIS, Y_AXIS);
                else this->select_plane(Y_AXIS, Z_AXIS, X_AXIS);
                break;
            }
            // Inch mode is broken see https://github.com/Carvera-Community/Carvera_Community_Firmware/issues/209
            // case 20: this->inch_mode = true;   break;
            case 20: {
                THEKERNEL->streams->printf("ERROR: Imperial Units are unsupported\n");
                THEKERNEL->call_event(ON_HALT, nullptr);
                THEKERNEL->set_halt_reason(MANUAL);
                return;
            }
            case 21: this->inch_mode = false;   break;
            
            // Cutter compensation commands
            case 40: // G40 - Compensation Off
            {
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G40: Flushing buffer (count=%d)\n", compensation_preprocessor->get_buffer_count());
                // CRITICAL: BEFORE disabling compensation
                compensation_preprocessor->flush();  // Set is_flushing flag to bypass lookahead requirement
                int flush_count = 0;
                while (compensation_preprocessor->get_buffer_count() > 0) {
                    Gcode* compensated = compensation_preprocessor->get_compensated_gcode();
                    if (compensated != nullptr) {
                        flush_count++;
                        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G40_FLUSH[%d]: %s\n", flush_count, compensated->get_command());
                        // Process the remaining buffered moves through normal path
                        MOTION_MODE_T motion = NONE;
                        if (compensated->has_g && (compensated->g == 0 || compensated->g == 1)) {
                            motion = (compensated->g == 0) ? SEEK : LINEAR;
                        } else if (compensated->has_g && (compensated->g == 2 || compensated->g == 3)) {
                            motion = (compensated->g == 2) ? CW_ARC : CCW_ARC;
                        }
                        if (motion != NONE) {
                            process_move(compensated, motion);
                        }
                        // Pool-owned Gcode: recycled by CompensationPreprocessor; do NOT delete here.
                    } else {
                        COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G40_FLUSH: NULL gcode returned!\n");
                        break;  // Safety: avoid infinite loop if something goes wrong
                    }
                }
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G40: Flushed %d moves, compensation OFF\n", flush_count);
                // Emit load-balance report now that the run is complete (metrics builds only)
#if CUTTER_COMPENSATION_METRICS_ENABLED
                compensation_preprocessor->print_load_balance_report(THEKERNEL->streams);
#endif
                // Now it's safe to disable compensation
                compensation_preprocessor->set_compensation(CompensationType::NONE, 0.0f);
                // Clear any pending suspend state — G40 is an explicit cancel
                this->comp_suspended = false;
            }
            break;
                
            case 41: // G41 - Compensation Left
            case 42: // G42 - Compensation Right
            {
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>ROBOT: G%d handler CALLED\n", gcode->g);
                if (!this->absolute_mode) {
                    THEKERNEL->streams->printf("ERROR: G41/G42 cannot be enabled while in G91 relative mode. Use G90 first.\n");
                    THEKERNEL->set_halt_reason(MANUAL);
                    THEKERNEL->call_event(ON_HALT, nullptr);
                    break;
                }
                if (plane_axis_0 != X_AXIS || plane_axis_1 != Y_AXIS || plane_axis_2 != Z_AXIS) {
                    THEKERNEL->streams->printf("ERROR: G41/G42 compensation requires G17 (XY plane). G18/G19 compensation is not yet supported.\n");
                    THEKERNEL->set_halt_reason(MANUAL);
                    THEKERNEL->call_event(ON_HALT, nullptr);
                    break;
                }
                float radius = 0.0f;
                if (!compensation_preprocessor->resolve_diameter(
                        gcode->has_letter('D'), gcode->has_letter('D') ? gcode->get_value('D') : 0.0f,
                        THEKERNEL->eeprom_data->TOOL_DIA,
                        THEKERNEL->eeprom_data->TOOL_DIA_WEAR,
                        gcode->stream, &radius)) {
                    THEKERNEL->set_halt_reason(MANUAL);
                    THEKERNEL->call_event(ON_HALT, nullptr);
                    break;
                }
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G%d: resolved radius=%.3f\n", gcode->g, radius);
                CompensationType type = (gcode->g == 41) ? CompensationType::LEFT : CompensationType::RIGHT;
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G%d: Compensation %s, radius=%.3f\n", 
                    gcode->g, (type == CompensationType::LEFT ? "LEFT" : "RIGHT"), radius);

                // Start a fresh metrics window for this compensation run.
#if CUTTER_COMPENSATION_METRICS_ENABLED
                compensation_preprocessor->reset_load_balance_metrics();
#endif
                
                // CRITICAL: Initialize uncompensated position to current WCS position
                // Must convert from MCS to WCS because G-code coordinates are in WCS
                wcs_t wcs_pos = mcs2wcs(machine_position);
                float wcs_position[3] = {
                    std::get<X_AXIS>(wcs_pos),
                    std::get<Y_AXIS>(wcs_pos),
                    std::get<Z_AXIS>(wcs_pos)
                };
                compensation_preprocessor->set_compensation(type, radius);
                compensation_preprocessor->set_initial_position(wcs_position);
                COMPENSATION_TRACE_PRINTF(gcode->stream, ">>G%d: Initial WCS pos X=%.3f Y=%.3f Z=%.3f\n",
                    gcode->g, wcs_position[X_AXIS], wcs_position[Y_AXIS], wcs_position[Z_AXIS]);
            }
            break;

            case 54: case 55: case 56: case 57: case 58: case 59:
                // select WCS 0-8: G54..G59, G59.1, G59.2, G59.3
                current_wcs = gcode->g - 54;
                if(gcode->g == 59 && gcode->subcode > 0) {
                    current_wcs += gcode->subcode;
                    if(current_wcs >= MAX_WCS) current_wcs = MAX_WCS - 1;
                }
                if (current_wcs > 0 && current_wcs < 6) {
                    THEKERNEL->eeprom_data->current_wcs = current_wcs;
                    THEKERNEL->write_eeprom_data();
                }else{
                    THEKERNEL->eeprom_data->current_wcs = 0;
                    THEKERNEL->write_eeprom_data();
                }
                break;

            case 90: this->absolute_mode = true; this->e_absolute_mode = true; break;
            case 91: this->absolute_mode = false; this->e_absolute_mode = false; break;

            case 92: {
                if(gcode->subcode == 1 || gcode->subcode == 2 || gcode->get_num_args() == 0) {
                    // reset G92 offsets to 0
                    g92_offset = wcs_t(0, 0, 0, 0, 0);

                } else if (gcode->subcode == 4) {
                    // G92.4 is a smoothie special it sets manual homing for X,Y,Z
					THECONVEYOR->wait_for_idle();
                    // do a manual homing based on given coordinates, no endstops required
                    if(gcode->has_letter('X')){ THEROBOT->reset_axis_position(gcode->get_value('X'), X_AXIS); }
                    if(gcode->has_letter('Y')){ THEROBOT->reset_axis_position(gcode->get_value('Y'), Y_AXIS); }
                    if(gcode->has_letter('Z')){ THEROBOT->reset_axis_position(gcode->get_value('Z'), Z_AXIS); }

                    if(gcode->has_letter('A')){
                    	if (gcode->has_letter('S')) {
                    		// shrink A value
                    		float mpos[5];
							mpos[X_AXIS] = 0;
							mpos[Y_AXIS] = 0;
							mpos[Z_AXIS] = 0;
							mpos[B_AXIS] = 0;
							mpos[A_AXIS] = THEROBOT->actuators[A_AXIS]->get_current_position();
							Robot::wcs_t pos = THEROBOT->mcs2wcs(mpos);
							float wa = std::get<A_AXIS>(pos);
							float ma = THEROBOT->actuators[A_AXIS]->get_current_position();
							if(fabs(wa) > 360)
							{
								float deltwa = wa - fmodf(wa, 360.0);
								ma = ma - deltwa;
								THEROBOT->reset_axis_position(ma, A_AXIS);
							}
                    	} else if(gcode->has_letter('R')){                    		 
                    		float x, y, z, a, b;
                        	std::tie(x, y, z, a, b) = wcs_offsets[current_wcs];    
                    		// first shrink A value
                    		float ma = actuators[A_AXIS]->get_current_position();
                    		ma = fmodf(ma, 360.0);
                    		THEROBOT->reset_axis_position(ma, A_AXIS);
                    		
                    		// second cal the target actuators[A_AXIS]
                    		float mb = gcode->get_value('A') + a;
                    		float mc = fmodf(mb, 360.0);
                    		
                    		float delta[A_AXIS+1];
                    		for (size_t j = 0; j <= A_AXIS; ++j) delta[j]= 0;
                    		delta[A_AXIS]= mc - ma; // we go the max
                    		THEROBOT->delta_move(delta, actuators[A_AXIS]->get_max_rate(), A_AXIS+1);
                    		// wait for A moving
        					THECONVEYOR->wait_for_idle();
                    		// third
                    		THEROBOT->reset_axis_position(gcode->get_value('A')+a, A_AXIS);  
                            if (current_wcs <= 5) {
                                THEKERNEL->eeprom_data->WCScoord[current_wcs][0] = x;
                                THEKERNEL->eeprom_data->WCScoord[current_wcs][1] = y;
                                THEKERNEL->eeprom_data->WCScoord[current_wcs][2] = z;
                                THEKERNEL->eeprom_data->WCScoord[current_wcs][3] = a;
                                THEKERNEL->write_eeprom_data();
                            }
                    		
                    	} else {
                        	THEROBOT->reset_axis_position(gcode->get_value('A'), A_AXIS);
                    	}
                    }

                } else if (gcode->subcode == 3) {
                    // initialize G92 to the specified values, only used for saving it with M500
                    float x= 0, y= 0, z= 0, a= 0, b= 0;
                    if(gcode->has_letter('X')) x= gcode->get_value('X');
                    if(gcode->has_letter('Y')) y= gcode->get_value('Y');
                    if(gcode->has_letter('Z')) z= gcode->get_value('Z');
                    if(gcode->has_letter('A')) a= gcode->get_value('A');
                    if(gcode->has_letter('B')) b= gcode->get_value('B');
                    g92_offset = wcs_t(x, y, z, a, b);

                } else if (gcode->subcode == 5) {
                    // set laser mode offset
                	setLaserOffset();
                } else {
                    // standard setting of the g92 offsets, making current WCS position whatever the coordinate arguments are
                    float x, y, z, a, b;
                    std::tie(x, y, z, a, b) = g92_offset;
                    // get current position in WCS
                    wcs_t pos= mcs2wcs(machine_position);

                    // adjust g92 offset to make the current wpos == the value requested
                    if(gcode->has_letter('X')){
                        x += to_millimeters(gcode->get_value('X')) - std::get<X_AXIS>(pos);
                    }
                    if(gcode->has_letter('Y')){
                        y += to_millimeters(gcode->get_value('Y')) - std::get<Y_AXIS>(pos);
                    }
                    if(gcode->has_letter('Z')) {
                        z += to_millimeters(gcode->get_value('Z')) - std::get<Z_AXIS>(pos);
                    }
                    if(gcode->has_letter('A')) {
                        //a += to_millimeters(gcode->get_value('A')) - std::get<A_AXIS>(pos);
                        a += gcode->get_value('A') - std::get<A_AXIS>(pos);
                    }
                    if(gcode->has_letter('B')) {
                        //b += to_millimeters(gcode->get_value('B')) - std::get<B_AXIS>(pos);
                        b += gcode->get_value('B') - std::get<B_AXIS>(pos);
                    }
                    g92_offset = wcs_t(x, y, z, a, b);
                }
/*
                #if MAX_ROBOT_ACTUATORS > 3
                if(gcode->subcode == 0 && (gcode->has_letter('E') || gcode->get_num_args() == 0)){
                    // reset the E position, legacy for 3d Printers to be reprap compatible
                    // find the selected extruder
                    int selected_extruder= get_active_extruder();
                    if(selected_extruder > 0) {
                        float e= gcode->has_letter('E') ? gcode->get_value('E') : 0;
                        machine_position[selected_extruder]= compensated_machine_position[selected_extruder]= e;
                        actuators[selected_extruder]->change_last_milestone(get_e_scale_fnc ? e*get_e_scale_fnc() : e);
                    }
                }
                if(gcode->subcode == 0 && gcode->get_num_args() > 0) {
                    for (int i = A_AXIS; i < n_motors; i++) {
                        // ABC just need to set machine_position and compensated_machine_position if specified
                        char axis= 'A'+i-3;
                        float ap= gcode->get_value(axis);
                        if((!actuators[i]->is_extruder() || ap == 0) && gcode->has_letter(axis)) {
                            machine_position[i]= compensated_machine_position[i]= ap;
                            actuators[i]->change_last_milestone(ap); // this updates the last_milestone in the actuator
                        }
                    }
                }
                #endif
*/
                return;
            }
            break;
            case 93: this->inverse_time_mode = true; break;
            case 94: this->inverse_time_mode = false;
        }

    } else if( gcode->has_m) {
        switch( gcode->m ) {
            // case 0: // M0 feed hold, (M0.1 is release feed hold, except we are in feed hold)
            //     if(THEKERNEL->is_grbl_mode()) THEKERNEL->set_feed_hold(gcode->subcode == 0);
            //     break;

            case 30: // M30 end of program in grbl mode (otherwise it is delete sdcard file)
                if(!THEKERNEL->is_grbl_mode()) break;
                // fall through to M2. Next line informs the compiler, do not edit
                // fall through
            case 2: // M2 end of program
                //current_wcs = 0;
                absolute_mode = true;
                inverse_time_mode = false;
                seconds_per_minute= 60;
                break;
            case 17:
                THEKERNEL->call_event(ON_ENABLE, (void*)1); // turn all enable pins on
                break;

            case 18: // this allows individual motors to be turned off, no parameters falls through to turn all off
                if(gcode->get_num_args() > 0) {
                    // bitmap of motors to turn off, where bit 1:X, 2:Y, 3:Z, 4:A, 5:B, 6:C
                    uint32_t bm= 0;
                    for (int i = 0; i < n_motors; ++i) {
                        char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-3));
                        if(gcode->has_letter(axis)) bm |= (0x02<<i); // set appropriate bit
                    }

                    // handle E parameter as currently selected extruder ABC
                    if(gcode->has_letter('E')) {
                        // find first selected extruder
                        int i= get_active_extruder();
                        if(i > 0) {
                            bm |= (0x02<<i); // set appropriate bit
                        }
                    }

                    THEKERNEL->conveyor->wait_for_idle();
                    THEKERNEL->call_event(ON_ENABLE, (void *)bm);
                    break;
                }
                // fall through
            case 84:
                THEKERNEL->conveyor->wait_for_idle();
                THEKERNEL->call_event(ON_ENABLE, nullptr); // turn all enable pins off
                break;

            case 82: e_absolute_mode= true; break;
            case 83: e_absolute_mode= false; break;

            case 92: // M92 - set steps per mm
                for (int i = 0; i < n_motors; ++i) {
                    if(actuators[i]->is_extruder()) continue; //extruders handle this themselves
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    if(gcode->has_letter(axis)) {
	                    if(i <= Z_AXIS)
	                    {
	                        actuators[i]->change_steps_per_mm(this->to_millimeters(gcode->get_value(axis)));
	                    }
	                    else
	                    {
	                    	actuators[i]->change_steps_per_mm(gcode->get_value(axis));
	                    }
                    }
                    gcode->stream->printf("%c:%f ", axis, actuators[i]->get_steps_per_mm());
                }
                gcode->add_nl = true;
                check_max_actuator_speeds();
                return;

            case 114:{
                std::string buf;
                print_position(gcode->subcode, buf, true); // ignore extruders as they will print E themselves
                gcode->txt_after_ok.append(buf);
                return;
            }

            case 120: // push state
                push_state();
                break;

            case 121: // pop state
                pop_state();
                break;

            case 203: // M203 Set maximum feedrates in mm/sec, M203.1 set maximum actuator feedrates
                    if(gcode->get_num_args() == 0) {
                        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
                            gcode->stream->printf(" %c: %g ", 'X' + i, gcode->subcode == 0 ? this->max_speeds[i] : actuators[i]->get_max_rate());
                        }
                        if(gcode->subcode == 1) {
                            for (size_t i = A_AXIS; i < n_motors; i++) {
                                if(actuators[i]->is_extruder()) continue; //extruders handle this themselves
                                gcode->stream->printf(" %c: %g ", 'A' + i - A_AXIS, actuators[i]->get_max_rate());
                            }
                        }else{
                            gcode->stream->printf(" S: %g ", this->max_speed);
                        }

                        gcode->add_nl = true;

                    }else{
                        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
                            if (gcode->has_letter('X' + i)) {
                                float v= gcode->get_value('X'+i);
                                if(gcode->subcode == 0) this->max_speeds[i]= v;
                                else if(gcode->subcode == 1) actuators[i]->set_max_rate(v);
                            }
                        }

                        if(gcode->subcode == 1) {
                            // ABC axis only handle actuator max speeds
                            for (size_t i = A_AXIS; i < n_motors; i++) {
                                if(actuators[i]->is_extruder()) continue; //extruders handle this themselves
                                int c= 'A' + i - A_AXIS;
                                if(gcode->has_letter(c)) {
                                    float v= gcode->get_value(c);
                                    actuators[i]->set_max_rate(v);
                                }
                            }

                        }else{
                            if(gcode->has_letter('S')) max_speed= gcode->get_value('S');
                        }


                        // this format is deprecated
                        if(gcode->subcode == 0 && (gcode->has_letter('A') || gcode->has_letter('B') || gcode->has_letter('C'))) {
                            gcode->stream->printf("NOTE this format is deprecated, Use M203.1 instead\n");
                            for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
                                if (gcode->has_letter('A' + i)) {
                                    float v= gcode->get_value('A'+i);
                                    actuators[i]->set_max_rate(v);
                                }
                            }
                        }

                        if(gcode->subcode == 1) check_max_actuator_speeds();
                    }
                    break;

            case 204: // M204 Snnn - set default acceleration to nnn, Xnnn Ynnn Znnn sets axis specific acceleration
                if (gcode->has_letter('S')) {
                    float acc = gcode->get_value('S'); // mm/s^2
                    // enforce minimum
                    if (acc < 1.0F) acc = 1.0F;
                    this->default_acceleration = acc;
                }
                for (int i = 0; i < n_motors; ++i) {
                    if(actuators[i]->is_extruder()) continue; //extruders handle this themselves
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    if(gcode->has_letter(axis)) {
                        float acc = gcode->get_value(axis); // mm/s^2
                        // enforce positive
                        if (acc <= 0.0F) acc = NAN;
                        actuators[i]->set_acceleration(acc);
                    }
                }
                break;

            case 205: // M205 Xnnn - set junction deviation, Z - set Z junction deviation, Snnn - Set minimum planner speed
                if (gcode->has_letter('X')) {
                    float jd = gcode->get_value('X');
                    // enforce minimum
                    if (jd < 0.0F)
                        jd = 0.0F;
                    THEKERNEL->planner->junction_deviation = jd;
                }
                if (gcode->has_letter('Z')) {
                    float jd = gcode->get_value('Z');
                    // enforce minimum, -1 disables it and uses regular junction deviation
                    if (jd <= -1.0F)
                        jd = NAN;
                    THEKERNEL->planner->z_junction_deviation = jd;
                }
                if (gcode->has_letter('S')) {
                    float mps = gcode->get_value('S');
                    // enforce minimum
                    if (mps < 0.0F)
                        mps = 0.0F;
                    THEKERNEL->planner->minimum_planner_speed = mps;
                }
                break;

            case 211: // M211 Sn turns soft endstops on/off
                if(gcode->has_letter('S')) {
                    soft_endstop_enabled= gcode->get_uint('S') == 1;
                }else{
                    gcode->stream->printf("Soft endstops are %s", soft_endstop_enabled ? "Enabled" : "Disabled");
                    for (int i = X_AXIS; i <= Z_AXIS; ++i) {
                        if(isnan(soft_endstop_min[i])) {
                            gcode->stream->printf(",%c min is disabled", 'X'+i);
                        } else {
                        	gcode->stream->printf(",%c min = %1.3f", 'X'+i, soft_endstop_min[i]);
                        }
                        if(isnan(soft_endstop_max[i])) {
                            gcode->stream->printf(",%c max is disabled", 'X'+i);
                        } else {
                        	gcode->stream->printf(",%c max = %1.3f", 'X'+i, soft_endstop_max[i]);
                        }
                        if(!is_homed(i)) {
                            gcode->stream->printf(",%c axis is not homed", 'X'+i);
                        }                     }
                    gcode->stream->printf("\n");
                }
                break;

            case 220: // M220 - speed override percentage
                if (gcode->has_letter('S')) {
                    float factor = gcode->get_value('S');
                    // enforce minimum 10% speed
                    if (factor < 10.0F)
                        factor = 10.0F;
                    // enforce maximum 10x speed
                    if (factor > 1000.0F)
                        factor = 1000.0F;

                    seconds_per_minute = 6000.0F / factor;
                } else {
                    gcode->stream->printf("Speed factor at %6.2f %%\n", 6000.0F / seconds_per_minute);
                }
                break;

            case 400: // wait until all moves are done up to this point
                THEKERNEL->conveyor->wait_for_idle();
                break;

            case 500: // M500 saves some volatile settings to config override file
            case 503: { // M503 just prints the settings
                gcode->stream->printf(";Steps per unit:\nM92 ");
                for (int i = 0; i < n_motors; ++i) {
                    if(actuators[i]->is_extruder()) continue; //extruders handle this themselves
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    gcode->stream->printf("%c%1.5f ", axis, actuators[i]->get_steps_per_mm());
                }
                gcode->stream->printf("\n");

                // only print if not NAN
                gcode->stream->printf(";Acceleration mm/sec^2:\nM204 S%1.5f ", default_acceleration);
                for (int i = 0; i < n_motors; ++i) {
                    if(actuators[i]->is_extruder()) continue; // extruders handle this themselves
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    if(!isnan(actuators[i]->get_acceleration())) gcode->stream->printf("%c%1.5f ", axis, actuators[i]->get_acceleration());
                }
                gcode->stream->printf("\n");

                gcode->stream->printf(";X- Junction Deviation, Z- Z junction deviation, S - Minimum Planner speed mm/sec:\nM205 X%1.5f Z%1.5f S%1.5f\n", THEKERNEL->planner->junction_deviation, isnan(THEKERNEL->planner->z_junction_deviation)?-1:THEKERNEL->planner->z_junction_deviation, THEKERNEL->planner->minimum_planner_speed);

                gcode->stream->printf(";Max cartesian feedrates in mm/sec:\nM203 X%1.5f Y%1.5f Z%1.5f S%1.5f\n", this->max_speeds[X_AXIS], this->max_speeds[Y_AXIS], this->max_speeds[Z_AXIS], this->max_speed);

                gcode->stream->printf(";Max actuator feedrates in mm/sec:\nM203.1 ");
                for (int i = 0; i < n_motors; ++i) {
                    if(actuators[i]->is_extruder()) continue; // extruders handle this themselves
                    char axis= (i <= Z_AXIS ? 'X'+i : 'A'+(i-A_AXIS));
                    gcode->stream->printf("%c%1.5f ", axis, actuators[i]->get_max_rate());
                }
                gcode->stream->printf("\n");

                // get or save any arm solution specific optional values
                BaseSolution::arm_options_t options;
                if(arm_solution->get_optional(options) && !options.empty()) {
                    gcode->stream->printf(";Optional arm solution specific settings:\nM665");
                    for(auto &i : options) {
                        gcode->stream->printf(" %c%1.4f", i.first, i.second);
                    }
                    gcode->stream->printf("\n");
                }

                // save wcs_offsets and current_wcs
                // TODO this may need to be done whenever they change to be compliant
                if(save_g54) {
                    gcode->stream->printf(";WCS settings\n");
                    gcode->stream->printf("%s\n", wcs2gcode(current_wcs).c_str());
                    int n = 1;
                    for(auto &i : wcs_offsets) {
                        if(i != wcs_t(0, 0, 0, 0, 0)) {
                            float x, y, z, a, b;
                            std::tie(x, y, z, a, b) = i;
                            gcode->stream->printf("G10 L2 P%d X%f Y%f Z%f A%f B%f ; %s\n", n, x, y, z, a, b, wcs2gcode(n-1).c_str());
                        }
                        ++n;
                    }
                }
                if(save_g92) {
                    // linuxcnc saves G92, so we do too if configured, default is to not save to maintain backward compatibility
                    // also it needs to be used to set Z0 on rotary deltas as M206/306 can't be used, so saving it is necessary in that case
                    if(g92_offset != wcs_t(0, 0, 0, 0, 0)) {
                        float x, y, z, a, b;
                        std::tie(x, y, z, a, b) = g92_offset;
                        gcode->stream->printf("G92.3 X%f Y%f Z%f A%f B%f\n", x, y, z, a, b); // sets G92 to the specified values
                    }
                }
            }
            break;

            case 665: { // M665 set optional arm solution variables based on arm solution.
                // the parameter args could be any letter each arm solution only accepts certain ones
                BaseSolution::arm_options_t options = gcode->get_args();
                options.erase('S'); // don't include the S
                options.erase('U'); // don't include the U
                if(options.size() > 0) {
                    // set the specified options
                    arm_solution->set_optional(options);
                }
                options.clear();
                if(arm_solution->get_optional(options)) {
                    // foreach optional value
                    for(auto &i : options) {
                        // print all current values of supported options
                        gcode->stream->printf("%c: %8.4f ", i.first, i.second);
                        gcode->add_nl = true;
                    }
                }

                if(gcode->has_letter('S')) { // set delta segments per second, not saved by M500
                    this->delta_segments_per_second = gcode->get_value('S');
                    gcode->stream->printf("Delta segments set to %8.4f segs/sec\n", this->delta_segments_per_second);

                } else if(gcode->has_letter('U')) { // or set mm_per_line_segment, not saved by M500
                    this->mm_per_line_segment = gcode->get_value('U');
                    this->delta_segments_per_second = 0;
                    gcode->stream->printf("mm per line segment set to %8.4f\n", this->mm_per_line_segment);
                }

                break;
            }
        }
    }

    // Motion commands are handled here
    if( motion_mode != NONE) {
        is_g123= motion_mode != SEEK;
        process_move(gcode, motion_mode);
        // THEKERNEL->streams->printf("GCode: [%s], mode:[%d]\n", gcode->get_command(), motion_mode);
    } else {
        is_g123= false;
    }
    
    current_motion_mode = motion_mode;

    next_command_is_MCS = false; // must be on same line as G0 or G1
}

int Robot::get_active_extruder() const
{
    for (int i = E_AXIS; i < n_motors; ++i) {
        // find first selected extruder
        if(actuators[i]->is_extruder() && actuators[i]->is_selected()) return i;
    }
    return 0;
}

void Robot::rotate(float *x, float *y, float *z)
{
    float x_old = *x;
    float y_old = *y;
    *x = x_old * cos_r[current_wcs] - y_old * sin_r[current_wcs];
    *y = x_old * sin_r[current_wcs] + y_old * cos_r[current_wcs];
}   

void Robot::unrotate(float *x, float *y, float *z)
{
    float x_old = *x;
    float y_old = *y;
    *x = x_old * cos_r[current_wcs] + y_old * sin_r[current_wcs];
    *y = -x_old * sin_r[current_wcs] + y_old * cos_r[current_wcs];
}

// process a G0/G1/G2/G3
void Robot::process_move(Gcode *gcode, enum MOTION_MODE_T motion_mode)
{
    // we have a G0/G1/G2/G3 so extract parameters and apply offsets to get machine coordinate target
    // get XYZ and one E (which goes to the selected extruder)/A and B
    float param[5]{NAN, NAN, NAN, NAN, NAN};
    wcs_t pos= mcs2wcs(machine_position);

    // process primary axis
    for(int i= X_AXIS; i <= Z_AXIS; ++i) {
        char letter= 'X'+i;
        if( gcode->has_letter(letter) ) {
            param[i] = this->to_millimeters(gcode->get_value(letter));
        }
    }

    float offset[3]{0,0,0};
    for(char letter = 'I'; letter <= 'K'; letter++) {
        if( gcode->has_letter(letter) ) {
            offset[letter - 'I'] = this->to_millimeters(gcode->get_value(letter));
        }
    }
    // calculate target in machine coordinates (less compensation transform which needs to be done after segmentation)
    float target[n_motors];
    float arc_target_unrotated[n_motors];
    memcpy(target, machine_position, n_motors*sizeof(float));
    memcpy(arc_target_unrotated, machine_position, n_motors*sizeof(float));

    if(!next_command_is_MCS) {
        if (this->absolute_mode) {
            // fill in the missing parameters with the current position in absolute mode
            if (isnan(param[X_AXIS])) {
                param[X_AXIS] = std::get<X_AXIS>(pos);
            }
            if (isnan(param[Y_AXIS])) {
                param[Y_AXIS] = std::get<Y_AXIS>(pos);
            }
            if (isnan(param[Z_AXIS])) {
                param[Z_AXIS] = std::get<Z_AXIS>(pos);
            }
            /*
            While compensation offset is frozen for a G18/G19 plane movements, carry the frozen XY
            offset as a fixed translation. Only explicit G17 plane gets the offset added / modified. 
            This is to help with typical multiplane lead in / out styles from CAM software. 
            */
            if (this->comp_suspended) {
                if (gcode->has_letter('X')) param[X_AXIS] += this->comp_frozen_offset[X_AXIS];
                if (gcode->has_letter('Y')) param[Y_AXIS] += this->comp_frozen_offset[Y_AXIS];
            }
            // apply g92 offset and tool offset
            param[X_AXIS] = param[X_AXIS] - std::get<X_AXIS>(g92_offset) + std::get<X_AXIS>(tool_offset);
            param[Y_AXIS] = param[Y_AXIS] - std::get<Y_AXIS>(g92_offset) + std::get<Y_AXIS>(tool_offset);
            param[Z_AXIS] = param[Z_AXIS] - std::get<Z_AXIS>(g92_offset) + std::get<Z_AXIS>(tool_offset);

            // rotate the parameters
            // param[x-z] after rotation is the vector from wcs origin to target in the machine coordinate system
            rotate(&param[X_AXIS], &param[Y_AXIS], &param[Z_AXIS]);
            
            target[X_AXIS] = ROUND_NEAR_HALF(std::get<X_AXIS>(wcs_offsets[current_wcs]) + param[X_AXIS]);
            target[Y_AXIS] = ROUND_NEAR_HALF(std::get<Y_AXIS>(wcs_offsets[current_wcs]) + param[Y_AXIS]);
            target[Z_AXIS] = ROUND_NEAR_HALF(std::get<Z_AXIS>(wcs_offsets[current_wcs]) + param[Z_AXIS]);

                        
            arc_target_unrotated[X_AXIS] = target[X_AXIS] - machine_position[X_AXIS];
            arc_target_unrotated[Y_AXIS] = target[Y_AXIS] - machine_position[Y_AXIS];
            arc_target_unrotated[Z_AXIS] = target[Z_AXIS] - machine_position[Z_AXIS];            
            unrotate(&arc_target_unrotated[X_AXIS], &arc_target_unrotated[Y_AXIS], &arc_target_unrotated[Z_AXIS]);
            arc_target_unrotated[X_AXIS] = ROUND_NEAR_HALF(arc_target_unrotated[X_AXIS] + machine_position[X_AXIS]);
            arc_target_unrotated[Y_AXIS] = ROUND_NEAR_HALF(arc_target_unrotated[Y_AXIS] + machine_position[Y_AXIS]);
            arc_target_unrotated[Z_AXIS] = ROUND_NEAR_HALF(arc_target_unrotated[Z_AXIS] + machine_position[Z_AXIS]);

        } else {
            // prepare the parameters for rotation, if they are not set, set them to 0 -> no movement on that axis
            for(int i= X_AXIS; i <= Z_AXIS; ++i) {
                if (isnan(param[i])) {
                    param[i] = 0.0;
                }
            }

            arc_target_unrotated[X_AXIS] = ROUND_NEAR_HALF(param[X_AXIS] + machine_position[X_AXIS]);
            arc_target_unrotated[Y_AXIS] = ROUND_NEAR_HALF(param[Y_AXIS] + machine_position[Y_AXIS]);
            arc_target_unrotated[Z_AXIS] = ROUND_NEAR_HALF(param[Z_AXIS] + machine_position[Z_AXIS]);

            // rotate the relative vector from the current position to the target
            // param[x-z] after rotation is the vector from the current position to the target in the machine coordinate system
            rotate(&param[X_AXIS], &param[Y_AXIS], &param[Z_AXIS]);

            target[X_AXIS] = ROUND_NEAR_HALF(param[X_AXIS] + machine_position[X_AXIS]);
            target[Y_AXIS] = ROUND_NEAR_HALF(param[Y_AXIS] + machine_position[Y_AXIS]);
            target[Z_AXIS] = ROUND_NEAR_HALF(param[Z_AXIS] + machine_position[Z_AXIS]);
        }

    }else{
        // already in machine coordinates, we do not add wcs or tool offset for that
        for(int i= X_AXIS; i <= Z_AXIS; ++i) {
            if(!isnan(param[i])) target[i] = ROUND_NEAR_HALF(param[i]);
        }
    }

    float delta_e= NAN;

    #if MAX_ROBOT_ACTUATORS > 3
/*
    // process extruder parameters, for active extruder only (only one active extruder at a time)
    int selected_extruder= 0;
    if(gcode->has_letter('E')) {
        selected_extruder= get_active_extruder();
        param[E_AXIS]= gcode->get_value('E');
    }

    // do E for the selected extruder
    if(selected_extruder > 0 && !isnan(param[E_AXIS])) {
        if(this->e_absolute_mode) {
            target[selected_extruder]= param[E_AXIS];
            delta_e= target[selected_extruder] - machine_position[selected_extruder];
        }else{
            delta_e= param[E_AXIS];
            target[selected_extruder] = delta_e + machine_position[selected_extruder];
        }
    }

    // process ABC axis, this is mutually exclusive to using E for an extruder, so if E is used and A then the results are undefined
    for (int i = A_AXIS; i < n_motors; ++i) {
        char letter = 'A' + i - A_AXIS;
        if (letter != 'B' && gcode->has_letter(letter)) {
            float p = gcode->get_value(letter);
            if(this->absolute_mode) {
                target[i]= p;
            }else{
                target[i]= p + machine_position[i];
            }
        }
    }
*/
	for (int i = A_AXIS; i < n_motors; ++i) {
        char letter = 'A' + i - A_AXIS;
        if( gcode->has_letter(letter) ) {
            //param[i] = this->to_millimeters(gcode->get_value(letter));
            param[i] = gcode->get_value(letter);
        }
    }
    if(!next_command_is_MCS) {
        if (this->absolute_mode) {
            // apply wcs offsets and g92 offset and tool offset
            if(!isnan(param[A_AXIS])) {
                target[A_AXIS]= ROUND_NEAR_HALF(param[A_AXIS] + std::get<A_AXIS>(wcs_offsets[current_wcs]) - std::get<A_AXIS>(g92_offset) + std::get<A_AXIS>(tool_offset));
            }
                	                	
            if(!isnan(param[B_AXIS])) {
                target[B_AXIS]= ROUND_NEAR_HALF(param[B_AXIS] + std::get<B_AXIS>(wcs_offsets[current_wcs]) - std::get<B_AXIS>(g92_offset) + std::get<B_AXIS>(tool_offset));

            }
        } else {
            // they are deltas from the machine_position if specified
            for(int i= A_AXIS; i <= B_AXIS; ++i) {
                if(!isnan(param[i])) target[i] = ROUND_NEAR_HALF(param[i] + machine_position[i]);
            }
        }
    }else{
        // already in machine coordinates, we do not add wcs or tool offset for that
        for(int i= A_AXIS; i <= B_AXIS; ++i) {
            if(!isnan(param[i])) target[i] = ROUND_NEAR_HALF(param[i]);
        }
    }
    
    #endif

    // G0 is non-modal for feed: without F use default seek rate; F on G0 applies only to that line
    if (motion_mode == SEEK) {
        if (THEKERNEL->config->is_config_cache_loaded()) {
            this->seek_rate = THEKERNEL->config->value(default_seek_rate_checksum)->as_number(3000.0F);
        } else {
            this->seek_rate = 3000.0F;
        }
    }

    if( gcode->has_letter('F') ) {
        float f_value = this->to_millimeters( gcode->get_value('F') );
        if (f_value <= 0.0F) {
            gcode->is_error = true;
            gcode->txt_after_ok = (f_value == 0 ? "Undefined feed rate\n" : "feed rate < 0\n");
            THEKERNEL->streams->printf(f_value == 0 ? "ERROR: Undefined feed rate\n" : "ERROR: feed rate < 0\n");
            return;
        }
        if( motion_mode == SEEK )
            this->seek_rate = f_value;
        else
            this->feed_rate = f_value;
    } else if (motion_mode != SEEK && this->inverse_time_mode) {
        THEKERNEL->set_halt_reason(MANUAL);
        THEKERNEL->streams->printf("ERROR: Inverse-time feed mode requires F parameter on every G01/G02/G03 line.\n");
        THEKERNEL->call_event(ON_HALT, nullptr);
        return;
    }

    if(gcode->has_letter('S')) {
    	s_value = gcode->get_value('S');
    }

    // S is modal When specified on a G0/1/2/3 command
    if(gcode->has_letter('S')) {
    	s_value = gcode->get_value('S');
    }

    /*
	s_count = 1;
	int index = gcode->index_of_letter('S');
    if (index >= 0) {
		s_value = gcode->get_value_at_index(index);
		s_values[0] = s_value;

		index = gcode->index_of_letter(':', index + 1);
		if(index >= 0) {
			s_values[1] = gcode->get_value_at_index(index);
			s_count = 2;

			index = gcode->index_of_letter(':', index+1);
			if(index >= 0) {
				s_values[2] = gcode->get_value_at_index(index);
				s_count = 3;

				index = gcode->index_of_letter(':', index+1);
				if(index >= 0) {
					s_values[3] = gcode->get_value_at_index(index);
					s_count = 4;

					index = gcode->index_of_letter(':', index+1);
					if(index >= 0) {
						s_values[4] = gcode->get_value_at_index(index);
						s_count = 5;

						index = gcode->index_of_letter(':', index+1);
						if(index >= 0) {
							s_values[5] = gcode->get_value_at_index(index);
							s_count = 6;

							index = gcode->index_of_letter(':', index+1);
							if(index >= 0) {
								s_values[6] = gcode->get_value_at_index(index);
								s_count = 7;

								index = gcode->index_of_letter(':', index+1);
								if(index >= 0) {
									s_values[7] = gcode->get_value_at_index(index);
									s_count = 8;
								}
							}
						}
					}
				}
			}
		}
	}*/

    // fill
    arc_target_unrotated[A_AXIS] = target[A_AXIS];
    arc_target_unrotated[B_AXIS] = target[B_AXIS];

    // S is modal When specified on a G0/1/2/3 command
    // if(gcode->has_letter('S')) {
    //	s_value = gcode->get_value('S');
    //}

    bool moved= false;

    // Perform any physical actions
    switch(motion_mode) {
        case NONE: break;

        case SEEK:
            {
                // rapid moves are always in mm/min
                bool saved_itm = this->inverse_time_mode;
                this->inverse_time_mode = false;
                moved = this->append_line(gcode, target, this->seek_rate, delta_e );
                this->inverse_time_mode = saved_itm;
            }
            break;

        case LINEAR:
            moved = this->append_line(gcode, target, this->feed_rate, delta_e );
            break;

        case CW_ARC:
        case CCW_ARC:
            // Note arcs are not currently supported by extruder based machines, as 3D slicers do not use arcs (G2/G3)
            moved = this->compute_arc(gcode, offset, arc_target_unrotated, target, motion_mode);
            break;
    }

    if (THECONVEYOR->motion_abort_requested()) return;

    // needed to act as start of next arc command
    memcpy(arc_milestone, target, sizeof(arc_milestone));

    if(moved) {
        // set machine_position to the calculated target
        memcpy(machine_position, target, n_motors * sizeof(float));
    }
}

// reset the machine position for all axis. Used for homing.
// after homing we supply the cartesian coordinates that the head is at when homed,
// however for Z this is the compensated machine position (if enabled)
// So we need to apply the inverse compensation transform to the supplied coordinates to get the correct machine position
// this will make the results from M114 and ? consistent after homing.
// This works for cases where the Z endstop is fixed on the Z actuator and is the same regardless of where XY are.
void Robot::reset_axis_position(float x, float y, float z)
{
    // set both the same initially
    compensated_machine_position[X_AXIS]= machine_position[X_AXIS] = x;
    compensated_machine_position[Y_AXIS]= machine_position[Y_AXIS] = y;
    compensated_machine_position[Z_AXIS]= machine_position[Z_AXIS] = z;

    if(compensationTransform) {
        // apply inverse transform to get machine_position
        compensationTransform(machine_position, true, false);
    }

    memcpy(arc_milestone, machine_position, sizeof(arc_milestone));

    // now set the actuator positions based on the supplied compensated position
    ActuatorCoordinates actuator_pos;
    arm_solution->cartesian_to_actuator(this->compensated_machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++)
        actuators[i]->change_last_milestone(actuator_pos[i]);
}

// Reset the position for an axis (used in homing, and to reset extruder after suspend)
void Robot::reset_axis_position(float position, int axis)
{
    compensated_machine_position[axis] = position;
    if(axis <= Z_AXIS) {
        reset_axis_position(compensated_machine_position[X_AXIS], compensated_machine_position[Y_AXIS], compensated_machine_position[Z_AXIS]);

#if MAX_ROBOT_ACTUATORS > 3
    }else if(axis < n_motors) {
        // ABC and/or extruders need to be set as there is no arm solution for them
        machine_position[axis]= compensated_machine_position[axis]= position;
        actuators[axis]->change_last_milestone(machine_position[axis]);
#endif
    }
}

// similar to reset_axis_position but directly sets the actuator positions in actuators units (eg mm for cartesian, degrees for rotary delta)
// then sets the axis positions to match. currently only called from Endstops.cpp and RotaryDeltaCalibration.cpp
void Robot::reset_actuator_position(const ActuatorCoordinates &ac)
{
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        if(!isnan(ac[i])) actuators[i]->change_last_milestone(ac[i]);
    }

    // now correct axis positions then recorrect actuator to account for rounding
    reset_position_from_current_actuator_position();
}

// Use FK to find out where actuator is and reset to match
// TODO maybe we should only reset axis that are being homed unless this is due to a ON_HALT
void Robot::reset_position_from_current_actuator_position()
{
    ActuatorCoordinates actuator_pos;
    for (size_t i = X_AXIS; i < n_motors; i++) {
        // NOTE actuator::current_position is curently NOT the same as actuator::machine_position after an abrupt abort
        actuator_pos[i] = actuators[i]->get_current_position();
//		if (fabsf(actuator_pos[i] - machine_position[i]) > 0.01F)  {
//			THEKERNEL->streams->printf("Reset %c position from %1.3f to %1.3f\n", 'X' + i, machine_position[i], actuator_pos[i]);
//		}

    }

    // discover machine position from where actuators actually are
    arm_solution->actuator_to_cartesian(actuator_pos, compensated_machine_position);
    memcpy(machine_position, compensated_machine_position, sizeof machine_position);
//    THEKERNEL->streams->printf("[%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f]\n",
//    		actuator_pos[0], actuator_pos[1], actuator_pos[2], machine_position[0], machine_position[1], machine_position[2], compensated_machine_position[0], compensated_machine_position[1], compensated_machine_position[2]);


    // compensated_machine_position includes the compensation transform so we need to get the inverse to get actual machine_position
    if(compensationTransform) compensationTransform(machine_position, true, false); // get inverse compensation transform

    // Arcs must start at the actual position after a jog or interrupted move.
    memcpy(arc_milestone, machine_position, sizeof(arc_milestone));

    // now reset actuator::machine_position, NOTE this may lose a little precision as FK is not always entirely accurate.
    // NOTE This is required to sync the machine position with the actuator position, we do a somewhat redundant cartesian_to_actuator() call
    // to get everything in perfect sync.
    arm_solution->cartesian_to_actuator(compensated_machine_position, actuator_pos);
    for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
        actuators[i]->change_last_milestone(actuator_pos[i]);
    }


//    THEKERNEL->streams->printf("[%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f][%1.3f,%1.3f,%1.3f]\n",
//    		actuator_pos[0], actuator_pos[1], actuator_pos[2], machine_position[0], machine_position[1], machine_position[2], compensated_machine_position[0], compensated_machine_position[1], compensated_machine_position[2]);

    // Handle extruders and/or ABC axis
    #if MAX_ROBOT_ACTUATORS > 3
    for (int i = A_AXIS; i < n_motors; i++) {
        // ABC and/or extruders just need to set machine_position and compensated_machine_position
        float ap= actuator_pos[i];
        if(actuators[i]->is_extruder() && get_e_scale_fnc) ap /= get_e_scale_fnc(); // inverse E scale if there is one and this is an extruder
        machine_position[i]= compensated_machine_position[i]= ap;
        actuators[i]->change_last_milestone(actuator_pos[i]); // this updates the last_milestone in the actuator
    }
    #endif
}

// this needs to be done if compensation is turned off for continuous jog
void Robot::reset_compensated_machine_position()
{
    if(compensationTransform) {
        compensationTransform = nullptr;
        // we want to leave it where we have set Z, not where it ended up AFTER compensation so
        // this should correct the Z position to the machine_position
        is_g123 = false; // we don't want the laser to fire
        if(!append_milestone(machine_position, this->seek_rate, 0)) {
            reset_axis_position(machine_position[X_AXIS], machine_position[Y_AXIS], machine_position[Z_AXIS]);
        }
    }
}

// Convert target (in machine coordinates) to machine_position, then convert to actuator position and append this to the planner
// target is in machine coordinates without the compensation transform, however we save a compensated_machine_position that includes
// all transforms and is what we actually convert to actuator positions
bool Robot::append_milestone(const float target[], float feed_rate, unsigned int line)
{
    if (THECONVEYOR->motion_abort_requested()) return false;

    float deltas[n_motors];
    float transformed_target[n_motors]; // adjust target for bed compensation
    float unit_vec[N_PRIMARY_AXIS];

    // unity transform by default
    memcpy(transformed_target, target, n_motors*sizeof(float));

    // check function pointer and call if set to transform the target to compensate for bed
    if(compensationTransform) {
        // some compensation strategies can transform XYZ, some just change Z
        compensationTransform(transformed_target, false, false);
    }

    bool move= false;
    float sos= 0; // sum of squares for just primary axis (XYZ usually)

    // find distance moved by each axis, use transformed target from the current compensated machine position
    for (size_t i = 0; i < n_motors; i++) {
        deltas[i] = transformed_target[i] - compensated_machine_position[i];
        if(fabsf(deltas[i]) < 0.00001F) continue;
        // at least one non zero delta
        move = true;
        if(i < N_PRIMARY_AXIS) {
            sos += powf(deltas[i], 2);
        }
    }

    // check soft endstops only for homed axis that are enabled
    if(soft_endstop_enabled && !THEKERNEL->is_zprobing()) {
        const bool rotary_installed = THEKERNEL->axis_is_on[A_AXIS];
        float effective_y_min = soft_endstop_min[Y_AXIS];
        if (rotary_installed && !isnan(rotary_clearance_y_min) &&
            (isnan(effective_y_min) || rotary_clearance_y_min > effective_y_min)) {
            effective_y_min = rotary_clearance_y_min;
        }
        for (int i = 0; i <= Z_AXIS; ++i) {
            if(!is_homed(i)) continue;
            const float minimum = i == Y_AXIS ? effective_y_min : soft_endstop_min[i];
            if( 
                ( (!isnan(minimum) && transformed_target[i] < minimum) && deltas[i] < 0 )
                || 
                ( (!isnan(soft_endstop_max[i]) && transformed_target[i] > soft_endstop_max[i]) && deltas[i] > 0 )
            ) {
                if(soft_endstop_halt && !THECONVEYOR->is_continuous_mode()) {
                    THEKERNEL->streams->printf("ERROR: Soft Endstop %c was exceeded - reset or $X or M999 required\n", i+'X');
                    THEKERNEL->set_halt_reason(SOFT_LIMIT);
                    THEKERNEL->call_event(ON_HALT, nullptr);
                    return false;

                //} else if(soft_endstop_truncate) {
                    // TODO VERY hard to do need to go back and change the target, and calculate intercept with the edge
                    // and store all preceding vectors that have on eor more points ourtside of bounds so we can create a propper clip against the boundaries

                } else if (!THECONVEYOR->is_continuous_mode()) {
                    // ignore it
                    THEKERNEL->streams->printf("Soft Endstop %c was exceeded - entire move ignored\n", i+'X');
                    return false;
                }
            }
        }
    }

    // nothing moved
    if(!move) return false;

    // see if this is a primary axis move or not
    bool auxilliary_move= true;
    for (int i = 0; i < N_PRIMARY_AXIS; ++i) {
        if(fabsf(deltas[i]) >= 0.00001F) {
            auxilliary_move= false;
            break;
        }
    }

    // total movement, use XYZ if a primary axis otherwise we calculate distance for E after scaling to mm
    float distance= auxilliary_move ? 0 : sqrtf(sos);

    // it is unlikely but we need to protect against divide by zero, so ignore insanely small moves here
    // as the last milestone won't be updated we do not actually lose any moves as they will be accounted for in the next move
    if (!auxilliary_move && distance < 0.00001F) return false;

    // find actuator position given the machine position, use actual adjusted target
    ActuatorCoordinates actuator_pos;
    if(!disable_arm_solution) {
        arm_solution->cartesian_to_actuator( transformed_target, actuator_pos );
        // some arm solutions can indicate a halt if the calcs go bad
    }else{
        // basically the same as cartesian, would be used for special homing situations like for scara
        for (size_t i = X_AXIS; i <= Z_AXIS; i++) {
            actuator_pos[i] = transformed_target[i];
        }
    }

#if MAX_ROBOT_ACTUATORS > 3
    sos = 0;
    // for the extruders just copy the position, and possibly scale it from mm³ to mm
    for (size_t i = A_AXIS; i < n_motors; i++) {
        actuator_pos[i]= transformed_target[i];
        if(actuators[i]->is_extruder() && get_e_scale_fnc) {
            // NOTE this relies on the fact only one extruder is active at a time
            // scale for volumetric or flow rate
            // TODO is this correct? scaling the absolute target? what if the scale changes?
            // for volumetric it basically converts mm³ to mm, but what about flow rate?
            actuator_pos[i] *= get_e_scale_fnc();
        }
        if (auxilliary_move) {
            // for E only moves we need to use the scaled E to calculate the distance
            sos += powf(actuator_pos[i] - actuators[i]->get_last_milestone(), 2);
        }
    }
    if (auxilliary_move) {
        distance = sqrtf(sos); // distance in mm of the e move, or degrees for A/B-only moves
        if (distance < 0.00001F) return false;
        // Skip negligible A-axis-only moves (e.g. G0 A0 when A is already 0) to avoid feed rate
        // overflow: planner expects distance in mm but A-only distance is in degrees.
        if (fabsf(deltas[A_AXIS]) >= 0.00001F && distance < 0.001F) return false;
    }
    #endif

    if (this->inverse_time_mode) {
        // in G93/inverse time mode, the feed rate is given as 1/min,
        // by multiplying it with the distance we get mm/min, the same as in G94
        feed_rate *= distance;
    }

    float rate_mm_s = feed_rate / seconds_per_minute;

    if (!auxilliary_move) {
         for (size_t i = X_AXIS; i < N_PRIMARY_AXIS; i++) {
            // find distance unit vector for primary axis only
            unit_vec[i] = deltas[i] / distance;

            // Do not move faster than the configured cartesian limits for XYZ
            if ( i <= Z_AXIS && max_speeds[i] > 0 ) {
                float axis_speed = fabsf(unit_vec[i] * rate_mm_s);

                if (axis_speed > max_speeds[i]) {
                    //float last_rate_mm_s = rate_mm_s;
                    rate_mm_s *= ( max_speeds[i] / axis_speed );
                    // THEKERNEL->streams->printf("Reduce Speed of %d from %1.2f to %1.2f\n", i, last_rate_mm_s, rate_mm_s);
                }
            }
        }

        if(this->max_speed > 0 && rate_mm_s > this->max_speed) {
            // float last_rate_mm_s = rate_mm_s;
            rate_mm_s = this->max_speed;
            // THEKERNEL->streams->printf("Reduce Total Speed from %1.2f to %1.2f\n", last_rate_mm_s, rate_mm_s);
        }
    }

    DEBUG_PRINTF("distance: %f, rate_mm_s: %f, aux_move: %d\n", distance, rate_mm_s, auxilliary_move);

    // use default acceleration to start with
    float acceleration = default_acceleration;

    float isecs = distance / rate_mm_s;

	// check per-actuator speed limits
	for (size_t actuator = 0; actuator < n_motors; actuator++) {

		float d = fabsf(actuator_pos[actuator] - actuators[actuator]->get_last_milestone());
		if (d < 0.00001F || !actuators[actuator]->is_selected()) continue; // no realistic movement for this actuator

		float actuator_rate = d / isecs;

        // FIX: Only check compensation for G1/G2/G3, ignore for G0
		if (actuator == A_AXIS && this->is_g123) {
		    // THEKERNEL->streams->printf("d: %f, rate: %f, distance: %f, aux_move: %d, acc: %f, isecs: %f, line: %d\n", d, actuator_rate, distance, auxilliary_move, acceleration, isecs, line);
		    float a_perimeter = PI * 2;
			// A Axis moved, calculate real A Axis speed based on Y and Z wcs
	        wcs_t curr_mpos = wcs_t(target[X_AXIS], target[Y_AXIS], target[Z_AXIS], 0, 0);
	        wcs_t curr_wpos = this->mcs2wcs(curr_mpos);
			float abs_y_wcs = fabsf(std::get<Y_AXIS>(curr_wpos));
			float abs_z_wcs = fabsf(std::get<Z_AXIS>(curr_wpos));
			float rotation_radius = (abs_y_wcs > 0.00001 || abs_z_wcs > 0.00001) ? sqrtf(powf(abs_y_wcs, 2) + powf(abs_z_wcs, 2)) : 0;
            
            // FIX: Changed 1.0 to 0.1 to allow small radius compensation
			if (rotation_radius > 0.1) {
				a_perimeter = PI * 2 * rotation_radius;
		    }
			if (auxilliary_move) {
				// A axis move only, speed up if necessary, but only in mm/min G94 mode
				float mm_per_sec = a_perimeter * (rate_mm_s / 360);
				if (!this->inverse_time_mode && mm_per_sec < rate_mm_s) {
					// speed up
					rate_mm_s *= (rate_mm_s / mm_per_sec);
				}
				if (rate_mm_s > actuators[actuator]->get_max_rate()) {
					rate_mm_s = actuators[actuator]->get_max_rate();
				}
				float ma = actuators[actuator]->get_acceleration(); // in mm / sec² or degree / sec² for A axis
				if (!isnan(ma)) acceleration = ma;
				// THEKERNEL->streams->printf("only A: %1.4f, %1.4f, %1.4f, %1.4f\r\n", abs_y_wcs, abs_z_wcs, rate_mm_s, a_perimeter);
				continue;
			} else {
				// A axis move along with other axis
                // Fix: Speed UP or DOWN to match surface speed
				float mm_per_sec = actuator_rate * a_perimeter / 360;
                
                // Allow compensation in BOTH directions if the difference is significant
				if (!this->inverse_time_mode && fabsf(mm_per_sec - rate_mm_s) > 0.001 && mm_per_sec > 0.00001) {
                    // Calculate ratio to match target surface speed
                    float ratio = rate_mm_s / mm_per_sec;
                    
					actuator_rate *= ratio;
					rate_mm_s *= ratio;
					isecs = d / rate_mm_s;
					// THEKERNEL->streams->printf("Adjusting Speed to : %1.4f, %1.4f, %1.4f\n", isecs, rate_mm_s, actuator_rate);
				}
				// if (rate_mm_s < 1)  rate_mm_s = 1;
				// THEKERNEL->streams->printf("Not only A: %1.4f, %1.4f, %1.4f, %1.4f, %1.4f\r\n", abs_y_wcs, abs_z_wcs, actuator_rate, rate_mm_s, a_perimeter);
			}
		}

		if (actuator_rate > actuators[actuator]->get_max_rate()) {
			rate_mm_s *= (actuators[actuator]->get_max_rate() / actuator_rate);
			isecs =  distance / rate_mm_s;
			if (actuator == A_AXIS && !auxilliary_move) {
				isecs = d / rate_mm_s;
			}
			DEBUG_PRINTF("new rate: %f - %d\n", rate_mm_s, actuator);
            // THEKERNEL->streams->printf("Reduce actuator Speed %d, from %1.2f to %1.2f\n", actuator, actuator_rate, rate_mm_s);
		}

		DEBUG_PRINTF("act: %d, d: %f, distance: %f, actrate: %f, rate: %f, secs: %f, acc: %f\n", actuator, d, distance, actuator_rate, rate_mm_s, 1/isecs, acceleration);

		// adjust acceleration to lowest found, for all actuators as this also corrects
		// the math for a tiny X move and large A move
		float ma = actuators[actuator]->get_acceleration(); // in mm / sec² or degree / sec² for A axis
		if (!isnan(ma)) {  // if axis does not have acceleration set then it uses the default_acceleration
			float ca = (d / distance) * acceleration;
			if (ca > ma) {
				if (actuator == A_AXIS) {
					acceleration *= (ma * 3 / ca);
				} else {
					acceleration *= (ma / ca);
				}
				DEBUG_PRINTF("new acceleration: %f\n", acceleration);
				// THEKERNEL->streams->printf("Reduce acceleration from %1.2f to %1.2f, %f\n", ca, acceleration, rate_mm_s);
			}
		}
	}

    // if we are in feed hold wait here until it is released, this means that even segmented lines will pause
    while(THEKERNEL->get_feed_hold()) {
        THEKERNEL->call_event(ON_IDLE, this);
        // if we also got a HALT then break out of this
        if(THEKERNEL->is_halted() || THECONVEYOR->motion_abort_requested()) return false;
    }

    // Append the block to the planner
    // NOTE that distance here should be either the distance travelled by the XYZ axis, or the E mm travel if a solo E move
    // NOTE this call will bock until there is room in the block queue, on_idle will continue to be called
    if(THEKERNEL->planner->append_block( actuator_pos, n_motors, rate_mm_s, distance, auxilliary_move ? nullptr : unit_vec, acceleration, s_value, is_g123, line)) {
// 2024
//    if(THEKERNEL->planner->append_block( actuator_pos, n_motors, rate_mm_s, distance, auxilliary_move ? nullptr : unit_vec, acceleration, s_values, s_count, is_g123, line)) {
        // this is the new compensated machine position
        memcpy(this->compensated_machine_position, transformed_target, n_motors * sizeof(float));
        return true;
    }

    // no actual move, should never happen
    return false;
}

// Used to plan a single move used by things like endstops when homing, zprobe, extruder firmware retracts etc.
bool Robot::delta_move(const float *delta, float rate_mm_s, uint8_t naxis)
{
    if(THEKERNEL->is_halted() || THECONVEYOR->motion_abort_requested()) return false;

    // catch negative or zero feed rates
    if(rate_mm_s <= 0.0F) {
        return false;
    }

    // get the absolute target position, default is current machine_position
    float target[n_motors];
    memcpy(target, machine_position, n_motors*sizeof(float));

    // add in the deltas to get new target
    for (int i= 0; i < naxis; i++) {
        target[i] += delta[i];
    }

    is_g123= false; // we don't want the laser to fire

    bool saved_itm = this->inverse_time_mode;
    this->inverse_time_mode = false; // force G94 since delta feedrates are always in mm/sec
    // submit for planning and if moved update machine_position
    bool moved = append_milestone(target, rate_mm_s * seconds_per_minute, 0);
    if(moved) {
        memcpy(machine_position, target, n_motors*sizeof(float));
        memcpy(arc_milestone, target, sizeof(arc_milestone));
    }
    this->inverse_time_mode = saved_itm; // restore G93/G94

    return moved;
}

// Append a move to the queue ( cutting it into segments if needed )
bool Robot::append_line(Gcode *gcode, const float target[], float feed_rate, float delta_e)
{
    // catch negative or zero feed rates and return the same error as GRBL does
    if(feed_rate <= 0.0F) {
        gcode->is_error= true;
        gcode->txt_after_ok= (feed_rate == 0 ? "Undefined feed rate\n" : "feed rate < 0\n");
        THEKERNEL->streams->printf(feed_rate == 0 ? "ERROR: Undefined feed rate\n" : "ERROR: feed rate < 0\n");
        return false;
    }

    // Find out the distance for this move in XYZ in MCS
    float millimeters_of_travel = sqrtf(powf( target[X_AXIS] - machine_position[X_AXIS], 2 ) +  powf( target[Y_AXIS] - machine_position[Y_AXIS], 2 ) +  powf( target[Z_AXIS] - machine_position[Z_AXIS], 2 ));

    if(millimeters_of_travel < 0.00001F) {
        // we have no movement in XYZ, probably E only extrude or retract
        return this->append_milestone(target, feed_rate, gcode->line);
    }

    /*
        For extruders, we need to do some extra work to limit the volumetric rate if specified...
        If using volumetric limts we need to be using volumetric extrusion for this to work as Ennn needs to be in mm³ not mm
        We ask Extruder to do all the work but we need to pass in the relevant data.
        NOTE we need to do this before we segment the line (for deltas)
    */
    /*
    if(!isnan(delta_e) && gcode->has_g && gcode->g == 1) {
        float data[2]= {delta_e, rate_mm_s / millimeters_of_travel};
        if(PublicData::set_value(extruder_checksum, target_checksum, data)) {
            rate_mm_s *= data[1]; // adjust the feedrate
        }
    }*/

    // We cut the line into smaller segments. This is only needed on a cartesian robot for zgrid, but always necessary for robots with rotational axes like Deltas.
    // In delta robots either mm_per_line_segment can be used OR delta_segments_per_second
    // The latter is more efficient and avoids splitting fast long lines into very small segments, like initial z move to 0, it is what Johanns Marlin delta port does
    uint16_t segments;

    if(this->disable_segmentation || (!segment_z_moves && !gcode->has_letter('X') && !gcode->has_letter('Y'))) {
        segments= 1;

    } else if(this->delta_segments_per_second > 1.0F) {
        // enabled if set to something > 1, it is set to 0.0 by default
        // segment based on current speed and requested segments per second
        // the faster the travel speed the fewer segments needed
        // NOTE rate is mm/sec and we take into account any speed override
        float seconds = seconds_per_minute / feed_rate;
        if (!this->inverse_time_mode) {
            // in G94 mode, the feed rate is per mm
            seconds *= millimeters_of_travel;
        }
        segments = max(1.0F, ceilf(this->delta_segments_per_second * seconds));
        // TODO if we are only moving in Z on a delta we don't really need to segment at all

    } else {
        if(this->mm_per_line_segment == 0.0F) {
            segments = 1; // don't split it up
        } else {
            segments = ceilf( millimeters_of_travel / this->mm_per_line_segment);
        }
    }

    if (this->inverse_time_mode) {
        // in inverse-time G93 mode, we need to divide the total time between segments
        // the feed_rate is an inverse of time, so we multiply to divide
        feed_rate *= segments;
    }

    bool moved= false;
    if (segments > 1) {
        // A vector to keep track of the endpoint of each segment
        float segment_delta[n_motors];
        float segment_end[n_motors];
        memcpy(segment_end, machine_position, n_motors*sizeof(float));

        // How far do we move each segment?
        for (int i = 0; i < n_motors; i++)
            segment_delta[i] = (target[i] - machine_position[i]) / segments;

        // segment 0 is already done - it's the end point of the previous move so we start at segment 1
        // We always add another point after this loop so we stop at segments-1, ie i < segments
        for (int i = 1; i < segments; i++) {
            if(THEKERNEL->is_halted() || THECONVEYOR->motion_abort_requested()) return false;
            for (int j = 0; j < n_motors; j++)
                segment_end[j] += segment_delta[j];

            // Append the end of this segment to the queue
            // this can block waiting for free block queue or if in feed hold
            bool b= this->append_milestone(segment_end, feed_rate, gcode->line);
            moved= moved || b;
        }
    }

    // Append the end of this full move to the queue
    if(this->append_milestone(target, feed_rate, gcode->line)) moved= true;

    this->next_command_is_MCS = false; // always reset this

    return moved;
}


// Append an arc to the queue ( cutting it into segments as needed )
// TODO does not support any E parameters so cannot be used for 3D printing.
bool Robot::append_arc(Gcode * gcode, const float target[], const float rotated_target[], const float offset[], float radius, bool is_clockwise )
{
    // catch negative or zero feed rates and return the same error as GRBL does
    if(this->feed_rate <= 0.0F) {
        gcode->is_error= true;
        gcode->txt_after_ok= (this->feed_rate == 0 ? "Undefined feed rate" : "feed rate < 0");
        THEKERNEL->streams->printf(this->feed_rate == 0 ? "ERROR: Undefined feed rate\n" : "ERROR: feed rate < 0\n");
        return false;
    }
    float offset_rotated[3]{0, 0, 0};
    memcpy(offset_rotated, offset, 3*sizeof(float));
    rotate(&offset_rotated[0], &offset_rotated[1], &offset_rotated[2]);
    float arc_center[3]{0, 0, 0};
    float arc_start_vector[3]{0, 0, 0};
    float linear_vector[3]{0, 0, 0};
    float arc_target_vector[3]{0, 0, 0};

    // Scary math.
    // We need to use arc_milestone here to get accurate arcs as previous machine_position may have been skipped due to small movements
    // Center of the arc
    arc_center[this->plane_axis_0] = this->arc_milestone[this->plane_axis_0] + offset_rotated[this->plane_axis_0]; 
    arc_center[this->plane_axis_1] = this->arc_milestone[this->plane_axis_1] + offset_rotated[this->plane_axis_1];
    arc_center[this->plane_axis_2] = this->arc_milestone[this->plane_axis_2] + offset_rotated[this->plane_axis_2];
    // Linear vector from start to target
    linear_vector[this->plane_axis_2] = target[this->plane_axis_2] - this->arc_milestone[this->plane_axis_2];
    // Rotate the linear vector here already
    rotate(&linear_vector[0], &linear_vector[1], &linear_vector[2]);
    // Radius vector from center to start position
    arc_start_vector[this->plane_axis_0] = -offset[this->plane_axis_0]; 
    arc_start_vector[this->plane_axis_1] = -offset[this->plane_axis_1];
    // Radius vector from center to target position
    arc_target_vector[this->plane_axis_0] = target[this->plane_axis_0] - this->arc_milestone[this->plane_axis_0] - offset[this->plane_axis_0]; 
    arc_target_vector[this->plane_axis_1] = target[this->plane_axis_1] - this->arc_milestone[this->plane_axis_1] - offset[this->plane_axis_1];

    float angular_travel = 0;
    //check for condition where atan2 formula will fail due to everything canceling out exactly
    if((this->arc_milestone[this->plane_axis_0]==target[this->plane_axis_0]) && (this->arc_milestone[this->plane_axis_1]==target[this->plane_axis_1])) {
        if (is_clockwise) { // set angular_travel to -2pi for a clockwise full circle
           angular_travel = (-2 * PI);
        } else { // set angular_travel to 2pi for a counterclockwise full circle
           angular_travel = (2 * PI);
        }
    } else {
        // Patch from GRBL Firmware - Christoph Baumann 04072015
        // CCW angle between position and target from circle center. Only one atan2() trig computation required.
        // Only run if not a full circle or angular travel will incorrectly result in 0.0f
        angular_travel = atan2f(arc_start_vector[this->plane_axis_0] * arc_target_vector[this->plane_axis_1] - arc_start_vector[this->plane_axis_1] * arc_target_vector[this->plane_axis_0], arc_start_vector[this->plane_axis_0] * arc_target_vector[this->plane_axis_0] + arc_start_vector[this->plane_axis_1] * arc_target_vector[this->plane_axis_1]);
        
        if (plane_axis_2 == Y_AXIS) { is_clockwise = !is_clockwise; }  //Math for XZ plane is reverse of other 2 planes
        if (is_clockwise) { // adjust angular_travel to be in the range of -2pi to 0 for clockwise arcs
           if (angular_travel > 0) { angular_travel -= (2 * PI); }
        } else {  // adjust angular_travel to be in the range of 0 to 2pi for counterclockwise arcs
           if (angular_travel < 0) { angular_travel += (2 * PI); }
        }
    }
    // Find the distance for this gcode
    float millimeters_of_travel = hypotf(angular_travel * radius, fabsf(linear_vector[this->plane_axis_2]));

    // We don't care about non-XYZ moves ( for example the extruder produces some of those )
    if( millimeters_of_travel < 0.000001F ) {
        return false;
    }

    // limit segments by maximum arc error
    float arc_segment = this->mm_per_arc_segment;
    if ((this->mm_max_arc_error > 0) && (2 * radius > this->mm_max_arc_error)) {
        float min_err_segment = 2 * sqrtf((this->mm_max_arc_error * (2 * radius - this->mm_max_arc_error)));
        if (this->mm_per_arc_segment < min_err_segment) {
            arc_segment = min_err_segment;
        }
    }

    // catch fall through on above
    if(arc_segment < 0.0001F) {
        arc_segment= 0.5F; /// the old default, so we avoid the divide by zero
    }

    // Figure out how many segments for this gcode
    // TODO for deltas we need to make sure we are at least as many segments as requested, also if mm_per_line_segment is set we need to use the
    uint16_t segments = floorf(millimeters_of_travel / arc_segment);
    bool moved= false;

    // Note: for arcs, we handle the G93 transform here rather than in append_milestone
    // because we divide time by segment count, not by linear distance.
    // The rate_mm_s passed to append_milestone is already in mm/min.
    float rate_mm_s = this->feed_rate;
    if (this->inverse_time_mode) {
        // in inverse-time/G93 mode, we need to divide the total time between segments
        // the rate_mm_s is an inverse of time, so we multiply to divide
        rate_mm_s *= segments;
    }

    if(segments > 1) {
        float theta_per_segment = angular_travel / segments;
        linear_vector[this->plane_axis_0] = linear_vector[this->plane_axis_0] / segments;
        linear_vector[this->plane_axis_1] = linear_vector[this->plane_axis_1] / segments;
        linear_vector[this->plane_axis_2] = linear_vector[this->plane_axis_2] / segments;

        /* Vector rotation by transformation matrix: r is the original vector, r_T is the rotated vector,
        and phi is the angle of rotation. Based on the solution approach by Jens Geisler.
        r_T = [cos(phi) -sin(phi);
        sin(phi) cos(phi] * r ;
        For arc generation, the center of the circle is the axis of rotation and the radius vector is
        defined from the circle center to the initial position. Each line segment is formed by successive
        vector rotations. This requires only two cos() and sin() computations to form the rotation
        matrix for the duration of the entire arc. Error may accumulate from numerical round-off, since
        all float numbers are single precision on the Arduino. (True float precision will not have
        round off issues for CNC applications.) Single precision error can accumulate to be greater than
        tool precision in some cases. Therefore, arc path correction is implemented.

        Small angle approximation may be used to reduce computation overhead further. This approximation
        holds for everything, but very small circles and large mm_per_arc_segment values. In other words,
        theta_per_segment would need to be greater than 0.1 rad and N_ARC_CORRECTION would need to be large
        to cause an appreciable drift error. N_ARC_CORRECTION~=25 is more than small enough to correct for
        numerical drift error. N_ARC_CORRECTION may be on the order a hundred(s) before error becomes an
        issue for CNC machines with the single precision Arduino calculations.
        This approximation also allows mc_arc to immediately insert a line segment into the planner
        without the initial overhead of computing cos() or sin(). By the time the arc needs to be applied
        a correction, the planner should have caught up to the lag caused by the initial mc_arc overhead.
        This is important when there are successive arc motions.
        */
        // Vector rotation matrix values
        float cos_T = 1 - 0.5F * theta_per_segment * theta_per_segment; // Small angle approximation
        float sin_T = theta_per_segment;

        // TODO we need to handle the ABC axis here by segmenting them
        float arc_target[n_motors];
        float sin_Ti;
        float cos_Ti;
        float r_axisi;
        uint16_t i;
        int8_t count = 0;

        // init array for all axis
        memcpy(arc_target, machine_position, n_motors*sizeof(float));

        // Initialize the linear axis
        arc_target[this->plane_axis_2] = this->machine_position[this->plane_axis_2];

        for (i = 1; i < segments; i++) { // Increment (segments-1)
            if(THEKERNEL->is_halted() || THECONVEYOR->motion_abort_requested()) return false;

            if (count < this->arc_correction ) {
                // Apply vector rotation matrix
                r_axisi = arc_start_vector[this->plane_axis_0] * sin_T + arc_start_vector[this->plane_axis_1] * cos_T;
                arc_start_vector[this->plane_axis_0] = arc_start_vector[this->plane_axis_0] * cos_T - arc_start_vector[this->plane_axis_1] * sin_T;
                arc_start_vector[this->plane_axis_1] = r_axisi;
                count++;
            } else {
                // Arc correction to radius vector. Computed only every N_ARC_CORRECTION increments.
                // Compute exact location by applying transformation matrix from initial radius vector(=-offset).
                cos_Ti = cosf(i * theta_per_segment);
                sin_Ti = sinf(i * theta_per_segment);
                arc_start_vector[this->plane_axis_0] = -offset[this->plane_axis_0] * cos_Ti + offset[this->plane_axis_1] * sin_Ti;
                arc_start_vector[this->plane_axis_1] = -offset[this->plane_axis_0] * sin_Ti - offset[this->plane_axis_1] * cos_Ti;
                count = 0;
            }
            
            memcpy(arc_target_vector, arc_start_vector, 3*sizeof(float));
            rotate(&arc_target_vector[0], &arc_target_vector[1], &arc_target_vector[2]);
            arc_target[this->plane_axis_0] = arc_center[this->plane_axis_0] + arc_target_vector[this->plane_axis_0] + i * linear_vector[this->plane_axis_0];
            arc_target[this->plane_axis_1] = arc_center[this->plane_axis_1] + arc_target_vector[this->plane_axis_1] + i * linear_vector[this->plane_axis_1];
            arc_target[this->plane_axis_2] = arc_center[this->plane_axis_2] + arc_target_vector[this->plane_axis_2] + i * linear_vector[this->plane_axis_2];

            for (int j = A_AXIS; j < n_motors; j++) {
                arc_target[j] = machine_position[j] + i * (target[j] - machine_position[j]) / segments;
            }

            // Append this segment to the queue
            bool b= this->append_milestone(arc_target, rate_mm_s, gcode->line);
            moved= moved || b;
        }
    }

    // Ensure last segment arrives at target location.
    if(this->append_milestone(rotated_target, rate_mm_s, gcode->line)) moved= true;

    return moved;
}

// Do the math for an arc and add it to the queue
bool Robot::compute_arc(Gcode * gcode, const float offset[], const float target[], const float rotated_target[], enum MOTION_MODE_T motion_mode)
{

    // Find the radius
    float radius = hypotf(offset[this->plane_axis_0], offset[this->plane_axis_1]);

    // Set clockwise/counter-clockwise sign for mc_arc computations
    bool is_clockwise = false;
    if( motion_mode == CW_ARC ) {
        is_clockwise = true;
    }

    // Append arc
    return this->append_arc(gcode, target, rotated_target, offset, radius, is_clockwise );
}


float Robot::theta(float x, float y)
{
    float t = atanf(x / fabs(y));
    if (y > 0) {
        return(t);
    } else {
        if (t > 0) {
            return(PI - t);
        } else {
            return(-PI - t);
        }
    }
}

void Robot::select_plane(uint8_t axis_0, uint8_t axis_1, uint8_t axis_2)
{
    this->plane_axis_0 = axis_0;
    this->plane_axis_1 = axis_1;
    this->plane_axis_2 = axis_2;
}

void Robot::clearToolOffset()
{
    this->tool_offset= wcs_t(0,0,0,0,0);

    THEKERNEL->eeprom_data->TLO = 0;

}

bool Robot::is_compensation_active() const
{
    return compensation_preprocessor->is_active();
}

CompensationType Robot::get_compensation_type() const
{
    return compensation_preprocessor->get_comp_type();
}

float Robot::get_compensation_radius() const
{
    return compensation_preprocessor->get_comp_radius();
}

void Robot::loadToolOffset(const float offset[N_PRIMARY_AXIS]) {
	this->tool_offset = wcs_t(offset[0], offset[1], offset[2], 0, 0);
    // update laser offset
    setLaserOffset();
}

void Robot::saveToolOffset(const float offset[N_PRIMARY_AXIS], const float cur_tool_mz) {
	this->loadToolOffset(offset);
    // save data to eeprom
    THEKERNEL->eeprom_data->TLO = offset[2];
    THEKERNEL->eeprom_data->TOOLMZ = cur_tool_mz;
    THEKERNEL->write_eeprom_data();
}

void Robot::setLaserOffset()
{
	if (THEKERNEL->get_laser_mode()) {
		g92_offset = wcs_t(laser_module_offset_x, laser_module_offset_y, laser_module_offset_z, 0, 0);
		THEKERNEL->streams->printf("Laser offset set to: %1.3f, %1.3f, %1.3f\n", laser_module_offset_x, laser_module_offset_y, laser_module_offset_z);
		// g92_offset = wcs_t(laser_module_offset_x, laser_module_offset_y, laser_module_offset_z + std::get<Z_AXIS>(tool_offset));
	}
}

void Robot::clearLaserOffset() {
	this->g92_offset = wcs_t(0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
}


float Robot::get_feed_rate() const
{
    return THEKERNEL->gcode_dispatch->get_modal_command() == 0 ? seek_rate : feed_rate;
}

bool Robot::is_homed(uint8_t i) const
{
    if(i >= 3) return false; // safety

    // if we are homing we ignore soft endstops so return false
    bool homing;
    bool ok = PublicData::get_value(endstops_checksum, get_homing_status_checksum, 0, &homing);
    if(!ok || homing) return false;

    // check individual axis homing status
    bool homed[3];
    ok = PublicData::get_value(endstops_checksum, get_homed_status_checksum, 0, homed);
    if(!ok) return false;
    return homed[i];
}

bool Robot::is_homed_all_axes()
{
    if (this->home_override){
        return true;
    }
    for (int i = X_AXIS; i <= Z_AXIS; ++i) {
        if (!this->is_homed(i)){
            THEKERNEL->streams->printf("ERROR: Machine has not been homed. Use M887 to disable homed check\n");
            THEKERNEL->set_halt_reason(HOME_FAIL);
            THEKERNEL->call_event(ON_HALT, nullptr);
            return false;
        }
    }
    return true;
}

void Robot::override_homed_check(bool home_override_value) {
    this->home_override = home_override_value;
    return;
}

void Robot::report_homing_status()
{
    THEKERNEL->streams->printf(
        "Initial homing status: X:%s Y:%s Z:%s OVERRIDE:%s\n",
        this->is_homed(X_AXIS) ? "YES" : "NO",
        this->is_homed(Y_AXIS) ? "YES" : "NO",
        this->is_homed(Z_AXIS) ? "YES" : "NO",
        this->home_override ? "YES" : "NO"
    );
}

void Robot::set_tool_not_calibrated(bool value)
{
    tool_not_calibrated = value;
    THEKERNEL->eeprom_data->tool_not_calibrated = value;
    THEKERNEL->write_eeprom_data();
}

bool Robot::get_tool_not_calibrated()
{
    return tool_not_calibrated;
}
