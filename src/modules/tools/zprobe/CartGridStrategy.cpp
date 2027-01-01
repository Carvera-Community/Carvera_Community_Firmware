/*
 This code is derived from (and mostly copied from) Johann Rocholls code at https://github.com/jcrocholl/Marlin/blob/deltabot/Marlin/Marlin_main.cpp
 license is the same as his code.

    Summary
    -------
    Probes grid_size points in X and Y (total probes grid_size * grid_size) and stores the relative offsets from the 0,0 Z height
    When enabled every move will calculate the Z offset based on interpolating the height offset within the grids nearest 4 points.

    Configuration
    -------------
    The strategy must be enabled in the config as well as zprobe.

      leveling-strategy.rectangular-grid.enable         true

    The size of the grid can be set with...
      leveling-strategy.rectangular-grid.size        7
    or
      leveling-strategy.rectangular-grid.grid_x_size        7
      leveling-strategy.rectangular-grid.grid_y_size        7
    this is the X and Y size of the grid, it must be an odd number, the default is 7 which is 49 probe points

    If both "size" and "grid_x_size" and "grid_x_size defined "grid_x_size" and "grid_x_size" will be used.
    If "grid_x_size" and "grid_x_size" omitted then "size" will be used.
    If "size" omitted default value will be used.

    I and J params used for grid size. If both omitted values from config will be used. If only one provided (I or J) then it will be used for both x_size and y-size.

    The width and length of the rectangle that is probed is set with...

      leveling-strategy.rectangular-grid.x_size       100
      leveling-strategy.rectangular-grid.y_size       90

   Optionally probe offsets from the nozzle or tool head can be defined with...

      leveling-strategy.rectangular-grid.probe_offsets  0,0,0  # probe offsets x,y (z is always 0)

      they may also be set with M565 X0 Y0

    If the saved grid is to be loaded on boot then this must be set in the config...

      leveling-strategy.rectangular-grid.save        true

      Then when M500 is issued it will save M375 which will cause the grid to be loaded on boot. The default is to not autoload the grid on boot

    An initial_height can be set that moves the Z to that Z position before the initial probe, this should be around 5-10mm above the bed.
    NOTE this is the ABSOLUTE Z machine position and presumes the Z axis home has been set correctly. The default is disabled.
    If this is not set the probe will start from the current position.

      leveling-strategy.rectangular-grid.initial_height  10

    If two corners rectangular mode is activated using "leveling-strategy.rectangular-grid.only_by_two_corners true" then G29/31/32 will not work without providing XYAB parameters
        XY - start point, AB rectangle size from starting point
        "Two corners"" is not absolutely the correct name for this mode, because it uses only one corner and rectangle size.
        It can be turned off with G32 R0 and turned on with G32 R1.

    Display mode of current grid can be changed to human readable mode (table with coordinates) by using
       leveling-strategy.rectangular-grid.human_readable  true

    For probes like the bltouch you can define a before probe and after probe GCode sequence (to deploy and stow the probe)
        leveling-strategy.rectangular-grid.before_probe_gcode M280
        leveling-strategy.rectangular-grid.after_probe_gcode M281


    Usage
    -----
    G29 test probes a rectangle of width Xnnn and Ynnn starting at the current XY probe position, optionally Innn Jnnn can be used to change the grid size

    G31/G32 probes the grid and turns the compensation on, this will remain in effect until reset or M561/M370
        optional parameters Xn Yn sets the size for this rectangular probe, which gets saved with M375
        if in two corners mode X and Y are the start position and A and B are the width and length of probe area
        R1 forces two corners mode, using current position as the start position offset by X and Y
        (R1 is sticky, use R0 to turn it off)
    M370 clears the grid and turns off compensation
    M374 Save grid to /sd/cartesian.grid (Note grid cannot be saved in two corners mode)
    M374.1 delete /sd/cartesian.grid
    M375 Load the grid from /sd/cartesian.grid and enable compensation
    M375.1 display the current grid
    M375.2 Xn Yn An Bn In Jn configure an in-memory grid and clear its points
    M375.3 In Jn Zn set one in-memory grid point by zero-based index
    M375.4 validate and enable the in-memory grid
    M375.5 turns off compensation (without clearing the grid). Note: can be useful for tool change, since the grid affects TLO.
    M561 clears the grid and turns off compensation
    M565 defines the probe offsets from the nozzle or tool head


    M500 saves the probe points
    M503 displays the current settings
*/

#include "CartGridStrategy.h"
#include "PcbProbe.h"
#include "libs/FirmwareFileSystem.h"

#include "Kernel.h"
#include "Config.h"
#include "Robot.h"
#include "StreamOutputPool.h"
#include "Gcode.h"
#include "checksumm.h"
#include "ConfigValue.h"
#include "PublicDataRequest.h"
#include "PublicData.h"
#include "Conveyor.h"
#include "ZProbe.h"
#include "StepperMotor.h"
#include <cstring>
#include "nuts_bolts.h"
#include "utils.h"

#include <string>
#include <algorithm>
#include <new>
#include <cstdlib>
#include <cmath>
#include <fastmath.h>

#define grid_size_checksum           CHECKSUM("size")
#define grid_x_size_checksum         CHECKSUM("grid_x_size")
#define grid_y_size_checksum         CHECKSUM("grid_y_size")
#define tolerance_checksum           CHECKSUM("tolerance")
#define save_checksum                CHECKSUM("save")
#define probe_offsets_checksum       CHECKSUM("probe_offsets")
#define initial_height_checksum      CHECKSUM("initial_height")
#define x_size_checksum              CHECKSUM("x_size")
#define y_size_checksum              CHECKSUM("y_size")
#define do_home_checksum             CHECKSUM("do_home")
#define m_attach_checksum            CHECKSUM("m_attach")
#define mount_position_checksum      CHECKSUM("mount_position")
#define only_by_two_corners_checksum CHECKSUM("only_by_two_corners")
#define human_readable_checksum      CHECKSUM("human_readable")
#define height_limit_checksum        CHECKSUM("height_limit")
#define dampening_start_checksum     CHECKSUM("dampening_start")
#define before_probe_gcode_checksum  CHECKSUM("before_probe_gcode")
#define after_probe_gcode_checksum   CHECKSUM("after_probe_gcode")
#define flex_x_points_checksum       CHECKSUM("flex_x_points")
#define flex_compensation_always_active_checksum CHECKSUM("flex_compensation_always_active")

#define GRIDFILE "/sd/cartesian.grid"
#define GRIDFILE_NM "/sd/cartesian_nm.grid"
#define FLEX_COMPENSATION_FILE "/sd/flex_compensation.dat"

#define FLEX_COMPENSATION_VERSION 2

CartGridStrategy::CartGridStrategy(ZProbe *zprobe) : LevelingStrategy(zprobe)
{
    grid = nullptr;
    flex_compensation_data = nullptr;
    flex_compensation_active = false;
    cartesian_grid_active = false;
    flex_compensation_always_active = false;
    loaded_flex_compensation_version = 0.0f;
    flex_z_measurement_active = false;
}

CartGridStrategy::~CartGridStrategy()
{
    delete [] grid;
    delete [] flex_compensation_data;
}

bool CartGridStrategy::handleConfig()
{

    uint8_t grid_size = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, grid_size_checksum)->as_number(7);
    this->current_grid_x_size = this->configured_grid_x_size = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, grid_x_size_checksum)->as_number(grid_size);
    this->current_grid_y_size = this->configured_grid_y_size = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, grid_y_size_checksum)->as_number(grid_size);

    // we use a different file format depending on whether it is square or not
    this->new_file_format= true;

    this->force_debug = false;

    pcb_spread = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, CHECKSUM("pcb_max_spread"))->as_number(0.020F);
    pcb_residual = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, CHECKSUM("pcb_max_residual"))->as_number(0.150F);
    tolerance = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, tolerance_checksum)->as_number(0.03F);
    save = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, save_checksum)->as_bool(false);
    do_home = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, do_home_checksum)->as_bool(true);
    only_by_two_corners = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, only_by_two_corners_checksum)->as_bool(false);
    human_readable = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, human_readable_checksum)->as_bool(false);
    do_manual_attach = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, m_attach_checksum)->as_bool(false);

    this->height_limit = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, height_limit_checksum)->as_number(NAN);
    this->dampening_start = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, dampening_start_checksum)->as_number(NAN);

    if(!isnan(this->height_limit) && !isnan(this->dampening_start)) {
        this->damping_interval = height_limit - dampening_start;
    } else {
        this->damping_interval = NAN;
    }

    this->x_start = 0.0F;
    this->y_start = 0.0F;
    this->x_size = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, x_size_checksum)->as_number(0.0F);
    this->y_size = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, y_size_checksum)->as_number(0.0F);
    if (this->x_size == 0.0F || this->y_size == 0.0F) {
        THEKERNEL->streams->printf("Error: Invalid config, x_size and y_size must be defined\n");
        return false;
    }

    // the initial height above the bed we stop the intial move down after home to find the bed
    // this should be a height that is enough that the probe will not hit the bed and is an offset from max_z (can be set to 0 if max_z takes into account the probe offset)
    this->initial_height = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, initial_height_checksum)->as_number(NAN);
    if(initial_height <= 0) initial_height= NAN;

    // Probe offsets xxx,yyy,zzz
    {
        std::string po = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, probe_offsets_checksum)->as_string("0,0,0");
        std::vector<float> v = parse_number_list(po.c_str());
        if(v.size() >= 3) {
            this->probe_offsets = std::make_tuple(v[0], v[1], v[2]);
        }
    }

    //  manual attachment point xxx,yyy,zzz
    if (do_manual_attach)
    {
        std::string ap = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, mount_position_checksum)->as_string("0,0,50");
        std::vector<float> w = parse_number_list(ap.c_str());
        if(w.size() >= 3) {
            m_attach = new float[3];
            m_attach[0]= w[0];
            m_attach[1]= w[1];
            m_attach[2]= w[2];
        }else{
            // error
            m_attach= nullptr;
            do_manual_attach= false;
        }
    }else{
        m_attach= nullptr;
    }

    this->before_probe = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, before_probe_gcode_checksum)->as_string("");
    this->after_probe = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, after_probe_gcode_checksum)->as_string("");

    // for the gcode commands we need to replace _ for space
    std::replace(before_probe.begin(), before_probe.end(), '_', ' '); // replace _ with space
    std::replace(after_probe.begin(), after_probe.end(), '_', ' '); // replace _ with space

    grid = new(std::nothrow) float[configured_grid_x_size * configured_grid_y_size];

    if(grid == nullptr) {
        THEKERNEL->streams->printf("Error: Not enough memory\n");
        return false;
    }

    // Flex compensation configuration
    this->flex_x_points = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, flex_x_points_checksum)->as_number(30);
    this->flex_x_start = 0.0F;

    if (this->flex_x_points <= 30){
        // Allocate memory for flex compensation data
        flex_compensation_data = new(std::nothrow) float[flex_x_points * 2];
    }else{
        THEKERNEL->set_flex_compensation_load_error(2);
        flex_compensation_active = false;
        return false;
    }
    

    if(flex_compensation_data == nullptr) {
        THEKERNEL->streams->printf("Error: Not enough memory for flex compensation data\n");
        return false;
    }

    this->flex_compensation_always_active = THEKERNEL->config->value(leveling_strategy_checksum, cart_grid_leveling_strategy_checksum, flex_compensation_always_active_checksum)->as_bool(false);
    reset_flex_compensation();
    reset_bed_level();

    if(flex_compensation_always_active) {
        if(load_flex_compensation_data(THEKERNEL->streams)) {
            flex_compensation_active = true;
            updateCompensationTransform();
        } else {
            THEKERNEL->set_flex_compensation_load_error(true);
            flex_compensation_active = false;
            updateCompensationTransform();
        }
    }

    return true;
}

bool CartGridStrategy::can_save_grid() const
{
    return !isnan(grid[0]) && !pcb_readback_only && (!pcb_map || cartesian_grid_active);
}

void CartGridStrategy::save_grid(StreamOutput *stream)
{
#if defined(NO_SD_CARD)
    stream->printf("ERROR: File storage is not available on this machine\n");
    return;
#else
    if(!can_save_grid()) {
        stream->printf("error:No grid to save\n");
        return;
    }

    // we use a different file format depending on whether it is square or not
    const char *filename= (this->new_file_format) ? GRIDFILE_NM : GRIDFILE;
    FILE *fp = fwfs::fopen(filename, "w");
    if(fp == NULL) {
        stream->printf("error:Failed to open grid file %s\n", filename);
        return;
    }
    uint8_t tmp_configured_grid_size = current_grid_x_size;
    if(fwfs::fwrite(&tmp_configured_grid_size, sizeof(uint8_t), 1, fp) != 1) {
        stream->printf("error:Failed to write grid x size\n");
        fwfs::fclose(fp);
        return;
    }

    if(this->new_file_format){
        tmp_configured_grid_size = current_grid_y_size;
        if(fwfs::fwrite(&tmp_configured_grid_size, sizeof(uint8_t), 1, fp) != 1) {
            stream->printf("error:Failed to write grid y size\n");
            fwfs::fclose(fp);
            return;
        }
    }

    if(fwfs::fwrite(&x_start, sizeof(float), 1, fp) != 1)  {
        stream->printf("error:Failed to write x_start\n");
        fwfs::fclose(fp);
        return;
    }
    
    if(fwfs::fwrite(&y_start, sizeof(float), 1, fp) != 1)  {
        stream->printf("error:Failed to write y_start\n");
        fwfs::fclose(fp);
        return;
    }

    if(fwfs::fwrite(&x_size, sizeof(float), 1, fp) != 1)  {
        stream->printf("error:Failed to write x_size\n");
        fwfs::fclose(fp);
        return;
    }

    if(fwfs::fwrite(&y_size, sizeof(float), 1, fp) != 1)  {
        stream->printf("error:Failed to write y_size\n");
        fwfs::fclose(fp);
        return;
    }

    for (int y = 0; y < current_grid_y_size; y++) {
        for (int x = 0; x < current_grid_x_size; x++) {
            if(fwfs::fwrite(&grid[x + (current_grid_x_size * y)], sizeof(float), 1, fp) != 1) {
                stream->printf("error:Failed to write grid\n");
                fwfs::fclose(fp);
                return;
            }
        }
    }
    stream->printf("grid saved to %s\n", filename);
    fwfs::fclose(fp);
#endif
}

bool CartGridStrategy::load_grid(StreamOutput *stream)
{
#if defined(NO_SD_CARD)
    stream->printf("ERROR: File storage is not available on this machine\n");
    return false;
#else
    // we use a different file format depending on whether it is square or not
    const char *filename= (this->new_file_format) ? GRIDFILE_NM : GRIDFILE;

    FILE *fp = fwfs::fopen(filename, "r");
    if(fp == NULL) {
        stream->printf("error:Failed to open grid %s\n", filename);
        return false;
    }

    uint8_t load_grid_x_size, load_grid_y_size;
    float x, y, temp_x_start, temp_y_start;

    if(fwfs::fread(&load_grid_x_size, sizeof(uint8_t), 1, fp) != 1) {
        stream->printf("error:Failed to read grid size\n");
        fwfs::fclose(fp);
        return false;
    }

    if(load_grid_x_size > configured_grid_x_size) {
        stream->printf("error:grid size x is greater than config - read %d - config %d\n", load_grid_x_size, configured_grid_x_size);
        fwfs::fclose(fp);
        return false;
    }

    load_grid_y_size = load_grid_x_size;

    if(this->new_file_format){
        if(fwfs::fread(&load_grid_y_size, sizeof(uint8_t), 1, fp) != 1) {
            stream->printf("error:Failed to read grid size\n");
            fwfs::fclose(fp);
            return false;
        }

        if(load_grid_y_size > configured_grid_y_size) {
            stream->printf("error:grid size y is greater than config - read %d - config %d\n", load_grid_y_size, configured_grid_y_size);
            fwfs::fclose(fp);
            return false;
        }
    }

    current_grid_x_size = load_grid_x_size;
    current_grid_y_size = load_grid_y_size;

    if(fwfs::fread(&temp_x_start, sizeof(float), 1, fp) != 1) {
        stream->printf("error:Failed to read x_start\n");
        fwfs::fclose(fp);
        return false;
    }

    if(fwfs::fread(&temp_y_start, sizeof(float), 1, fp) != 1) {
        stream->printf("error:Failed to read y_start\n");
        fwfs::fclose(fp);
        return false;
    }

    x_start = temp_x_start;
    y_start = temp_y_start;

    if(fwfs::fread(&x, sizeof(float), 1, fp) != 1) {
        stream->printf("error:Failed to read grid x size\n");
        fwfs::fclose(fp);
        return false;
    }

    if(fwfs::fread(&y, sizeof(float), 1, fp) != 1) {
        stream->printf("error:Failed to read grid y size\n");
        fwfs::fclose(fp);
        return false;
    }

    x_size = x;
    y_size = y;

    // keep track of worst case delta
    float max_delta = 0, max_z = grid[0], min_z = grid[0]; //initilize to sane values

    for (int y = 0; y < current_grid_y_size; y++) {
        for (int x = 0; x < current_grid_x_size; x++) {
            if(fwfs::fread(&grid[x + (current_grid_x_size * y)], sizeof(float), 1, fp) != 1) {
                stream->printf("error:Failed to read grid\n");
                fwfs::fclose(fp);
                return false;
            }
            if((grid[x + (current_grid_x_size * y)]) > max_z) max_z = grid[x + (current_grid_x_size * y)];
            if((grid[x + (current_grid_x_size * y)]) < min_z) min_z = grid[x + (current_grid_x_size * y)];
        }
    }
    max_delta = fabs(max_z - min_z);
    THEROBOT->set_max_delta(max_delta);
    stream->printf("grid loaded, grid: (%f, %f), size: %d x %d\n", x_size, y_size, load_grid_x_size, load_grid_y_size);
    fwfs::fclose(fp);
    return true;
#endif
}

void CartGridStrategy::cancel_pcb(bool manual_halt)
{
    auto& review = THEKERNEL->pcb_review;
    if(!pcb_map && !review.job && !pcb_readback_only) return;
    // A playing file also raises ON_ABORT. Only keep a validated surface
    // for inspection when no setup, review or file abort is in progress.
    pcb_readback_only = manual_halt && !review.job && !THEKERNEL->is_aborted()
        && (pcb_readback_only || (pcb_map && cartesian_grid_active));
    review.start(0);
    pcb_failed = true;
    pcb_map = false;
    setAdjustFunction(false);
    if(pcb_readback_only) THEROBOT->set_max_delta(0.0F);
    else reset_bed_level();
}

void CartGridStrategy::reject_pcb()
{
    cancel_pcb();
    if(!THEKERNEL->is_halted()) {
        THEKERNEL->set_halt_reason(PROBE_FAIL);
        THEKERNEL->call_event(ON_HALT, nullptr);
    }
}

bool CartGridStrategy::handleGcode(Gcode *gcode)
{
    // M375.2–5 and the rotary pitch ramp can alter the grid outside PCB review.
    if(THEKERNEL->pcb_review.job && gcode->has_m &&
       ((gcode->m == 375 && gcode->subcode != 1) || gcode->m == 376)) {
        gcode->stream->printf("ERROR: Cannot replace the grid during a PCB job\n");
        reject_pcb();
        return true;
    }
    if(THEKERNEL->pcb_review.approved &&
       ((gcode->has_g && (gcode->g == 31 || gcode->g == 32)) ||
        (gcode->has_m && (gcode->m == 370 || gcode->m == 561 || gcode->m == 495)))) {
        gcode->stream->printf("ERROR: PCB map changed before playback\n");
        reject_pcb();
        return true;
    }
    if(gcode->has_g) {
        if(gcode->g == 31 || gcode->g == 32) { // do a grid probe
            // first wait for an empty queue i.e. no moves left
            THEKERNEL->conveyor->wait_for_idle();

            const bool pcb_mode = gcode->has_letter('Q');
            if(pcb_mode) {
                setAdjustFunction(false);
                reset_bed_level();
                pcb_map = true;
                if(THEKERNEL->factory_set->MachineModel != CARVERA || !THEROBOT->is_homed_all_axes() ||
                   THEKERNEL->get_laser_mode() || THEROBOT->get_tool_not_calibrated() ||
                   !zprobe->pcb_ready() || do_manual_attach || flex_compensation_active ||
                   THEKERNEL->is_halted() || THEKERNEL->is_aborted() ||
                   gcode->get_int('Q') <= 0 || gcode->get_int('Q') > 999999 || gcode->has_letter('P') ||
                   !(pcb_spread > 0 && pcb_residual > 0 && std::isfinite(pcb_spread) && std::isfinite(pcb_residual))) {
                    gcode->stream->printf("ERROR: PCB scan needs homed C1, calibrated released T0 Z probe and valid settings\n");
                    reject_pcb();
                    return true;
                }
            } else {
                if(pcb_readback_only) reset_bed_level();
                pcb_map = false;
            }

            // home if needed
            if (do_home && !only_by_two_corners && !(gcode->has_letter('R') && gcode->get_int('R') == 1)){
                zprobe->home();
            }

            if(!before_probe.empty()) {
                Gcode gc(before_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            THEROBOT->disable_segmentation= true;
            if(!doProbe(gcode)) {
                if(pcb_mode) {
                    THEROBOT->disable_segmentation = false;
                    gcode->stream->printf("ERROR: PCB scan rejected. Inspect probe and surface.\n");
                    reject_pcb();
                    return true;
                }
                gcode->stream->printf("Probe failed to complete, check the initial probe height and/or initial_height settings\n");
            } else {
                pcb_failed = false;
                if(!THEKERNEL->pcb_review.recovery) gcode->stream->printf("Probe completed.\n");
            }
            THEROBOT->disable_segmentation= false;

            if(!THEKERNEL->pcb_review.held() && !after_probe.empty()) {
                Gcode gc(after_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            return true;

        }else if(gcode->g == 29) {
            // first wait for an empty queue i.e. no moves left
            THEKERNEL->conveyor->wait_for_idle();

            // home if needed
            if (do_home && !only_by_two_corners && !(gcode->has_letter('R') && gcode->get_int('R') == 1)){
                zprobe->home();
            }

            if(!before_probe.empty()) {
                Gcode gc(before_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            if(!scan_bed(gcode)) {
                gcode->stream->printf("scan failed to complete\n");
            }

            if(!after_probe.empty()) {
                Gcode gc(after_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }
            return true;

        }else if(gcode->g == 33) { // G33: Perform flex measurement and enable compensation

            if (THEKERNEL->is_flex_compensation_load_error() == 2) {
                gcode->stream->printf("ERROR: Configured flex compensation size too big. Max size is 30\n");
                return false;
            }

            if(THEKERNEL->factory_set->MachineModel != CARVERA_AIR) {
                gcode->stream->printf("Flex compensation is only supported on Carvera Air\n");
                return false;
            }

            // Wait for empty queue
            THEKERNEL->conveyor->wait_for_idle();

            if(!before_probe.empty()) {
                Gcode gc(before_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            THEROBOT->disable_segmentation = true;
            if(!doFlexMeasurement(gcode)) {
                gcode->stream->printf("Flex measurement failed to complete\n");
            } else {
                gcode->stream->printf("Flex measurement completed and compensation enabled.\n");
                THEKERNEL->set_flex_compensation_load_error(0);
            }
            THEROBOT->disable_segmentation = false;

            if(!after_probe.empty()) {
                Gcode gc(after_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            return true;

        } else if(gcode->g == 34) { // G34: Flex Z measurement on machine bed (same X grid as G33)

            if (THEKERNEL->is_flex_compensation_load_error() == 2) {
                gcode->stream->printf("ERROR: Configured flex compensation size too big. Max size is 30\n");
                return false;
            }

            if(THEKERNEL->factory_set->MachineModel != CARVERA_AIR) {
                gcode->stream->printf("Flex compensation is only supported on Carvera Air\n");
                return false;
            }

            THEKERNEL->conveyor->wait_for_idle();

            if(!before_probe.empty()) {
                Gcode gc(before_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            if(!doFlexZMeasurement(gcode)) {
                gcode->stream->printf("Flex Z measurement failed to complete\n");
            } else {
                gcode->stream->printf("Flex Z measurement completed.\n");
                THEKERNEL->set_flex_compensation_load_error(0);
            }

            if(!after_probe.empty()) {
                Gcode gc(after_probe, &(StreamOutput::NullStream));
                THEKERNEL->call_event(ON_GCODE_RECEIVED, &gc);
            }

            return true;
        }

    } else if(gcode->has_m) {
        if(gcode->m == 377) {
            int id = gcode->get_int('Q');
            auto& review = THEKERNEL->pcb_review;
            if(gcode->subcode == 4 || gcode->subcode == 5) return true; // handled by the ATC
            if(gcode->subcode == 2 || gcode->subcode == 3) {
                if(!pcb_map || review.recovery != PcbReview::point ||
                   !review.matches(id, gcode->get_int('I'), gcode->get_uint('R'))) {
                    gcode->stream->printf("PCB stale repair request ignored\r\n");
                    return true;
                }
                if(!can_resume_pcb() || !review.same_pose(THEROBOT)) {
                    gcode->stream->printf("ERROR: PCB hold position or reference invalid\r\n");
                    reject_pcb();
                    return true;
                }
                if(gcode->subcode == 3) {
                    review.recovery = PcbReview::checking;
                    return true;
                }
                if(review.missed) return true; // Never estimate a lost trigger.
                int i = review.index;
                const float z = surface.estimate(i, pcb_spread);
                if(std::isfinite(z)) {
                    grid[i] = z;
                    gcode->stream->printf("PCB ESTIMATED %d %d %.4f\r\n", id, i, z);
                }
                if(!finish_pcb(gcode->stream, id)) {
                    gcode->stream->printf("ERROR: Invalid PCB reference or fit after estimate\r\n");
                    reject_pcb();
                }
                return true;
            }
            if(gcode->subcode == 6) {
                if(!pcb_map || !review.pending || review.job != id || review.recovery != PcbReview::none) {
                    gcode->stream->printf("PCB stale edit ignored\r\n");
                    return true;
                }
                const int n = surface.nx * surface.ny;
                const int i = gcode->get_int('I'), seq = gcode->get_int('R'), count = gcode->get_int('L');
                char *end = nullptr;
                // The reported reading is rounded to 0.0001 mm (half a unit of tolerance).
                const float z = gcode->get_int('V', &end) / 10000.0F;
                if(!end || (*end && *end != ' ' && *end != '\r' && *end != '\n') ||
                   seq != review.edits + 1 || seq > count || count >= n ||
                   (review.edits && count != review.edit_count) || i <= review.last_edit || i >= n ||
                   !at_pcb_clearance() || !review.same_pose(THEROBOT) || !surface.valid_reference(pcb_spread) ||
                   !std::isfinite(grid[i]) || fabsf(grid[i] - z) > 0.100051F) {
                    gcode->stream->printf("ERROR: Invalid PCB edit or hold position\r\n");
                    reject_pcb();
                    return true;
                }
                grid[i] = z;
                review.last_edit = i;
                review.edits = seq;
                review.edit_count = count;
                if(seq == count) {
                    if(surface.suspect(pcb_residual) >= 0) {
                        gcode->stream->printf("ERROR: Edited PCB grid failed surface check\r\n");
                        reject_pcb();
                        return true;
                    }
                    THEROBOT->set_max_delta(surface.range());
                }
                gcode->stream->printf("PCB EDIT %d %d %d %d %.4f\r\n", id, seq, count, i, grid[i]);
                return true;
            }
            if(gcode->subcode == 0 && id > 0 && id <= 999999 &&
               THEKERNEL->factory_set->MachineModel == CARVERA && !THEKERNEL->pcb_review.job) {
                const int revision = gcode->get_int('R');
                const bool wcs = revision == 2 && gcode->get_int('W') == 1;
                gcode->stream->printf("PCB READY %d%s%s\r\n", id, revision == 2 ? " R2" : revision == 1 ? " R1" : "",
                                      wcs ? " W1" : "");
            } else if(gcode->subcode == 1 && pcb_map && review.pending && review.job == id) {
                if(!at_pcb_clearance() || !review.same_pose(THEROBOT) || !surface.valid_reference(pcb_spread) ||
                   review.edits != review.edit_count || gcode->get_int('R') != review.edits ||
                   !review.accept(id)) {
                    gcode->stream->printf("ERROR: PCB approval position or reference invalid\r\n");
                    reject_pcb();
                    return true;
                }
                setAdjustFunction(true);
                gcode->stream->printf("PCB APPROVED %d\r\n", id);
            } else {
                gcode->stream->printf("ERROR: PCB review unavailable or ID mismatch\r\n");
            }
            return true;
        }
        if(gcode->m == 495 && gcode->has_letter('Q')) {
            setAdjustFunction(false);
            reset_bed_level();
            return true;
        }
        if(gcode->m == 370 || gcode->m == 561) { // M370, M561: Clear bed
            pcb_map = pcb_failed = false;
            // disable cartesian grid compensation only
            cartesian_grid_active = false;
            updateCompensationTransform();
            reset_bed_level();
            gcode->stream->printf("Cartesian grid cleared and disabled\n");
            return true;

        } else if(gcode->m == 374) { // M374: Save grid, M374.1: delete saved grid
            if(gcode->subcode == 1) {
#if defined(NO_SD_CARD)
                gcode->stream->printf("ERROR: File storage is not available on this machine\n");
#else
                // we use a different file format depending on whether it is square or not
                const char *filename= (this->new_file_format) ? GRIDFILE_NM : GRIDFILE;
                fwfs::remove(filename);
                gcode->stream->printf("%s deleted\n", filename);
#endif
            } else {
                __disable_irq();
                save_grid(gcode->stream);
                __enable_irq();
            }

            return true;

        } else if(gcode->m == 375) { // Grid load/display/in-memory construction
            if(gcode->subcode == 1) {
                if(pcb_readback_only) gcode->stream->printf("PCB grid for inspection only. Compensation disabled after halt.\n");
                print_bed_level(gcode->stream, gcode->has_letter('S'));

            } else if(gcode->subcode == 2) {
                // M375.2 Xstart Ystart Xsize Ysize Xpoints Ypoints: start grid definition.
                // Example: M375.2 X-181.6 Y-131 A46 B20 I2 J2
                if(!gcode->has_letter('X') || !gcode->has_letter('Y') ||
                   !gcode->has_letter('A') || !gcode->has_letter('B') ||
                   !gcode->has_letter('I') || !gcode->has_letter('J')) {
                    gcode->stream->printf("ERROR: M375.2 requires X Y A B I J\n");
                    return true;
                }

                const int nx = gcode->get_int('I');
                const int ny = gcode->get_int('J');
                const float width = gcode->get_value('A');
                const float height = gcode->get_value('B');

                if(nx < 2 || ny < 2) {
                    gcode->stream->printf("ERROR: M375.2 grid must be at least 2x2\n");
                    return true;
                }
                if(nx > configured_grid_x_size || ny > configured_grid_y_size) {
                    gcode->stream->printf(
                        "ERROR: M375.2 grid %dx%d exceeds configured maximum %dx%d\n",
                        nx, ny, configured_grid_x_size, configured_grid_y_size);
                    return true;
                }
                if(width == 0.0F || height == 0.0F) {
                    gcode->stream->printf("ERROR: M375.2 A and B must be non-zero\n");
                    return true;
                }

                cartesian_grid_active = false;
                updateCompensationTransform();
                current_grid_x_size = nx;
                current_grid_y_size = ny;
                x_start = gcode->get_value('X');
                y_start = gcode->get_value('Y');
                x_size = width;
                y_size = height;
                reset_bed_level(); // Set every point to NAN until explicitly supplied.

            } else if(pcb_readback_only && (gcode->subcode == 3 || gcode->subcode == 4)) {
                gcode->stream->printf("ERROR: Cannot edit or enable a PCB grid retained after halt\n");
            } else if(gcode->subcode == 3) {
                // M375.3 I<x-index> J<y-index> Z<offset>: set grid point.
                if(!gcode->has_letter('I') || !gcode->has_letter('J') || !gcode->has_letter('Z')) {
                    gcode->stream->printf("ERROR: M375.3 requires I J Z\n");
                    return true;
                }

                if(cartesian_grid_active) {
                    gcode->stream->printf("ERROR: Disable the grid before changing points\n");
                    return true;
                }

                const int x = gcode->get_int('I');
                const int y = gcode->get_int('J');
                if(x < 0 || x >= current_grid_x_size || y < 0 || y >= current_grid_y_size) {
                    gcode->stream->printf(
                        "ERROR: M375.3 point I%d J%d outside grid %dx%d\n",
                        x, y, current_grid_x_size, current_grid_y_size);
                    return true;
                }

                const float z = gcode->get_value('Z');
                if(isnan(z) || isinf(z)) {
                    gcode->stream->printf("ERROR: M375.3 Z must be finite\n");
                    return true;
                }

                grid[x + current_grid_x_size * y] = z;

            } else if(gcode->subcode == 4) {
                // M375.4: validate all points and enable compensation.
                float min_z = 0.0F;
                float max_z = 0.0F;
                bool first = true;

                for(int y = 0; y < current_grid_y_size; ++y) {
                    for(int x = 0; x < current_grid_x_size; ++x) {
                        const float z = grid[x + current_grid_x_size * y];
                        if(isnan(z) || isinf(z)) {
                            gcode->stream->printf(
                                "ERROR: M375.4 grid point I%d J%d is unset\n", x, y);
                            return true;
                        }
                        if(first) {
                            min_z = max_z = z;
                            first = false;
                        } else {
                            min_z = std::min(min_z, z);
                            max_z = std::max(max_z, z);
                        }
                    }
                }

                const float max_delta = fabs(max_z - min_z);
                THEROBOT->set_max_delta(max_delta);
                cartesian_grid_active = true;
                updateCompensationTransform();

            } else if(gcode->subcode == 5) {
                // M375.5: disable grid
                cartesian_grid_active = false;
                updateCompensationTransform();

            } else {
                if(pcb_failed) {
                    gcode->stream->printf("ERROR: Saved grid blocked after PCB failure\n");
                    return true;
                }
                pcb_map = false;
                if (load_grid(gcode->stream)) {
                    cartesian_grid_active = true;
                    updateCompensationTransform();
                }
            }
            return true;
        } else if(gcode->m == 376) { // M376: add a Z ramp along X to the grid (used by M469.6 S3)
            if(!gcode->has_letter('X') || !gcode->has_letter('I')) {
                gcode->stream->printf("error:M376 needs X (where the ramp is zero) and I (Z per mm of X)\n");
                return true;
            }
            THEKERNEL->conveyor->wait_for_idle();
            add_x_ramp(gcode->get_value('X'), gcode->get_value('I'), gcode->stream);
            return true;

        } else if(gcode->m == 380) { // M380: Disable flex compensation, M380.1: Display data, M380.2: Save, M380.3: Load, M380.4: Delete
            if(gcode->subcode == 1) {
                // Display current flex compensation data
                print_flex_compensation_data(gcode->stream);
            } else if(gcode->subcode == 2) {
                // Save flex compensation data
                __disable_irq();
                save_flex_compensation_data(gcode->stream);
                __enable_irq();
            } else if(gcode->subcode == 3) {
                // Load flex compensation data
                if (load_flex_compensation_data(gcode->stream)) {
                    flex_compensation_active = true;
                    updateCompensationTransform();
                    THEKERNEL->set_flex_compensation_load_error(0);
                }else{
                    flex_compensation_active = false;
                    updateCompensationTransform();
                }
            } else if(gcode->subcode == 4) {
                // Delete flex compensation data
#if defined(NO_SD_CARD)
                gcode->stream->printf("ERROR: File storage is not available on this machine\n");
#else
                fwfs::remove(FLEX_COMPENSATION_FILE);
                gcode->stream->printf("Flex compensation data deleted\n");
#endif
            } else if(gcode->subcode == 5) {
                // Set flex compensation version
                if (gcode->has_letter('V')) {
                    if (gcode->get_value('V') == 1) {
                        loaded_flex_compensation_version = 1.0f;
                        gcode->stream->printf("Flex compensation version set to v%1.3f\n", loaded_flex_compensation_version);
                    }else if(gcode->get_value('V') == 2) {
                        loaded_flex_compensation_version = 2.0f;
                        gcode->stream->printf("Flex compensation version set to v%1.3f\n", loaded_flex_compensation_version);
                    }else{
                        gcode->stream->printf("ERROR: Invalid flex compensation version\n");
                        return false;
                    }
                }
            } else {
                // Disable flex compensation only
                flex_compensation_active = false;
                updateCompensationTransform();
                reset_flex_compensation();
                gcode->stream->printf("Flex compensation disabled\n");
            }
            return true;
        } else if(gcode->m == 565) { // M565: Set Z probe offsets
            float x = 0, y = 0, z = 0;
            if(gcode->has_letter('X')) x = gcode->get_value('X');
            if(gcode->has_letter('Y')) y = gcode->get_value('Y');
            if(gcode->has_letter('Z')) z = gcode->get_value('Z');
            probe_offsets = std::make_tuple(x, y, z);
            return true;

        } else if(gcode->m == 500 || gcode->m == 503) { // M500 save, M503 display
            float x, y, z;
            std::tie(x, y, z) = probe_offsets;
            gcode->stream->printf(";Probe offsets:\nM565 X%1.5f Y%1.5f Z%1.5f\n", x, y, z);
            if(save) {
                if(can_save_grid()) gcode->stream->printf(";Load saved grid\nM375\n");
                else if(gcode->m == 503) gcode->stream->printf(";WARNING No grid to save\n");
            }
            return true;
        }
    }

    return false;
}

#define X_PROBE_OFFSET_FROM_EXTRUDER std::get<0>(probe_offsets)
#define Y_PROBE_OFFSET_FROM_EXTRUDER std::get<1>(probe_offsets)
#define Z_PROBE_OFFSET_FROM_EXTRUDER std::get<2>(probe_offsets)

// Add Z = slope * (X - x_zero) to the grid. With no grid active, a 2 x 2 grid covering the
// soft endstop travel (plus a margin) is created first. Compensation is zero outside the grid,
// so an active grid that does not cover the travel is refused rather than leave a Z step at its edge.
bool CartGridStrategy::add_x_ramp(float x_zero, float slope, StreamOutput *stream)
{
    const float margin = 20.0F;
    const float tx0 = THEROBOT->get_soft_endstop_min(X_AXIS), tx1 = THEROBOT->get_soft_endstop_max(X_AXIS);
    const float ty0 = THEROBOT->get_soft_endstop_min(Y_AXIS), ty1 = THEROBOT->get_soft_endstop_max(Y_AXIS);
    if(isnan(tx0) || isnan(tx1) || isnan(ty0) || isnan(ty1) || grid == nullptr ||
       configured_grid_x_size < 2 || configured_grid_y_size < 2) {
        stream->printf("error:M376 needs X and Y soft endstop limits and a grid size of at least 2\n");
        return false;
    }
    const float travel_x_min = std::min(tx0, tx1), travel_x_max = std::max(tx0, tx1);
    const float travel_y_min = std::min(ty0, ty1), travel_y_max = std::max(ty0, ty1);

    if(cartesian_grid_active && !isnan(grid[0])) {
        const float gx_min = std::min(x_start, x_start + x_size), gx_max = std::max(x_start, x_start + x_size);
        const float gy_min = std::min(y_start, y_start + y_size), gy_max = std::max(y_start, y_start + y_size);
        if(gx_min > travel_x_min || gx_max < travel_x_max || gy_min > travel_y_min || gy_max < travel_y_max) {
            stream->printf("error:The active grid does not cover the machine travel. Clear it with M370 first.\n");
            return false;
        }
    } else {
        pcb_readback_only = false;
        current_grid_x_size = 2;
        current_grid_y_size = 2;
        x_start = travel_x_min - margin;
        x_size = travel_x_max - travel_x_min + 2.0F * margin;
        y_start = travel_y_min - margin;
        y_size = travel_y_max - travel_y_min + 2.0F * margin;
        for(int i = 0; i < 4; i++) grid[i] = 0.0F;
    }

    for(int iy = 0; iy < current_grid_y_size; iy++) {
        for(int ix = 0; ix < current_grid_x_size; ix++) {
            const float node_x = x_start + x_size * ix / (current_grid_x_size - 1);
            grid[ix + iy * current_grid_x_size] += slope * (node_x - x_zero);
        }
    }

    // Range reported in the status (|O:) like a loaded or probed grid
    float min_z = grid[0], max_z = grid[0];
    for(int i = 1; i < current_grid_x_size * current_grid_y_size; i++) {
        min_z = std::min(min_z, grid[i]);
        max_z = std::max(max_z, grid[i]);
    }
    THEROBOT->set_max_delta(max_z - min_z);

    cartesian_grid_active = true;
    updateCompensationTransform();
    stream->printf("Grid: added Z %.7f mm per mm of X, zero at X%.3f\n", slope, x_zero);
    return true;
}

void CartGridStrategy::setAdjustFunction(bool on)
{
    // Legacy method - now just sets cartesian grid state and updates transform
    cartesian_grid_active = on;
    updateCompensationTransform();
}

void CartGridStrategy::updateCompensationTransform()
{   
    if(flex_compensation_active) {
        THEKERNEL->set_flex_compensation_active(true);
    } else {
        THEKERNEL->set_flex_compensation_active(false);
    }
    // Enable compensation transform if ANY compensation is active
    if(cartesian_grid_active || flex_compensation_active) {
        // set the compensationTransform in robot
        using std::placeholders::_1;
        using std::placeholders::_2;
        using std::placeholders::_3;
        THEROBOT->compensationTransform = std::bind(&CartGridStrategy::doCompensation, this, _1, _2, _3);
    } else {
        // clear it
        THEROBOT->compensationTransform = nullptr;
    }
}

bool CartGridStrategy::findBed(float x, float y, float z)
{
    const bool strict = pcb_map && !cartesian_grid_active;
    if(!isnan(initial_height)) {
        zprobe->coordinated_move(NAN, NAN, initial_height, zprobe->getFastFeedrate()); // move Z only to initial_height
    }
    zprobe->coordinated_move(x - X_PROBE_OFFSET_FROM_EXTRUDER, y - Y_PROBE_OFFSET_FROM_EXTRUDER, NAN, zprobe->getFastFeedrate()); // move at initial_height to x, y

    // find bed at 0,0 run at fast feed rate
    float mm;
    if(strict && (!pcb_map || THEKERNEL->is_halted() || THEKERNEL->is_aborted())) return false;
    if(!zprobe->run_probe_return(mm, zprobe->getFastFeedrate(), -1, false, strict)) return false;

    if(strict && (!pcb_map || zprobe->getProbeStatus() || THEKERNEL->is_halted() || THEKERNEL->is_aborted())) return false;

    // leave head probe_height above bed
    float dz = z - mm;
    zprobe->coordinated_move(NAN, NAN, dz, zprobe->getFastFeedrate(), true); // relative move

    return true;
}

bool CartGridStrategy::scan_bed(Gcode *gc)
{
    float _x_start, _y_start, _x_size, _y_size;
    int n = gc->has_letter('I') ? gc->get_value('I') : configured_grid_x_size;
    int m = gc->has_letter('J') ? gc->get_value('J') : configured_grid_y_size;

    if((n < 5)||(m < 5)) {
        gc->stream->printf("Need at least a 5x5 grid to scan\n");
        return false;
    }

    if(gc->has_letter('X') && gc->has_letter('Y')) {
        _x_size = gc->get_value('X'); // override default probe width
        _y_size = gc->get_value('Y'); // override default probe length
    } else {
        gc->stream->printf("X and Y parameters needed to specify x size and y size\n");
        return false;
    }

    // NOTE as we are positioning the probe we need to reverse offset for the probe offset
    _x_start = THEROBOT->get_axis_position(X_AXIS) + X_PROBE_OFFSET_FROM_EXTRUDER;
    _y_start = THEROBOT->get_axis_position(Y_AXIS) + Y_PROBE_OFFSET_FROM_EXTRUDER;

    if(!findBed(_x_start, _y_start, gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight())) return false;

    // do first reference probe at start
    float mm;
    if(!zprobe->doProbeAt(mm, _x_start - X_PROBE_OFFSET_FROM_EXTRUDER, _y_start - Y_PROBE_OFFSET_FROM_EXTRUDER)) return false;
    float z_reference = (gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight()) - mm;
    gc->stream->printf("first probe at X%1.3f, Y%1.3f is %1.3f mm\n", _x_start, _y_start, z_reference);
    float max_delta= fabs(z_reference);

    float x_step = _x_size / n;
    float y_step = _y_size / m;
    float max_z = z_reference;
    float min_z = z_reference;
    for (int c = 0; c < m; ++c) {
        std::string scanline;
        float y = _y_start + y_step * c;
        for (int r = 0; r < n; ++r) {
            float x = _x_start + x_step * r;
            if(!zprobe->doProbeAt(mm, x - X_PROBE_OFFSET_FROM_EXTRUDER, y - Y_PROBE_OFFSET_FROM_EXTRUDER)) return false;
            float z = (gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight()) - mm;
            max_z = (z > max_z ) ? z : max_z;
            min_z = (z < min_z ) ? z : min_z;	
            z = z - z_reference;
            char buf[16];
            size_t n= snprintf(buf, sizeof(buf), "%1.3f ", z);
            scanline.append(buf, n);
            if(fabs(z) > max_delta) max_delta= fabs(z);
        }
        gc->stream->printf("%s\n", scanline.c_str());
    }
    gc->stream->printf("Max deviation from zero: %1.3f\n", max_delta);
    max_delta = fabs(max_z - min_z);
    gc->stream->printf("Max deviation between highest and lowest: %1.3f\n", max_delta);
    return true;
}

bool CartGridStrategy::pcb_cancelled() const
{
    return !pcb_map || THEKERNEL->is_halted() || THEKERNEL->is_aborted();
}

bool CartGridStrategy::pcb_ready() const
{
    return !pcb_cancelled() && THECONVEYOR->is_idle() && THEROBOT->is_homed_all_axes() && !THEROBOT->get_tool_not_calibrated()
        && !THEKERNEL->get_laser_mode() && zprobe->pcb_ready()
        && PcbReview::on_step(THEROBOT, Z_AXIS);
}

bool CartGridStrategy::at_pcb_clearance() const
{
    return pcb_ready()
        && fabsf(THEROBOT->get_axis_position(Z_AXIS) - (scan_clearance_z + THEKERNEL->eeprom_data->TLO)) < 0.002F;
}

bool CartGridStrategy::can_resume_pcb() const
{
    const auto& review = THEKERNEL->pcb_review;
    return !pcb_cancelled() && review.job && surface.can_resume(review.index, pcb_spread)
        && (surface.cursor == surface.nx*surface.ny || review.missed)
        && (review.recovery != PcbReview::point || at_pcb_clearance());
}

// G53 targets are serialized to three decimals. After a trigger Robot
// replaces those coordinates with the actual whole-step positions.
static bool pcb_at_xy(float x, float y)
{
    auto at = [](int axis, float target) {
        const float position = THEROBOT->get_axis_position(axis);
        const float scale = THEROBOT->actuators[axis]->get_steps_per_mm();
        return PcbReview::on_step(THEROBOT, axis)
            && (fabsf(position - target) <= 0.00055F || roundf(position * scale) == roundf(target * scale));
    };
    return at(X_AXIS, x) && at(Y_AXIS, y);
}

bool CartGridStrategy::measure_pcb(StreamOutput *stream, int index, const char *stage, float& value)
{
    const float x = x_start + surface.dx*(index%surface.nx), y = y_start + surface.dy*(index/surface.nx);
    const float tx = x - X_PROBE_OFFSET_FROM_EXTRUDER, ty = y - Y_PROBE_OFFSET_FROM_EXTRUDER;
    auto& review = THEKERNEL->pcb_review;
    auto failure = [&](const char *reason) {
        stream->printf("PCB guard %s target %.5f %.5f %.5f axis %.5f %.5f %.5f motor %.5f %.5f %.5f pin %d\n",
            reason, tx, ty, scan_clearance_z + THEKERNEL->eeprom_data->TLO,
            THEROBOT->get_axis_position(X_AXIS), THEROBOT->get_axis_position(Y_AXIS), THEROBOT->get_axis_position(Z_AXIS),
            THEROBOT->actuators[X_AXIS]->get_current_position(), THEROBOT->actuators[Y_AXIS]->get_current_position(),
            THEROBOT->actuators[Z_AXIS]->get_current_position(), zprobe->getProbeStatus());
        return reason;
    };
    if(!at_pcb_clearance()) {
        failure("before XY move");
        return false;
    }
    zprobe->coordinated_move(tx, ty, NAN, zprobe->getFastFeedrate()*4);
    if(!at_pcb_clearance() || !pcb_at_xy(tx, ty)) {
        failure("before descent");
        return false;
    }
    const uint32_t sx = THEROBOT->actuators[X_AXIS]->get_current_step();
    const uint32_t sy = THEROBOT->actuators[Y_AXIS]->get_current_step();
    const uint32_t sz = THEROBOT->actuators[Z_AXIS]->get_current_step();
    auto same_xy = [&]() {
        return THEROBOT->actuators[X_AXIS]->get_current_step() == sx && PcbReview::on_step(THEROBOT, X_AXIS)
            && THEROBOT->actuators[Y_AXIS]->get_current_step() == sy && PcbReview::on_step(THEROBOT, Y_AXIS);
    };
    auto in_position = [&]() {
        return at_pcb_clearance() && same_xy() && THEROBOT->actuators[Z_AXIS]->get_current_step() == sz;
    };
    const float limit = fminf(scan_height + 1.0F, zprobe->getMaxZ());
    if(!(limit > 0 && std::isfinite(limit))) return false;
    bool disagreement = false;
    const bool adaptive = review.adaptive && index > 0 && !strcmp(stage, "grid") && index != review.index;
    bool ok = pcb::measure(pcb_spread, value, [&](float& z) -> const char * {
        if(!in_position()) return failure("unsafe before touch");
        const float start = THEROBOT->get_axis_position(Z_AXIS);
        float travel = NAN;
        const bool hit = zprobe->run_probe_return(travel, zprobe->getSlowFeedrate(), limit, false, true);
        if(pcb_cancelled()) return "cancelled";
        if(!hit) {
            const float bottom = THEROBOT->get_axis_position(Z_AXIS);
            stream->printf("PCB miss travel %.4f limit %.4f pin %d\n", travel, limit, zprobe->getProbeStatus());
            if(!review.retry_misses || !review.job || index <= 0 || !surface.valid_reference(pcb_spread)
               || !pcb_ready() || !same_xy() || !pcb::completed_descent(start, bottom, travel, limit))
                return failure("unverified miss");
            // Retrace only the completed Z stroke. Never retry a descent here.
            zprobe->coordinated_move(NAN, NAN, start, zprobe->getSlowFeedrate());
        } else {
            z = scan_height - travel;
        }
        if(!same_xy()) return failure("XY changed");
        if(!PcbReview::on_step(THEROBOT, Z_AXIS) || THEROBOT->actuators[Z_AXIS]->get_current_step() != sz)
            return failure("Z return failed");
        if(zprobe->getProbeStatus()) return failure("probe not released");
        if(!in_position()) return failure("clearance or setup invalid");
        if(hit) return nullptr;
        missed_index = index;
        return "missed trigger";
    }, [&](const pcb::Samples& set, int retry, const char *reason) {
        pcb_retries += retry;
        disagreement = retry && std::isfinite(set.spread) && set.spread > pcb_spread;
        stream->printf("PCB %s X%.3f Y%.3f raw %.4f %.4f %.4f median %.4f spread %.4f retry %d %s\n",
                       stage, x, y, set.raw[0], set.raw[1], set.raw[2], set.median, set.spread, retry, reason);
    }, adaptive ? surface.expected_height(index) : NAN);
    if(!ok && disagreement && index > 0 && review.recoverable && in_position()) {
        value = NAN;
        return true;
    }
    return ok;
}

bool CartGridStrategy::hold_miss(StreamOutput *stream, int id)
{
    auto& review = THEKERNEL->pcb_review;
    const int i = missed_index;
    if(!review.retry_misses || !id || review.job != id || !at_pcb_clearance()
       || !surface.can_resume(i, pcb_spread)) return false;
    grid[i] = NAN;
    review.flag(i);
    review.missed = true;
    review.save_pose(THEROBOT);
    stream->printf("PCB MISS %d %d %u %.3f %.3f %d\r\n", id, i, review.revision,
                   x_start + surface.dx*(i%surface.nx), y_start + surface.dy*(i/surface.nx), surface.cursor);
    return true;
}

bool CartGridStrategy::probe_pcb(StreamOutput *stream, float height, int id)
{
    const int nx = current_grid_x_size, ny = current_grid_y_size;
    if(pcb_cancelled() || !findBed(x_start, y_start, height) || pcb_cancelled() || zprobe->getProbeStatus()) {
        stream->printf("PCB X%.3f Y%.3f fast find or release failed\n", x_start, y_start);
        return false;
    }
    pcb_retries = 0;
    scan_height = height;
    // Preserve the physical clearance across T0 removal and recalibration.
    scan_clearance_z = THEROBOT->get_axis_position(Z_AXIS) - THEKERNEL->eeprom_data->TLO;
    surface = pcb::Surface{grid, nx, ny, x_size/(nx-1), y_size/(ny-1)};
    missed_index = -1;
    return run_grid(stream, id, false);
}

bool CartGridStrategy::run_grid(StreamOutput *stream, int id, bool resume)
{
    auto measure = [&](int i, const char *stage, float& z) {
        return measure_pcb(stream, i, stage, z);
    };
    auto flag = [&](int i, float fit) {
        stream->printf("PCB suspect X%.3f Y%.3f offset %.4f fit %.4f\n",
                       x_start + surface.dx*(i%surface.nx), y_start + surface.dy*(i/surface.nx), grid[i], fit);
    };
    if(resume && !surface.verify_reference(pcb_spread, measure)) return false;
    const char *error = resume ? surface.continue_scan(pcb_spread, pcb_residual, measure, flag)
                               : surface.scan(pcb_spread, pcb_residual, measure, flag);
    if(missed_index > 0) return hold_miss(stream, id);
    if(error && !(surface.unresolved > 0 && THEKERNEL->pcb_review.recoverable)) {
        stream->printf("PCB rejected: %s\n", error);
        return false;
    }
    return finish_pcb(stream, id);
}

void CartGridStrategy::retry_pcb()
{
    auto& review = THEKERNEL->pcb_review;
    auto *stream = THEKERNEL->streams;
    const int id = review.job;
    const float clearance = scan_clearance_z + THEKERNEL->eeprom_data->TLO;
    const float start_z = THEROBOT->get_axis_position(Z_AXIS);
    if(review.recovery != PcbReview::checking || !can_resume_pcb() || !pcb_ready() || !review.same_pose(THEROBOT) ||
       !std::isfinite(clearance) || !(start_z >= clearance || at_pcb_clearance()) || THEKERNEL->get_atc_state() != ATC_NONE) {
        stream->printf("ERROR: PCB retry requires calibrated T0 and unchanged setup\r\n");
        reject_pcb();
        return;
    }
    // The ATC returns to the saved XY at machine clearance. Descend only
    // at the reference and compare against the original slow measurement.
    const bool saved = THEROBOT->disable_segmentation;
    THEROBOT->disable_segmentation = true;
    zprobe->coordinated_move(x_start - X_PROBE_OFFSET_FROM_EXTRUDER, y_start - Y_PROBE_OFFSET_FROM_EXTRUDER,
                             NAN, zprobe->getFastFeedrate()*4);
    auto reference_xy = [&]() {
        return pcb_at_xy(x_start - X_PROBE_OFFSET_FROM_EXTRUDER, y_start - Y_PROBE_OFFSET_FROM_EXTRUDER);
    };
    bool at_reference = pcb_ready() && reference_xy() && THEROBOT->get_axis_position(Z_AXIS) == start_z;
    if(at_reference) zprobe->coordinated_move(NAN, NAN, clearance, zprobe->getFastFeedrate());
    bool ok = at_reference && at_pcb_clearance() && reference_xy();
    if(ok && review.missed) ++pcb_retries;
    missed_index = -1;
    if(ok && surface.cursor < surface.nx*surface.ny) {
        ok = review.missed && surface.point_index() == review.index && run_grid(stream, id, true);
    } else if(ok) {
        ok = surface.retry(review.index, pcb_spread, pcb_residual, [&](int i, const char *stage, float& z) {
            return measure_pcb(stream, i, stage, z);
        });
        ok = missed_index > 0 ? hold_miss(stream, id) : ok && finish_pcb(stream, id);
    }
    THEROBOT->disable_segmentation = saved;
    if(!ok) {
        stream->printf("ERROR: PCB retry failed or reference changed. Start a fresh scan.\r\n");
        reject_pcb();
    }
}

bool CartGridStrategy::finish_pcb(StreamOutput *stream, int id)
{
    if(!at_pcb_clearance() || surface.cursor != surface.nx*surface.ny || !surface.valid_reference(pcb_spread)
       || !std::isfinite(surface.end) || fabsf(surface.end - surface.reference) > pcb_spread + 0.000001F) return false;
    auto& review = THEKERNEL->pcb_review;
    const int nx = surface.nx, ny = surface.ny;
    const int i = surface.suspect(pcb_residual);
    if(i >= 0) {
        if(!i || !review.recoverable || review.job != id) return false;
        if(!at_pcb_clearance()) return false;
        review.flag(i);
        review.missed = false;
        review.save_pose(THEROBOT);
        float z = surface.estimate(i, pcb_spread);
        if(z == grid[i]) z = NAN;
        stream->printf("PCB REPAIR %d %d %u %.3f %.3f %.4f %.4f %.4f\r\n",
                       id, i, review.revision, x_start + surface.dx*(i%nx), y_start + surface.dy*(i/nx),
                       surface.reference, grid[i], z);
        return true;
    }
    review.recovery = PcbReview::none;
    print_bed_level(stream);
    if(pcb_cancelled()) return false;
    THEROBOT->set_max_delta(surface.range());
    if(THEKERNEL->pcb_review.job) {
        if(!review.request(id)) return false;
        review.save_pose(THEROBOT);
        for(int i = 0; i < nx*ny; ++i) {
            stream->printf("PCB POINT %d %d %.4f\r\n", id, i, grid[i]);
        }
        stream->printf("PCB EDITABLE %d 1 %.4f %.4f %.4f %.4f\r\n", id, x_start, y_start, surface.dx, surface.dy);
        stream->printf("PCB REVIEW %d %d %d %.4f %.4f %d %d\r\n", id, nx, ny,
                       surface.reference, surface.end, pcb_retries, surface.rechecks);
    } else {
        setAdjustFunction(true);
    }
    return true;
}

bool CartGridStrategy::doProbe(Gcode *gc)
{
    bool use_wcs= false;
    gc->stream->printf("Rectangular Grid Probe...\n");

    // if R1 then force only_by_two_corners using current position for start point
    // R0 turns off two corners mode
    if(gc->has_letter('R')) {
        if(gc->get_int('R') == 1) {
            only_by_two_corners= true;
            use_wcs= true;
            gc->stream->printf("Leveling start, offset by XY\n");
        }else{
            only_by_two_corners= false;
        }
    }

    if(only_by_two_corners){
        if(gc->has_letter('X') && gc->has_letter('Y') && gc->has_letter('A') && gc->has_letter('B')){
            if(use_wcs) {
                float xo = gc->get_value('X'); // offset current start position
                float yo = gc->get_value('Y');
                // NOTE as we are positioning the probe we need to reverse offset for the probe offset
                this->x_start = THEROBOT->get_axis_position(X_AXIS) + xo + X_PROBE_OFFSET_FROM_EXTRUDER;
                this->y_start = THEROBOT->get_axis_position(Y_AXIS) + yo + Y_PROBE_OFFSET_FROM_EXTRUDER;
            }else{
                this->x_start = gc->get_value('X'); // override default probe start point
                this->y_start = gc->get_value('Y'); // override default probe start point
            }
            this->x_size = gc->get_value('A'); // override default probe width
            this->y_size = gc->get_value('B'); // override default probe length
        } else {
            gc->stream->printf("In only_by_two_corners mode all XYAB parameters needed\n");
            return false;
        }
    } else {
        if(gc->has_letter('X')) this->x_size = gc->get_value('X'); // override default probe width, will get saved
        if(gc->has_letter('Y')) this->y_size = gc->get_value('Y'); // override default probe length, will get saved
        this->x_start= 0;
        this->y_start= 0;
    }

    if(x_size == 0 || y_size == 0) {
        gc->stream->printf("ERROR: Probe Size cannot be 0\n");
        return false;
    }

    // Temporarily disable cartesian grid compensation during probing
    cartesian_grid_active = false;
    updateCompensationTransform();
    reset_bed_level();

    if(gc->has_letter('Q')) {
        float nx = gc->has_letter('I') ? gc->get_value('I') : configured_grid_x_size;
        float ny = gc->has_letter('J') ? gc->get_value('J') : configured_grid_y_size;
        float h = gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight();
        if(!(nx >= 3 && nx <= configured_grid_x_size && nx == floorf(nx) &&
             ny >= 3 && ny <= configured_grid_y_size && ny == floorf(ny) && h > 0 &&
             std::isfinite(h) && std::isfinite(x_start) && std::isfinite(y_start) &&
             std::isfinite(x_size) && std::isfinite(y_size))) {
            gc->stream->printf("Invalid PCB area, clearance or grid dimensions (minimum 3x3)\n");
            return false;
        }
        current_grid_x_size = nx;
        current_grid_y_size = ny;
        return probe_pcb(gc->stream, h, gc->get_int('Q'));
    }

    if(gc->has_letter('I')) current_grid_x_size = gc->get_value('I'); // override default grid x size
    if(gc->has_letter('J')) current_grid_y_size = gc->get_value('J'); // override default grid y size

    if((this->current_grid_x_size * this->current_grid_y_size)  > (this->configured_grid_x_size * this->configured_grid_y_size)){
        gc->stream->printf("Grid size (%d x %d = %d) bigger than configured (%d x %d = %d). Change configuration.\n",
                            this->current_grid_x_size, this->current_grid_y_size, this->current_grid_x_size*this->current_grid_x_size,
                            this->configured_grid_x_size, this->configured_grid_y_size, this->configured_grid_x_size*this->configured_grid_y_size);
        return false;
    }

    if (do_manual_attach) {
        // Move to the attachment point defined
        zprobe->coordinated_move( m_attach[0], m_attach[1], m_attach[2], zprobe->getFastFeedrate());

        gc->stream->printf(" ************************************************************\n");
        gc->stream->printf("     Ensure probe is attached and trigger probe when done\n");
        gc->stream->printf(" ************************************************************\n");

        while( !zprobe->getProbeStatus()) {
            if(THEKERNEL->is_halted()) return(false);
            THEKERNEL->call_event(ON_IDLE);
        }
    }

    // find bed, and leave probe probe_height above bed
    if(!findBed(x_start, y_start, gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight())) {
        gc->stream->printf("Finding bed failed, check the initial height setting\n");
        return false;
    }

    gc->stream->printf("Probe start ht: %0.3f mm, start MCS x,y: %0.3f,%0.3f, rectangular bed width,height in mm: %0.3f,%0.3f, grid size: %dx%d\n", gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight(),
    		x_start, y_start, x_size, y_size, current_grid_x_size, current_grid_y_size);

    // do first probe at start point
    float mm;
    if(!zprobe->doProbeAt(mm, this->x_start - X_PROBE_OFFSET_FROM_EXTRUDER, this->y_start - Y_PROBE_OFFSET_FROM_EXTRUDER)) return false;
    float z_reference = (gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight()) - mm; // this should be zero
    gc->stream->printf("probe at 0,0 is %1.3f mm\n", z_reference);

    // keep track of worst case delta
    float max_delta= fabs(z_reference);
    float max_z = z_reference;
    float min_z = z_reference;

    // probe all the points of the grid
    for (int yCount = 0; yCount < this->current_grid_y_size; yCount++) {
        float yProbe = this->y_start + (this->y_size / (this->current_grid_y_size - 1)) * yCount;
        int xStart, xStop, xInc;
        if (yCount % 2) {
            xStart = this->current_grid_x_size - 1;
            xStop = -1;
            xInc = -1;
        } else {
            xStart = 0;
            xStop = this->current_grid_x_size;
            xInc = 1;
        }

        for (int xCount = xStart; xCount != xStop; xCount += xInc) {
            float xProbe = this->x_start + (this->x_size / (this->current_grid_x_size - 1)) * xCount;

            if(!zprobe->doProbeAt(mm, xProbe - X_PROBE_OFFSET_FROM_EXTRUDER, yProbe - Y_PROBE_OFFSET_FROM_EXTRUDER)){
                return false;
            }

            float measured_z = (gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight()) - mm; // this is the delta z from bed at 0,0
            max_z = (measured_z > max_z ) ? measured_z : max_z;
            min_z = (measured_z < min_z ) ? measured_z : min_z;	
            measured_z = measured_z - z_reference;
            gc->stream->printf("DEBUG: X%1.3f, Y%1.3f, Z%1.3f\n", xProbe, yProbe, measured_z);
            grid[xCount + (this->current_grid_x_size * yCount)] = measured_z;
            if(fabs(measured_z) > max_delta) max_delta= fabs(measured_z);
        }
    }

    print_bed_level(gc->stream);

    gc->stream->printf("Max deviation from zero: %1.3f\n", max_delta);
    max_delta = fabs(max_z - min_z);
    gc->stream->printf("Max deviation between highest and lowest: %1.3f\n", max_delta);

    if (do_manual_attach) {
        // Move to the attachment point defined for removal of probe
        zprobe->coordinated_move( m_attach[0], m_attach[1], m_attach[2], zprobe->getFastFeedrate());

        gc->stream->printf(" ********************\n");
        gc->stream->printf("     Remove probe\n");
        gc->stream->printf(" ********************\n");
    }

    cartesian_grid_active = true;
    updateCompensationTransform();

    THEROBOT->set_max_delta(max_delta);

    return true;
}

void CartGridStrategy::doCompensation(float *target, bool inverse, bool debug)
{
    // First handle flex compensation if active (applied first as requested)
    if(flex_compensation_active && flex_compensation_data != nullptr && flex_current_x_points > 0) {
        // Convert constants to integers (multiply by 10000 for fixed-point arithmetic)
        int rod_distance_int = 900000;
        int triangle_y_int = 900000;            // Y distance between the plane through both rods to the center of the spindle (90.0 * 10000)
        int machine_offset_z_int = 510000;      // Z distance between the centerplane between the rods and the end of the spindle (51.0 * 10000)
        int sensor_machine_z_int = -1153400;   // Z machine coordinate if the tool length would be 0 (-115.36 * 10000)
        int refmz_int = (int)(THEKERNEL->eeprom_data->REFMZ * 10000.0f);                  
        int TLO_int = (int)(THEKERNEL->eeprom_data->TLO * 10000.0f);
        float interpolated_delta = 0.0;

        // Convert target Z to integer for calculation
        int target_z_int = (int)(target[Z_AXIS] * 10000.0f);
        int triangle_z_int = abs(target_z_int) + machine_offset_z_int + TLO_int + refmz_int - sensor_machine_z_int;
        float triangle_length_float = sqrtf((triangle_y_int / 10000.0f) * (triangle_y_int / 10000.0f) + (triangle_z_int / 10000.0f) * (triangle_z_int / 10000.0f));
        float y_rot = 0.0;
        float z_rot = 0.0;
        float z_trans = 0.0;

        // Check if target is within flex compensation range
        if (target[X_AXIS] >= flex_x_start && target[X_AXIS] <= flex_x_start + flex_x_size) {
            // Calculate grid spacing using integers
            int flex_x_size_int = (int)(flex_x_size * 10000.0f);
            int grid_spacing_int = flex_x_size_int / (flex_current_x_points - 1);
            
            // Find which grid segment the target falls into
            int target_x_int = (int)(target[X_AXIS] * 10000.0f);
            int flex_x_start_int = (int)(flex_x_start * 10000.0f);
            int relative_x_int = target_x_int - flex_x_start_int;
            int grid_index = relative_x_int / grid_spacing_int;
            
            // Clamp grid_index to valid range
            if (grid_index >= flex_current_x_points - 1) {
                grid_index = flex_current_x_points - 2;  // Use last segment
            }
            if (grid_index < 0) {
                grid_index = 0;  // Use first segment
            }
            
            // Calculate interpolation factor using integers
            int grid_x_low_int = flex_x_start_int + grid_index * grid_spacing_int;
            int grid_x_high_int = flex_x_start_int + (grid_index + 1) * grid_spacing_int;
            int t_numerator = target_x_int - grid_x_low_int;
            int t_denominator = grid_x_high_int - grid_x_low_int;
            
            // Calculate interpolation factor t (0 to 10000 for 0.0 to 1.0)
            int t_int = 0;
            if (t_denominator != 0) {
                t_int = (t_numerator * 10000) / t_denominator;
            }
            
            // Clamp t_int to [0, 10000] range
            if (t_int < 0) t_int = 0;
            if (t_int > 10000) t_int = 10000;
            
            // Linear interpolation between two grid points using integers
            float delta_low = flex_compensation_data[grid_index];
            float delta_high = flex_compensation_data[grid_index + 1];
            interpolated_delta = delta_low + (t_int / 10000.0f) * (delta_high - delta_low);
            if (loaded_flex_compensation_version == (float)(FLEX_COMPENSATION_VERSION)) {
                z_trans = flex_compensation_data[grid_index + flex_current_x_points] + (t_int / 10000.0f) * (flex_compensation_data[grid_index + flex_current_x_points + 1] - flex_compensation_data[grid_index + flex_current_x_points]);
            }
        }else{
            if(target[X_AXIS] < this->flex_x_start){
                interpolated_delta = flex_compensation_data[0];
                if (loaded_flex_compensation_version == (float)(FLEX_COMPENSATION_VERSION)) {
                    z_trans = flex_compensation_data[flex_current_x_points];
                }
            }else{
                interpolated_delta = flex_compensation_data[flex_current_x_points - 1];
                if (loaded_flex_compensation_version == (float)(FLEX_COMPENSATION_VERSION)) {
                    z_trans = flex_compensation_data[flex_current_x_points - 1 + flex_current_x_points];
                }
            }
        }
        if (loaded_flex_compensation_version == 1.0f && !flex_z_measurement_active) {
            z_trans = -0.5f * interpolated_delta * (rod_distance_int / (2.0f *10000.0f));
        }else if(flex_z_measurement_active) {
            z_trans = 0.0f;
        }

        // The data has been normalized to a radius of 1.0 so we need to multiply by the triangle length to get the actual distance for the rotational components
        interpolated_delta = interpolated_delta * triangle_length_float;

        // rotational component
        y_rot = cos(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * interpolated_delta;
        z_rot = -1.0f * sin(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * interpolated_delta;

        if (inverse) {
            target[Y_AXIS] = target[Y_AXIS] - y_rot;
            target[Z_AXIS] = target[Z_AXIS] - z_rot - z_trans;
        } else {
            target[Y_AXIS] = target[Y_AXIS] + y_rot;
            target[Z_AXIS] = target[Z_AXIS] + z_rot + z_trans;
        }
    }

    // Then handle cartesian grid compensation if active (applied to flex-compensated coordinates)
    if(cartesian_grid_active && !isnan(grid[0])) {
        // Adjust print surface height by linear interpolation over the bed_level array.
        // offset scale: 1 for default (use offset as is)
        float scale = 1.0;
        if (!isnan(this->damping_interval)) {
            // if the height is below our compensation limit:
            if(target[Z_AXIS] <= this->height_limit) {
                // scale the offset as necessary:
                if(target[Z_AXIS] >= this->dampening_start) {
                    scale = (1.0 - ((target[Z_AXIS] - this->dampening_start) / this->damping_interval));
                } // else leave scale at 1.0;
            } else {
                return; // if Z is higher than max, no compensation
            }
        }

        // find min/maxes, and handle the case where size is negative (assuming this is possible? Legacy code supported this)
        float min_x = std::min(this->x_start, this->x_start + this->x_size);
        float max_x = std::max(this->x_start, this->x_start + this->x_size);
        float min_y = std::min(this->y_start, this->y_start + this->y_size);
        float max_y = std::max(this->y_start, this->y_start + this->y_size);

        // clamp the input to the bounds of the compensation grid
        // if a point is beyond the bounds of the grid, it will get the offset of the closest grid point
        //    float x_target = std::min(std::max(target[X_AXIS], min_x), max_x);
        //    float y_target = std::min(std::max(target[Y_AXIS], min_y), max_y);

        // change to set offset = 0 if a point is beyond the bounds of the grid
        float x_target = target[X_AXIS];
        float y_target = target[Y_AXIS];
        if (x_target < min_x - 0.001 || x_target > max_x + 0.001 || y_target < min_y - 0.001 || y_target > max_y + 0.001) {
            // Continue to flex compensation even if cartesian grid is out of bounds
        } else {
            // we need to make sure that floor_x and floor_y are always < grid_size-1
            float grid_x = std::max(0.001F, std::min(this->current_grid_x_size - 1.001F, (x_target - this->x_start) / (this->x_size / (this->current_grid_x_size - 1))));
            float grid_y = std::max(0.001F, std::min(this->current_grid_y_size - 1.001F, (y_target - this->y_start) / (this->y_size / (this->current_grid_y_size - 1))));
            int floor_x = floorf(grid_x);
            int floor_y = floorf(grid_y);
            float ratio_x = grid_x - floor_x;
            float ratio_y = grid_y - floor_y;
            float z1 = grid[(floor_x) + ((floor_y) * this->current_grid_x_size)];
            float z2 = grid[(floor_x) + ((floor_y + 1) * this->current_grid_x_size)];
            float z3 = grid[(floor_x + 1) + ((floor_y) * this->current_grid_x_size)];
            float z4 = grid[(floor_x + 1) + ((floor_y + 1) * this->current_grid_x_size)];
            float left = (1 - ratio_y) * z1 + ratio_y * z2;
            float right = (1 - ratio_y) * z3 + ratio_y * z4;
            float offset = (1 - ratio_x) * left + ratio_x * right;

            // handle case where the grid was incomplete (should never happen)
            if(!isnan(offset)) {
                if (inverse) {
                    target[Z_AXIS] -= offset * scale;
                } else {
                    target[Z_AXIS] += offset * scale;
                }
            }
        }
    }

    if (debug) {
        THEKERNEL->streams->printf("//DEBUG: NEW TARGET: %f, %f, %f\n", target[0], target[1], target[2]);
        if(flex_compensation_active) {
            THEKERNEL->streams->printf("//DEBUG: Flex compensation active (applied first)\n");
        }
        if(cartesian_grid_active && !isnan(grid[0])) {
            THEKERNEL->streams->printf("//DEBUG: Cartesian grid compensation active (applied to flex-compensated coordinates)\n");
        }
    }
}


// Print calibration results for plotting or manual frame adjustment.
void CartGridStrategy::print_bed_level(StreamOutput *stream, bool short_output)
{
    if(!human_readable){
        for (int y = 0; y < current_grid_y_size; y++) {
            for (int x = 0; x < current_grid_x_size; x++) {
                stream->printf("%1.4f ", grid[x + (current_grid_x_size * y)]);
            }
            stream->printf("\n");
        }
    } else {

        int xStart = (x_size>0) ? 0 : (current_grid_x_size - 1);
        int xStop = (x_size>0) ? current_grid_x_size : -1;
        int xInc = (x_size>0) ? 1: -1;

        int yStart = (y_size<0) ? 0 : (current_grid_y_size - 1);
        int yStop = (y_size<0) ? current_grid_y_size : -1;
        int yInc = (y_size<0) ? 1: -1;

        stream->printf("Cartesian grid: %s", cartesian_grid_active ? "active" : "inactive");
        if(cartesian_grid_active) {
            stream->printf(", max_delta %.5f", THEROBOT->get_max_delta());
        }
        stream->printf("\n");
        stream->printf("MCS grid bounds: X%.4f Y%.4f -> X%.4f Y%.4f\n", x_start, y_start, x_start+x_size, y_start+y_size);

        if (!short_output) {
            for (int y = yStart; y != yStop; y += yInc) {
                stream->printf(":%10.4f|", y * (y_size / (current_grid_y_size - 1)));
                for (int x = xStart; x != xStop; x += xInc) {
                    stream->printf("%10.4f ",  grid[x + (current_grid_x_size * y)]);
                }
                stream->printf("\n");
            }
            stream->printf(":           ");
            for (int x = xStart; x != xStop; x += xInc) {
                stream->printf("-----+-----");
            }
            stream->printf("\n");
            stream->printf(":           ");
            for (int x = xStart; x != xStop; x += xInc) {
                stream->printf("%10.4f ",  x * (x_size / (current_grid_x_size - 1)));
            }
            stream->printf("\n");
        }

    }

}

void CartGridStrategy::reset_bed_level()
{
    pcb_readback_only = false;
    for (int y = 0; y < current_grid_y_size; y++) {
        for (int x = 0; x < current_grid_x_size; x++) {
            grid[x + (current_grid_x_size * y)] = NAN;
        }
    }
    THEROBOT->set_max_delta(0.0);
}

// Flex compensation methods
bool CartGridStrategy::doFlexMeasurement(Gcode *gc)
{
    gc->stream->printf("Reset old flex compensation data...\n");
    reset_flex_compensation();

    // Parse G33 parameters
    float y_coordinate = 0.0F;
    int num_points = 0;

    if(gc->has_letter('Y')) {
        y_coordinate = gc->get_value('Y');
    } else {
        gc->stream->printf("ERROR: Y parameter required for G33\n");
        return false;
    }

    if(gc->has_letter('X')) {
        this->flex_x_size = gc->get_value('X');
    } else {
        gc->stream->printf("ERROR: X parameter required for G33\n");
        return false;
    }

    if(gc->has_letter('I')) {
        num_points = gc->get_value('I');
        flex_current_x_points = num_points;
    } else {
        gc->stream->printf("ERROR: I parameter required for G33\n");
        return false;
    }

    int repeat = 1;
    if(gc->has_letter('L') && gc->get_int('L') > 1) {
        repeat = gc->get_value('L');
    }

    if(this->flex_x_size <= 0 || num_points <= 0) {
        gc->stream->printf("ERROR: X and I parameters must be positive\n");
        return false;
    }

    // Validate that num_points matches flex_x_points
    if(num_points > flex_x_points) {
        gc->stream->printf("ERROR: I parameter (%d) must not be greater than flex_x_points (%d)\n", num_points, flex_x_points);
        return false;
    }

    // Get current machine position
    float current_x = THEROBOT->get_axis_position(X_AXIS);
    float current_y = THEROBOT->get_axis_position(Y_AXIS);
    float current_z = THEROBOT->get_axis_position(Z_AXIS);

    int rod_distance_int = 900000;
    int machine_offset_z_int = 510000;      // Z distance between the centerplane between the rods and the end of the spindle (51.0 * 10000)
    int sensor_machine_z_int = -1153400;   // Z machine coordinate if the tool length would be 0 (-115.36 * 10000)
    int refmz_int = (int)(THEKERNEL->eeprom_data->REFMZ * 10000.0f);                  
    int TLO_int = (int)(THEKERNEL->eeprom_data->TLO * 10000.0f);

    int triangle_y_int = 900000;            // Y distance between the plane through both rods to the center of the spindle (90.0 * 10000)
    int triangle_z_int = abs(current_z * 10000.0f	) + machine_offset_z_int + TLO_int + refmz_int - sensor_machine_z_int;
    float triangle_length_float = sqrtf((triangle_y_int / 10000.0f) * (triangle_y_int / 10000.0f) + (triangle_z_int / 10000.0f) * (triangle_z_int / 10000.0f));

    this->flex_x_start = current_x;

    gc->stream->printf("Starting flex measurement at current position: X%1.3f Y%1.3f Z%1.3f\n", current_x, current_y, current_z);

    // First measurement as reference
    float reference_y = 0.0F;

    // Calculate X step size
    float x_step = this->flex_x_size / (num_points - 1);

    zprobe->init_parameters_and_out_coords();
    // Set up probe parameters for Y-axis probing
    probe_parameters& params = zprobe->get_probe_parameters();
    params.y_axis_distance = y_coordinate;
    params.feed_rate = (gc->has_letter('F')) ? gc->get_value('F') : 600;
    params.rapid_rate = (gc->has_letter('R')) ? gc->get_value('R') : 800;
    
    for(int r = 1; r <= repeat; r++) {
        zprobe->coordinated_move(current_x, current_y, NAN, params.rapid_rate / 60);
        // Probe at each point along X-axis
        for(int i = 0; i < num_points; i++) {
            if(THEKERNEL->is_halted()) {
                gc->stream->printf("ERROR: Halted during flex measurement\n");
                return false;
            }
            float probe_x = current_x + (i * x_step);
            zprobe->coordinated_move(probe_x, NAN, NAN, params.rapid_rate / 60);
            
            // Use ZProbe's internal fast_slow_probe_sequence for Y-axis
            if (!zprobe->fast_slow_probe_sequence_public(Y_AXIS, 1)) return false;
            
            // Get the result from ZProbe's output coordinates
            xy_output_coordinates& coords = zprobe->get_output_coordinates();
            float measured_y = coords.y_positive_y_out;
            
            if(isnan(measured_y)) {
                gc->stream->printf("ERROR: Failed to probe at point %d\n", i);
                return false;
            }
            
            if (i == 0){
                reference_y = measured_y;
            }
            // Calculate delta from reference
            float delta = measured_y - reference_y;
            if (r > 1) {
                flex_compensation_data[i] = (delta / (triangle_length_float * cos(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))))) / r + flex_compensation_data[i] * (r - 1) / r;
            }else{
                flex_compensation_data[i] = delta / (triangle_length_float * cos(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))));
            }
            
            gc->stream->printf("RUN: %d | POINT: %d | X: %1.3f | PROBED Y: %1.3f, DELTA Y: %1.3f\n", r, i, probe_x, measured_y, delta);
        }
    }
    if (repeat > 1) {
        gc->stream->printf("--- Average flex compensation data (x, (y+z)) ---\n");
    }else{
        gc->stream->printf("--- Flex compensation data (x, (y+z)) ---\n");
    }
    for (int i = 0; i < flex_current_x_points; i++) {
        gc->stream->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (num_points - 1))), flex_compensation_data[i] * triangle_length_float);
    }
    if (repeat > 1) {
        gc->stream->printf("--- Average delta Y measurement (x, y) ---\n");
    }else{
        gc->stream->printf("--- Delta Y measurement (x, y) ---\n");
    }
    for (int i = 0; i < flex_current_x_points; i++) {
        gc->stream->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (num_points - 1))), flex_compensation_data[i] * cos(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * triangle_length_float);
    }
    if (repeat > 1) {
        gc->stream->printf("--- Average delta Z calculation (x, z) ---\n");
    }else{
        gc->stream->printf("--- Delta Z calculation (x, z) ---\n");
    }
    for (int i = 0; i < flex_current_x_points; i++) {
        gc->stream->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (num_points - 1))), flex_compensation_data[i] * sin(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * triangle_length_float + (flex_compensation_data[i] * (rod_distance_int / 10000.0f)));
    }

    flex_compensation_active = true;
    loaded_flex_compensation_version = 1.0f;
    updateCompensationTransform();
    gc->stream->printf("Flex measurement completed and activated\n");
    return true;
}

bool CartGridStrategy::doFlexZMeasurement(Gcode *gc)
{
    if(flex_compensation_data == nullptr) {
        return false;
    }
    // G34 uses the X grid of active flex compensation, or else of the stored flex data, so a Y
    // profile from G33 is kept. X and I define a new grid from the current X, like G33, when
    // there is no flex data or it holds only a Z profile; then only the Z profile is applied.
    bool was_active = flex_compensation_active;
    // after an input error flex compensation stays as it was: stored data loaded only for its grid
    // is dropped again
    auto input_error = [this, was_active]() {
        if(!was_active && flex_compensation_active) reset_flex_compensation();
        return false;
    };
    bool new_grid = false;
    if(!flex_compensation_active) {
        bool stored = false;
#if !defined(NO_SD_CARD)
        FILE *fp = fwfs::fopen(FLEX_COMPENSATION_FILE, "r");
        if(fp != NULL) {
            fwfs::fclose(fp);
            stored = true;
        }
#endif
        if(stored) {
            if(!load_flex_compensation_data(gc->stream)) {
                gc->stream->printf("ERROR: Stored flex data could not be loaded. Delete it with M380.4 to start a new grid\n");
                return false;
            }
        } else {
            new_grid = true;
        }
    }
    if(!new_grid && (gc->has_letter('X') || gc->has_letter('I'))) {
        bool y_profile = false;
        for(int i = 0; i < flex_current_x_points; i++) {
            if(flex_compensation_data[i] != 0.0F) {
                y_profile = true;
                break;
            }
        }
        if(y_profile) {
            gc->stream->printf("ERROR: The flex data has a Y profile from G33, its grid cannot be changed. Run G34 without X and I or run G33 again with the desired grid size\n");
            return input_error();
        }
        new_grid = true;
    }
    if(new_grid) {
        if(!gc->has_letter('X') || !gc->has_letter('I')) {
            gc->stream->printf("ERROR: X and I are required for G34 without flex data\n");
            return input_error();
        }
        float size = gc->get_value('X');
        int points = gc->get_int('I');
        if(size <= 0.0F || points < 2 || points > flex_x_points) {
            gc->stream->printf("ERROR: X must be positive and I between 2 and %d\n", flex_x_points);
            return input_error();
        }
        reset_flex_compensation();
        flex_x_start = THEROBOT->get_axis_position(X_AXIS);
        flex_x_size = size;
        flex_current_x_points = points;
    } else if(flex_current_x_points < 2 || flex_x_size <= 0.0F) {
        gc->stream->printf("ERROR: Load flex grid (M380.3) or run G33 before G34\n");
        return input_error();
    } else {
        gc->stream->printf("Using the X grid of the current flex data\n");
    }

    int repeat = 1;
    if(gc->has_letter('L') && gc->get_int('L') > 1) {
        repeat = (int)gc->get_value('L');
    }

    float probe_y = THEROBOT->get_axis_position(Y_AXIS);
    float x_step = flex_x_size / (flex_current_x_points - 1);
    float rapid = (gc->has_letter('R')) ? gc->get_value('R') : 800;

    zprobe->init_parameters_and_out_coords();

    gc->stream->printf("Flex Z bed probe along X: start X=%1.3f span=%1.3f points=%d probe Y=%1.3f\n",
                       flex_x_start, flex_x_size, flex_current_x_points, probe_y);
    gc->stream->printf("// Index 0 skipped (no bed); ref at i=1; Z[0] extrapolated from Z[1],Z[2] if I>=3\n");

    float z_reference = 0.0F;
    float mm = 0.0F;

    // a halt or failed probe leaves partial data. Flex compensation that was off stays off. Active
    // flex compensation goes back to the stored flex data, or is discarded when nothing is stored.
    auto abandon = [this, gc, was_active]() {
        flex_z_measurement_active = false;
        if(!was_active) {
            reset_flex_compensation();
            gc->stream->printf("Flex compensation stays off\n");
            return;
        }
        bool stored = false;
#if !defined(NO_SD_CARD)
        FILE *fp = fwfs::fopen(FLEX_COMPENSATION_FILE, "r");
        if(fp != NULL) {
            fwfs::fclose(fp);
            stored = true;
        }
#endif
        if(stored && load_flex_compensation_data(gc->stream)) {
            gc->stream->printf("Stored flex data restored\n");
        } else {
            reset_flex_compensation();
            gc->stream->printf("Flex data discarded\n");
        }
    };

    flex_z_measurement_active = true;
    for(int r = 1; r <= repeat; r++) {
        for(int i = 1; i < flex_current_x_points; i++) {
            if(THEKERNEL->is_halted()) {
                gc->stream->printf("ERROR: Halted during flex Z measurement\n");
                abandon();
                return false;
            }
            float probe_x = flex_x_start + (i * x_step);
            zprobe->coordinated_move(probe_x, probe_y, NAN, rapid / 60);
            if(!zprobe->doProbeAt(mm, probe_x, probe_y)) {
                gc->stream->printf("ERROR: Z probe failed at point %d\n", i);
                abandon();
                return false;
            }
            float z_abs = (gc->has_letter('H') ? gc->get_value('H') : zprobe->getProbeHeight()) - mm;
            if(i == 1) {
                z_reference = z_abs;
            }
            float delta = z_abs - z_reference;
            if(r > 1) {
                flex_compensation_data[i + flex_current_x_points] = delta / (float)r + flex_compensation_data[i + flex_current_x_points] * (float)(r - 1) / (float)r;
            } else {
                flex_compensation_data[i + flex_current_x_points] = delta;
            }
            gc->stream->printf("RUN: %d | POINT: %d | X: %1.3f | DELTA Z: %1.3f\n", r, i, probe_x, delta);
        }
    }

    // Option 2: same grid as Y; index 0 not probed — linear extrapolation along X using samples at i=1 and i=2
    // delta[i] = z_i - z_ref with z_ref at i=1 => delta[0] = z0 - z1 = (2*z1 - z2) - z1 = z1 - z2 = -delta[2]
    if(flex_current_x_points >= 3) {
        float d2 = flex_compensation_data[2 + flex_current_x_points];
        flex_compensation_data[0 + flex_current_x_points] = -d2;
        gc->stream->printf("// Z[0] extrapolated: delta[0] = -delta[2] (%1.4f)\n", flex_compensation_data[flex_current_x_points]);
    } else {
        flex_compensation_data[0 + flex_current_x_points] = 0.0F;
        gc->stream->printf("// Z[0] set to 0 (need I>=3 for extrapolation from Z[1],Z[2])\n");
    }

    gc->stream->printf("--- Flex Z delta vs point 1 (machine X, delta Z mm) ---\n");
    for(int i = 0; i < flex_current_x_points; i++) {
        gc->stream->printf("%1.3f, %1.3f\n", flex_x_start + (i * x_step), flex_compensation_data[i + flex_current_x_points]);
    }
    flex_z_measurement_active = false;
    loaded_flex_compensation_version = (float)(FLEX_COMPENSATION_VERSION);
    if(new_grid) {
        flex_compensation_active = true;
        updateCompensationTransform();
    }
    return true;
}

void CartGridStrategy::print_flex_compensation_data(StreamOutput *stream)
{
    if (!flex_compensation_active) {
        stream->printf("error: Flex compensation is not active\n");
        return;
    }

    // Get current machine position
    float current_z = THEROBOT->get_axis_position(Z_AXIS);
    
    int machine_offset_z_int = 510000;      // Z distance between the centerplane between the rods and the end of the spindle (51.0 * 10000)
    int sensor_machine_z_int = -1153400;   // Z machine coordinate if the tool length would be 0 (-115.36 * 10000)
    int refmz_int = (int)(THEKERNEL->eeprom_data->REFMZ * 10000.0f);                  
    int TLO_int = (int)(THEKERNEL->eeprom_data->TLO * 10000.0f);
 
    int triangle_y_int = 900000;            // Y distance between the plane through both rods to the center of the spindle (90.0 * 10000)
    int triangle_z_int = abs(current_z * 10000.0f	) + machine_offset_z_int + TLO_int + refmz_int - sensor_machine_z_int;

    float triangle_length_float = sqrtf((triangle_y_int / 10000.0f) * (triangle_y_int / 10000.0f) + (triangle_z_int / 10000.0f) * (triangle_z_int / 10000.0f));

    THEKERNEL->streams->printf("Flex compensation version: v%1.3f\n", loaded_flex_compensation_version);

    THEKERNEL->streams->printf("--- Average flex compensation data (x, (y+z)) ---\n");
    for (int i = 0; i < flex_current_x_points; i++) {
        THEKERNEL->streams->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (flex_current_x_points - 1))), flex_compensation_data[i] * triangle_length_float);
    }
    
    THEKERNEL->streams->printf("--- Average delta Y measurement at current Z height (x, y) ---\n");

    for (int i = 0; i < flex_current_x_points; i++) {
        THEKERNEL->streams->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (flex_current_x_points - 1))), flex_compensation_data[i] * cos(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * triangle_length_float);
    }
    
    THEKERNEL->streams->printf("--- Average delta Z_rotational calculation at current Z height (x, z) ---\n");
    for (int i = 0; i < flex_current_x_points; i++) {
        THEKERNEL->streams->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (flex_current_x_points - 1))), flex_compensation_data[i] * sin(atan((triangle_y_int / 10000.0f) / (triangle_z_int / 10000.0f))) * triangle_length_float);
    }

    if (loaded_flex_compensation_version == (float)(FLEX_COMPENSATION_VERSION)) {
        THEKERNEL->streams->printf("--- Flex Z measurement data (x, z) ---\n");
        for (int i = 0; i < flex_current_x_points; i++) {
            THEKERNEL->streams->printf("%1.3f, %1.3f\n", this->flex_x_start + (i * (this->flex_x_size / (flex_current_x_points - 1))), flex_compensation_data[i + flex_current_x_points]);
        }
    }
    return;
}

void CartGridStrategy::save_flex_compensation_data(StreamOutput *stream)
{
#if defined(NO_SD_CARD)
    stream->printf("ERROR: File storage is not available on this machine\n");
    return;
#else
    // Check if we have valid compensation data to save
    if(flex_compensation_data == nullptr || flex_current_x_points == 0) {
        stream->printf("error: No flex compensation data to save\n");
        return;
    }

    if(flex_current_x_points > flex_x_points) {
        stream->printf("error: Invalid flex grid size\n");
        return;
    }

    bool has_valid_data = false;
    for(int i = 0; i < flex_current_x_points * 2; i++) {
        if(!isnan(flex_compensation_data[i])) {
            has_valid_data = true;
            break;
        }
    }
    
    if(!has_valid_data) {
        stream->printf("error: No valid flex compensation data to save\n");
        return;
    }

    FILE *fp = fwfs::fopen(FLEX_COMPENSATION_FILE, "w");
    if(fp == NULL) {
        stream->printf("error: Failed to open flex compensation file %s\n", FLEX_COMPENSATION_FILE);
        return;
    }

    // Write version (float)
    if(fwfs::fwrite(&loaded_flex_compensation_version, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to write version\n");
        fwfs::fclose(fp);
        return;
    }

    // Write flex_x_start (float)
    if(fwfs::fwrite(&flex_x_start, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to write flex_x_start\n");
        fwfs::fclose(fp);
        return;
    }

    // Write flex_current_grid_x_size (uint8_t)
    if(fwfs::fwrite(&flex_current_x_points, sizeof(uint8_t), 1, fp) != 1) {
        stream->printf("error: Failed to write flex_current_grid_x_size\n");
        fwfs::fclose(fp);
        return;
    }

    // Write flex_x_size (float)
    if(fwfs::fwrite(&flex_x_size, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to write flex_x_size\n");
        fwfs::fclose(fp);
        return;
    }

    for(int i = 0; i < flex_current_x_points * 2; i++) {
        if(fwfs::fwrite(&flex_compensation_data[i], sizeof(float), 1, fp) != 1) {
            stream->printf("error: Failed to write flex data at index %d\n", i);
            fwfs::fclose(fp);
            return;
        }
    }

    stream->printf("Flex compensation data saved to %s (format v%d)\n", FLEX_COMPENSATION_FILE, FLEX_COMPENSATION_VERSION);
    stream->printf("Saved: flex_x_start=%.3f, flex_grid_size=%d, flex_x_size=%.3f\n", 
                   flex_x_start, flex_current_x_points, flex_x_size);
    fwfs::fclose(fp);
#endif
}

bool CartGridStrategy::load_flex_compensation_data(StreamOutput *stream)
{
#if defined(NO_SD_CARD)
    stream->printf("ERROR: File storage is not available on this machine\n");
    return false;
#else
    if (THEKERNEL->is_flex_compensation_load_error() == 2) {
        stream->printf("ERROR: Configured flex compensation size too big. Max size is 30\n");
        return false;
    }

    FILE *fp = fwfs::fopen(FLEX_COMPENSATION_FILE, "r");
    if(fp == NULL) {
        stream->printf("error: Failed to open flex compensation file %s\n", FLEX_COMPENSATION_FILE);
        return false;
    }

    float load_flex_x_start;
    uint8_t load_flex_current_x_points;
    float load_flex_x_size;

    // Read version (float)
    if(fwfs::fread(&loaded_flex_compensation_version, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to read version\n");
        fwfs::fclose(fp);
        return false;
    }

    if(loaded_flex_compensation_version > (float)(FLEX_COMPENSATION_VERSION) || loaded_flex_compensation_version < 0) {
        if(loaded_flex_compensation_version > 0) {
            stream->printf("error: Invalid flex compensation version | Expected: %f, Found: %f\n", (float)(FLEX_COMPENSATION_VERSION), loaded_flex_compensation_version);
        }else{
            stream->printf("error: Invalid flex compensation version\n");
        }
        stream->printf("error: Please delete the flex compensation file (M380.4) and run the flex compensation measurement again\n");
        fwfs::fclose(fp);
        return false;
    }

    // Read flex_x_start (float)
    if(fwfs::fread(&load_flex_x_start, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to read flex_x_start\n");
        fwfs::fclose(fp);
        return false;
    }

    // Read flex_current_grid_x_size (uint8_t)
    if(fwfs::fread(&load_flex_current_x_points, sizeof(uint8_t), 1, fp) != 1) {
        stream->printf("error: Failed to read flex_current_grid_x_size\n");
        fwfs::fclose(fp);
        return false;
    }

    // Validate grid size
    if(load_flex_current_x_points > flex_x_points) {
        stream->printf("error: Loaded flex grid size %d exceeds maximum configured size %d\n", 
                      load_flex_current_x_points, flex_x_points);
        fwfs::fclose(fp);
        return false;
    }

    // Read flex_x_size (float)
    if(fwfs::fread(&load_flex_x_size, sizeof(float), 1, fp) != 1) {
        stream->printf("error: Failed to read flex_x_size\n");
        fwfs::fclose(fp);
        return false;
    }

    // Reset compensation data to NAN
    reset_flex_compensation();
    if (loaded_flex_compensation_version == 1.0f) {
        // Load compensation data for the actual grid size used
        for(int i = 0; i < load_flex_current_x_points; i++) {
            if(fwfs::fread(&flex_compensation_data[i], sizeof(float), 1, fp) != 1) {
                stream->printf("error: Failed to read flex compensation data at index %d\n", i);
                fwfs::fclose(fp);
                return false;
            }
        }
    }else if(loaded_flex_compensation_version == (float)(FLEX_COMPENSATION_VERSION)){
        // Load compensation data for the actual grid size used
        for(int i = 0; i < load_flex_current_x_points; i++) {
            if(fwfs::fread(&flex_compensation_data[i], sizeof(float), 1, fp) != 1) {
                stream->printf("error: Failed to read flex compensation data at index %d\n", i);
                fwfs::fclose(fp);
                return false;
            }
        }
        for(int i = load_flex_current_x_points; i < load_flex_current_x_points * 2; i++) {
            if(fwfs::fread(&flex_compensation_data[i], sizeof(float), 1, fp) != 1) {
                stream->printf("error: Failed to read flex compensation data at index %d\n", i);
                fwfs::fclose(fp);
                return false;
            }
        }
    }

    // Set the loaded values
    flex_x_start = load_flex_x_start;
    flex_current_x_points = load_flex_current_x_points;
    flex_x_size = load_flex_x_size;
    flex_compensation_active = true;
    updateCompensationTransform();

    stream->printf("Flex compensation data loaded from %s\n", FLEX_COMPENSATION_FILE);
    stream->printf("Loaded: flex_x_start=%.3f, flex_grid_size=%d, flex_x_size=%.3f\n", 
                   flex_x_start, flex_current_x_points, flex_x_size);
    fwfs::fclose(fp);
    return true;
#endif
}

void CartGridStrategy::reset_flex_compensation()
{
    memset(flex_compensation_data, 0, flex_x_points * sizeof(float) * 2);
    flex_compensation_active = false;
    flex_current_x_points = 0;
    updateCompensationTransform();
}
