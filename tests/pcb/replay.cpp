// Host-only C1 simulation. replay.py supplies the production method bodies.
#include "modules/tools/zprobe/PcbProbe.h"
#include "libs/PcbReview.h"
#include <cstdio>
#include <tuple>
#include <string>
#include <iostream>
using std::isinf;
using std::isnan;

#define CHECK(v) do { if(!(v)) { fprintf(stderr, "failed line %d: %s\n", __LINE__, #v); exit(2); } } while(0)
enum { X_AXIS, Y_AXIS, Z_AXIS, ATC_NONE, CARVERA, PROBE_FAIL, MANUAL, ON_HALT, NONE, zprobe_checksum, get_pcb_resume_checksum };
constexpr float X_PROBE_OFFSET_FROM_EXTRUDER = 0, Y_PROBE_OFFSET_FROM_EXTRUDER = 0;
std::string scenario;
struct StreamOutput {
    template<class... T> void printf(const char *s, T... args) { std::printf(s, args...); }
} output;
struct Gcode {
    std::string line;
    StreamOutput *stream = &output;
    int m = 377, subcode = 0;
    Gcode(std::string s, StreamOutput *out = &output) : line(s), stream(out) {
        if(line[0] == 'M') std::sscanf(line.c_str(), "M%d.%d", &m, &subcode);
    }
    bool has_letter(char c) const { return line.find(c) != std::string::npos; }
    float get_value(char c) const { return std::strtof(line.c_str() + line.find(c) + 1, nullptr); }
    int get_int(char c, char **end = nullptr) {
        auto i = line.find(c);
        if(i == std::string::npos) return 0;
        auto start = line.c_str()+i+1;
        int value = strtol(start, end, 10);
        if(end && *end == start) *end = nullptr;
        return value;
    }
    unsigned get_uint(char c) { return get_int(c); }
};
struct Kernel {
    PcbReview pcb_review;
    Kernel *eeprom_data = this, *factory_set = this;
    Kernel *conveyor = this;
    float TLO = 0;
    int MachineModel = CARVERA, FuncSetting = 4;
    bool halted = false, sleeping = false, playing_file = false;
    int halt_reason = MANUAL;
    StreamOutput *streams = &output;
    bool is_halted() { return halted; }
    bool is_aborted() { return false; }
    bool get_laser_mode() { return false; }
    int get_atc_state() { return ATC_NONE; }
    void set_halt_reason(int reason) { CHECK(reason == PROBE_FAIL); halt_reason = reason; }
    int get_halt_reason() const { return halt_reason; }
    bool is_sleeping() const { return sleeping; }
    void call_event(int, void *);
    void set_zprobing(bool) {}
    bool is_idle() const { return true; }
    void wait_for_idle() {}
} kernel, *THEKERNEL = &kernel, *THECONVEYOR = &kernel;
auto& review = kernel.pcb_review;
struct Motor {
    int steps = 0;
    float get_steps_per_mm() const { return 200; }
    float get_current_position() const { return steps / 200.f; }
    uint32_t get_current_step() const { return steps; }
};
struct Robot {
    Motor motors[3], *actuators[3] = {motors, motors+1, motors+2};
    float axis[3] = {};
    bool disable_segmentation = false;
    bool is_homed_all_axes() { return true; }
    bool get_tool_not_calibrated() { return false; }
    float get_axis_position(int i) { return axis[i]; }
    void move(int i, float v) {
        if(std::isnan(v)) return;
        char text[24];
        snprintf(text, sizeof text, "%.3f", v);
        axis[i] = strtof(text, nullptr);
        motors[i].steps = lroundf(axis[i]*200);
    }
    void delta_move(float *d, float, int);
    void reset_position_from_current_actuator_position() {
        for(int i=0; i<3; ++i) axis[i] = motors[i].get_current_position();
    }
    void set_last_probe_position(std::tuple<int,int,float,int>) {}
    float max_delta = 0;
    void set_max_delta(float delta) { max_delta = delta; }
    float get_max_delta() const { return max_delta; }
    float get_soft_endstop_min(int) const { return -400; }
    float get_soft_endstop_max(int) const { return 0; }
} robot, *THEROBOT = &robot;
void safe_delay_ms(unsigned) {}
int moves = 0, touches = 0;
struct ZProbe {
    struct CartGridStrategy *cart_grid;
    void on_halt(void *);
    void on_abort(void *);
    bool probing, calibrating, probe_detected, reverse_z = false;
    float dwell_before_probing = 0, max_z = 10, slow_feedrate = 2, fast_feedrate = 10, return_feedrate = 5;
    int debounce, cali_debounce;
    struct Pin { bool active = false; bool get() { return active; } } pin;
    void reset_probe_tracking() {}
    float getMaxZ() { return max_z; }
    float getFastFeedrate() { return fast_feedrate; }
    float getSlowFeedrate() { return slow_feedrate; }
    bool pcb_ready() { return !pin.active; }
    bool getProbeStatus() { return pin.active; }
    bool run_probe(float&, float, float, bool);
    bool run_probe_return(float&, float, float, bool, bool);
    void coordinated_move(float x, float y, float z, float, bool = false);
} probe;
#include "probe.inc"
struct CartGridStrategy {
    ZProbe *zprobe = &probe;
    float storage[25], *grid = storage;
    float x_start = -346.767F, y_start = -223.032F, x_size = 79.214F, y_size = 49.214F;
    int configured_grid_x_size = 5, configured_grid_y_size = 5;
    int current_grid_x_size = 5, current_grid_y_size = 5, pcb_retries = 0, missed_index = -1;
    float scan_height, scan_clearance_z, pcb_spread = .020F, pcb_residual = .150F;
    bool pcb_map = false, pcb_failed = false, cartesian_grid_active = false, human_readable = true;
    bool enabled = false, pcb_readback_only = false;
    pcb::Surface surface{};
    void reset_bed_level();
    bool can_save_grid() const;
    void updateCompensationTransform() { enabled = cartesian_grid_active; }
    void setAdjustFunction(bool b) { cartesian_grid_active = b; updateCompensationTransform(); }
    void print_bed_level(StreamOutput*, bool = false);
    bool add_x_ramp(float, float, StreamOutput*);
    bool load_grid(StreamOutput*) { CHECK(false); return false; }
    bool findBed(float, float, float) { robot.move(2, -100); return true; }
    bool pcb_cancelled() const;
    bool pcb_ready() const;
    bool can_resume_pcb() const;
    bool at_pcb_clearance() const;
    bool measure_pcb(StreamOutput*, int, const char*, float&);
    bool hold_miss(StreamOutput*, int);
    bool run_grid(StreamOutput*, int, bool);
    bool probe_pcb(StreamOutput*, float, int);
    bool finish_pcb(StreamOutput*, int);
    void cancel_pcb(bool manual_halt = false);
    void reject_pcb();
    void retry_pcb();
    bool doProbe(Gcode *gc) { return probe_pcb(gc->stream, 5, gc->get_int('Q')); }
    bool scan(Gcode *gcode) {
        const bool pcb_mode = true;
        pcb_map = true;
        #include "g32.inc"
        return true;
    }
    bool command(Gcode *gcode) {
        #include "dispatch.inc"
        #include "clear.inc"
        #include "read.inc"
        return false;
    }
} cart;
#include "grid.inc"
#include "ramp.inc"
#include "save.inc"
#include "halt.inc"
#include "cancel.inc"
#include "scan.inc"
void Kernel::call_event(int event, void *argument) {
    CHECK(event == ON_HALT);
    halted = argument == nullptr;
    // Player handles the halt before ZProbe and aborts a file still playing.
    if(halted && playing_file) {
        playing_file = false;
        probe.on_abort(nullptr);
    }
    probe.on_halt(argument);
    if(halted && halt_reason == PROBE_FAIL) puts("Halt Happened at Line: 0,percent: 0, time: 322\nAborted by halt");
}

void Robot::delta_move(float *d, float, int) {
    CHECK(!kernel.halted && !probe.pin.active && !cart.enabled);
    const int i = cart.surface.point_index();
    const bool stop = i == 20 && fabsf(axis[1]+173.818F)<.01F && (!review.revision || scenario == "repeat");
    const bool miss = stop && ++touches % 3 == 0 && scenario != "valid";
    probe.probe_detected = !miss && !(scenario == "ref" && i == 0);
    // The first four rows are the observed medians in row-major order.
    const float board[] = {
        .020F, .075F, .110F, .110F,-.015F,
        .090F, .150F, .165F, .135F, .025F,
        .120F, .180F, .180F, .155F, .100F,
        .120F, .170F, .145F, .135F, .165F,
        .110F, .140F, .145F, .135F, .165F
    };
    float z = i < 25 && !review.revision ? board[i] : .020F;
    if(review.revision && i >= 20 && i < 25 && fabsf(axis[1]+173.818F)<.01F) z = board[i];
    if(i == 20 && fabsf(axis[1]+173.818F)<.01F) z = scenario == "valid" ? .120F : .110F;
    if(scenario == "drift" && review.revision) z = .100F;
    if(scenario == "pads") {
        const int offsets[] = {
             0,  70, 100,  95,   5,
            55, 145, 135,  95,  50,
            70, 160, 190, 155,  70,
            75, 130, 110,  75, 120,
            75,  80,  90,  65,  75
        };
        z = i < 25 ? .020F + offsets[i]/1000.0F : .025F;
    }
    axis[2] += d[2];
    motors[2].steps = lroundf((axis[2] + (probe.probe_detected ? 1+z : 0))*200);
    if(miss && scenario == "partial") motors[2].steps += 1;
    if(miss && scenario == "pretrigger") probe.pin.active = true;
}
void ZProbe::coordinated_move(float x, float y, float z, float, bool) {
    CHECK(!kernel.halted && !cart.enabled);
    ++moves;
    if(!std::isnan(x)) CHECK(robot.axis[2] >= -100 && !pin.active);
    robot.move(0,x); robot.move(1,y); robot.move(2,z);
    if(cart.surface.cursor != 20 || std::isnan(z) || review.revision) return;
    if(scenario == "pin") pin.active = true;
    if(scenario == "xy") robot.motors[1].steps++;
    if(scenario == "z" || (scenario == "miss-z" && !probe_detected)) robot.motors[2].steps--;
    if(!probe_detected) CHECK(std::isnan(x) && std::isnan(y) && z == -100);
}

uint32_t now = 0;
uint32_t us_ticker_read() { return now; }
namespace PublicData {
    bool get_value(int, int key, bool *p) {
        CHECK(key == get_pcb_resume_checksum);
        *p = !probe.pin.active && cart.can_resume_pcb();
        return true;
    }
}
int active_tool = 0, atc_status = NONE;
bool is_custom_tool_defined(int t) { return t == 0; }
void on_gcode_received(Gcode *change) {
    active_tool = change->line == "M6T0" ? 0 : -1;
    atc_status = 1;
}
void change_tool(Gcode *gcode) {
    #include "change.inc"
}
struct Rack {
    float clearance_z = -3;
    void rapid_move(bool, float, float, float z, float, float) {
        robot.move(2, z);
        if(scenario == "rack-z") robot.motors[2].steps--;
    }
    void complete_change() {
        #include "lift.inc"
        atc_status = NONE;
        #include "docked.inc"
    }
} rack;
void power(float wp_voltage) {
    #include "power.inc"
}
void mode(Gcode *gcode) {
    const int pcb_job = gcode->get_int('Q');
    #include "mode.inc"
}

int main(int argc, char **argv) {
    CHECK(argc == 2);
    probe.cart_grid = &cart;
    scenario = argv[1];
    if(scenario == "pads") {
        cart.x_start = -342.210F;
        cart.y_start = -218.475F;
        cart.x_size = 70.100F;
        cart.y_size = 40.100F;
    }
    Gcode ready("M377 Q653951 R2 W1"), setup("M495 X10.3928Y10.3928O5F5A79.2144B49.2144I5J5H5Q653951U3");
    cart.command(&ready);
    puts("ok");
    review.start(653951);
    CHECK(review.next("G55") == PcbReview::run);
    CHECK(review.next(setup.line.c_str()) == PcbReview::run);
    mode(&setup);
    CHECK(review.adaptive && review.retry_misses);
    puts(setup.line.c_str());
    Gcode scan("G32Q653951R1X0Y0A79.214B49.214I5J5H5.000");
    puts(scan.line.c_str());
    puts("Rectangular Grid Probe...\nLeveling start, offset by XY");
    cart.scan(&scan);
    puts("ok");
    if(kernel.halted) {
        CHECK(!review.job && !cart.enabled && std::isnan(cart.grid[0]));
        return 0;
    }
    puts("M400\nok\nM494.2\nok\nDone ATC");
    CHECK(review.next(nullptr) == PcbReview::hold && !cart.enabled);
    if(scenario != "valid" && scenario != "pads") {
        CHECK(review.missed && review.index == 20 && cart.surface.cursor == 20 && touches == 3);
        CHECK(fabsf(cart.grid[1]-.055F)<.0001F && fabsf(cart.grid[15]-.100F)<.0001F);
        CHECK(std::isnan(cart.grid[20]) && std::isnan(cart.grid[21]));
        CHECK(cart.surface.valid_reference(.020F) && fabsf(cart.surface.reference-.020F)<.0001F);
        CHECK(fabsf(robot.axis[1] - (-223.032F + 49.214F)) > .002F);
    }
    float saved[20];
    memcpy(saved, cart.grid, sizeof saved);
    std::string line;
    while(std::getline(std::cin, line)) {
        puts("@command");
        if(line == "play") {
            CHECK(review.approved && review.next(nullptr) == PcbReview::run && cart.enabled);
            #include "play.inc"
            kernel.playing_file = true;
            CHECK(!review.job && cart.enabled);
            continue;
        }
        if(line == "finish") {
            CHECK(kernel.playing_file && cart.enabled);
            kernel.playing_file = false;
            continue;
        }
        if(line == "halt" || line == "sleep" || line == "fault") {
            kernel.sleeping = line == "sleep";
            if(line == "fault") kernel.set_halt_reason(PROBE_FAIL);
            kernel.call_event(ON_HALT, nullptr);
            CHECK(kernel.halted && !review.job && !cart.enabled && robot.max_delta == 0);
            kernel.call_event(ON_HALT, &kernel);
            CHECK(!kernel.halted && !cart.enabled);
            continue;
        }
        if(line == "abort") {
            kernel.playing_file = false;
            probe.on_abort(nullptr);
            CHECK(!review.job && std::isnan(cart.grid[0]));
            puts("Aborted by user");
            continue;
        }
        int before = moves;
        if(scenario == "lost-z") robot.motors[2].steps--;
        if(scenario == "lost-ref") cart.surface.reference = NAN;
        if(scenario == "late-pin" && review.pending) probe.pin.active = true;
        if(scenario == "lost-docked-ref" && review.recovery == PcbReview::docked) cart.surface.reference = NAN;
        Gcode command(line);
        if(command.m == 375 || command.m == 376 || command.m == 370 || command.m == 561) {
            const bool active = cart.enabled;
            CHECK(cart.command(&command));
            CHECK(moves == before);
            if(cart.pcb_readback_only) CHECK(!cart.can_save_grid() && !cart.enabled);
            if(command.m == 375 && command.subcode == 1) CHECK(cart.enabled == active);
            continue;
        }
        cart.command(&command);
        if(command.subcode == 6) {
            CHECK(moves == before);
            if(!kernel.halted && review.pending && review.edits) {
                const int i = review.last_edit;
                CHECK(i && i < 25 && fabsf(cart.grid[i] - command.get_int('V')/10000.0F) < .00001F);
                if(i < 20) saved[i] = cart.grid[i];
            }
        }
        if(!kernel.halted) change_tool(&command);
        puts("ok");
        if(atc_status != NONE) rack.complete_change();
        if(review.recovery == PcbReview::docked) {
            power(3.8F);
            now += 60000000;
            power(3.8F);
        }
        if(review.recovery == PcbReview::checking) cart.retry_pcb();
        if(scenario == "lost-z" || scenario == "lost-ref") CHECK(moves == before);
        if(kernel.halted || !review.job) {
            CHECK(!cart.enabled);
            if(kernel.halted) break;
            continue;
        }
        CHECK(!memcmp(saved, cart.grid, sizeof saved));
        CHECK(cart.enabled == review.approved);
        CHECK(review.next(nullptr) == (review.approved ? PcbReview::run : PcbReview::hold));
        if(review.pending) CHECK(cart.surface.cursor == 25 && std::isfinite(cart.grid[20]));
    }
}
