#pragma once

#include <cstring>
#include <cstdlib>
#include <cmath>
#include <cstdint>

// One controller run, from buffered setup through the first file line.
struct PcbReview {
    int job = 0;
    bool pending = false;
    bool approved = false;
    // A single ordered batch keeps each adjustment relative to its original reading.
    uint16_t edits = 0, edit_count = 0, last_edit = 0;
    bool recoverable = false;
    bool retry_misses = false;
    bool adaptive = false;
    bool missed = false;
    float hold_z = NAN;
    uint32_t hold_steps[3] = {};

    // C1 Cartesian probing runs without compensation. StepperMotor rounds
    // the requested position to the nearest step on each axis.
    template<class Robot>
    static bool on_step(Robot *robot, int axis) {
        const auto *motor = robot->actuators[axis];
        const float scale = motor->get_steps_per_mm();
        const float steps = robot->get_axis_position(axis) * scale;
        return scale > 0 && std::isfinite(scale) && std::isfinite(steps)
            && roundf(steps) == int32_t(motor->get_current_step());
    }

    template<class Robot>
    void save_pose(Robot *robot) {
        hold_z = robot->get_axis_position(2);
        for(int a = 0; a < 3; ++a) hold_steps[a] = robot->actuators[a]->get_current_step();
    }
    template<class Robot>
    bool same_pose(Robot *robot) const {
        for(int a = 0; a < 3; ++a) {
            if(!on_step(robot, a) || hold_steps[a] != robot->actuators[a]->get_current_step()) return false;
        }
        return fabsf(robot->get_axis_position(2) - hold_z) < 0.002F;
    }
    int charge_seconds = 0;
    uint32_t charge_start = 0, last_voltage = 0;
    bool monitoring = false, charged = false;

    void begin_charge(int seconds) {
        charge_seconds = seconds;
        monitoring = charged = false;
    }
    int voltage_report(float volts, uint32_t now) {
        if(!monitoring) charge_start = now;
        monitoring = true;
        last_voltage = now;
        int remaining = charge_seconds - int((now - charge_start) / 1000000U);
        charged = remaining <= 0 && volts >= 3.70F && volts <= 4.2F;
        return remaining > 0 ? remaining : 0;
    }
    bool pickup_allowed(uint32_t now) const {
        return !charge_seconds || (charged && now - last_voltage < 5000000U);
    }
    enum Recovery { none, point, parking, docked, picking, checking };
    Recovery recovery = none;
    int index = -1;
    unsigned revision = 0;

    bool request_charge = false;

    // Use one new voltage report after docking. The normal maximum voltage
    // cutoff stays in control, including when the pack is already full.
    bool start_charging(float volts, float cutoff) {
        if(recovery != docked || !request_charge || !(volts > 0)) return false;
        request_charge = false;
        return volts < cutoff;
    }
    bool held() const { return pending || recovery != none; }
    bool matches(int id, int i, unsigned rev) const {
        return job && job == id && index == i && i > 0 && revision == rev;
    }
    void flag(int i) {
        index = i;
        ++revision;
        recovery = point;
    }

    // The Controller selects the work coordinate system for each margin
    // and for leveling. Never accept motion words on the same line.
    static bool setup_command(const char *line) {
        if(std::strncmp(line, "G5", 2) == 0) {
            if(line[2] >= '4' && line[2] <= '9' && !line[3]) return true;
            return std::strncmp(line, "G59.", 4) == 0 && line[4] >= '1' && line[4] <= '3' && !line[5];
        }
        if(std::strncmp(line, "M495 ", 5) == 0) {
            return std::strpbrk(line+5, "GMT") == nullptr &&
                   (std::strchr(line, 'Q') || (std::strchr(line, 'C') && std::strchr(line, 'D')));
        }
        const char lift[] = "G90 G53 G0 Z";
        if(std::strncmp(line, lift, sizeof(lift)-1) != 0) return false;
        const char *value = line + sizeof(lift)-1;
        char *end;
        float z = std::strtof(value, &end);
        return end != value && std::isfinite(z) && !*end;
    }

    void start(int id) { *this = PcbReview{}; job = id; }
    bool request(int id) {
        if(!job || job != id || held() || approved) return false;
        pending = true;
        return true;
    }
    bool accept(int id) {
        if(!pending || recovery != none || job != id) return false;
        pending = false;
        approved = true;
        return true;
    }
    enum Action { run, hold, reject };

    // A null command means the setup queue is empty and the file would start.
    Action next(const char *command) const {
        if(held()) return hold;
        if(!job || approved) return run;
        return command && setup_command(command) ? run : reject;
    }
};
