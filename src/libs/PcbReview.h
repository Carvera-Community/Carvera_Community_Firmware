#pragma once

#include <cstring>
#include <cstdlib>
#include <cmath>

// One controller run, from buffered setup through the first file line.
struct PcbReview {
    int job = 0;
    bool pending = false;
    bool approved = false;
    bool recoverable = false;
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

    // Controller setup sends a clearance lift, optional margin, then leveling.
    static bool setup_command(const char *line) {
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
