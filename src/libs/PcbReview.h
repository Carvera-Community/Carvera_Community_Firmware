#pragma once

#include <cstring>
#include <cstdlib>
#include <cmath>

// One controller run, from buffered setup through the first file line.
struct PcbReview {
    int job = 0;
    bool pending = false;
    bool approved = false;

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

    void start(int id) { job = id; pending = approved = false; }
    bool request(int id) {
        if(!job || job != id || pending || approved) return false;
        pending = true;
        return true;
    }
    bool accept(int id) {
        if(!pending || job != id) return false;
        pending = false;
        approved = true;
        return true;
    }
    enum Action { run, hold, reject };

    // A null command means the setup queue is empty and the file would start.
    Action next(const char *command) const {
        if(!job || approved) return run;
        if(pending) return hold;
        return command && setup_command(command) ? run : reject;
    }
};
