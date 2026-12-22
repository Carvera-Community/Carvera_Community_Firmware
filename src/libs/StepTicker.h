/*
      This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
      Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
      Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
      You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/



#pragma once

#include <stdint.h>
#include <array>
#include <bitset>
#include <functional>
#include <atomic>

#include "ActuatorCoordinates.h"
#include "TSRingBuffer.h"

class StepperMotor;
class Block;

// handle 2.62 Fixed point
#define STEPTICKER_FPSCALE (1LL<<62)
#define STEPTICKER_FROMFP(x) ((float)(x)/STEPTICKER_FPSCALE)

class StepTicker{
    public:
        StepTicker();
        ~StepTicker();
        void set_frequency( float frequency );
        void set_unstep_time( float microseconds );
        int register_motor(StepperMotor* motor);
        float get_frequency() const { return frequency; }
        void unstep_tick();
        const Block *get_current_block() const { return current_block; }

        void step_tick (void);
        void handle_finish (void);
        void start();
        void request_feed_hold(bool f) { feed_hold_request = f ? 1 : 0; }
        // True while the step clock is slowing, stopped, or speeding back up
        bool is_feed_hold_active() const { return feed_hold_state != 0; }
        // True once steps have stopped for the hold
        bool is_feed_hold_holding() const { return feed_hold_state == 3; }

        // whatever setup the block should register this to know when it is done
        std::function<void()> finished_fnc{nullptr};

        static StepTicker *getInstance() { return instance; }

    private:
        static StepTicker *instance;

        bool start_next_block();
        // Change the step timer period without restarting the timer.
        // If the counter is already past the new match, the match would not fire until the 32-bit counter wraps.
        void apply_step_frequency(float frequency);
        // Returns true when this tick must not issue steps.
        bool update_feed_hold();
        uint32_t feed_hold_ramp_ticks(float from_hz, float to_hz) const;

        float frequency;
        float applied_frequency{0};
        float feed_hold_frequency{0};
        float feed_hold_reduction{0};
        uint32_t period;
        uint32_t feed_hold_count{0};
        uint32_t feed_hold_last_us{0};
        uint32_t feed_hold_ticks_seen{0};
        uint32_t feed_hold_tick_limit{0};
        std::array<StepperMotor*, k_max_actuators> motor;
        std::bitset<k_max_actuators> unstep;

        Block *current_block;
        uint32_t current_tick{0};

        // 0 idle, 1 begin slowdown, 2 slowing, 3 held, 4 begin speedup, 5 speeding up
        volatile uint8_t feed_hold_state{0};
        volatile uint8_t feed_hold_request{0};

        struct {
            volatile bool running:1;
            uint8_t num_motors:4;
        };
};
