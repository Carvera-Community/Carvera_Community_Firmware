#include "modules/tools/zprobe/PcbProbe.h"
#include "libs/PcbReview.h"

#include <cassert>
#include <initializer_list>
#include <cstring>
#include <cstdio>

static void samples()
{
    const float touches[] = {0.175F, -0.705F, 0.180F, 0.195F, 0.175F, 0.180F};
    int n = 0, reports = 0;
    float median = NAN;
    auto read = [&](float& z) -> const char * { z = touches[n++]; return nullptr; };
    auto report = [&](const pcb::Samples& s, int retry, const char *) {
        assert(retry == reports++);
        if(!retry) assert(s.spread > 0.8F && s.median == 0.175F);
    };
    assert(pcb::measure(0.020F, median, read, report));
    assert(median == 0.180F && reports == 2 && n == 6);
    n = reports = 0;
    median = NAN;
    assert(!pcb::measure(0.010F, median, read, report));
    assert(std::isnan(median) && n == 6);

    for(const char *failure : {"cancelled", "missed trigger", "probe not released"}) {
        n = 0;
        assert(!pcb::measure(0.020F, median, [&](float& z) {
            z = 0;
            return ++n == 2 ? failure : nullptr;
        }, [&](const pcb::Samples&, int retry, const char *reason) {
            assert(retry == 0 && reason == failure);
        }));
        assert(n == 2);
    }
}

// M375.1 prints the back row first. Firmware stores the front row first.
static const float copper[] = {
     0.000F, 0.055F, 0.085F, 0.085F,-0.055F,
     0.075F, 0.130F, 0.145F, 0.110F,-0.010F,
     0.105F, 0.165F, 0.160F, 0.130F, 0.065F,
     0.100F, 0.145F, 0.125F, 0.110F, 0.130F,
     0.100F, 0.110F, 0.040F, 0.050F, 0.155F
};

static void maps()
{
    float grid[54];
    auto unexpected = [](int, float) { assert(false); };
    pcb::Surface fixture{grid, 5, 5, 19.8035F, 12.3035F};
    assert(!fixture.scan(0.020F, 0.150F, [](int i, const char *, float& z) {
        z = copper[i];
        return true;
    }, unexpected));
    for(int i = 0; i < 25; ++i) assert(grid[i] == copper[i]);

    for(int model = 0; model < 3; ++model) {
        pcb::Surface surface{grid, 9, 6, 79.214F/8, 49.214F/5};
        int count = 0;
        assert(!surface.scan(0.020F, 0.150F, [&](int i, const char *, float& z) {
            float x = (i%9)*surface.dx, y = (i/9)*surface.dy;
            z = model ? 0.003F*x - 0.002F*y : 0;
            if(model == 2) z += 0.00005F*(x*x+y*y);
            ++count;
            return true;
        }, unexpected));
        assert(count == 56);
    }

    // A stable hole at the origin biases every other offset equally.
    for(int spike = 0; spike < 54; ++spike) {
        for(bool persistent : {false, true}) {
            pcb::Surface surface{grid, 9, 6, 9.9F, 9.84F};
            int flags = 0;
            auto result = surface.scan(0.020F, 0.150F, [&](int i, const char *stage, float& z) {
                z = 0.0175F*(i%9) + 0.021875F*(i/9);
                if(i == spike && (persistent || strcmp(stage,"recheck") != 0)) z -= 0.8975F;
                return true;
            }, [&](int i, float) { assert(i == spike); ++flags; });
            assert(flags == 1 && surface.rechecks == 1);
            assert(bool(result) == (persistent || spike == 0));
            if(spike == 42 && persistent) {
                assert(fabsf(grid[41]-0.175F) < 0.00001F);
                assert(fabsf(grid[42]+0.705F) < 0.00001F);
                assert(fabsf(grid[43]-0.210F) < 0.00001F);
            }
        }
    }
    for(const char *bad : {"reference", "end", "cancel"}) {
        int count = 0;
        assert(fixture.scan(0.020F, 0.150F, [&](int, const char *stage, float& z) {
            z = strcmp(stage, bad) == 0 ? 0.050F : 0;
            ++count;
            return strcmp(bad, "cancel") || count != 7;
        }, unexpected));
        assert(count == (!strcmp(bad,"reference") ? 2 : !strcmp(bad,"end") ? 27 : 7));
    }
}

// Four adjacent columns visible in the truncated back of the bottom map.
// Do not fit over the missing cell or connect these to the distant left edge.
static void partial_bottom()
{
    float offsets[] = {
        0.190F,  0.200F, -0.005F, 0.230F,
        0.175F, -0.705F,  0.210F, 0.235F,
        0.160F, -0.205F,  0.205F, 0.235F,
           NAN,  0.160F, -0.475F, 0.225F
    };
    pcb::Surface patch{offsets, 4, 4, 5.51536F, 3.36293F};
    assert(offsets[5] - patch.predict(5) < -0.77F);
    assert(offsets[14] - patch.predict(14) < -0.69F);
    assert(std::isnan(patch.predict(9)));
    assert(fabsf(patch.estimate(5, 0.020F) - 0.1825F) < 0.00001F);
    assert(fabsf(patch.estimate(14, 0.020F) - 0.2050F) < 0.00001F);
    assert(fabsf(offsets[9] - (offsets[8]+offsets[10])/2 + 0.3875F) < 0.00001F);
    assert(!patch.validate(0.15F, [](int, float, float&, int) { assert(false); return false; }));
}

static void recovery()
{
    float grid[25];
    pcb::Surface s{grid, 5, 5, 20, 12};
    // A persistent depression is eligible only after the reference still agrees.
    const float first = -0.035F;
    auto fault = [&](int i, const char *, float& z) {
        z = first + (i == 12 ? -0.705F : 0.0F);
        return true;
    };
    assert(s.scan(0.020F, 0.150F, fault, [](int i, float) { assert(i == 12); }));
    assert(s.unresolved == 12 && s.reference == first && s.end == first);
    assert(std::isnan(s.estimate(0, 0.020F)));
    assert(s.estimate(12, 0.020F) == 0.0F);
    grid[12] = s.estimate(12, 0.020F);
    assert(s.suspect(0.150F) == -1);

    // The estimate remains relative to the original slow reference on a slope.
    for(int i = 0; i < 25; ++i) grid[i] = 0.05F*(i%5) + 0.025F*(i/5);
    grid[12] = -0.705F;
    assert(fabsf(s.estimate(12, 0.020F) - 0.150F) < 0.00001F);
    grid[6] = grid[7] = NAN;
    assert(s.suspect(0.150F) == 6);
    const int expected[] = {0, 6, 7, 12, 0};
    int n = 0;
    assert(s.retry(12, 0.020F, 0.150F, [&](int i, const char *, float& z) {
        assert(n < 5 && i == expected[n++]);
        z = first + 0.05F*(i%5) + 0.025F*(i/5);
        return true;
    }));
    assert(n == 5 && s.suspect(0.150F) == -1 && s.reference == first);
    assert(fabsf(grid[12] - 0.150F) < 0.00001F);

    for(int fail = 0; fail < 3; ++fail) {
        n = 0;
        assert(!s.retry(12, 0.020F, 0.150F, [&](int i, const char *, float& z) {
            z = first;
            if(n++ == fail) {
                if(i == 0) z += 0.05F; // changed reference after reseating
                else return false; // missed trigger
            }
            return true;
        }));
        assert(n == fail+1);
    }
    auto drift = [&](int i, const char *stage, float& z) {
        fault(i, stage, z);
        if(!strcmp(stage, "end")) z += 0.1F;
        return true;
    };
    assert(s.scan(0.020F, 0.150F, drift, [](int, float) {}));
    assert(s.unresolved == -1);
    for(float& z : grid) z = NAN;
    assert(std::isnan(s.estimate(12, 0.020F)));
}

static void recovery_hold()
{
    PcbReview r;
    r.start(31);
    r.recoverable = true;
    r.flag(12);
    assert(r.matches(31, 12, 1));
    assert(!r.matches(31, 11, 1) && !r.matches(32, 12, 1));
    for(auto phase : {PcbReview::point, PcbReview::parking, PcbReview::docked,
                      PcbReview::picking, PcbReview::checking}) {
        r.recovery = phase;
        assert(r.next(nullptr) == PcbReview::hold);
        assert(r.next("M6T1") == PcbReview::hold);
        assert(r.next("G1 Z-0.10") == PcbReview::hold);
        assert(!r.accept(31) && !r.request(31));
    }
    r.recovery = PcbReview::docked;
    r.request_charge = true;
    assert(!r.start_charging(0, 4.1F));
    assert(r.start_charging(3.87F, 4.1F));
    assert(!r.start_charging(3.87F, 4.1F));
    r.request_charge = true;
    assert(!r.start_charging(4.1F, 4.1F));
    r.flag(12);
    assert(!r.matches(31, 12, 1) && r.matches(31, 12, 2));
    r.recovery = PcbReview::none;
    assert(r.request(31) && r.next(nullptr) == PcbReview::hold);
    assert(r.accept(31) && r.next(nullptr) == PcbReview::run);
    r.start(0);
    assert(!r.matches(31, 12, 2) && !r.recoverable);
}

static void playback()
{
    assert(PcbReview::setup_command("G90 G53 G0 Z-20"));
    assert(PcbReview::setup_command("M495 X0Y0C80D49"));
    assert(PcbReview::setup_command("M495 X0Y0O0F0A79.214B49.214I9J6H5Q31"));
    for(const char *cmd : {"M3 S12000", "M6T2", "G1 Z-0.1", "G90 G53 G0 Z-20 G1 X1",
                           "M495 X0Y0A79B49I9J6H5", "M495 X0Y0C80D49M3"}) {
        assert(!PcbReview::setup_command(cmd));
    }
    PcbReview review;
    assert(review.next(nullptr) == PcbReview::run);
    review.start(31);
    assert(review.next(nullptr) == PcbReview::reject);
    assert(review.next("M6T2") == PcbReview::reject);
    assert(review.next("G1 Z-0.1") == PcbReview::reject);
    assert(review.next("M495 X0Y0O0F0A79.214B49.214I9J6H5Q31") == PcbReview::run);
    assert(!review.accept(31) && !review.request(32));
    assert(review.request(31));
    assert(review.next("M6T2") == PcbReview::hold);
    assert(review.next("G1 Z-0.1") == PcbReview::hold);
    assert(!review.accept(32) && review.next(nullptr) == PcbReview::hold);
    assert(review.accept(31) && review.next(nullptr) == PcbReview::run);
    assert(!review.accept(31));
    review.start(32);
    assert(review.next(nullptr) == PcbReview::reject && review.request(32));
    review.start(0);
    assert(!review.accept(32));
}

static void interrupted_scan()
{
    using pcb::Touch;
    assert(pcb::completed_descent(-100, -106, 6, 6));
    assert(!pcb::completed_descent(-100, -106, NAN, 6));
    assert(!pcb::completed_descent(-100, -106, 5.9F, 6));
    assert(!pcb::completed_descent(-100, -94, -6, 6));
    int attempts = 0;
    assert(pcb::retry_miss([&]() { ++attempts; return Touch::missed; },
                           []() { return false; }) == Touch::unsafe && attempts == 1);
    attempts = 0;
    assert(pcb::retry_miss([&]() { return ++attempts == 1 ? Touch::missed : Touch::valid; },
                           []() { return true; }) == Touch::valid && attempts == 2);
    attempts = 0;
    assert(pcb::retry_miss([&]() { ++attempts; return Touch::unsafe; },
                           []() { assert(false); return true; }) == Touch::unsafe && attempts == 1);

    // Reproduce the stopped 5x5 job, including misses on reversed rows.
    for(int stop : {9, 20, 24}) {
        float grid[25];
        pcb::Surface surface{grid, 5, 5, 19.8035F, 12.3035F};
        int visits[25] = {}, waits = 0;
        bool repaired = false;
        auto measure = [&](int i, const char *stage, float& z) {
            z = 0.015F;
            if(strcmp(stage, "grid")) return true;
            ++visits[i];
            if(i != stop || repaired) return true;
            return pcb::retry_miss([&]() {
                int n = 0;
                bool ok = pcb::measure(0.02F, z, [&](float& raw) -> const char* {
                    if(++n == 3) return "missed trigger";
                    raw = 0.110F;
                    return nullptr;
                }, [](const pcb::Samples& set, int retry, const char*) {
                    assert(!retry && set.raw[0] == set.raw[1] && std::isnan(set.raw[2]));
                });
                return ok ? Touch::valid : Touch::missed;
            }, [&]() { ++waits; return true; }) == Touch::valid;
        };
        auto flag = [](int, float) { assert(false); };
        assert(surface.scan(0.020F, 0.150F, measure, flag));
        assert(waits == 1 && surface.point_index() == stop && std::isnan(grid[stop]));
        if(stop == 20) assert(surface.cursor == 20 && visits[21] == 0);
        assert(!surface.verify_reference(0.020F, [](int, const char*, float& z) { z = 0.1F; return true; }));
        repaired = true;
        assert(surface.verify_reference(0.020F, measure));
        assert(!surface.continue_scan(0.020F, 0.150F, measure, flag));
        assert(surface.cursor == 25);
        for(int i = 0; i < 25; ++i) assert(visits[i] == 1 + (i == stop) && grid[i] == 0);
    }
}

static void adaptive_and_charging()
{
    for(bool adaptive : {true, false}) {
        float grid[25];
        pcb::Surface surface{grid, 5, 5, 20, 12};
        int touches = 0;
        auto measure = [&](int i, const char *stage, float& z) {
            const float prediction = adaptive && !strcmp(stage, "grid") ? surface.expected_height(i) : NAN;
            return pcb::measure(0.02F, z, [&](float& raw) -> const char* {
                ++touches;
                raw = 0.015F;
                return nullptr;
            }, [](const pcb::Samples&, int, const char*) {}, prediction);
        };
        assert(!surface.scan(0.02F, 0.15F, measure, [](int, float) { assert(false); }));
        assert(touches == (adaptive ? 49 : 81));
    }
    int n = 0;
    float value;
    assert(pcb::measure(0.02F, value, [&](float& raw) -> const char* {
        ++n;
        raw = 0.125F;
        return nullptr;
    }, [](const pcb::Samples&, int, const char*) {}, 0.0F) && n == 3);
    PcbReview r;
    r.begin_charge(60);
    const uint32_t t = 0xff000000U;
    assert(!r.pickup_allowed(t));
    assert(r.voltage_report(3.8F, t) == 60);
    assert(r.voltage_report(3.8F, t+59000000U) == 1 && !r.pickup_allowed(t+59000000U));
    assert(r.voltage_report(3.6F, t+60000000U) == 0 && !r.pickup_allowed(t+60000000U));
    assert(!r.voltage_report(3.8F, t+61000000U) && r.pickup_allowed(t+61000000U));
    assert(!r.pickup_allowed(t+67000000U));
    r.begin_charge(300);
    assert(!r.pickup_allowed(t) && r.voltage_report(3.8F, t) == 300);
}

int main()
{
    interrupted_scan();
    adaptive_and_charging();
    samples();
    maps();
    partial_bottom();
    playback();
    recovery();
    recovery_hold();
    puts("PCB probe tests passed");
}
