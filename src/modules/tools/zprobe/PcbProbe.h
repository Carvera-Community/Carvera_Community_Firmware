#pragma once

#include <cmath>

namespace pcb {

struct Samples {
    float raw[3] = {NAN, NAN, NAN};
    float median = NAN;
    float spread = NAN;
};

// The read callback returns the reason to stop, or nullptr after a released touch.
template<class Read, class Report>
bool measure(float limit, float& result, Read read, Report report, float expected = NAN)
{
    for(int retry = 0; retry <= 1; ++retry) {
        Samples set;
        for(float& z : set.raw) {
            const char *error = read(z);
            if(error || !std::isfinite(z)) {
                report(set, retry, error ? error : "invalid reading");
                return false;
            }
            if(!retry && &z == set.raw && std::isfinite(expected) && fabsf(z - expected) <= limit) {
                result = set.median = z;
                report(set, 0, "adaptive");
                return true;
            }
        }
        const float a = set.raw[0], b = set.raw[1], c = set.raw[2];
        const float lo = fminf(a, b), hi = fmaxf(a, b);
        set.spread = fmaxf(hi, c) - fminf(lo, c);
        // Allow for float rounding of travel distances at the spread boundary.
        const bool disagree = set.spread > limit + 0.000001F;
        set.median = fmaxf(lo, fminf(hi, c));
        if(disagree) {
            report(set, retry, retry ? "reject spread" : "retry spread");
            continue;
        }
        report(set, retry, "ok");
        result = set.median;
        return true;
    }
    return false;
}

// Only a full, verified downward stroke may be retraced. A pretrigger,
// rejected move, reversed axis or partial stop cannot qualify as a miss.
inline bool completed_descent(float start, float bottom, float travel, float limit)
{
    return std::isfinite(start) && std::isfinite(bottom) && std::isfinite(travel)
        && limit > 0 && bottom < start && travel > 0
        && bottom == start - limit && fabsf(travel - limit) < 0.01F;
}

struct Surface {
    float *grid;
    int nx, ny;
    float dx, dy;
    float reference = NAN, end = NAN;
    int rechecks = 0;
    int unresolved = -1;
    int cursor = 0; // Next serpentine position. Grid storage remains row-major.

    float range() const {
        float low = grid[0], high = grid[0];
        for(int i = 1; i < nx*ny; ++i) {
            low = fminf(low, grid[i]);
            high = fmaxf(high, grid[i]);
        }
        return high - low;
    }

    bool valid_reference(float spread) const {
        return grid && cursor > 0 && cursor <= nx*ny && std::isfinite(reference)
            && std::isfinite(grid[0]) && fabsf(grid[0]) <= spread + 0.000001F;
    }

    bool can_resume(int i, float spread) const {
        return valid_reference(spread) && i > 0 && i < nx*ny
            && (cursor == nx*ny || (point_index() == i && std::isnan(grid[i])));
    }

    int point_index() const {
        int row = cursor / nx, column = cursor % nx;
        return row*nx + ((row & 1) ? nx-1-column : column);
    }

    // Only previously measured neighbors are populated during the first pass.
    float expected_height(int i) const {
        return reference + estimate(i, 0.0F);
    }

    // Every stored height is relative to the original slow reference.
    // Use the median of adjoining offsets so a second deep hole cannot
    // pull the estimate toward it. Never include the suspect itself.
    float estimate(int index, float spread) const
    {
        if(index <= 0 || index >= nx*ny) return NAN;
        const int x = index % nx, y = index / nx;
        float samples[8];
        int n = 0;
        for(int j = y-1; j <= y+1; ++j) {
            for(int i = x-1; i <= x+1; ++i) {
                if(i < 0 || i >= nx || j < 0 || j >= ny || (i == x && j == y)) continue;
                float h = grid[j*nx+i];
                if(!std::isfinite(h)) continue;
                int k = n++;
                while(k && samples[k-1] > h) {
                    samples[k] = samples[k-1];
                    --k;
                }
                samples[k] = h;
            }
        }
        if(n < 3) return NAN;
        float offset = (samples[(n-1)/2] + samples[n/2])*0.5F;
        return fabsf(offset) <= spread ? 0.0F : offset;
    }

    // Leave the test point out of a local plane fit. Shift the 3x3 window
    // inward at an edge so there are still two independent slope estimates.
    float predict(int index) const
    {
        const int x = index % nx, y = index / nx;
        const int left = x == 0 ? 0 : (x == nx-1 ? nx-3 : x-1);
        const int bottom = y == 0 ? 0 : (y == ny-1 ? ny-3 : y-1);
        float w = 0, u = 0, v = 0, z = 0, uu = 0, vv = 0, uv = 0, uz = 0, vz = 0;
        for(int j = bottom; j < bottom+3; ++j) {
            for(int i = left; i < left+3; ++i) {
                if(i == x && j == y) continue;
                float a = (i-x)*dx, b = (j-y)*dy;
                float weight = 1.0F / (a*a + b*b);
                float h = grid[j*nx+i];
                w += weight;
                u += weight*a;
                v += weight*b;
                z += weight*h;
                uu += weight*a*a;
                vv += weight*b*b;
                uv += weight*a*b;
                uz += weight*a*h;
                vz += weight*b*h;
            }
        }
        // Eliminate the intercept, solve for slopes, evaluate at (0,0).
        uu -= u*u/w;
        vv -= v*v/w;
        uv -= u*v/w;
        uz -= u*z/w;
        vz -= v*z/w;
        float det = uu*vv - uv*uv;
        if(!(det > 0)) return NAN;
        return (z - (u*(uz*vv - vz*uv) + v*(vz*uu - uz*uv))/det)/w;
    }

    template<class Measure, class Flag>
    const char *scan(float spread, float limit, Measure measure, Flag flag)
    {
        cursor = 0;
        unresolved = -1;
        for(int i = 0; i < nx*ny; ++i) grid[i] = NAN;
        if(!measure(0, "reference", reference) || !std::isfinite(reference)) return "reference touch failed";
        return continue_scan(spread, limit, measure, flag);
    }

    template<class Measure, class Flag>
    const char *continue_scan(float spread, float limit, Measure measure, Flag flag)
    {
        unresolved = -1;
        for(; cursor < nx*ny; ++cursor) {
            int i = point_index();
            float z;
            if(!measure(i, "grid", z)) return "grid touch failed";
            grid[i] = z - reference;
            if(i == 0 && (!std::isfinite(grid[0]) || fabsf(grid[0]) > spread + 0.000001F)) return "reference disagrees with first point";
        }

        if(!validate(limit, [&](int i, float fit, float& z, int) {
            flag(i, fit);
            ++rechecks;
            if(!measure(i, "recheck", z)) return false;
            z -= reference;
            return i != 0 || fabsf(z) <= spread + 0.000001F;
        }) && unresolved <= 0) return "unresolved deviation, inspect surface and reference";

        if(!measure(0, "end", end)) {
            unresolved = -1;
            return "final reference failed";
        }
        if(!std::isfinite(end) || fabsf(end - reference) > spread + 0.000001F) {
            unresolved = -1;
            return "reference drift";
        }
        return unresolved < 0 ? nullptr : "unresolved grid point";
    }

    template<class Measure>
    bool verify_reference(float spread, Measure measure) {
        return measure(0, "verify", end) && std::isfinite(end) &&
               fabsf(end - reference) <= spread + 0.000001F;
    }

    // Revisit the selected outlier and any other exhausted spread sets.
    // The board must still agree with the first slow Z both before and after.
    template<class Measure>
    bool retry(int index, float spread, float limit, Measure measure) {
        if(index <= 0 || index >= nx*ny) return false;
        if(!verify_reference(spread, measure)) return false;
        for(int i = 1; i < nx*ny; ++i) {
            if(i != index && std::isfinite(grid[i])) continue;
            float z;
            ++rechecks;
            if(!measure(i, "retry", z)) return false;
            grid[i] = z - reference;
        }
        // A large deviation can mask a second one. Refit after each new
        // contact and return to the operator if the same point persists.
        for(int pass = 0; pass < 3; ++pass) {
            int i = suspect(limit);
            if(i <= 0 || i == index || !std::isfinite(grid[i])) break;
            float z;
            ++rechecks;
            if(!measure(i, "retry", z)) return false;
            grid[i] = z - reference;
            index = i;
        }
        return verify_reference(spread, measure);
    }

    // Missing values are exhausted spread retries. Resolve them before
    // fitting, since even a single missing neighbor invalidates a fit.
    int suspect(float limit) const
    {
        for(int i = 0; i < nx*ny; ++i) {
            if(!std::isfinite(grid[i])) return i;
        }
        float worst = limit;
        int index = -1;
        for(int i = 0; i < nx*ny; ++i) {
            float residual = fabsf(grid[i] - predict(i));
            if(!std::isfinite(residual)) return 0; // invalid fit, never repair the reference
            if(residual > worst) {
                worst = residual;
                index = i;
            }
        }
        return index;
    }

    // Check the largest residual first: a spike can distort nearby fits too.
    template<class Reprobe>
    bool validate(float limit, Reprobe reprobe) {
        unresolved = -1;
        for(int pass = 0; ; ++pass) {
            const int i = suspect(limit);
            if(i < 0) return true;
            if(!std::isfinite(grid[i]) || pass >= 3) {
                unresolved = i;
                return false;
            }
            float expected = predict(i);
            float measured = NAN;
            if(!std::isfinite(expected) || !reprobe(i, expected, measured, pass)) return false;
            grid[i] = measured;
            if(!std::isfinite(measured) || fabsf(measured - expected) > limit) {
                unresolved = i;
                return false;
            }
        }
    }
};

} // namespace pcb
