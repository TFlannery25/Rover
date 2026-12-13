// drive_command.h — turns a body velocity (v, omega) into per-side wheel speed targets.
// Header-only, no ROS or OS dependencies, so it can be unit-tested on its own.
//
// Skid-steer differential model (same geometry the wheel_odometry node uses):
//   v_left  = v - omega * track / 2
//   v_right = v + omega * track / 2
//   counts/s = speed / meters_per_count
// The STM32 only ever sees counts/s: it knows nothing about wheel diameter or track width.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rover {

struct WheelTargets {
    double  left_cps  = 0.0;   // counts/s after scaling/clamping
    double  right_cps = 0.0;
    int16_t left_units  = 0;   // wire format: 0.1 counts/s
    int16_t right_units = 0;
};

// If either side would exceed max_cps, BOTH sides are scaled down by the same factor, so the
// commanded turning radius is preserved (the rover slows down instead of changing its path).
inline WheelTargets twistToTargets(double v, double omega, double track_m,
                                   double meters_per_count, double max_cps) {
    double l = (v - omega * track_m / 2.0) / meters_per_count;
    double r = (v + omega * track_m / 2.0) / meters_per_count;

    const double peak = std::max(std::fabs(l), std::fabs(r));
    if (peak > max_cps && peak > 0.0) {
        const double s = max_cps / peak;
        l *= s;
        r *= s;
    }

    auto toUnits = [](double cps) {
        const long u = std::lround(cps * 10.0);
        return static_cast<int16_t>(std::max(-32767L, std::min(32767L, u)));
    };

    WheelTargets t;
    t.left_cps    = l;
    t.right_cps   = r;
    t.left_units  = toUnits(l);
    t.right_units = toUnits(r);
    return t;
}

}  // namespace rover