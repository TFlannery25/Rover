// wheel_odometry.h — skid-steer dead reckoning from cumulative wheel counts.
// Pure C++ (no ROS), so it can be unit-tested on its own.
//
// Counts are cumulative and signed, in the firmware's wheel order: LF, LR, RF, RR.
// Left side = average of LF and LR, right side = average of RF and RR.
//   d   = (left + right) / 2            distance moved
//   dth = (right - left) / track_width  heading change (CCW positive)
// The pose is integrated with the midpoint method. Speeds are computed over a short
// window because one count is about 10 mm, so single-frame speeds are mostly 0 or 1 count.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace rover {

struct OdomState {
    double x = 0.0, y = 0.0, theta = 0.0;   // m, m, rad (theta wrapped to +-pi)
    double vx = 0.0, wz = 0.0;              // m/s forward, rad/s CCW
};

class WheelOdometry {
public:
    WheelOdometry(double meters_per_count, double track_width_m, double window_s = 0.1, double max_gap_s = 0.5)
        : mpc_(meters_per_count), track_(track_width_m), window_(window_s), maxGap_(max_gap_s) {}

    // counts: cumulative counts LF, LR, RF, RR. t_sec: timestamp of this sample in seconds.
    void update(const std::array<int64_t, 4>& counts, double t_sec) {
        if (!have_) {                        // first sample is only the baseline
            last_ = counts; lastT_ = t_sec; have_ = true;
            return;
        }
        const double dt = t_sec - lastT_;
        if (dt <= 0.0) return;               // duplicate or out-of-order stamp: ignore

        const double dl = 0.5 * ((counts[0] - last_[0]) + (counts[1] - last_[1])) * mpc_;
        const double dr = 0.5 * ((counts[2] - last_[2]) + (counts[3] - last_[3])) * mpc_;
        const double d   = 0.5 * (dl + dr);
        const double dth = (dr - dl) / track_;

        s_.x += d * std::cos(s_.theta + 0.5 * dth);
        s_.y += d * std::sin(s_.theta + 0.5 * dth);
        s_.theta = wrap(s_.theta + dth);

        if (dt > maxGap_) {                  // data gap: distance is still right (counts are
            accD_ = accTh_ = accT_ = 0.0;    // cumulative) but the speed over it is meaningless
            s_.vx = s_.wz = 0.0;
        } else {
            accD_ += d; accTh_ += dth; accT_ += dt;
            if (accT_ >= window_) {
                s_.vx = accD_ / accT_;
                s_.wz = accTh_ / accT_;
                accD_ = accTh_ = accT_ = 0.0;
            }
        }
        last_ = counts; lastT_ = t_sec;
    }

    const OdomState& state() const { return s_; }
    void reset() { s_ = OdomState(); have_ = false; accD_ = accTh_ = accT_ = 0.0; }

private:
    static double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

    double mpc_, track_, window_, maxGap_;
    OdomState s_;
    bool have_ = false;
    std::array<int64_t, 4> last_{};
    double lastT_ = 0.0, accD_ = 0.0, accTh_ = 0.0, accT_ = 0.0;
};

}  // namespace rover