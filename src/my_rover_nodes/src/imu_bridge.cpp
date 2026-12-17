// imu_bridge.cpp — reads frames from the STM32 over serial and publishes
//   /imu           sensor_msgs/Imu         (IMU frames, type 0x01)
//   /wheel_counts  sensor_msgs/JointState  (wheel frames, type 0x02; debug/plot topic)
// and sends velocity commands to the STM32 (type 0x10) from
//   /cmd_vel       geometry_msgs/Twist     (v in m/s, omega in rad/s)
// Commands are converted to per-side counts/s and sent at a fixed rate (default 20 Hz). If
// /cmd_vel goes quiet, the node sends "brake" frames instead; the STM32's own 250 ms timeout
// is the second layer if the Pi stops talking altogether.
//
// Layers (kept separate on purpose):
//   SerialPort       (serial_port.h)    raw bytes in/out of /dev/stm32
//   FrameParser      (rover_protocol.h) bytes -> CRC-checked frames, resync, stats
//   ImuBridge (here) frames -> ROS messages
//
// The node polls the port from a timer (no extra thread).
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

#include "drive_command.h"
#include "rover_protocol.h"
#include "serial_port.h"

using namespace std::chrono_literals;

class ImuBridge : public rclcpp::Node {
public:
    ImuBridge() : Node("imu_bridge") {
        port_path_   = declare_parameter<std::string>("serial_port", "/dev/stm32");
        baud_        = declare_parameter<int>("baudrate", 115200);
        frame_id_    = declare_parameter<std::string>("frame_id", "imu_link");
        topic_       = declare_parameter<std::string>("topic", "imu");
        poll_ms_     = declare_parameter<int>("poll_period_ms", 5);
        zero_yaw_    = declare_parameter<bool>("zero_yaw_on_start", true);
        // Variances (sigma^2). First estimates from observed noise at rest; tune later.
        gyro_var_    = declare_parameter<double>("gyro_variance", 0.0025);    // (0.05 rad/s)^2
        accel_var_   = declare_parameter<double>("accel_variance", 0.01);     // (0.1 m/s^2)^2
        yaw_var_     = declare_parameter<double>("yaw_variance", 0.05);       // rad^2, yaw drifts
        // Roll/pitch are not measured by the firmware; large variance = "don't trust".
        tilt_var_    = declare_parameter<double>("roll_pitch_variance", 1000.0);

        wheels_topic_ = declare_parameter<std::string>("wheels_topic", "wheel_counts");
        vel_window_ms_ = declare_parameter<int>("wheel_velocity_window_ms", 100);

        // Command path (Pi -> STM32). Geometry must match the wheel_odometry node: when you
        // recalibrate wheel_diameter_m / track_width_m, change both nodes.
        send_commands_ = declare_parameter<bool>("send_commands", true);
        cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
        // /cmd_vel message type. Nav2 publishes Twist; the TurtleBot3 keyboard teleop publishes
        // TwistStamped. A type mismatch connects nothing and prints no error, so pick the one you use.
        cmd_vel_stamped_ = declare_parameter<bool>("cmd_vel_stamped", false);
        wheel_cmd_topic_ = declare_parameter<std::string>("wheel_cmd_topic", "wheel_cmd");
        const double wheel_diameter_m = declare_parameter<double>("wheel_diameter_m", 0.06604);
        const int    counts_per_rev   = declare_parameter<int>("counts_per_rev", 20);
        track_width_m_   = declare_parameter<double>("track_width_m", 0.1778);
        const double cmd_send_hz      = declare_parameter<double>("cmd_send_hz", 20.0);
        cmd_timeout_s_   = declare_parameter<double>("cmd_vel_timeout_s", 0.5);
        // Per-wheel speed limit, counts/s (1 count = ~10.4 mm, so 100 = ~1.0 m/s). Start low.
        max_wheel_cps_   = std::min(3000.0, std::max(1.0, declare_parameter<double>("max_wheel_cps", 100.0)));
        if (wheel_diameter_m <= 0.0 || counts_per_rev <= 0 || track_width_m_ <= 0.0 || cmd_send_hz <= 0.0)
            throw std::runtime_error("wheel_diameter_m, counts_per_rev, track_width_m and cmd_send_hz must be > 0");
        meters_per_count_ = 3.14159265358979323846 * wheel_diameter_m / counts_per_rev;

        pub_ = create_publisher<sensor_msgs::msg::Imu>(topic_, 10);
        wheels_pub_ = create_publisher<sensor_msgs::msg::JointState>(wheels_topic_, 10);
        wheel_cmd_pub_ = create_publisher<sensor_msgs::msg::JointState>(wheel_cmd_topic_, 10);
        if (cmd_vel_stamped_) {
            cmd_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                cmd_vel_topic_, 10,
                [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) { onCmdVel(m->twist); });
        } else {
            cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
                cmd_vel_topic_, 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) { onCmdVel(*m); });
        }
        poll_timer_  = create_wall_timer(std::chrono::milliseconds(poll_ms_), [this] { poll(); });
        cmd_timer_   = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / cmd_send_hz)),
            [this] { sendCommand(); });
        stats_timer_ = create_wall_timer(10s, [this] { logStats(); });

        RCLCPP_INFO(get_logger(), "Publishing /%s (frame %s) and /%s from %s @ %d baud",
                    topic_.c_str(), frame_id_.c_str(), wheels_topic_.c_str(), port_path_.c_str(), baud_);
        RCLCPP_INFO(get_logger(), "Commands: %s /%s (%s) -> STM32 at %.0f Hz, %.1f mm/count, track %.4f m, "
                    "max %.0f counts/s, brake if /%s silent > %.2f s",
                    send_commands_ ? "ENABLED," : "DISABLED (send_commands=false),", cmd_vel_topic_.c_str(),
                    cmd_vel_stamped_ ? "TwistStamped" : "Twist",
                    cmd_send_hz, meters_per_count_ * 1000.0, track_width_m_, max_wheel_cps_,
                    cmd_vel_topic_.c_str(), cmd_timeout_s_);
        tryOpen();
    }

private:
    void tryOpen() {
        if (port_.open(port_path_, baud_)) {
            RCLCPP_INFO(get_logger(), "Opened %s", port_path_.c_str());
            warned_ = false;
        } else if (!warned_) {
            RCLCPP_WARN(get_logger(), "Cannot open serial port: %s (retrying every second)", port_.lastError().c_str());
            warned_ = true;
        }
    }

    // Called on a real read/write error (e.g. cable unplugged): drop the port and all stream state.
    void handlePortFailure(const char* what) {
        RCLCPP_ERROR(get_logger(), "Serial %s failed (%s); closing and retrying", what, port_.lastError().c_str());
        port_.close();
        parser_ = rover::FrameParser();                      // discard any half-received frame
        lastSeq_ = -1;
        wLastSeq_ = -1;
        haveRef_ = false;
    }

    void onCmdVel(const geometry_msgs::msg::Twist& m) {
        cmdV_ = m.linear.x;                                  // forward speed, m/s
        cmdW_ = m.angular.z;                                 // yaw rate, rad/s
        lastCmdTime_ = std::chrono::steady_clock::now();
        haveCmd_ = true;
    }

    // Runs at cmd_send_hz. Always sends a frame while the port is open: an "enabled" frame
    // while /cmd_vel is fresh, a "brake" frame otherwise. The constant stream is also the
    // heartbeat the STM32 watches.
    void sendCommand() {
        if (!send_commands_ || !port_.isOpen()) return;

        bool enabled = false;
        rover::WheelTargets t;
        const double age_s = haveCmd_
            ? std::chrono::duration<double>(std::chrono::steady_clock::now() - lastCmdTime_).count()
            : 1e9;
        if (age_s <= cmd_timeout_s_) {
            if (std::isfinite(cmdV_) && std::isfinite(cmdW_)) {
                t = rover::twistToTargets(cmdV_, cmdW_, track_width_m_, meters_per_count_, max_wheel_cps_);
                enabled = true;
            } else if (!warnedNan_) {
                RCLCPP_WARN(get_logger(), "/%s contained NaN/inf; braking", cmd_vel_topic_.c_str());
                warnedNan_ = true;
            }
        }
        if (enabled) warnedNan_ = false;

        if (enabled != lastEnabled_) {
            if (enabled) RCLCPP_INFO(get_logger(), "/%s active: driving", cmd_vel_topic_.c_str());
            else if (haveCmd_ && age_s > cmd_timeout_s_)
                RCLCPP_INFO(get_logger(), "/%s silent for > %.2f s: braking", cmd_vel_topic_.c_str(), cmd_timeout_s_);
            lastEnabled_ = enabled;
        }

        uint8_t frame[rover::kVelocityCmdFrameLen];
        const size_t n = rover::encodeVelocityCmd(cmdSeq_++, enabled, t.left_units, t.right_units, frame);
        const ssize_t w = port_.write(frame, n);
        if (w < 0) { handlePortFailure("write"); return; }
        if (static_cast<size_t>(w) == n) cmdSent_++;
        else cmdShort_++;                                    // partial write: the CRC will reject it

        // For plotting target vs measured speed (counts/s; same units as /wheel_counts velocity).
        sensor_msgs::msg::JointState js;
        js.header.stamp = now();
        js.name = {"L", "R"};
        js.velocity = {t.left_cps, t.right_cps};
        wheel_cmd_pub_->publish(js);
    }

    void poll() {
        if (!port_.isOpen()) {
            if (++retry_ticks_ * poll_ms_ >= 1000) { retry_ticks_ = 0; tryOpen(); }
            return;
        }

        batch_.clear();
        wbatch_.clear();
        uint8_t chunk[256];
        for (;;) {                                           // drain everything currently waiting
            ssize_t n = port_.read(chunk, sizeof chunk);
            if (n < 0) {
                handlePortFailure("read");
                break;
            }
            if (n == 0) break;
            parser_.feed(chunk, static_cast<size_t>(n),
                [this](uint8_t type, const uint8_t* payload, size_t len) {
                    if (type == rover::kMsgImu && len == rover::kImuPayloadLen)
                        batch_.push_back(rover::decodeImu(payload));
                    else if (type == rover::kMsgWheels && len == rover::kWheelsPayloadLen)
                        wbatch_.push_back(rover::decodeWheels(payload));
                });
            if (static_cast<size_t>(n) < sizeof chunk) break;
        }
        if (batch_.empty() && wbatch_.empty()) return;

        // Stamp with the Pi's receive time. If several frames arrived in one read, back-date
        // the earlier ones by their STM32 timestamp differences so they stay evenly spaced.
        const rclcpp::Time now = this->now();
        if (!batch_.empty()) {
            const uint32_t tLast = batch_.back().timestamp_ms;
            for (const auto& m : batch_) {
                const int64_t age_ms = static_cast<int32_t>(tLast - m.timestamp_ms);   // wrap-safe
                publish(m, now - rclcpp::Duration(std::chrono::milliseconds(age_ms)));
            }
        }
        if (!wbatch_.empty()) {
            const uint32_t tLast = wbatch_.back().timestamp_ms;
            for (const auto& w : wbatch_) {
                const int64_t age_ms = static_cast<int32_t>(tLast - w.timestamp_ms);
                publishWheels(w, now - rclcpp::Duration(std::chrono::milliseconds(age_ms)));
            }
        }
    }

    // Wheel counts -> JointState. position[i] = raw cumulative counts (NOT radians yet:
    // slots per revolution is still unverified), velocity[i] = counts/s over a sliding window.
    // Order matches the firmware enum: LF, LR, RF, RR.
    void publishWheels(const rover::WheelsMsg& w, const rclcpp::Time& stamp) {
        if (wLastSeq_ >= 0) {
            const int diff = (w.seq - wLastSeq_) & 0xFF;
            if (diff == 0)      wDup_++;
            else if (diff != 1) wLost_ += diff - 1;
        }
        wLastSeq_ = w.seq;
        wCount_++;

        if (!haveRef_) {
            for (int i = 0; i < 4; i++) { refCount_[i] = w.count[i]; vel_[i] = 0.0; }
            refTs_ = w.timestamp_ms;
            haveRef_ = true;
        } else {
            const uint32_t dt_ms = w.timestamp_ms - refTs_;                       // wrap-safe
            if (dt_ms >= static_cast<uint32_t>(vel_window_ms_)) {
                for (int i = 0; i < 4; i++) {
                    vel_[i] = static_cast<double>(w.count[i] - refCount_[i]) * 1000.0 / dt_ms;
                    refCount_[i] = w.count[i];
                }
                refTs_ = w.timestamp_ms;
            }
        }

        sensor_msgs::msg::JointState msg;
        msg.header.stamp = stamp;
        msg.name = {"LF", "LR", "RF", "RR"};
        msg.position.resize(4);
        msg.velocity.resize(4);
        for (int i = 0; i < 4; i++) {
            msg.position[i] = static_cast<double>(w.count[i]);
            msg.velocity[i] = vel_[i];
        }
        wheels_pub_->publish(msg);
    }

    void publish(const rover::ImuMsg& m, const rclcpp::Time& stamp) {
        // sequence bookkeeping (uint8 wraps at 256)
        if (lastSeq_ >= 0) {
            const int diff = (m.seq - lastSeq_) & 0xFF;
            if (diff == 0)      duplicates_++;
            else if (diff != 1) lost_ += diff - 1;
        }
        lastSeq_ = m.seq;
        count_++;

        if (zero_yaw_ && !haveYaw0_) { yaw0_ = m.yaw; haveYaw0_ = true; }
        double yaw = m.yaw - (zero_yaw_ ? yaw0_ : 0.0);
        yaw = std::atan2(std::sin(yaw), std::cos(yaw));      // re-wrap to +-pi

        sensor_msgs::msg::Imu msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id_;

        // Firmware sends yaw only, so roll = pitch = 0 here.
        msg.orientation.x = 0.0;
        msg.orientation.y = 0.0;
        msg.orientation.z = std::sin(yaw / 2.0);
        msg.orientation.w = std::cos(yaw / 2.0);
        msg.orientation_covariance = {tilt_var_, 0, 0,  0, tilt_var_, 0,  0, 0, yaw_var_};

        msg.angular_velocity.x = m.gyro[0];
        msg.angular_velocity.y = m.gyro[1];
        msg.angular_velocity.z = m.gyro[2];
        msg.angular_velocity_covariance = {gyro_var_, 0, 0,  0, gyro_var_, 0,  0, 0, gyro_var_};

        msg.linear_acceleration.x = m.accel[0];
        msg.linear_acceleration.y = m.accel[1];
        msg.linear_acceleration.z = m.accel[2];
        msg.linear_acceleration_covariance = {accel_var_, 0, 0,  0, accel_var_, 0,  0, 0, accel_var_};

        pub_->publish(msg);
    }

    void logStats() {
        const auto& s = parser_.stats();
        const double hz = static_cast<double>(count_ - countAtLastLog_) / 10.0;
        countAtLastLog_ = count_;
        const double whz = static_cast<double>(wCount_ - wCountAtLastLog_) / 10.0;
        wCountAtLastLog_ = wCount_;
        RCLCPP_INFO(get_logger(), "imu: %.1f Hz  wheels: %.1f Hz  frames=%u crc_fail=%u bad_len=%u lost imu=%u wheels=%u dup imu=%u wheels=%u  cmd tx=%u short=%u",
                    hz, whz, s.framesOk, s.crcFailures, s.badLengths, lost_, wLost_, duplicates_, wDup_,
                    cmdSent_, cmdShort_);
        if (lost_ > lostAtLastLog_ || wLost_ > wLostAtLastLog_ || s.crcFailures > crcAtLastLog_)
            RCLCPP_WARN(get_logger(), "link errors in the last 10 s: lost imu=%u wheels=%u crc_fail=%u",
                        lost_ - lostAtLastLog_, wLost_ - wLostAtLastLog_, s.crcFailures - crcAtLastLog_);
        lostAtLastLog_ = lost_;
        wLostAtLastLog_ = wLost_;
        crcAtLastLog_ = s.crcFailures;
    }

    // parameters
    std::string port_path_, frame_id_, topic_, wheels_topic_;
    int baud_ = 115200, poll_ms_ = 5, vel_window_ms_ = 100;
    bool zero_yaw_ = true;
    double gyro_var_, accel_var_, yaw_var_, tilt_var_;

    // command path
    bool send_commands_ = true;
    std::string cmd_vel_topic_, wheel_cmd_topic_;
    bool cmd_vel_stamped_ = false;
    double track_width_m_ = 0.1778, meters_per_count_ = 0.0, cmd_timeout_s_ = 0.5, max_wheel_cps_ = 100.0;

    // layers
    rover::SerialPort port_;
    rover::FrameParser parser_;
    std::vector<rover::ImuMsg> batch_;
    std::vector<rover::WheelsMsg> wbatch_;

    // ROS
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheels_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr wheel_cmd_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_sub_;
    rclcpp::TimerBase::SharedPtr poll_timer_, stats_timer_, cmd_timer_;

    // state
    bool warned_ = false, haveYaw0_ = false;
    int retry_ticks_ = 0, lastSeq_ = -1;
    float yaw0_ = 0.0f;
    uint32_t count_ = 0, countAtLastLog_ = 0, lost_ = 0, lostAtLastLog_ = 0;
    uint32_t duplicates_ = 0, crcAtLastLog_ = 0;

    // command state
    double cmdV_ = 0.0, cmdW_ = 0.0;
    bool haveCmd_ = false, lastEnabled_ = false, warnedNan_ = false;
    std::chrono::steady_clock::time_point lastCmdTime_{};
    uint8_t cmdSeq_ = 0;
    uint32_t cmdSent_ = 0, cmdShort_ = 0;

    // wheel state
    int wLastSeq_ = -1;
    uint32_t wCount_ = 0, wCountAtLastLog_ = 0, wLost_ = 0, wLostAtLastLog_ = 0, wDup_ = 0;
    bool haveRef_ = false;
    int32_t refCount_[4] = {0, 0, 0, 0};
    uint32_t refTs_ = 0;
    double vel_[4] = {0, 0, 0, 0};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuBridge>());
    rclcpp::shutdown();
    return 0;
}