// wheel_odometry_node.cpp — /wheel_counts (JointState, raw counts) -> /odom + odom->base_footprint TF.
//
// Runs separately from imu_bridge. Parameters are Pi-side so they can be tuned without a firmware reflash.
#include <array>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "my_rover_nodes/wheel_odometry.h"

class WheelOdometryNode : public rclcpp::Node {
public:
    WheelOdometryNode() : Node("wheel_odometry") {
        const double diameter = declare_parameter<double>("wheel_diameter_m", 0.06604);   // 2.6 in, measured
        const int    cpr      = declare_parameter<int>("counts_per_rev", 20);             // confirmed
        const double track    = declare_parameter<double>("track_width_m", 0.1778);       // 7 in physical; calibrate
        const double window   = declare_parameter<double>("velocity_window_s", 0.2);   // 1 count = 10 mm, so shorter windows are noisy
        in_topic_   = declare_parameter<std::string>("counts_topic", "wheel_counts");
        odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        // First-guess covariances (not measured). Heading from skid-steer wheels is weak, so yaw is loose.
        pos_var_ = declare_parameter<double>("position_variance", 0.01);
        yaw_var_ = declare_parameter<double>("yaw_variance", 0.1);
        vx_var_  = declare_parameter<double>("vx_variance", 0.01);
        wz_var_  = declare_parameter<double>("wz_variance", 0.1);

        const double mpc = M_PI * diameter / static_cast<double>(cpr);
        odom_ = std::make_unique<rover::WheelOdometry>(mpc, track, window);

        pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        if (publish_tf_) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        sub_ = create_subscription<sensor_msgs::msg::JointState>(
            in_topic_, 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { onCounts(*m); });

        RCLCPP_INFO(get_logger(),
                    "wheel_odometry: %.3f mm/count (diameter %.4f m, %d counts/rev), track %.4f m, TF %s",
                    mpc * 1000.0, diameter, cpr, track, publish_tf_ ? "on" : "off");
    }

private:
    void onCounts(const sensor_msgs::msg::JointState& m) {
        // Map by joint name so a changed order can't silently swap wheels.
        if (!mapped_) {
            if (!buildMap(m)) return;
        }
        std::array<int64_t, 4> c{};
        for (int i = 0; i < 4; i++) c[i] = std::llround(m.position[idx_[i]]);
        const double t = static_cast<double>(m.header.stamp.sec) + 1e-9 * m.header.stamp.nanosec;
        odom_->update(c, t);
        publish(m.header.stamp);
    }

    bool buildMap(const sensor_msgs::msg::JointState& m) {
        static const char* want[4] = {"LF", "LR", "RF", "RR"};
        if (m.name.size() < 4 || m.position.size() < 4) {
            RCLCPP_WARN_ONCE(get_logger(), "wheel_counts message has fewer than 4 joints");
            return false;
        }
        for (int i = 0; i < 4; i++) {
            idx_[i] = -1;
            for (size_t k = 0; k < m.name.size(); k++)
                if (m.name[k] == want[i]) idx_[i] = static_cast<int>(k);
            if (idx_[i] < 0 || static_cast<size_t>(idx_[i]) >= m.position.size()) {
                RCLCPP_ERROR_ONCE(get_logger(), "joint %s not found in wheel_counts", want[i]);
                return false;
            }
        }
        mapped_ = true;
        return true;
    }

    void publish(const builtin_interfaces::msg::Time& stamp) {
        const auto& s = odom_->state();
        const double qz = std::sin(s.theta / 2.0), qw = std::cos(s.theta / 2.0);

        nav_msgs::msg::Odometry o;
        o.header.stamp = stamp;
        o.header.frame_id = odom_frame_;
        o.child_frame_id = base_frame_;
        o.pose.pose.position.x = s.x;
        o.pose.pose.position.y = s.y;
        o.pose.pose.orientation.z = qz;
        o.pose.pose.orientation.w = qw;
        o.twist.twist.linear.x = s.vx;
        o.twist.twist.angular.z = s.wz;
        // 6x6 row-major covariances; unmeasured axes get a large value.
        o.pose.covariance = {pos_var_, 0, 0, 0, 0, 0,
                             0, pos_var_, 0, 0, 0, 0,
                             0, 0, 1e6, 0, 0, 0,
                             0, 0, 0, 1e6, 0, 0,
                             0, 0, 0, 0, 1e6, 0,
                             0, 0, 0, 0, 0, yaw_var_};
        o.twist.covariance = {vx_var_, 0, 0, 0, 0, 0,
                              0, 1e6, 0, 0, 0, 0,      // vy: a skid-steer base can't be measured sideways
                              0, 0, 1e6, 0, 0, 0,
                              0, 0, 0, 1e6, 0, 0,
                              0, 0, 0, 0, 1e6, 0,
                              0, 0, 0, 0, 0, wz_var_};
        pub_->publish(o);

        if (tf_) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = stamp;
            t.header.frame_id = odom_frame_;
            t.child_frame_id = base_frame_;
            t.transform.translation.x = s.x;
            t.transform.translation.y = s.y;
            t.transform.rotation.z = qz;
            t.transform.rotation.w = qw;
            tf_->sendTransform(t);
        }
    }

    std::string in_topic_, odom_frame_, base_frame_;
    bool publish_tf_ = true, mapped_ = false;
    double pos_var_, yaw_var_, vx_var_, wz_var_;
    int idx_[4] = {0, 1, 2, 3};

    std::unique_ptr<rover::WheelOdometry> odom_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WheelOdometryNode>());
    rclcpp::shutdown();
    return 0;
}