#include "ackermann_chassis/chassis_controller.hpp"
#include "ackermann_interfaces/msg/drive.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
namespace ac = ackermann_chassis;
using Drive = ackermann_interfaces::msg::Drive;
using JointState = sensor_msgs::msg::JointState;
using Float = std_msgs::msg::Float64;
using Status = std_msgs::msg::String;

const std::array<std::string, 4> actuators{
    "front_left_steering", "front_right_steering", "rear_left_wheel", "rear_right_wheel"};
constexpr double pi = 3.14159265358979323846;

const char* state_name(ac::CommandState state)
{
    switch (state) {
    case ac::CommandState::AwaitingCommand: return "awaiting_command";
    case ac::CommandState::Tracking: return "tracking";
    case ac::CommandState::TimedOut: return "timed_out";
    case ac::CommandState::InvalidCommand: return "invalid_command";
    case ac::CommandState::ClockFault: return "clock_fault";
    }
    return "unknown";
}

struct Measurement {
    double speed;
    double steering;
    double yaw_rate;
};

class ChassisNode final : public rclcpp::Node {
public:
    ChassisNode() : Node("chassis_node")
    {
        auto& k = parameters_.kinematics;
        k.wheelbase_m = number("wheelbase_m", k.wheelbase_m);
        k.front_track_m = number("front_track_m", k.front_track_m);
        k.rear_track_m = number("rear_track_m", k.rear_track_m);
        k.wheel_radius_m = number("wheel_radius_m", k.wheel_radius_m);
        k.max_inner_steering_rad = number("max_inner_steering_rad", k.max_inner_steering_rad);
        k.max_rear_axle_speed_mps = number("max_rear_axle_speed_mps", k.max_rear_axle_speed_mps);
        k.max_rear_wheel_speed_radps = number("max_rear_wheel_speed_radps", k.max_rear_wheel_speed_radps);
        parameters_.max_acceleration_mps2 = number("max_acceleration_mps2", parameters_.max_acceleration_mps2);
        parameters_.max_braking_mps2 = number("max_braking_mps2", parameters_.max_braking_mps2);
        parameters_.watchdog_braking_mps2 = number("watchdog_braking_mps2", parameters_.watchdog_braking_mps2);
        parameters_.max_front_steering_rate_radps = number("max_front_steering_rate_radps", parameters_.max_front_steering_rate_radps);
        parameters_.command_timeout = period("command_timeout_ms", 300);
        feedback_timeout_ = period("feedback_timeout_ms", 500);
        const auto control_period = period("control_period_ms", 20);
        odom_frame_ = fixed_parameter("odom_frame", std::string("odom"));
        base_frame_ = fixed_parameter("base_frame", std::string("base_link"));
        if (odom_frame_.empty() || base_frame_.empty() || odom_frame_ == base_frame_
            || odom_frame_.front() == '/' || base_frame_.front() == '/') {
            throw std::invalid_argument("TF frame IDs must be distinct, non-empty, and relative");
        }
        controller_.emplace(parameters_, ac::ChassisController::Clock::now());

        for (std::size_t i = 0; i < actuators.size(); ++i) {
            actuator_publishers_[i] = create_publisher<Float>("actuators/" + actuators[i], 1);
        }
        odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        feedback_ = create_publisher<Drive>("drive_feedback", 10);
        status_ = create_publisher<Status>("chassis_status", 10);
        if (fixed_parameter("publish_odom_tf", true)) {
            tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        }

        command_ = create_subscription<Drive>("drive_command", 1, [this](Drive::ConstSharedPtr msg) {
            const auto now = ac::ChassisController::Clock::now();
            if (feedback_fresh(now)) {
                controller_->receive({msg->speed_mps, msg->steering_rad}, now);
            }
        });
        auto joint_qos = rclcpp::SensorDataQoS();
        joint_qos.keep_last(1);
        joints_ = create_subscription<JointState>("joint_states", joint_qos,
            [this](JointState::ConstSharedPtr msg) { on_joints(*msg); });
        timer_ = create_wall_timer(control_period, [this] { update_targets(); });
    }

private:
    using MotionTime = ac::ChassisController::TimePoint;

    template<class Value>
    Value fixed_parameter(const std::string& name, const Value& value)
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        return declare_parameter<Value>(name, value, descriptor);
    }

    double number(const std::string& name, double value)
    {
        return fixed_parameter(name, value);
    }

    std::chrono::milliseconds period(const std::string& name, std::int64_t fallback)
    {
        const auto ms = fixed_parameter(name, fallback);
        if (ms <= 0 || ms > 60000) {
            throw std::invalid_argument(name + " must be within 1–60000 ms");
        }
        return std::chrono::milliseconds(ms);
    }

    bool feedback_fresh(MotionTime now) const
    {
        return last_feedback_ && now - *last_feedback_ <= feedback_timeout_;
    }

    void invalidate_command(MotionTime now)
    {
        controller_->receive({std::numeric_limits<double>::quiet_NaN(), 0.0}, now);
    }

    void update_targets()
    {
        const auto now = ac::ChassisController::Clock::now();
        const bool fresh = feedback_fresh(now);
        if (!fresh && !feedback_interlocked_) {
            invalidate_command(now);
        }
        feedback_interlocked_ = !fresh;
        const auto output = controller_->update(now);
        const auto& t = output.targets;
        const std::array<double, 4> values{t.front_left_steering_rad, t.front_right_steering_rad,
                                           t.rear_left_speed_radps, t.rear_right_speed_radps};
        for (std::size_t i = 0; i < values.size(); ++i) {
            Float msg;
            msg.data = values[i];
            actuator_publishers_[i]->publish(msg);
        }
        Status msg;
        msg.data = fresh ? state_name(output.state) : (last_feedback_ ? "feedback_stale" : "awaiting_feedback");
        status_->publish(msg);
    }

    std::optional<Measurement> measure(const JointState& message) const
    {
        std::array<double, 4> values{};
        for (std::size_t i = 0; i < actuators.size(); ++i) {
            const auto it = std::find(message.name.begin(), message.name.end(), actuators[i] + "_joint");
            if (it == message.name.end()) {
                return {};
            }
            const auto index = static_cast<std::size_t>(it - message.name.begin());
            const auto& field = i < 2 ? message.position : message.velocity;
            if (index >= field.size() || !std::isfinite(field[index])) {
                return {};
            }
            values[i] = field[index];
        }
        const auto& k = parameters_.kinematics;
        if (std::abs(values[0]) >= pi / 2.0 || std::abs(values[1]) >= pi / 2.0) {
            return {};
        }
        const double sin_left = std::sin(values[0]);
        const double sin_right = std::sin(values[1]);
        const double left_denom = k.wheelbase_m * std::cos(values[0]) + k.front_track_m / 2.0 * sin_left;
        const double right_denom = k.wheelbase_m * std::cos(values[1]) - k.front_track_m / 2.0 * sin_right;
        if (left_denom <= 0.0 || right_denom <= 0.0) {
            return {};
        }
        const double curvature = 0.5 * (sin_left / left_denom + sin_right / right_denom);
        const double speed = k.wheel_radius_m * (0.5 * values[2] + 0.5 * values[3]);
        if (!std::isfinite(speed) || !std::isfinite(curvature) || !std::isfinite(speed * curvature)) {
            return {};
        }
        return Measurement{speed, std::atan(k.wheelbase_m * curvature), speed * curvature};
    }

    void on_joints(const JointState& message)
    {
        const auto measured = measure(message);
        if (!measured || message.header.stamp.sec < 0
            || message.header.stamp.nanosec >= 1000000000U) {
            return;
        }
        const rclcpp::Time stamp(message.header.stamp, RCL_ROS_TIME);
        if (last_stamp_ && stamp == *last_stamp_) {
            return;
        }
        const auto now = ac::ChassisController::Clock::now();
        if (last_feedback_ && !feedback_fresh(now)) {
            invalidate_command(now);
        }
        last_feedback_ = now;
        if (last_stamp_ && stamp < *last_stamp_) {
            x_ = 0.0;
            y_ = 0.0;
            yaw_ = 0.0;
            odom_stamp_.reset();
            invalidate_command(now);
        }
        last_stamp_ = stamp;

        if (odom_stamp_) {
            const double dt = (stamp - *odom_stamp_).seconds();
            if (dt < 0.0199) {
                return;
            }
            if (dt <= 0.25) {
                const double omega = 0.5 * (previous_.yaw_rate + measured->yaw_rate);
                const double v = 0.5 * (previous_.speed + measured->speed);
                const double dyaw = omega * dt;
                const double half = dyaw / 2.0;
                const double arc = std::abs(half) > 1e-8 ? std::sin(half) / half : 1.0;
                x_ += v * dt * arc * std::cos(yaw_ + half);
                y_ += v * dt * arc * std::sin(yaw_ + half);
                yaw_ = std::remainder(yaw_ + dyaw, 2.0 * pi);
            }
        }
        previous_ = *measured;
        odom_stamp_ = stamp;
        publish_motion(message, *measured);
    }

    void publish_motion(const JointState& message, Measurement measured)
    {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = message.header.stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;
        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;
        odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
        odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
        odom.twist.twist.linear.x = measured.speed;
        odom.twist.twist.angular.z = measured.yaw_rate;
        odom.pose.covariance[0] = 0.02;
        odom.pose.covariance[7] = 0.02;
        odom.pose.covariance[35] = 0.04;
        odom.twist.covariance[0] = 0.02;
        odom.twist.covariance[7] = 0.2;
        odom.twist.covariance[35] = 0.04;
        for (const auto index : {14, 21, 28}) {
            odom.pose.covariance[index] = 1e6;
            odom.twist.covariance[index] = 1e6;
        }

        geometry_msgs::msg::TransformStamped transform;
        transform.header = odom.header;
        transform.child_frame_id = odom.child_frame_id;
        transform.transform.translation.x = x_;
        transform.transform.translation.y = y_;
        transform.transform.rotation = odom.pose.pose.orientation;
        if (tf_) { tf_->sendTransform(transform); }
        odom_->publish(odom);

        Drive feedback;
        feedback.header = odom.header;
        feedback.header.frame_id = base_frame_;
        feedback.speed_mps = measured.speed;
        feedback.steering_rad = measured.steering;
        feedback_->publish(feedback);
    }

    ac::ControllerParameters parameters_;
    std::optional<ac::ChassisController> controller_;
    std::chrono::milliseconds feedback_timeout_;
    std::optional<MotionTime> last_feedback_;
    bool feedback_interlocked_{true};
    std::optional<rclcpp::Time> last_stamp_;
    std::optional<rclcpp::Time> odom_stamp_;
    Measurement previous_{};
    double x_{0.0}, y_{0.0}, yaw_{0.0};
    std::string odom_frame_, base_frame_;
    std::array<rclcpp::Publisher<Float>::SharedPtr, 4> actuator_publishers_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<Drive>::SharedPtr feedback_;
    rclcpp::Publisher<Status>::SharedPtr status_;
    rclcpp::Subscription<Drive>::SharedPtr command_;
    rclcpp::Subscription<JointState>::SharedPtr joints_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<ChassisNode>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("chassis_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

