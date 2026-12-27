#include "ackermann_safety/cbf.hpp"
#include "ackermann_interfaces/msg/drive.hpp"

#include <nav_msgs/msg/odometry.hpp>
#include "ackermann_interfaces/msg/surface_scan.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
namespace ac = ackermann_chassis;
namespace cbf = ackermann_safety;
using Drive = ackermann_interfaces::msg::Drive;
using Scan = ackermann_interfaces::msg::SurfaceScan;
using Odom = nav_msgs::msg::Odometry;
using Status = std_msgs::msg::String;
using Float = std_msgs::msg::Float64;

const char* label(cbf::State state)
{
    switch (state) {
    case cbf::State::Nominal: return "nominal";
    case cbf::State::Filtered: return "filtered";
    case cbf::State::OutsideGuard: return "outside_guard";
    case cbf::State::Infeasible: return "infeasible";
    case cbf::State::Invalid: return "invalid_input";
    }
    return "invalid_input";
}

class CbfNode final : public rclcpp::Node {
public:
    CbfNode() : Node("cbf_node")
    {
        cbf::Settings settings;
        settings.speed_cap = parameter("speed_cap_mps", settings.speed_cap);
        settings.acceleration = parameter("acceleration_mps2", settings.acceleration);
        settings.braking = parameter("braking_mps2", settings.braking);
        settings.virtual_steering_rate = parameter("virtual_steering_rate_radps", settings.virtual_steering_rate);
        settings.footprint_offset = parameter("footprint_offset_m", settings.footprint_offset);
        settings.footprint_radius = parameter("footprint_radius_m", settings.footprint_radius);
        settings.minimum_clearance = parameter("minimum_clearance_m", settings.minimum_clearance);
        settings.braking_reserve = parameter("braking_reserve_m", settings.braking_reserve);
        settings.alpha = parameter("alpha_per_s", settings.alpha);
        if (settings.speed_cap > 0.2 || settings.braking_reserve < 0.20
            || settings.footprint_radius < 0.62 + std::abs(settings.footprint_offset - 0.325)) {
            throw std::invalid_argument("CBF settings are outside the calibrated low-speed footprint and brake envelope");
        }
        nominal_timeout_ = timeout("nominal_timeout_ms", 300);
        odom_timeout_ = timeout("odom_timeout_ms", 250);
        const auto values = parameter<std::vector<double>>("static_obstacles", {});
        const bool live = parameter("live_surfaces", false);
        if ((!live && values.empty()) || values.size() % 3 != 0) {
            throw std::invalid_argument("static_obstacles requires at least one x, y, radius triple");
        }
        std::vector<cbf::Obstacle> obstacles;
        for (std::size_t i = 0; i < values.size(); i += 3) {
            obstacles.push_back({values[i], values[i+1], values[i+2]});
        }
        filter_.emplace(settings, std::move(obstacles));

        output_ = create_publisher<Drive>("cbf/filtered_drive", 1);
        status_ = create_publisher<Status>("cbf/status", 10);
        gap_ = create_publisher<Float>("cbf/guard_gap", 10);
        nominal_sub_ = create_subscription<Drive>("drive_nominal", 1, [this](Drive::ConstSharedPtr msg) {
            nominal_ = {msg->speed_mps, msg->steering_rad};
            nominal_time_ = Clock::now();
        });
        auto qos = rclcpp::SensorDataQoS();
        qos.keep_last(1);
        odom_sub_ = create_subscription<Odom>("odom", qos, [this](Odom::ConstSharedPtr msg) {
            receive_odom(*msg);
        });
        if (live) {
            scan_sub_ = create_subscription<Scan>("obstacles/surfaces", qos, [this](Scan::ConstSharedPtr msg) {
                const auto count = msg->x.size();
                if (msg->header.frame_id != "odom" || count == 0 || count != msg->y.size()
                    || count != msg->vx.size() || count != msg->vy.size()
                    || msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U) {
                    scan_.reset();
                    return;
                }
                scan_ = msg;
                scan_received_ = Clock::now();
            });
        }
        last_tick_ = Clock::now();
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
    }

private:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    template<class T>
    T parameter(const std::string& name, const T& value)
    {
        rcl_interfaces::msg::ParameterDescriptor info;
        info.read_only = true;
        return declare_parameter<T>(name, value, info);
    }

    std::chrono::milliseconds timeout(const std::string& name, std::int64_t value)
    {
        const auto ms = parameter(name, value);
        if (ms <= 0 || ms > 1000) {
            throw std::invalid_argument(name + " must be within 1–1000 ms");
        }
        return std::chrono::milliseconds(ms);
    }

    void receive_odom(const Odom& msg)
    {
        const auto& p = msg.pose.pose.position;
        const auto& q = msg.pose.pose.orientation;
        const double norm = std::hypot(q.z, q.w);
        if (msg.header.frame_id != "odom" || msg.child_frame_id != "base_link"
            || msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U
            || !std::isfinite(p.x) || !std::isfinite(p.y)
            || !(std::abs(q.x) < 0.01 && std::abs(q.y) < 0.01)
            || !std::isfinite(norm) || std::abs(norm - 1.0) > 0.01
            || !std::isfinite(msg.twist.twist.linear.x)) {
            odom_time_.reset();
            nominal_time_.reset();
            hold_for_stop_ = true;
            return;
        }
        const rclcpp::Time stamp(msg.header.stamp, RCL_ROS_TIME);
        if (odom_stamp_ && stamp == *odom_stamp_) {
            return;
        }
        if (odom_stamp_ && stamp < *odom_stamp_) {
            nominal_time_.reset();
            hold_for_stop_ = true;
        }
        odom_stamp_ = stamp;
        odom_time_ = Clock::now();
        pose_ = {p.x, p.y, 2.0 * std::atan2(q.z, q.w)};
        measured_speed_ = msg.twist.twist.linear.x;
    }

    void publish(ac::DriveCommand command, const char* state, std::optional<double> guard_gap = {})
    {
        Drive msg;
        msg.header.stamp = get_clock()->now();
        msg.header.frame_id = "base_link";
        msg.speed_mps = command.rear_axle_speed_mps;
        msg.steering_rad = command.virtual_steering_rad;
        output_->publish(msg);
        Status text;
        text.data = state;
        status_->publish(text);
        if (guard_gap && std::isfinite(*guard_gap)) {
            Float distance;
            distance.data = *guard_gap;
            gap_->publish(distance);
        }
        previous_ = command;
    }

    void stop(const char* reason)
    {
        hold_for_stop_ = true;
        publish({0.0, previous_.virtual_steering_rad}, reason);
    }

    void tick()
    {
        const auto now = Clock::now();
        const double elapsed = std::chrono::duration<double>(now - last_tick_).count();
        last_tick_ = now;
        if (!odom_time_ || now - *odom_time_ > odom_timeout_) {
            stop("waiting_odometry");
            return;
        }
        if (!nominal_time_ || now - *nominal_time_ > nominal_timeout_) {
            stop("nominal_timeout");
            return;
        }
        if (!ac::is_finite(nominal_) || elapsed > 0.10
            || measured_speed_ > 0.25 || measured_speed_ < -0.05) {
            stop("invalid_input");
            return;
        }
        if (hold_for_stop_ && std::abs(measured_speed_) > 0.01) {
            stop("stopping");
            return;
        }
        hold_for_stop_ = false;
        std::vector<cbf::Obstacle> surfaces;
        if (scan_sub_) {
            if (!scan_ || now - scan_received_ > std::chrono::milliseconds(350)) {
                stop("scan_stale");
                return;
            }
            const double age = (*odom_stamp_ - rclcpp::Time(scan_->header.stamp, RCL_ROS_TIME)).seconds();
            if (age < -0.10 || age > 0.25) {
                stop("scan_stale");
                return;
            }
            for (std::size_t i = 0; i < scan_->x.size(); ++i) {
                const double vx = scan_->vx[i], vy = scan_->vy[i];
                surfaces.push_back({scan_->x[i] + vx * std::max(0., age),
                                    scan_->y[i] + vy * std::max(0., age), 0.02, vx, vy});
            }
        }
        const auto result = filter_->evaluate(pose_, nominal_, previous_, std::min(elapsed, 0.04), surfaces);
        if (result.state != cbf::State::Nominal && result.state != cbf::State::Filtered) {
            hold_for_stop_ = true;
        }
        publish(result.command, label(result.state), result.minimum_guard_gap);
    }

    rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
    Scan::ConstSharedPtr scan_;
    TimePoint scan_received_{};
    std::optional<cbf::SafetyFilter> filter_;
    cbf::Pose pose_{};
    ac::DriveCommand nominal_{}, previous_{};
    std::optional<TimePoint> nominal_time_, odom_time_;
    std::optional<rclcpp::Time> odom_stamp_;
    TimePoint last_tick_;
    std::chrono::milliseconds nominal_timeout_, odom_timeout_;
    double measured_speed_{0.0};
    bool hold_for_stop_{false};
    rclcpp::Subscription<Drive>::SharedPtr nominal_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    rclcpp::Publisher<Drive>::SharedPtr output_;
    rclcpp::Publisher<Status>::SharedPtr status_;
    rclcpp::Publisher<Float>::SharedPtr gap_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<CbfNode>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("cbf_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

