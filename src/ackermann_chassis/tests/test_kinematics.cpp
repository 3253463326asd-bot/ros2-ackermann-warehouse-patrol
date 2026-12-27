#include "ackermann_chassis/kinematics.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace ac = ackermann_chassis;

void near(double value, double expected, const char* label, double tolerance = 1e-12)
{
    if (!std::isfinite(value) || std::abs(value - expected) > tolerance) {
        throw std::runtime_error(std::string(label) + ": actual=" + std::to_string(value)
                                 + " expected=" + std::to_string(expected));
    }
}

template<class Operation>
void rejects(Operation operation)
{
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Expected std::invalid_argument");
}

int main()
{
    try {
        const ac::AckermannKinematics model;
        const auto straight = model.targets({0.2, 0.0});
        near(straight.yaw_rate_radps, 0.0, "straight yaw rate");
        near(straight.front_left_steering_rad, 0.0, "straight left steering");
        near(straight.front_right_steering_rad, 0.0, "straight right steering");
        near(straight.rear_left_speed_radps, 0.2 / 0.164, "straight left wheel");
        near(straight.rear_right_speed_radps, straight.rear_left_speed_radps, "straight right wheel");

        const double command_angle = std::atan(0.650 * 0.55);
        const auto left = model.targets({0.2, command_angle});
        // Golden setpoints from the previously accepted Fortress mechanical trial.
        near(left.front_left_steering_rad, 0.4027503848687966, "Fortress left steering target");
        near(left.front_right_steering_rad, 0.29874104218059677, "Fortress right steering target");
        near(left.rear_left_speed_radps, 1.0233231707317072, "Fortress left wheel target");
        near(left.rear_right_speed_radps, 1.415701219512195, "Fortress right wheel target");
        near(left.yaw_rate_radps, 0.11, "left turn yaw rate");

        const auto right = model.targets({0.2, -command_angle});
        near(right.front_left_steering_rad, -left.front_right_steering_rad, "right front mirror");
        near(right.front_right_steering_rad, -left.front_left_steering_rad, "left front mirror");
        near(right.rear_left_speed_radps, left.rear_right_speed_radps, "right rear mirror");
        near(right.rear_right_speed_radps, left.rear_left_speed_radps, "left rear mirror");
        near(right.yaw_rate_radps, -left.yaw_rate_radps, "right turn yaw rate");

        const auto reverse = model.targets({-0.2, command_angle});
        near(reverse.front_left_steering_rad, left.front_left_steering_rad, "reverse steering");
        near(reverse.rear_left_speed_radps, -left.rear_left_speed_radps, "reverse left wheel");
        near(reverse.rear_right_speed_radps, -left.rear_right_speed_radps, "reverse right wheel");
        near(reverse.yaw_rate_radps, -left.yaw_rate_radps, "reverse yaw rate");

        const auto stopped = model.targets({0.0, command_angle});
        near(stopped.rear_left_speed_radps, 0.0, "stopped left wheel");
        near(stopped.rear_right_speed_radps, 0.0, "stopped right wheel");
        near(stopped.front_left_steering_rad, left.front_left_steering_rad, "standstill steering");
        near(model.targets({1e-15, 1e-15}).yaw_rate_radps, 1e-30 / 0.650, "low speed", 1e-42);

        const double huge = std::numeric_limits<double>::max();
        const auto limited = model.targets({huge, huge});
        near(limited.front_left_steering_rad, ac::KinematicParameters{}.max_inner_steering_rad,
             "inner steering limit");
        near(limited.applied.rear_axle_speed_mps, 0.5, "rear axle speed limit");

        ac::KinematicParameters narrow_speed_budget;
        narrow_speed_budget.rear_track_m = 0.70;
        narrow_speed_budget.max_rear_wheel_speed_radps = 1.0;
        const ac::AckermannKinematics slow(narrow_speed_budget);
        const auto wheel_limited = slow.targets({huge, huge});
        near(wheel_limited.rear_right_speed_radps, 1.0, "outside wheel speed limit");
        near((wheel_limited.rear_left_speed_radps + wheel_limited.rear_right_speed_radps)
             * narrow_speed_budget.wheel_radius_m / 2.0,
             wheel_limited.applied.rear_axle_speed_mps, "wheel speed limiting preserves center");

        rejects([&] { model.targets({std::numeric_limits<double>::infinity(), 0.0}); });
        rejects([&] { model.targets({0.0, std::numeric_limits<double>::quiet_NaN()}); });
        rejects([] { ac::KinematicParameters bad; bad.wheel_radius_m = 0.0;
                      const ac::AckermannKinematics invalid(bad); });
        rejects([] { ac::KinematicParameters bad; bad.max_inner_steering_rad = 1.6;
                      const ac::AckermannKinematics invalid(bad); });
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

