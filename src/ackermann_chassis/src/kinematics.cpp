#include "ackermann_chassis/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ackermann_chassis {
namespace {

constexpr double half_pi = 1.570796326794896619;

bool finite_positive(double value) noexcept
{
    return std::isfinite(value) && value > 0.0;
}

}  // namespace

bool is_finite(const DriveCommand& command) noexcept
{
    return std::isfinite(command.rear_axle_speed_mps)
        && std::isfinite(command.virtual_steering_rad);
}

AckermannKinematics::AckermannKinematics(KinematicParameters parameters)
    : parameters_(parameters)
{
    if (!finite_positive(parameters.wheelbase_m)
        || !finite_positive(parameters.front_track_m)
        || !finite_positive(parameters.rear_track_m)
        || !finite_positive(parameters.wheel_radius_m)
        || !finite_positive(parameters.max_inner_steering_rad)
        || parameters.max_inner_steering_rad >= half_pi
        || !finite_positive(parameters.max_rear_axle_speed_mps)
        || !finite_positive(parameters.max_rear_wheel_speed_radps)) {
        throw std::invalid_argument("Invalid Ackermann geometry or joint speed limits");
    }

    const double front_half = parameters.front_track_m / 2.0;
    const double rear_half = parameters.rear_track_m / 2.0;
    max_curvature_ = 1.0 / (parameters.wheelbase_m / std::tan(parameters.max_inner_steering_rad)
                            + front_half);
    const double max_tangent = parameters.wheelbase_m * max_curvature_;
    max_virtual_steering_ = std::atan(max_tangent);

    const double outer_speed_ratio = 1.0 + rear_half * max_curvature_;
    const double wheel_limited_speed =
        (parameters.max_rear_wheel_speed_radps / outer_speed_ratio) * parameters.wheel_radius_m;
    // Use a common speed ceiling valid at every steering angle, including while slewing.
    max_rear_axle_speed_ = std::min(parameters.max_rear_axle_speed_mps, wheel_limited_speed);

    const double minimum_front_ratio = 1.0 - front_half * max_curvature_;
    max_front_angle_gain_ =
        (1.0 + max_tangent * max_tangent) / (minimum_front_ratio * minimum_front_ratio);

    if (!finite_positive(max_curvature_) || !finite_positive(max_virtual_steering_)
        || !finite_positive(max_rear_axle_speed_) || !finite_positive(minimum_front_ratio)
        || !finite_positive(outer_speed_ratio) || !finite_positive(max_front_angle_gain_)
        || !std::isfinite(max_rear_axle_speed_ * max_curvature_)
        || !std::isfinite(max_rear_axle_speed_ / parameters.wheel_radius_m)) {
        throw std::invalid_argument("Ackermann geometry produces unrepresentable limits");
    }
}

DriveCommand AckermannKinematics::limit(const DriveCommand& request) const
{
    if (!is_finite(request)) {
        throw std::invalid_argument("Drive command must be finite");
    }
    return {
        std::clamp(request.rear_axle_speed_mps, -max_rear_axle_speed_, max_rear_axle_speed_),
        std::clamp(request.virtual_steering_rad, -max_virtual_steering_, max_virtual_steering_),
    };
}

JointTargets AckermannKinematics::targets(const DriveCommand& request) const
{
    const DriveCommand command = limit(request);
    const double curvature = std::clamp(
        std::tan(command.virtual_steering_rad) / parameters_.wheelbase_m,
        -max_curvature_, max_curvature_);
    const double front_offset = (parameters_.front_track_m / 2.0) * curvature;
    const double rear_offset = (parameters_.rear_track_m / 2.0) * curvature;
    const double front_tangent = parameters_.wheelbase_m * curvature;
    const double rear_center_speed = command.rear_axle_speed_mps / parameters_.wheel_radius_m;
    const double rear_limit = parameters_.max_rear_wheel_speed_radps;
    const double steering_limit = parameters_.max_inner_steering_rad;

    return {
        command,
        curvature,
        command.rear_axle_speed_mps * curvature,
        std::clamp(std::atan2(front_tangent, 1.0 - front_offset), -steering_limit, steering_limit),
        std::clamp(std::atan2(front_tangent, 1.0 + front_offset), -steering_limit, steering_limit),
        std::clamp(rear_center_speed * (1.0 - rear_offset), -rear_limit, rear_limit),
        std::clamp(rear_center_speed * (1.0 + rear_offset), -rear_limit, rear_limit),
    };
}

}  // namespace ackermann_chassis

