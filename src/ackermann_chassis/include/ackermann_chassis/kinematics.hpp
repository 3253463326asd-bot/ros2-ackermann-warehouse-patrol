#pragma once

namespace ackermann_chassis {

struct DriveCommand {
    double rear_axle_speed_mps{0.0};
    double virtual_steering_rad{0.0};
};

struct KinematicParameters {
    double wheelbase_m{0.650};
    double front_track_m{0.585};
    double rear_track_m{0.585};
    double wheel_radius_m{0.164};
    double max_inner_steering_rad{0.523598775598298873};
    double max_rear_axle_speed_mps{0.5};
    double max_rear_wheel_speed_radps{4.0};
};

struct JointTargets {
    DriveCommand applied;
    double curvature_per_m;
    double yaw_rate_radps;
    double front_left_steering_rad;
    double front_right_steering_rad;
    double rear_left_speed_radps;
    double rear_right_speed_radps;
};

bool is_finite(const DriveCommand& command) noexcept;

class AckermannKinematics {
public:
    explicit AckermannKinematics(KinematicParameters parameters = {});

    DriveCommand limit(const DriveCommand& request) const;
    JointTargets targets(const DriveCommand& request) const;

    double max_curvature_per_m() const noexcept { return max_curvature_; }
    double max_virtual_steering_rad() const noexcept { return max_virtual_steering_; }
    double max_rear_axle_speed_mps() const noexcept { return max_rear_axle_speed_; }
    double max_front_angle_gain() const noexcept { return max_front_angle_gain_; }

private:
    KinematicParameters parameters_;
    double max_curvature_{0.0};
    double max_virtual_steering_{0.0};
    double max_rear_axle_speed_{0.0};
    double max_front_angle_gain_{0.0};
};

}  // namespace ackermann_chassis

