#pragma once

#include "ackermann_chassis/kinematics.hpp"
#include <vector>

namespace ackermann_safety {

struct Pose { double x; double y; double yaw; };
struct Obstacle { double x; double y; double radius; double vx{0.0}; double vy{0.0}; };

struct Settings {
    // Geometry and driving caps use the previously validated platform.
    ackermann_chassis::KinematicParameters kinematics;
    double speed_cap{0.2};
    double acceleration{0.35};
    double braking{0.55};
    double virtual_steering_rate{0.48};
    double footprint_offset{0.325};
    double footprint_radius{0.62};
    double minimum_clearance{0.05};
    double braking_reserve{0.20};
    double alpha{1.8};
};

enum class State { Nominal, Filtered, OutsideGuard, Infeasible, Invalid };

struct Decision {
    ackermann_chassis::DriveCommand command;
    State state;
    double minimum_guard_gap;
    double yaw_rate;
};

class SafetyFilter {
public:
    SafetyFilter(Settings settings, std::vector<Obstacle> obstacles);
    Decision evaluate(Pose pose, ackermann_chassis::DriveCommand nominal,
                      ackermann_chassis::DriveCommand previous, double dt,
                      const std::vector<Obstacle>& surfaces = {}) const;

private:
    Settings settings_;
    std::vector<Obstacle> obstacles_;
    ackermann_chassis::AckermannKinematics kinematics_;
    double speed_cap_;
};

}  // namespace ackermann_safety

