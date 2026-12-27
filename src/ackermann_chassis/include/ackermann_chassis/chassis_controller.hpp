#pragma once

#include "ackermann_chassis/kinematics.hpp"

#include <chrono>
#include <optional>

namespace ackermann_chassis {

struct ControllerParameters {
    KinematicParameters kinematics;
    double max_acceleration_mps2{0.4};
    double max_braking_mps2{0.6};
    double watchdog_braking_mps2{0.8};
    double max_front_steering_rate_radps{1.0};
    std::chrono::milliseconds command_timeout{300};
};

enum class CommandState {
    AwaitingCommand,
    Tracking,
    TimedOut,
    InvalidCommand,
    ClockFault,
};

struct ControllerOutput {
    JointTargets targets;
    CommandState state;
};

class ChassisController {
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    ChassisController(ControllerParameters parameters, TimePoint start);

    // Supply local arrival time, and serialize calls to receive() and update().
    bool receive(const DriveCommand& request, TimePoint received_at);
    ControllerOutput update(TimePoint now);

private:
    void advance_to(TimePoint now);

    ControllerParameters parameters_;
    AckermannKinematics kinematics_;
    double virtual_steering_rate_;
    TimePoint last_update_;
    TimePoint state_time_;
    std::optional<TimePoint> last_input_;
    DriveCommand requested_{};
    DriveCommand applied_{};
    double last_output_steering_rad_{0.0};
    CommandState state_{CommandState::AwaitingCommand};
};

}  // namespace ackermann_chassis

