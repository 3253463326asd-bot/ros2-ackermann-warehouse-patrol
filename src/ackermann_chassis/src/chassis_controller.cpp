#include "ackermann_chassis/chassis_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ackermann_chassis {
namespace {

using TimePoint = ChassisController::TimePoint;

long double seconds_between(TimePoint later, TimePoint earlier) noexcept
{
    // Subtract floating tick counts to avoid signed duration overflow for malformed inputs.
    using FloatingTicks = std::chrono::duration<long double, TimePoint::duration::period>;
    const auto elapsed = FloatingTicks(later.time_since_epoch())
        - FloatingTicks(earlier.time_since_epoch());
    return std::chrono::duration<long double>(elapsed).count();
}

bool finite_positive(double value) noexcept
{
    return std::isfinite(value) && value > 0.0;
}

double move_toward(double current, double target, double max_change) noexcept
{
    if (target >= current) {
        return std::min(target, current + max_change);
    }
    return std::max(target, current - max_change);
}

}  // namespace

ChassisController::ChassisController(ControllerParameters parameters, TimePoint start)
    : parameters_(parameters),
      kinematics_(parameters.kinematics),
      virtual_steering_rate_(parameters.max_front_steering_rate_radps
                             / kinematics_.max_front_angle_gain()),
      last_update_(start),
      state_time_(start)
{
    if (!finite_positive(parameters.max_acceleration_mps2)
        || !finite_positive(parameters.max_braking_mps2)
        || !finite_positive(parameters.watchdog_braking_mps2)
        || !finite_positive(virtual_steering_rate_)
        || parameters.command_timeout <= std::chrono::milliseconds::zero()) {
        throw std::invalid_argument("Invalid Ackermann rate limits or watchdog timeout");
    }
}

bool ChassisController::receive(const DriveCommand& request, TimePoint received_at)
{
    if (received_at < state_time_) {
        state_ = CommandState::InvalidCommand;
        return false;
    }

    advance_to(received_at);
    last_input_ = received_at;
    if (!is_finite(request)) {
        state_ = CommandState::InvalidCommand;
        return false;
    }

    requested_ = kinematics_.limit(request);
    state_ = CommandState::Tracking;
    return true;
}

ControllerOutput ChassisController::update(TimePoint now)
{
    if (now < state_time_) {
        // Without a valid time base, send zero drive and keep the last issued steering.
        applied_ = {0.0, last_output_steering_rad_};
        last_update_ = std::max(last_update_, now);
        state_time_ = last_update_;
        last_input_.reset();
        state_ = CommandState::ClockFault;
    } else {
        advance_to(now);
        last_update_ = now;
        last_output_steering_rad_ = applied_.virtual_steering_rad;
    }
    return {kinematics_.targets(applied_), state_};
}

void ChassisController::advance_to(TimePoint now)
{
    long double elapsed = seconds_between(now, state_time_);
    state_time_ = now;
    if (state_ == CommandState::Tracking) {
        const long double age = seconds_between(now, *last_input_);
        const long double timeout =
            std::chrono::duration<long double>(parameters_.command_timeout).count();
        if (age >= timeout) {
            state_ = CommandState::TimedOut;
            // No new drive target was sent for the missed interval.
            elapsed = std::min(elapsed, age - timeout);
        }
    }
    const double dt = static_cast<double>(elapsed);
    const bool tracking = state_ == CommandState::Tracking;

    double desired_speed = tracking ? requested_.rear_axle_speed_mps : 0.0;
    const double current_speed = applied_.rear_axle_speed_mps;
    if ((current_speed > 0.0 && desired_speed < 0.0)
        || (current_speed < 0.0 && desired_speed > 0.0)) {
        desired_speed = 0.0;
    }

    double speed_rate = parameters_.watchdog_braking_mps2;
    if (tracking) {
        speed_rate = std::abs(desired_speed) > std::abs(current_speed)
            ? parameters_.max_acceleration_mps2 : parameters_.max_braking_mps2;
        applied_.virtual_steering_rad = move_toward(
            applied_.virtual_steering_rad, requested_.virtual_steering_rad,
            virtual_steering_rate_ * dt);
    }
    applied_.rear_axle_speed_mps = move_toward(current_speed, desired_speed, speed_rate * dt);
}

}  // namespace ackermann_chassis

