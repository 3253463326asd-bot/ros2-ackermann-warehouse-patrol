#include "ackermann_chassis/chassis_controller.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace ac = ackermann_chassis;
using namespace std::chrono_literals;

void check(bool passed, const char* message)
{
    if (!passed) {
        throw std::runtime_error(message);
    }
}

void near(double value, double expected, const char* message)
{
    if (!std::isfinite(value) || std::abs(value - expected) > 1e-12) {
        throw std::runtime_error(std::string(message) + ": actual=" + std::to_string(value)
                                 + " expected=" + std::to_string(expected));
    }
}

double speed(const ac::ControllerOutput& value)
{
    return value.targets.applied.rear_axle_speed_mps;
}

void timeout_stops()
{
    const ac::ChassisController::TimePoint start{};
    ac::ChassisController controller({}, start);
    const auto idle = controller.update(start);
    check(idle.state == ac::CommandState::AwaitingCommand, "initial command state");
    near(speed(idle), 0.0, "initial speed");
    check(controller.receive({0.5, 0.3}, start + 100ms), "receive valid input");
    near(speed(controller.update(start + 100ms)), 0.0, "arrival must not accelerate retroactively");
    near(speed(controller.update(start + 200ms)), 0.04, "acceleration limit");
    const auto last_tracking = controller.update(start + 399ms);
    check(last_tracking.state == ac::CommandState::Tracking, "watchdog fired before deadline");
    near(speed(last_tracking), 0.1196, "tracking speed before deadline");

    const auto expired = controller.update(start + 400ms);
    check(expired.state == ac::CommandState::TimedOut, "exact timeout boundary");
    near(speed(expired), speed(last_tracking), "no braking before deadline");
    const auto braking = controller.update(start + 450ms);
    near(speed(braking), 0.0796, "watchdog braking slew");
    near(braking.targets.front_left_steering_rad,
         last_tracking.targets.front_left_steering_rad, "hold left steering during watchdog stop");
    const auto stopped = controller.update(start + 600ms);
    near(stopped.targets.rear_left_speed_radps, 0.0, "left timeout stop");
    near(stopped.targets.rear_right_speed_radps, 0.0, "right timeout stop");
    check(stopped.state == ac::CommandState::TimedOut, "timeout status after stop");

    check(controller.receive({-0.2, 0.0}, start + 610ms), "recovery accepts fresh command");
    const auto resumed = controller.update(start + 660ms);
    check(resumed.state == ac::CommandState::Tracking, "tracking after watchdog");
    near(speed(resumed), -0.02, "recovery slew");

    ac::ChassisController missed_tick({}, start);
    missed_tick.receive({0.5, 0.0}, start);
    near(speed(missed_tick.update(start + 200ms)), 0.08, "speed before missed tick");
    const auto late = missed_tick.update(start + 350ms);
    check(late.state == ac::CommandState::TimedOut, "late tick timeout");
    near(speed(late), 0.04, "late tick brakes only time after deadline");
}

void reversal_and_invalid_input()
{
    const ac::ChassisController::TimePoint start{};
    ac::ChassisController controller({}, start);
    controller.receive({0.5, 0.0}, start);
    near(speed(controller.update(start + 100ms)), 0.04, "forward ramp");
    controller.receive({-0.5, 0.0}, start + 100ms);
    near(speed(controller.update(start + 150ms)), 0.01, "reversal braking");
    near(speed(controller.update(start + 200ms)), 0.0, "reversal passes through zero");
    near(speed(controller.update(start + 250ms)), -0.02, "reverse ramp");

    const double nan = std::numeric_limits<double>::quiet_NaN();
    check(!controller.receive({0.5, nan}, start + 250ms), "reject NaN steering");
    const auto invalid = controller.update(start + 260ms);
    check(invalid.state == ac::CommandState::InvalidCommand, "invalid command state");
    near(speed(invalid), -0.012, "invalid command begins braking");
    near(speed(controller.update(start + 300ms)), 0.0, "invalid command reaches zero");
    check(!controller.receive({0.5, 0.0}, start + 290ms), "reject older arrival");
    near(speed(controller.update(start + 310ms)), 0.0, "older command cannot re-enable drive");
    check(controller.receive({0.5, 0.0}, start + 310ms), "fresh command recovers from rejection");
    near(speed(controller.update(start + 360ms)), 0.02, "rate-limited recovery");
}

void clock_faults()
{
    const ac::ChassisController::TimePoint start{};
    ac::ChassisController controller({}, start);
    controller.receive({0.5, 0.0}, start);
    controller.update(start + 100ms);
    controller.receive({0.5, 0.0}, start + 500ms);
    const auto future = controller.update(start + 200ms);
    check(future.state == ac::CommandState::ClockFault, "future arrival clock fault");
    near(speed(future), 0.0, "future timestamp sends zero drive");
    check(controller.receive({0.5, 0.0}, start + 200ms), "future timestamp is cleared");
    near(speed(controller.update(start + 250ms)), 0.02, "clock recovery");
    const auto regressed = controller.update(start + 240ms);
    check(regressed.state == ac::CommandState::ClockFault, "backward tick clock fault");
    near(speed(regressed), 0.0, "backward tick sends zero drive");
    check(!controller.receive({0.5, 0.0}, start + 249ms), "old timeline rejected");
    check(controller.receive({0.5, 0.0}, start + 250ms), "clock high-water mark permits recovery");

    // A pathological but representable input must not overflow signed clock ticks.
    ac::ChassisController large_gap({}, ac::ChassisController::TimePoint::min());
    large_gap.receive({0.5, 0.0}, ac::ChassisController::TimePoint::min());
    const auto long_sleep = large_gap.update(ac::ChassisController::TimePoint::max());
    check(long_sleep.state == ac::CommandState::TimedOut, "long gap expires watchdog");
    near(speed(long_sleep), 0.0, "long gap sends zero drive");
}

void actuators_stay_within_limits()
{
    const ac::ChassisController::TimePoint start{};
    ac::ControllerParameters parameters;
    parameters.kinematics.max_rear_wheel_speed_radps = 1.0;
    ac::ChassisController controller(parameters, start);
    const std::array<ac::DriveCommand, 3> commands{
        ac::DriveCommand{0.5, 2.0}, ac::DriveCommand{0.5, -2.0}, ac::DriveCommand{-0.5, 2.0}};
    auto previous = controller.update(start);
    for (int i = 1; i <= 240; ++i) {
        const auto now = start + i * 20ms;
        const auto& input = commands[static_cast<std::size_t>((i - 1) / 80)];
        check(controller.receive(input, now - 10ms), "receive within step");
        const auto actual = controller.update(now);
        check(actual.state == ac::CommandState::Tracking, "stream stays tracking");
        check(std::abs(actual.targets.rear_left_speed_radps) <= 1.0, "left wheel limit");
        check(std::abs(actual.targets.rear_right_speed_radps) <= 1.0, "right wheel limit");
        check(std::abs(actual.targets.front_left_steering_rad
                       - previous.targets.front_left_steering_rad) <= 0.02 + 1e-12,
              "left steering rate limit");
        check(std::abs(actual.targets.front_right_steering_rad
                       - previous.targets.front_right_steering_rad) <= 0.02 + 1e-12,
              "right steering rate limit");
        check(std::abs(speed(actual) - speed(previous)) <= 0.6 * 0.02 + 1e-12,
              "center speed rate limit");
        previous = actual;
    }
    check(speed(previous) < 0.0, "sustained reverse command moves in reverse");
}

void clocked_stream_reaches_cruise()
{
    const ac::ChassisController::TimePoint start{};
    ac::ChassisController controller({}, start);
    controller.receive({0.5, 0.25}, start);
    auto current = controller.update(start);
    for (int i = 1; i <= 70; ++i) {
        const auto now = start + i * 20ms;
        // Receive and publish at the same tick without dropping the previous interval.
        check(controller.receive({0.5, 0.25}, now), "accept synchronous command stream");
        current = controller.update(now);
    }
    near(speed(current), 0.5, "regular commands cannot starve the acceleration ramp");
    const auto expiry = controller.update(start + 1700ms);
    check(expiry.state == ac::CommandState::TimedOut, "cruise expires at 300 ms");
    near(speed(expiry), 0.5, "nominal command at expiry");
    near(speed(controller.update(start + 2324ms)), 0.0008, "braking before 625 ms");
    near(speed(controller.update(start + 2325ms)), 0.0, "cruise command stops after 625 ms");
    std::cout << "Cruise watchdog: 300 ms detection, 625 ms commanded braking from 0.5 m/s\n";
}

void bad_configuration_is_rejected()
{
    ac::ControllerParameters bad;
    bad.command_timeout = 0ms;
    try {
        ac::ChassisController invalid(bad, {});
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Zero watchdog timeout was accepted");
}

int main()
{
    try {
        timeout_stops();
        reversal_and_invalid_input();
        clock_faults();
        actuators_stay_within_limits();
        clocked_stream_reaches_cruise();
        bad_configuration_is_rejected();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

