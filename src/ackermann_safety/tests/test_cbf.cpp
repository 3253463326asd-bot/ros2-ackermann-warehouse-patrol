#include "ackermann_safety/cbf.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace sf = ackermann_safety;

void check(bool accepted, const char* why)
{
    if (!accepted) { throw std::runtime_error(why); }
}

int main()
{
    try {
        const sf::Settings config;
        const sf::SafetyFilter clear(config, {});
        const auto acceleration = clear.evaluate({0, 0, 0}, {8, 2}, {0, 0}, .02);
        check(acceleration.state == sf::State::Nominal, "nominal inside constraints");
        check(std::abs(acceleration.command.rear_axle_speed_mps - .007) < 1e-12, "acceleration cap");
        check(std::abs(acceleration.command.virtual_steering_rad - .0096) < 1e-12, "steering slew");
        const auto stopped = clear.evaluate({0, 0, 0}, {-1, 0.1}, {0, 0}, .02);
        check(stopped.yaw_rate == 0 && stopped.command.rear_axle_speed_mps == 0, "no pivot or reverse");

        const sf::SafetyFilter front(config, {{1.7, 0, .14}});
        constexpr double x = .32;
        const auto protected_front = front.evaluate({x, 0, 0}, {.2, 0}, {.09, 0}, .3);
        check(protected_front.state == sf::State::Filtered, "head-on filtering");
        const double distance = 1.7 - x - .325;
        const double radius = .62 + .05 + .20 + .14;
        const double bound = config.alpha * (distance * distance - radius * radius) / (2*distance);
        check(std::abs(protected_front.command.rear_axle_speed_mps - bound) < 1e-10,
              "head-on optimum agrees with closed form");
        check(protected_front.yaw_rate == 0, "symmetry keeps steering straight");

        const auto approaching = clear.evaluate({0,0,0}, {.2,0}, {.2,0}, .4,
            {{1.35,0,.02,-.16,0}, {3.,1.,.02}});
        const auto leaving = clear.evaluate({0,0,0}, {.2,0}, {.2,0}, .4, {{1.35,0,.02,.16,0}});
        check(approaching.state == sf::State::Filtered && leaving.state == sf::State::Nominal,
              "moving surface must change the feasible speed");
        check(clear.evaluate({0,0,0}, {.2,0}, {.2,0}, .4,
              {{1.35,0,.02,-.5,0}}).state == sf::State::Infeasible, "closing speed exceeds authority");
        const sf::SafetyFilter left(config, {{1.55, .55, .14}, {4, 0, .2}});
        const sf::SafetyFilter right(config, {{1.55, -.55, .14}});
        const auto a = left.evaluate({.35, 0, 0}, {.2, 0}, {.17, 0}, .25);
        const auto b = right.evaluate({.35, 0, 0}, {.2, 0}, {.17, 0}, .25);
        check(a.state == sf::State::Filtered && b.state == sf::State::Filtered, "offset filtering");
        check(a.yaw_rate < 0 && b.yaw_rate > 0, "steer away from offset obstacle");
        check(std::abs(a.yaw_rate + b.yaw_rate) < 1e-10, "mirrored optimum");
        check(std::abs(a.command.rear_axle_speed_mps - b.command.rear_axle_speed_mps) < 1e-10,
              "mirrored velocity");
        const double dx = .35 + .325 - 1.55, dy = -.55;
        const double h = dx*dx + dy*dy - radius*radius;
        check(2 * (dx*a.command.rear_axle_speed_mps + dy*.325*a.yaw_rate) + config.alpha*h > -1e-8,
              "reconstructed actuator command satisfies barrier");

        const auto infeasible = front.evaluate({.36, 0, 0}, {.2, 0}, {.20, 0}, .02);
        check(infeasible.state == sf::State::Infeasible && infeasible.command.rear_axle_speed_mps == 0,
              "speed rate and barrier infeasibility schedules stop");
        const auto outside = front.evaluate({.55, 0, 0}, {.2, 0}, {.2, .1}, .02);
        check(outside.state == sf::State::OutsideGuard && outside.command.rear_axle_speed_mps == 0,
              "outside guard stop");
        check(outside.command.virtual_steering_rad == .1, "fault preserves steering");
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const auto invalid = front.evaluate({nan, 0, 0}, {.2, 0}, {.1, 0}, .02);
        check(invalid.state == sf::State::Invalid && invalid.command.rear_axle_speed_mps == 0,
              "invalid input stop");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

