#include "ackermann_safety/cbf.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace ackermann_safety {
namespace ac = ackermann_chassis;
namespace {

struct Point { double x; double y; };
struct HalfSpace { double a; double b; double c; };

constexpr double tolerance = 1e-9;

bool positive(double value)
{
    return std::isfinite(value) && value > 0.0;
}

bool nonnegative(double value)
{
    return std::isfinite(value) && value >= 0.0;
}

// The strictly convex objective is squared Euclidean distance after scaling yaw rate.
// In two dimensions the projection lies inside, on an edge, or at two intersecting edges.
std::optional<Point> project(Point target, const std::vector<HalfSpace>& unscaled)
{
    std::vector<HalfSpace> lines;
    lines.reserve(unscaled.size());
    for (const auto& [a, b, c] : unscaled) {
        const double norm = std::hypot(a, b);
        if (!std::isfinite(norm) || !std::isfinite(c)) {
            return {};
        }
        if (norm == 0.0) {
            if (c < 0.0) { return {}; }
            continue;
        }
        lines.push_back({a / norm, b / norm, c / norm});
    }

    std::optional<Point> best;
    double best_cost = std::numeric_limits<double>::infinity();
    const auto consider = [&](Point q) {
        if (!std::isfinite(q.x) || !std::isfinite(q.y)) {
            return;
        }
        for (const auto& line : lines) {
            if (line.a * q.x + line.b * q.y > line.c + tolerance) {
                return;
            }
        }
        const double cost = std::hypot(q.x - target.x, q.y - target.y);
        if (cost < best_cost) {
            best = q;
            best_cost = cost;
        }
    };

    consider(target);
    if (best) {
        return best;
    }
    for (std::size_t i = 0; i < lines.size(); ++i) {
        const auto& p = lines[i];
        const double difference = p.a * target.x + p.b * target.y - p.c;
        consider({target.x - difference * p.a, target.y - difference * p.b});
        for (std::size_t j = i + 1; j < lines.size(); ++j) {
            const auto& q = lines[j];
            const double determinant = p.a * q.b - p.b * q.a;
            if (std::abs(determinant) > 1e-12) {
                consider({(p.c * q.b - p.b * q.c) / determinant,
                          (p.a * q.c - p.c * q.a) / determinant});
            }
        }
    }
    return best;
}
}  // namespace

SafetyFilter::SafetyFilter(Settings settings, std::vector<Obstacle> obstacles)
    : settings_(settings), obstacles_(std::move(obstacles)), kinematics_(settings.kinematics),
      speed_cap_(std::min(settings.speed_cap, kinematics_.max_rear_axle_speed_mps()))
{
    if (!positive(settings.speed_cap) || !positive(settings.acceleration)
        || !positive(settings.braking) || !positive(settings.virtual_steering_rate)
        || !positive(settings.footprint_offset) || !positive(settings.footprint_radius)
        || !nonnegative(settings.minimum_clearance) || !nonnegative(settings.braking_reserve)
        || !positive(settings.alpha)) {
        throw std::invalid_argument("Invalid CBF physical limits or guard parameters");
    }
    for (const auto& ob : obstacles_) {
        if (!std::isfinite(ob.x) || !std::isfinite(ob.y) || !positive(ob.radius)) {
            throw std::invalid_argument("Static obstacle requires finite center and positive radius");
        }
    }
}

Decision SafetyFilter::evaluate(Pose pose, ac::DriveCommand nominal,
                                ac::DriveCommand previous, double dt,
                                const std::vector<Obstacle>& surfaces) const
{
    double min_gap = std::numeric_limits<double>::infinity();
    const double max_angle = kinematics_.max_virtual_steering_rad();
    const double held = std::isfinite(previous.virtual_steering_rad)
        ? std::clamp(previous.virtual_steering_rad, -max_angle, max_angle) : 0.0;
    const auto stop = [&](State state) { return Decision{{0.0, held}, state, min_gap, 0.0}; };
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.yaw)
        || !ac::is_finite(nominal) || !ac::is_finite(previous) || !positive(dt)) {
        return stop(State::Invalid);
    }

    const double l = settings_.kinematics.wheelbase_m;
    const double v_previous = std::clamp(previous.rear_axle_speed_mps, 0.0, speed_cap_);
    const double v_min = std::max(0.0, v_previous - settings_.braking * dt);
    const double v_max = std::min(speed_cap_, v_previous + settings_.acceleration * dt);
    const double angle_delta = settings_.virtual_steering_rate * dt;
    const double angle_min = std::max(-max_angle, held - angle_delta);
    const double angle_max = std::min(max_angle, held + angle_delta);
    const double k_min = std::tan(angle_min) / l;
    const double k_max = std::tan(angle_max) / l;
    const double v_nom = std::clamp(nominal.rear_axle_speed_mps, v_min, v_max);
    const double angle_nom = std::clamp(nominal.virtual_steering_rad, angle_min, angle_max);
    const Point target{v_nom, v_nom * std::tan(angle_nom)};
    // The QP coordinates are (v, l * yaw_rate).
    std::vector<HalfSpace> bounds{{1, 0, v_max}, {-1, 0, -v_min},
                                  {-l * k_max, 1, 0}, {l * k_min, -1, 0}};
    bounds.reserve(bounds.size() + obstacles_.size() + surfaces.size());
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    const double px = pose.x + settings_.footprint_offset * c;
    const double py = pose.y + settings_.footprint_offset * s;
    const double guard = settings_.footprint_radius + settings_.minimum_clearance
        + settings_.braking_reserve;
    // h_dot = 2 (p-o) dot (p_dot - obstacle_velocity).
    const auto constrain = [&](const Obstacle& obstacle) {
        if (!nonnegative(obstacle.radius) || !std::isfinite(obstacle.vx)
            || !std::isfinite(obstacle.vy)) { return false; }
        const double dx = px - obstacle.x;
        const double dy = py - obstacle.y;
        const double d = std::hypot(dx, dy);
        const double radius = guard + obstacle.radius;
        const double gap = d - radius;
        const double h = gap * (d + radius);
        if (!std::isfinite(h)) { return false; }
        min_gap = std::min(min_gap, gap);
        bounds.push_back({-2 * (dx * c + dy * s),
                          -2 * settings_.footprint_offset / l * (-dx * s + dy * c),
                          settings_.alpha * h - 2 * (dx * obstacle.vx + dy * obstacle.vy)});
        return true;
    };
    for (const auto& obstacle : obstacles_) {
        if (!constrain(obstacle)) { return stop(State::Invalid); }
    }
    for (const auto& point : surfaces) {
        if (!constrain(point)) { return stop(State::Invalid); }
    }
    if (min_gap < 0.0) {
        return stop(State::OutsideGuard);
    }
    const auto q = project(target, bounds);
    if (!q) {
        return stop(State::Infeasible);
    }
    const double v = std::clamp(q->x, v_min, v_max);
    // At standstill the optimizer has no yaw authority, but the wheels can pre-position.
    const double angle = v > 1e-8 ? std::clamp(std::atan(q->y / v), angle_min, angle_max)
                                   : angle_nom;
    const double omega = v * std::tan(angle) / l;
    const State status = std::hypot(v - target.x, l * omega - target.y) > tolerance
        ? State::Filtered : State::Nominal;
    return {{v, angle}, status, min_gap, omega};
}

}  // namespace ackermann_safety

