#include "control/controller_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace control {
namespace {

constexpr double kPi = 3.14159265358979323846;

double clamp(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

bool finiteNonNegative(double value) {
    return std::isfinite(value) && value >= 0.0;
}

Point2 interpolate(const Point2 &first, const Point2 &second, double ratio) {
    return {first.x + ratio * (second.x - first.x),
            first.y + ratio * (second.y - first.y)};
}

Point2 capturedPointToMap(const Point2 &point, const Pose2 &capture) {
    const double cosine = std::cos(capture.yaw);
    const double sine = std::sin(capture.yaw);
    return {capture.x + cosine * point.x - sine * point.y,
            capture.y + sine * point.x + cosine * point.y};
}

Point2 mapPointToCurrent(const Point2 &point, const Pose2 &current) {
    const double dx = point.x - current.x;
    const double dy = point.y - current.y;
    const double cosine = std::cos(current.yaw);
    const double sine = std::sin(current.yaw);
    return {cosine * dx + sine * dy, -sine * dx + cosine * dy};
}

double signedCurvature(const Point2 &first, const Point2 &second,
                       const Point2 &third) {
    const double a = std::hypot(second.x - first.x, second.y - first.y);
    const double b = std::hypot(third.x - second.x, third.y - second.y);
    const double c = std::hypot(third.x - first.x, third.y - first.y);
    const double denominator = a * b * c;
    if (!(denominator > 1e-9) || !std::isfinite(denominator)) {
        return 0.0;
    }
    return 2.0 * ((second.x - first.x) * (third.y - first.y) -
                  (second.y - first.y) * (third.x - first.x)) /
           denominator;
}

}  // namespace

double normalizeAngle(double angle) noexcept {
    if (!std::isfinite(angle)) {
        return angle;
    }
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0 * kPi;
    }
    return angle;
}

ReferenceBuilder::ReferenceBuilder(ReferenceConfig config) : config_(config) {
    if (!(config_.duplicate_epsilon_m > 0.0) ||
        !std::isfinite(config_.curvature_window_m) ||
        !(config_.curvature_window_m > 0.0) ||
        !(config_.heading_rejection_rad > 0.0) ||
        config_.heading_rejection_rad > kPi ||
        !finiteNonNegative(config_.continuity_weight) ||
        !std::isfinite(config_.maximum_projection_distance_m) ||
        !(config_.maximum_projection_distance_m > 0.0) ||
        config_.minimum_steps < 2) {
        throw std::invalid_argument("invalid reference configuration");
    }
}

void ReferenceBuilder::reset() noexcept {
    has_previous_projection_ = false;
    previous_projection_map_ = {};
    previous_stamp_seconds_ = 0.0;
}

PreparedReference ReferenceBuilder::prepare(
    const PathSnapshot &path, const Pose2 &current, double speed_mps,
    double dt_seconds, std::size_t requested_steps) {
    PreparedReference result;
    if (!std::isfinite(current.x) || !std::isfinite(current.y) ||
        !std::isfinite(current.yaw) || !finiteNonNegative(speed_mps) ||
        !(dt_seconds > 0.0) || !std::isfinite(dt_seconds) ||
        requested_steps < config_.minimum_steps ||
        !std::isfinite(path.capture_pose_map.x) ||
        !std::isfinite(path.capture_pose_map.y) ||
        !std::isfinite(path.capture_pose_map.yaw)) {
        result.error = "invalid state, dt, or horizon";
        return result;
    }

    std::vector<Point2> map_points;
    std::vector<Point2> current_points;
    for (const Point2 &raw : path.points_at_capture) {
        if (!std::isfinite(raw.x) || !std::isfinite(raw.y)) {
            result.error = "non-finite path point";
            return result;
        }
        const Point2 map = capturedPointToMap(raw, path.capture_pose_map);
        const Point2 local = mapPointToCurrent(map, current);
        if (current_points.empty() ||
            std::hypot(local.x - current_points.back().x,
                       local.y - current_points.back().y) >=
                config_.duplicate_epsilon_m) {
            map_points.push_back(map);
            current_points.push_back(local);
        }
    }
    // A single origin pose is the existing Path contract for a stop request.
    if (path.points_at_capture.size() == 1 &&
        std::hypot(path.points_at_capture.front().x,
                   path.points_at_capture.front().y) <= config_.duplicate_epsilon_m &&
        std::hypot(current_points.front().x, current_points.front().y) <=
            config_.maximum_projection_distance_m) {
        result.valid = true;
        result.stop_only = true;
        result.hold_requested = true;
        return result;
    }
    if (current_points.size() < 2) {
        result.error = "path has fewer than two distinct finite points";
        return result;
    }

    double best_cost = std::numeric_limits<double>::infinity();
    double best_ratio = 0.0;
    double best_heading = 0.0;
    std::size_t best_segment = 0;
    bool found = false;
    for (std::size_t index = 0; index + 1 < current_points.size(); ++index) {
        const double dx = current_points[index + 1].x - current_points[index].x;
        const double dy = current_points[index + 1].y - current_points[index].y;
        const double length_squared = dx * dx + dy * dy;
        if (!(length_squared > 0.0)) {
            continue;
        }
        const double heading = std::atan2(dy, dx);
        const double heading_error = std::abs(normalizeAngle(heading));
        if (heading_error > config_.heading_rejection_rad) {
            continue;
        }
        const double ratio = clamp(
            -(current_points[index].x * dx + current_points[index].y * dy) /
                length_squared,
            0.0, 1.0);
        const Point2 projection = interpolate(current_points[index],
                                             current_points[index + 1], ratio);
        if (std::hypot(projection.x, projection.y) >
            config_.maximum_projection_distance_m) {
            continue;
        }
        const Point2 projection_map = interpolate(map_points[index],
                                                  map_points[index + 1], ratio);
        const bool use_continuity = has_previous_projection_ &&
                                    path.stamp_seconds >= previous_stamp_seconds_;
        const double continuity = use_continuity
            ? std::hypot(projection_map.x - previous_projection_map_.x,
                         projection_map.y - previous_projection_map_.y)
            : 0.0;
        const double cost = std::hypot(projection.x, projection.y) +
                            0.5 * heading_error +
                            config_.continuity_weight * continuity;
        if (cost < best_cost) {
            best_cost = cost;
            best_ratio = ratio;
            best_heading = heading;
            best_segment = index;
            found = true;
        }
    }
    if (!found) {
        result.error = "no nearby path segment aligned with vehicle direction";
        return result;
    }

    const Point2 projection = interpolate(current_points[best_segment],
                                         current_points[best_segment + 1],
                                         best_ratio);
    result.lateral_error_m = std::sin(best_heading) * projection.x -
                             std::cos(best_heading) * projection.y;
    result.heading_error_rad = normalizeAngle(-best_heading);

    std::vector<Point2> forward{projection};
    if (std::hypot(current_points[best_segment + 1].x - projection.x,
                   current_points[best_segment + 1].y - projection.y) >=
        config_.duplicate_epsilon_m) {
        forward.push_back(current_points[best_segment + 1]);
    }
    forward.insert(forward.end(), current_points.begin() + best_segment + 2,
                   current_points.end());
    if (forward.size() < 2) {
        if (std::hypot(projection.x, projection.y) <= config_.duplicate_epsilon_m) {
            result.valid = true;
            result.stop_only = true;
        } else {
            result.error = "no usable path remains ahead";
        }
        return result;
    }

    std::vector<double> arc(forward.size(), 0.0);
    for (std::size_t index = 1; index < forward.size(); ++index) {
        arc[index] = arc[index - 1] +
                     std::hypot(forward[index].x - forward[index - 1].x,
                                forward[index].y - forward[index - 1].y);
    }
    result.remaining_length_m = arc.back();
    if (!std::isfinite(result.remaining_length_m)) {
        result.error = "non-finite path length";
        return result;
    }
    const double travel_per_step = speed_mps * dt_seconds;
    if (!std::isfinite(travel_per_step)) {
        result.error = "non-finite preview distance";
        return result;
    }
    const double available_steps = travel_per_step > 0.0
        ? result.remaining_length_m / travel_per_step
        : static_cast<double>(requested_steps);
    const std::size_t steps = available_steps >= requested_steps
        ? requested_steps : static_cast<std::size_t>(std::floor(available_steps));
    if (steps < config_.minimum_steps) {
        result.valid = true;
        result.stop_only = true;
        return result;
    }

    auto sample = [&](double station) {
        const auto upper = std::upper_bound(arc.begin(), arc.end(), station);
        const std::size_t segment = std::min(
            static_cast<std::size_t>(upper - arc.begin() - 1), arc.size() - 2);
        const double length = arc[segment + 1] - arc[segment];
        return interpolate(forward[segment], forward[segment + 1],
                           length > 0.0 ? (station - arc[segment]) / length : 0.0);
    };
    // The geometric stencil is independent of the MPC's temporal grid.
    // In particular 0.5 m must not stand in for v * 0.05 s at low speed.
    const double window = std::min(config_.curvature_window_m,
                                    result.remaining_length_m / 2.0);
    result.curvature.reserve(steps);
    for (std::size_t step = 0; step < steps; ++step) {
        const double station = travel_per_step * static_cast<double>(step);
        const double center = clamp(station, window,
                                     result.remaining_length_m - window);
        result.curvature.push_back(signedCurvature(
            sample(center - window), sample(center), sample(center + window)));
    }

    previous_projection_map_ = interpolate(map_points[best_segment],
                                           map_points[best_segment + 1],
                                           best_ratio);
    previous_stamp_seconds_ = path.stamp_seconds;
    has_previous_projection_ = true;
    result.valid = true;
    return result;
}

}  // namespace control
