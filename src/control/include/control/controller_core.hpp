#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace control {

struct Point2 {
    double x{0.0};
    double y{0.0};
};

struct Pose2 {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
};

struct PathSnapshot {
    std::vector<Point2> points_at_capture;
    Pose2 capture_pose_map;
    double stamp_seconds{0.0};
};

struct ReferenceConfig {
    double duplicate_epsilon_m{0.02};
    double curvature_window_m{0.5};
    double heading_rejection_rad{1.5707963267948966};
    double continuity_weight{0.25};
    double maximum_projection_distance_m{2.0};
    std::size_t minimum_steps{3};
};

struct PreparedReference {
    bool valid{false};
    bool stop_only{false};
    bool hold_requested{false};
    std::string error;
    std::vector<double> curvature;
    double lateral_error_m{0.0};
    double heading_error_rad{0.0};
    double remaining_length_m{0.0};
};

class ReferenceBuilder {
public:
    explicit ReferenceBuilder(ReferenceConfig config);
    PreparedReference prepare(const PathSnapshot &path, const Pose2 &current_pose_map,
                              double speed_mps, double dt_seconds,
                              std::size_t requested_steps);
    void reset() noexcept;

private:
    ReferenceConfig config_;
    bool has_previous_projection_{false};
    Point2 previous_projection_map_;
    double previous_stamp_seconds_{0.0};
};

double normalizeAngle(double angle) noexcept;

}  // namespace control
