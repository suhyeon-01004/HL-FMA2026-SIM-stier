#pragma once

#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace control {

struct AutowareMpcConfig {
    double wheelbase_m{2.944};
    double maximum_steering_rad{0.48};
    double maximum_steering_rate_radps{1.0471975512};
    double control_period_s{0.05};
    double prediction_period_s{0.1};
    int prediction_horizon{45};
    double steering_time_constant_s{0.05};
    double steering_gain{1.0};
    double delay_compensation_s{0.15};
    double weight_lateral_error{10.0};
    double weight_heading_error{3.0};
    double weight_heading_error_squared_velocity{0.3};
    double weight_steering_input{1.0};
    double weight_steering_input_squared_velocity{1.0};
    double weight_lateral_jerk{1.0};
    double weight_terminal_lateral_error{10.0};
    double weight_terminal_heading_error{0.1};
    double straight_lateral_weight_scale{0.2};
    double curve_steering_weight_scale{0.25};
    double curvature_weight_low{0.005};
    double curvature_weight_high{0.03};
    double first_steering_change_weight{2.0};
    int qpoases_max_iterations{500};
};

struct AutowareMpcResult {
    bool success{false};
    std::string reason;
    double steering_rad{0.0};
    double solve_time_ms{0.0};
    int horizon_steps{0};
};

class AutowareMpc {
public:
    explicit AutowareMpc(AutowareMpcConfig config);
    ~AutowareMpc();
    AutowareMpc(AutowareMpc &&) noexcept;
    AutowareMpc &operator=(AutowareMpc &&) noexcept;
    AutowareMpc(const AutowareMpc &) = delete;
    AutowareMpc &operator=(const AutowareMpc &) = delete;

    AutowareMpcResult solve(double lateral_error_m,
                            double heading_error_rad,
                            double speed_mps,
                            const std::vector<double> &curvature,
                            double curvature_sample_period_s,
                            double previous_steering_rad);
    void reset();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace control
