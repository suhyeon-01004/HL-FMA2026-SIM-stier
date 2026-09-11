/*
 * MPC matrix construction adapted from Autoware.AI mpc_follower.
 * Copyright 2018-2019 Autoware Foundation, Apache-2.0.
 * Source integration: suhyeon-01004/MOLIT2026-stier1 commit 8b3e819.
 */
#include "control/autoware_mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <Eigen/Core>
#include <qpOASES.hpp>

namespace control {
namespace {

double clamp(double value, double lower, double upper) {
    return std::max(lower, std::min(upper, value));
}

double curvatureBlend(double curvature, double low, double high) {
    const double ratio = clamp((std::abs(curvature) - low) / (high - low), 0.0, 1.0);
    return ratio * ratio * (3.0 - 2.0 * ratio);
}

double sampleCurvature(const std::vector<double> &values, double source_dt,
                       double time) {
    if (values.empty()) return 0.0;
    const double index = std::max(0.0, time / source_dt);
    const std::size_t lower = std::min(
        static_cast<std::size_t>(std::floor(index)), values.size() - 1);
    const std::size_t upper = std::min(lower + 1, values.size() - 1);
    const double ratio = index - std::floor(index);
    return values[lower] + ratio * (values[upper] - values[lower]);
}

}  // namespace

struct AutowareMpc::Impl {
    explicit Impl(AutowareMpcConfig value) : config(std::move(value)) {
        if (!(config.wheelbase_m > 0.0) ||
            !(config.maximum_steering_rad > 0.0) ||
            !(config.maximum_steering_rate_radps > 0.0) ||
            !(config.control_period_s > 0.0) ||
            !(config.prediction_period_s > 0.0) ||
            config.prediction_horizon < 3 ||
            !(config.steering_time_constant_s > 0.0) ||
            !(config.steering_gain > 0.0) ||
            !(config.curvature_weight_high > config.curvature_weight_low) ||
            config.qpoases_max_iterations < 1) {
            throw std::invalid_argument("invalid Autoware MPC configuration");
        }
        reset();
    }

    void reset() {
        solver.reset();
        solver_size = 0;
        input_buffer.assign(static_cast<std::size_t>(std::max(
            0, static_cast<int>(std::round(config.delay_compensation_s /
                                            config.control_period_s)))), 0.0);
    }

    void model(double speed, double curvature, double dt,
               Eigen::Matrix3d *a, Eigen::Vector3d *b,
               Eigen::Matrix<double, 2, 3> *c,
               Eigen::Vector3d *w, double *reference) const {
        const double delta = clamp(std::atan(config.wheelbase_m * curvature),
                                   -config.maximum_steering_rad,
                                   config.maximum_steering_rad);
        const double inverse_cosine_squared = 1.0 /
            std::max(0.1, std::cos(delta) * std::cos(delta));
        const double decay = std::exp(-dt / config.steering_time_constant_s);
        const double integral1 = -config.steering_time_constant_s *
            std::expm1(-dt / config.steering_time_constant_s);
        const double integral2 = config.steering_time_constant_s *
            (dt - integral1);
        const double yaw_gain = speed / config.wheelbase_m *
            inverse_cosine_squared;
        *a << 1.0, speed * dt, speed * yaw_gain * integral2,
              0.0, 1.0, yaw_gain * integral1,
              0.0, 0.0, decay;
        *b << speed * yaw_gain * config.steering_gain *
                  (0.5 * dt * dt - integral2),
              yaw_gain * config.steering_gain * (dt - integral1),
              config.steering_gain * (1.0 - decay);
        *c << 1.0, 0.0, 0.0,
              0.0, 1.0, 0.0;
        const double yaw_bias = -speed * curvature + speed /
            config.wheelbase_m *
            (std::tan(delta) - delta * inverse_cosine_squared);
        *w << 0.5 * speed * yaw_bias * dt * dt,
              yaw_bias * dt, 0.0;
        *reference = std::atan(config.wheelbase_m * curvature) /
            config.steering_gain;
    }

    bool solveQp(const Eigen::MatrixXd &hessian,
                 const Eigen::VectorXd &gradient,
                 const Eigen::MatrixXd &constraints,
                 const Eigen::VectorXd &lower,
                 const Eigen::VectorXd &upper,
                 const Eigen::VectorXd &constraint_lower,
                 const Eigen::VectorXd &constraint_upper,
                 Eigen::VectorXd *solution) {
        const int count = static_cast<int>(gradient.size());
        if (!solver || solver_size != count) {
            solver = std::make_unique<qpOASES::SQProblem>(count, count);
            solver->setPrintLevel(qpOASES::PL_NONE);
            solver_size = count;
            initialized = false;
        }
        h_storage = hessian;
        a_storage = constraints;
        int iterations = config.qpoases_max_iterations;
        const qpOASES::returnValue status = initialized
            ? solver->hotstart(h_storage.data(), gradient.data(), a_storage.data(),
                               lower.data(), upper.data(), constraint_lower.data(),
                               constraint_upper.data(), iterations)
            : solver->init(h_storage.data(), gradient.data(), a_storage.data(),
                           lower.data(), upper.data(), constraint_lower.data(),
                           constraint_upper.data(), iterations);
        initialized = status == qpOASES::SUCCESSFUL_RETURN;
        solution->setZero(count);
        return initialized &&
            solver->getPrimalSolution(solution->data()) ==
                qpOASES::SUCCESSFUL_RETURN && solution->allFinite();
    }

    AutowareMpcResult solve(double lateral_error, double heading_error,
                            double speed, const std::vector<double> &curvature,
                            double curvature_dt, double previous_steering) {
        AutowareMpcResult result;
        const auto start = std::chrono::steady_clock::now();
        if (!std::isfinite(lateral_error) || !std::isfinite(heading_error) ||
            !std::isfinite(speed) || speed < 0.0 ||
            !std::isfinite(previous_steering) || !(curvature_dt > 0.0) ||
            curvature.size() < 3) {
            result.reason = "invalid Autoware MPC input";
            return result;
        }
        if (config.qpoases_max_iterations < 2) {
            result.reason = "qpOASES iteration limit reached";
            return result;
        }
        const int available = 1 + static_cast<int>(std::floor(
            (curvature.size() - 1) * curvature_dt /
            config.prediction_period_s));
        const int horizon = std::min(config.prediction_horizon, available);
        result.horizon_steps = horizon;
        if (horizon < 3) {
            result.reason = "Autoware MPC reference horizon too short";
            return result;
        }
        const double model_speed = std::max(0.5, speed);
        Eigen::Vector3d state(lateral_error, heading_error,
                              clamp(previous_steering,
                                    -config.maximum_steering_rad,
                                    config.maximum_steering_rad));
        double delay_time = 0.0;
        for (double command : input_buffer) {
            Eigen::Matrix3d a;
            Eigen::Vector3d b, w;
            Eigen::Matrix<double, 2, 3> c;
            double reference = 0.0;
            model(model_speed, sampleCurvature(curvature, curvature_dt, delay_time),
                  config.control_period_s, &a, &b, &c, &w, &reference);
            state = a * state + b * command + w;
            delay_time += config.control_period_s;
        }

        const int nx = 3;
        const int ny = 2;
        Eigen::MatrixXd aex = Eigen::MatrixXd::Zero(nx * horizon, nx);
        Eigen::MatrixXd bex = Eigen::MatrixXd::Zero(nx * horizon, horizon);
        Eigen::VectorXd wex = Eigen::VectorXd::Zero(nx * horizon);
        Eigen::MatrixXd cex = Eigen::MatrixXd::Zero(ny * horizon, nx * horizon);
        Eigen::MatrixXd qex = Eigen::MatrixXd::Zero(ny * horizon, ny * horizon);
        Eigen::MatrixXd rex = Eigen::MatrixXd::Zero(horizon, horizon);
        Eigen::VectorXd reference = Eigen::VectorXd::Zero(horizon);
        Eigen::Matrix3d a;
        Eigen::Vector3d b, w;
        Eigen::Matrix<double, 2, 3> c;
        for (int i = 0; i < horizon; ++i) {
            const double k = sampleCurvature(
                curvature, curvature_dt,
                delay_time + i * config.prediction_period_s);
            double feedforward = 0.0;
            model(model_speed, k, config.prediction_period_s,
                  &a, &b, &c, &w, &feedforward);
            const int x = i * nx;
            if (i == 0) {
                aex.block<3, 3>(0, 0) = a;
                bex.block<3, 1>(0, 0) = b;
                wex.segment<3>(0) = w;
            } else {
                const int previous = (i - 1) * nx;
                aex.block<3, 3>(x, 0) = a * aex.block<3, 3>(previous, 0);
                for (int j = 0; j < i; ++j) {
                    bex.block<3, 1>(x, j) =
                        a * bex.block<3, 1>(previous, j);
                }
                wex.segment<3>(x) = a * wex.segment<3>(previous) + w;
            }
            bex.block<3, 1>(x, i) = b;
            cex.block<2, 3>(i * ny, x) = c;
            Eigen::Matrix2d q = Eigen::Matrix2d::Zero();
            q(0, 0) = i == horizon - 1
                ? config.weight_terminal_lateral_error
                : config.weight_lateral_error;
            q(1, 1) = (i == horizon - 1
                ? config.weight_terminal_heading_error
                : config.weight_heading_error) +
                model_speed * model_speed *
                    config.weight_heading_error_squared_velocity;
            const double blend = curvatureBlend(
                k, config.curvature_weight_low, config.curvature_weight_high);
            q(0, 0) *= config.straight_lateral_weight_scale +
                (1.0 - config.straight_lateral_weight_scale) * blend;
            qex.block<2, 2>(i * ny, i * ny) = q;
            rex(i, i) = (config.weight_steering_input +
                model_speed * model_speed *
                    config.weight_steering_input_squared_velocity) *
                (1.0 + (config.curve_steering_weight_scale - 1.0) * blend);
            reference(i) = std::abs(feedforward) < 1e-12 ? 0.0 : feedforward;
        }
        const Eigen::VectorXd reference_gradient = -rex * reference;
        for (int i = 0; i + 1 < horizon; ++i) {
            const double weight = model_speed * model_speed *
                config.weight_lateral_jerk;
            rex(i, i) += weight;
            rex(i + 1, i) -= weight;
            rex(i, i + 1) -= weight;
            rex(i + 1, i + 1) += weight;
        }
        const Eigen::MatrixXd cb = cex * bex;
        const Eigen::VectorXd free_response = cex * (aex * state + wex);
        Eigen::MatrixXd hessian = cb.transpose() * qex * cb + rex;
        Eigen::VectorXd gradient = cb.transpose() * qex * free_response +
            reference_gradient;
        const double first_weight = config.first_steering_change_weight *
            model_speed * model_speed * config.prediction_period_s /
            config.control_period_s;
        hessian(0, 0) += first_weight;
        gradient(0) -= first_weight * previous_steering;
        hessian.diagonal().array() += 1e-9;

        Eigen::MatrixXd constraints = Eigen::MatrixXd::Zero(horizon, horizon);
        Eigen::VectorXd constraint_lower = Eigen::VectorXd::Zero(horizon);
        Eigen::VectorXd constraint_upper = Eigen::VectorXd::Zero(horizon);
        for (int i = 0; i < horizon; ++i) {
            constraints(i, i) = 1.0;
            if (i == 0) {
                constraint_lower(i) = previous_steering -
                    config.maximum_steering_rate_radps * config.control_period_s;
                constraint_upper(i) = previous_steering +
                    config.maximum_steering_rate_radps * config.control_period_s;
            } else {
                constraints(i, i - 1) = -1.0;
                constraint_lower(i) = -config.maximum_steering_rate_radps *
                    config.prediction_period_s;
                constraint_upper(i) = config.maximum_steering_rate_radps *
                    config.prediction_period_s;
            }
        }
        const Eigen::VectorXd lower = Eigen::VectorXd::Constant(
            horizon, -config.maximum_steering_rad);
        const Eigen::VectorXd upper = Eigen::VectorXd::Constant(
            horizon, config.maximum_steering_rad);
        Eigen::VectorXd solution;
        if (!solveQp(hessian, gradient, constraints, lower, upper,
                     constraint_lower, constraint_upper, &solution)) {
            result.reason = "qpOASES failed";
            return result;
        }
        result.steering_rad = clamp(solution(0),
                                    -config.maximum_steering_rad,
                                    config.maximum_steering_rad);
        if (!input_buffer.empty()) {
            input_buffer.pop_front();
            input_buffer.push_back(result.steering_rad);
        }
        result.solve_time_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        result.success = std::isfinite(result.steering_rad);
        result.reason = result.success ? "ok" : "non-finite qpOASES solution";
        return result;
    }

    AutowareMpcConfig config;
    std::deque<double> input_buffer;
    std::unique_ptr<qpOASES::SQProblem> solver;
    int solver_size{0};
    bool initialized{false};
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
        h_storage, a_storage;
};

AutowareMpc::AutowareMpc(AutowareMpcConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}
AutowareMpc::~AutowareMpc() = default;
AutowareMpc::AutowareMpc(AutowareMpc &&) noexcept = default;
AutowareMpc &AutowareMpc::operator=(AutowareMpc &&) noexcept = default;

AutowareMpcResult AutowareMpc::solve(
    double lateral_error_m, double heading_error_rad, double speed_mps,
    const std::vector<double> &curvature, double curvature_sample_period_s,
    double previous_steering_rad) {
    return impl_->solve(lateral_error_m, heading_error_rad, speed_mps,
                        curvature, curvature_sample_period_s,
                        previous_steering_rad);
}

void AutowareMpc::reset() { impl_->reset(); }

}  // namespace control
