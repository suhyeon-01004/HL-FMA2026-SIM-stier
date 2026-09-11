#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <interfaces/msg/control_command.hpp>
#include <interfaces/msg/ego_status.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "control/controller_core.hpp"
#include "control/autoware_mpc.hpp"

namespace control {
namespace {

double stampSeconds(const builtin_interfaces::msg::Time &stamp) {
    return static_cast<double>(stamp.sec) +
           static_cast<double>(stamp.nanosec) * 1e-9;
}

double steadySeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct TimedPose {
    double stamp_seconds{0.0};
    Pose2 pose;
    double z_m{};
};

class MpcControlNode : public rclcpp::Node {
public:
    MpcControlNode() : Node("mpc_control") {
        loadParameters();
        reference_builder_ = std::make_unique<ReferenceBuilder>(reference_config_);
        lateral_mpc_ = std::make_unique<AutowareMpc>(autoware_mpc_config_);
        output_enabled_ = enable_output_ && calibration_verified_;
        if (enable_output_ && !calibration_verified_) {
            throw std::invalid_argument(
                "enable_output requires calibration_verified=true");
        }
        const rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(1))
            .best_effort().durability_volatile();
        ego_subscription_ = create_subscription<interfaces::msg::EgoStatus>(
            ego_topic_, qos,
            std::bind(&MpcControlNode::onEgo, this, std::placeholders::_1));
        path_subscription_ = create_subscription<nav_msgs::msg::Path>(
            path_topic_, qos,
            std::bind(&MpcControlNode::onPath, this, std::placeholders::_1));
        candidate_publisher_ = create_publisher<interfaces::msg::ControlCommand>(
            candidate_topic_, qos);
        command_publisher_ = create_publisher<interfaces::msg::ControlCommand>(
            command_topic_, qos);
        status_publisher_ = create_publisher<std_msgs::msg::String>(status_topic_, qos);
        timer_ = create_wall_timer(
            std::chrono::duration<double>(control_period_s_),
            std::bind(&MpcControlNode::onTimer, this));
        if (!output_enabled_) {
            RCLCPP_WARN(get_logger(),
                        "Control output disabled; publishing /control/candidate only");
        }
    }

private:
    void loadParameters() {
        ego_topic_ = declare_parameter("ego_topic", std::string("/ego_status"));
        path_topic_ = declare_parameter("path_topic", std::string("/local_path"));
        candidate_topic_ = declare_parameter(
            "candidate_topic", std::string("/control/candidate"));
        command_topic_ = declare_parameter("command_topic", std::string("/ctrl_cmd"));
        status_topic_ = declare_parameter(
            "status_topic", std::string("/control/status"));
        enable_output_ = declare_parameter("enable_output", false);
        calibration_verified_ = declare_parameter("calibration_verified", false);
        control_period_s_ = declare_parameter("control_period_s", 0.05);
        ego_timeout_s_ = declare_parameter("ego_timeout_s", 0.25);
        path_timeout_s_ = declare_parameter("path_timeout_s", 0.30);
        capture_pose_tolerance_s_ = declare_parameter(
            "capture_pose_tolerance_s", 0.10);
        respawn_jump_m_ = declare_parameter("respawn_jump_m", 5.0);
        maximum_height_difference_m_ = declare_parameter("maximum_height_difference_m", 2.0);
        reference_config_.maximum_projection_distance_m = declare_parameter(
            "maximum_projection_distance_m", 2.0);
        target_speed_mps_ = declare_parameter("target_speed_mps", 8.0);
        target_acceleration_mps2_ = declare_parameter(
            "target_acceleration_mps2", 0.0);
        autoware_mpc_config_.wheelbase_m = declare_parameter("wheelbase_m", 2.944);
        autoware_mpc_config_.maximum_steering_rad = declare_parameter(
            "maximum_steering_rad", 0.48);
        autoware_mpc_config_.maximum_steering_rate_radps = declare_parameter(
            "maximum_steering_rate_radps", 1.0471975512);
        autoware_mpc_config_.control_period_s = control_period_s_;
        autoware_mpc_config_.prediction_period_s = declare_parameter(
            "autoware_prediction_period_s", 0.1);
        autoware_mpc_config_.prediction_horizon = declare_parameter(
            "autoware_prediction_horizon", 45);
        autoware_mpc_config_.steering_time_constant_s = declare_parameter(
            "autoware_steering_time_constant_s", 0.05);
        autoware_mpc_config_.steering_gain = declare_parameter(
            "autoware_steering_gain", 1.0);
        autoware_mpc_config_.delay_compensation_s = declare_parameter(
            "autoware_delay_compensation_s", 0.15);
        autoware_mpc_config_.weight_lateral_error = declare_parameter(
            "autoware_weight_lateral_error", 10.0);
        autoware_mpc_config_.weight_heading_error = declare_parameter(
            "autoware_weight_heading_error", 3.0);
        autoware_mpc_config_.weight_heading_error_squared_velocity =
            declare_parameter("autoware_weight_heading_error_squared_velocity", 0.3);
        autoware_mpc_config_.weight_steering_input = declare_parameter(
            "autoware_weight_steering_input", 1.0);
        autoware_mpc_config_.weight_steering_input_squared_velocity =
            declare_parameter("autoware_weight_steering_input_squared_velocity", 1.0);
        autoware_mpc_config_.weight_lateral_jerk = declare_parameter(
            "autoware_weight_lateral_jerk", 1.0);
        autoware_mpc_config_.weight_terminal_lateral_error = declare_parameter(
            "autoware_weight_terminal_lateral_error", 10.0);
        autoware_mpc_config_.weight_terminal_heading_error = declare_parameter(
            "autoware_weight_terminal_heading_error", 0.1);
        autoware_mpc_config_.straight_lateral_weight_scale = declare_parameter(
            "autoware_straight_lateral_weight_scale", 0.2);
        autoware_mpc_config_.curve_steering_weight_scale = declare_parameter(
            "autoware_curve_steering_weight_scale", 0.25);
        autoware_mpc_config_.curvature_weight_low = declare_parameter(
            "autoware_curvature_weight_low", 0.005);
        autoware_mpc_config_.curvature_weight_high = declare_parameter(
            "autoware_curvature_weight_high", 0.03);
        autoware_mpc_config_.first_steering_change_weight = declare_parameter(
            "autoware_first_steering_change_weight", 2.0);
        autoware_mpc_config_.qpoases_max_iterations = declare_parameter(
            "autoware_qpoases_max_iterations", 500);
        if (!std::isfinite(control_period_s_) || !(control_period_s_ > 0.0) ||
            !std::isfinite(target_speed_mps_) || target_speed_mps_ < 0.0 ||
            !std::isfinite(target_acceleration_mps2_) ||
            !std::isfinite(maximum_height_difference_m_) ||
            !(maximum_height_difference_m_ > 0.0) ||
            !(ego_timeout_s_ > 0.0) || !(path_timeout_s_ > 0.0) ||
            !(capture_pose_tolerance_s_ >= 0.0) || !(respawn_jump_m_ > 0.0)) {
            throw std::invalid_argument("invalid control adapter parameter");
        }
    }

    bool findCapturePose(double stamp, TimedPose *pose) const {
        if (ego_history_.empty() || !(stamp > 0.0)) {
            return false;
        }
        const TimedPose *best = &ego_history_.front();
        double error = std::abs(best->stamp_seconds - stamp);
        for (const TimedPose &sample : ego_history_) {
            const double candidate = std::abs(sample.stamp_seconds - stamp);
            if (candidate < error) {
                best = &sample;
                error = candidate;
            }
        }
        if (error > capture_pose_tolerance_s_) {
            return false;
        }
        *pose = *best;
        return true;
    }

    void onEgo(const interfaces::msg::EgoStatus::SharedPtr message) {
        const double stamp = stampSeconds(message->header.stamp);
        const Pose2 pose{message->x, message->y, message->heading};
        const bool finite = std::isfinite(pose.x) && std::isfinite(pose.y) &&
                            std::isfinite(pose.yaw) && std::isfinite(message->z) &&
                            std::isfinite(message->speed) && message->speed >= 0.0;
        if (stamp > 0.0 && stamp <= ego_stamp_seconds_) return;
        if (message->header.frame_id != "map" || !finite || !(stamp > 0.0) ||
            stamp > now().seconds()) {
            have_ego_ = false;
            return;
        }
        // Replayed/duplicate samples never refresh receipt freshness or undo a reset.
        const double source_gap = stamp - ego_stamp_seconds_;
        if (ego_stamp_seconds_ > 0.0 &&
            (source_gap > ego_timeout_s_ ||
             steadySeconds() - ego_received_steady_seconds_ > ego_timeout_s_ ||
             std::hypot(pose.x - ego_pose_.x, pose.y - ego_pose_.y) > respawn_jump_m_ ||
             std::abs(message->z - ego_z_m_) > maximum_height_difference_m_ ||
             (source_gap <= ego_timeout_s_ &&
              std::abs(normalizeAngle(pose.yaw - ego_pose_.yaw)) >
                  reference_config_.heading_rejection_rad * 0.5))) {
            resetState("ego discontinuity");
            reset_cutoff_stamp_seconds_ = stamp;
        }
        ego_pose_ = pose;
        ego_z_m_ = message->z;
        speed_mps_ = message->speed;
        ego_stamp_seconds_ = stamp;
        ego_received_steady_seconds_ = steadySeconds();
        have_ego_ = true;
        ego_history_.push_back({stamp, pose, message->z});
        while (ego_history_.size() > 100) {
            ego_history_.pop_front();
        }
    }

    void onPath(const nav_msgs::msg::Path::SharedPtr message) {
        const double stamp = stampSeconds(message->header.stamp);
        if (stamp > 0.0 && (stamp < reset_cutoff_stamp_seconds_ ||
                           stamp < last_path_message_stamp_seconds_)) return;
        if (message->header.frame_id != "base_link" || !(stamp > 0.0) ||
            stamp > now().seconds()) {
            have_path_ = false;
            return;
        }
        if (stamp < reset_cutoff_stamp_seconds_ || stamp < last_path_message_stamp_seconds_ ||
            (stamp == last_path_message_stamp_seconds_ && have_path_ && !message->poses.empty())) {
            return;
        }
        last_path_message_stamp_seconds_ = stamp;
        // Empty or rejected new paths immediately revoke the previous path.
        have_path_ = false;
        if (message->poses.empty()) return;
        TimedPose capture;
        if (!findCapturePose(stamp, &capture)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Path rejected: no Ego pose at path capture stamp");
            return;
        }
        PathSnapshot candidate;
        candidate.stamp_seconds = stamp;
        candidate.capture_pose_map = capture.pose;
        candidate.points_at_capture.reserve(message->poses.size());
        for (const auto &pose : message->poses) {
            const auto &position = pose.pose.position;
            const auto &q = pose.pose.orientation;
            const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if ((!pose.header.frame_id.empty() && pose.header.frame_id != "base_link") ||
                (!(pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0) &&
                 std::abs(stampSeconds(pose.header.stamp) - stamp) > 1e-6) ||
                !std::isfinite(position.x) || !std::isfinite(position.y) ||
                !std::isfinite(position.z) || !std::isfinite(norm) ||
                std::abs(norm - 1.0) > 1e-3) {
                return;
            }
            candidate.points_at_capture.push_back({position.x, position.y});
        }
        if (message->poses.size() == 1) {
            const auto &pose = message->poses.front().pose;
            if (std::hypot(pose.position.x, pose.position.y) >
                    reference_config_.duplicate_epsilon_m ||
                std::abs(pose.orientation.x) + std::abs(pose.orientation.y) +
                    std::abs(pose.orientation.z) > 1e-6) return;
        }
        path_ = std::move(candidate);
        path_capture_z_m_ = capture.z_m;
        path_stamp_seconds_ = stamp;
        path_received_steady_seconds_ = steadySeconds();
        have_path_ = true;
        require_new_path_ = false;
    }

    void resetState(const std::string &reason) {
        ego_history_.clear();
        reference_builder_->reset();
        lateral_mpc_->reset();
        have_path_ = false;
        require_new_path_ = true;
        reset_detected_ = true;
        RCLCPP_WARN(get_logger(), "Controller reset: %s", reason.c_str());
    }

    void publishCommand(double steering, double speed, double acceleration,
                        const std::string &state, bool solver_success,
                        double solve_time_ms = 0.0) {
        const bool finite = std::isfinite(steering) && std::isfinite(speed) &&
                            speed >= 0.0 && std::isfinite(acceleration);
        if (!finite) {
            steering = previous_steering_rad_;
            speed = 0.0;
            acceleration = 0.0;
        }
        steering = std::clamp(steering, -autoware_mpc_config_.maximum_steering_rad,
                              autoware_mpc_config_.maximum_steering_rad);
        interfaces::msg::ControlCommand command;
        command.header.stamp = now();
        command.header.frame_id = "base_link";
        command.steering = static_cast<float>(steering);
        command.speed = static_cast<float>(speed);
        command.target_accel = static_cast<float>(acceleration);
        command.turn_signal = 0;
        candidate_publisher_->publish(command);
        if (output_enabled_) command_publisher_->publish(command);
        previous_steering_rad_ = command.steering;
        std_msgs::msg::String status;
        std::ostringstream stream;
        stream << "state=" << (finite ? state : "STOP_NONFINITE_COMMAND")
               << " controller=autoware_ai_mpc solver=qpoases_hotstart"
               << " solver_success=" << (finite && solver_success)
               << " solve_ms=" << solve_time_ms
               << " output_enabled=" << output_enabled_
               << " reset_detected=" << reset_detected_;
        status.data = stream.str();
        status_publisher_->publish(status);
        reset_detected_ = false;
    }

    void publishStop(const std::string &reason) {
        publishCommand(previous_steering_rad_, 0.0, 0.0, reason, false);
    }

    void onTimer() {
        const double ros_now = now().seconds();
        const double steady_now = steadySeconds();
        if (!have_ego_ || !(ros_now - ego_stamp_seconds_ >= 0.0) ||
            ros_now - ego_stamp_seconds_ > ego_timeout_s_ ||
            steady_now - ego_received_steady_seconds_ > ego_timeout_s_) {
            publishStop("STOP_STALE_EGO");
            return;
        }
        if (!have_path_ || require_new_path_ ||
            !(ros_now - path_stamp_seconds_ >= 0.0) ||
            ros_now - path_stamp_seconds_ > path_timeout_s_ ||
            steady_now - path_received_steady_seconds_ > path_timeout_s_) {
            publishStop("STOP_NO_LOCAL_PATH");
            return;
        }
        if (std::abs(ego_z_m_ - path_capture_z_m_) > maximum_height_difference_m_) {
            have_path_ = false;
            publishStop("STOP_PATH_HEIGHT_MISMATCH");
            return;
        }
        const std::size_t curvature_steps = static_cast<std::size_t>(
            std::ceil(autoware_mpc_config_.prediction_horizon *
                      autoware_mpc_config_.prediction_period_s /
                      control_period_s_)) + 4U;
        const PreparedReference reference = reference_builder_->prepare(
            path_, ego_pose_, speed_mps_, control_period_s_,
            curvature_steps);
        if (!reference.valid) {
            publishStop("STOP_INVALID_PATH:" + reference.error);
            return;
        }
        if (reference.stop_only) {
            publishStop(reference.hold_requested
                ? (speed_mps_ < 0.1 ? "HOLD" : "STOP_REQUESTED") : "STOP_SHORT_PATH");
            return;
        }
        const AutowareMpcResult lateral = lateral_mpc_->solve(
            reference.lateral_error_m, reference.heading_error_rad, speed_mps_,
            reference.curvature, control_period_s_,
            previous_steering_rad_);
        if (!lateral.success) {
            publishStop("STOP_MPC_FAILURE:" + lateral.reason);
            return;
        }

        publishCommand(lateral.steering_rad, target_speed_mps_,
                       target_acceleration_mps2_, "ACTIVE",
                       true, lateral.solve_time_ms);
    }

    std::string ego_topic_;
    std::string path_topic_;
    std::string candidate_topic_;
    std::string command_topic_;
    std::string status_topic_;
    bool enable_output_{false};
    bool calibration_verified_{false};
    bool output_enabled_{false};
    double ego_timeout_s_{0.25};
    double path_timeout_s_{0.30};
    double control_period_s_{0.05};
    double capture_pose_tolerance_s_{0.10};
    double respawn_jump_m_{5.0};
    double maximum_height_difference_m_{2.0};
    double target_speed_mps_{8.0};
    double target_acceleration_mps2_{0.0};
    ReferenceConfig reference_config_;
    AutowareMpcConfig autoware_mpc_config_;
    std::unique_ptr<ReferenceBuilder> reference_builder_;
    std::unique_ptr<AutowareMpc> lateral_mpc_;
    rclcpp::Subscription<interfaces::msg::EgoStatus>::SharedPtr ego_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
    rclcpp::Publisher<interfaces::msg::ControlCommand>::SharedPtr candidate_publisher_;
    rclcpp::Publisher<interfaces::msg::ControlCommand>::SharedPtr command_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::deque<TimedPose> ego_history_;
    PathSnapshot path_;
    Pose2 ego_pose_;
    double ego_z_m_{0.0};
    double path_capture_z_m_{0.0};
    double reset_cutoff_stamp_seconds_{0.0};
    double last_path_message_stamp_seconds_{0.0};
    double ego_stamp_seconds_{0.0};
    double path_stamp_seconds_{0.0};
    double ego_received_steady_seconds_{0.0};
    double path_received_steady_seconds_{0.0};
    double speed_mps_{0.0};
    double previous_steering_rad_{0.0};
    bool have_ego_{false};
    bool have_path_{false};
    bool require_new_path_{false};
    bool reset_detected_{false};
};

}  // namespace
}  // namespace control

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<control::MpcControlNode>());
    } catch (const std::exception &error) {
        RCLCPP_FATAL(rclcpp::get_logger("mpc_control"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
