#include "hdmap/hdmap.hpp"
#include "interfaces/msg/control_command.hpp"
#include "interfaces/msg/dynamic_status.hpp"
#include "interfaces/msg/ego_pose.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

double steadySeconds() {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

class SpeedFilter final : public rclcpp::Node {
public:
    SpeedFilter() : Node("speed_filter") {
        const auto path = declare_parameter<std::string>("map_path", "");
        map_ = hdmap::hdmap_init(path.empty() ? std::getenv("HDMAP_PATH") : path);
        input_timeout_s_ = declare_parameter("input_timeout_s", 0.25);
        input_topic_ = declare_parameter("input_topic", std::string("/ctrl_cmd"));
        output_topic_ = declare_parameter(
            "output_topic", std::string("/ctrl_cmd/filterd"));
        if (!std::isfinite(input_timeout_s_) || !(input_timeout_s_ > 0.0)) {
            throw std::invalid_argument("input_timeout_s must be finite and positive");
        }

        const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
        command_publisher_ =
            create_publisher<interfaces::msg::ControlCommand>(output_topic_, qos);
        cap_publisher_ = create_publisher<std_msgs::msg::Float32>("/speed_limit", qos);
        command_subscription_ = create_subscription<interfaces::msg::ControlCommand>(
            input_topic_, qos,
            [this](interfaces::msg::ControlCommand::ConstSharedPtr message) {
                filterCommand(*message);
            });
        ego_subscription_ = create_subscription<interfaces::msg::EgoPose>(
            "/ego_pose", qos,
            [this](const interfaces::msg::EgoPose &message) { receiveEgo(message); });
        dynamic_subscription_ = create_subscription<interfaces::msg::DynamicStatus>(
            "/dynamic_status", qos,
            [this](interfaces::msg::DynamicStatus::ConstSharedPtr message) {
                receiveDynamic(std::move(message));
            });
    }

private:
    void setCap(float cap) {
        cap_mps_ = cap;
        cap_received_steady_seconds_ = steadySeconds();
        have_cap_ = true;
        std_msgs::msg::Float32 message;
        message.data = cap;
        cap_publisher_->publish(message);
    }

    void receiveEgo(const interfaces::msg::EgoPose &message) {
        const auto stamp = rclcpp::Time(message.header.stamp).nanoseconds();
        if (stamp <= last_ego_stamp_) return;
        if (rclcpp::Time(message.header.stamp) > now()) {
            ego_history_.clear();
            setCap(0.F);
            return;
        }
        if (message.header.frame_id != "map" || stamp <= 0 ||
            !std::isfinite(message.x) || !std::isfinite(message.y) ||
            !std::isfinite(message.z) || !std::isfinite(message.heading)) {
            ego_history_.clear();
            last_ego_stamp_ = stamp;
            reset_cutoff_stamp_ = stamp;
            setCap(0.F);
            return;
        }
        if (!ego_history_.empty()) {
            const auto &previous = ego_history_.back();
            const double source_gap = (stamp - last_ego_stamp_) * 1e-9;
            const double receipt_gap = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - last_ego_received_).count();
            if (source_gap > input_timeout_s_ || receipt_gap > input_timeout_s_ ||
                std::hypot(message.x - previous.x, message.y - previous.y) > 5.0 ||
                std::abs(message.z - previous.z) > 2.0 ||
                std::abs(std::remainder(message.heading - previous.heading,
                                        2.0 * std::acos(-1.0))) >
                    std::acos(-1.0) / 4.0) {
                ego_history_.clear();
                reset_cutoff_stamp_ = stamp;
                setCap(0.F);
            }
        }
        last_ego_stamp_ = stamp;
        last_ego_received_ = std::chrono::steady_clock::now();
        ego_history_.push_back(message);
        while (ego_history_.size() > 100) ego_history_.pop_front();
        updateCap();
    }

    void receiveDynamic(interfaces::msg::DynamicStatus::ConstSharedPtr message) {
        const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
        if (stamp <= 0 || rclcpp::Time(message->header.stamp) > now()) {
            setCap(0.F);
            return;
        }
        if (dynamic_ && stamp <= rclcpp::Time(dynamic_->header.stamp).nanoseconds()) return;
        dynamic_ = std::move(message);
        dynamic_received_ = std::chrono::steady_clock::now();
        updateCap();
    }

    void updateCap() {
        if (!dynamic_) return;
        const auto stamp = rclcpp::Time(dynamic_->header.stamp).nanoseconds();
        if (stamp <= last_cap_source_stamp_ || stamp < reset_cutoff_stamp_) return;
        const double source_age = now().seconds() -
                                  rclcpp::Time(dynamic_->header.stamp).seconds();
        const double receipt_age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - dynamic_received_).count();
        if (dynamic_->header.frame_id != "map" || stamp <= 0 || source_age < 0.0 ||
            source_age > input_timeout_s_ || receipt_age > input_timeout_s_ ||
            dynamic_->speed_cap_mps.size() != map_->cells().size()) {
            last_cap_source_stamp_ = stamp;
            setCap(0.F);
            return;
        }

        const auto ego = std::find_if(
            ego_history_.rbegin(), ego_history_.rend(), [stamp](const auto &candidate) {
                return rclcpp::Time(candidate.header.stamp).nanoseconds() == stamp;
            });
        if (ego == ego_history_.rend()) return;
        last_cap_source_stamp_ = stamp;

        const double cosine = std::cos(ego->heading);
        const double sine = std::sin(ego->heading);
        lanelet::BasicPolygon2d footprint;
        for (const auto [x, y] : std::array<std::array<double, 2>, 4>{{
                 {3.808, .943}, {3.808, -.943}, {-1.040, -.943}, {-1.040, .943}}}) {
            footprint.emplace_back(ego->x + cosine * x - sine * y,
                                   ego->y + sine * x + cosine * y);
        }

        float cap = std::numeric_limits<float>::infinity();
        for (const auto cell : map_->cellTree().queryOverlaps(
                 footprint, ego->z, ego->z + 1.507)) {
            if (cell >= dynamic_->speed_cap_mps.size() ||
                !std::isfinite(dynamic_->speed_cap_mps[cell]) ||
                dynamic_->speed_cap_mps[cell] < 0.F) {
                setCap(0.F);
                return;
            }
            cap = std::min(cap, dynamic_->speed_cap_mps[cell]);
        }
        setCap(std::isfinite(cap) ? cap : 0.F);
    }

    void filterCommand(const interfaces::msg::ControlCommand &input) {
        const double stamp = rclcpp::Time(input.header.stamp).seconds();
        const double age = now().seconds() - stamp;
        if (input.header.frame_id != "base_link" || !(stamp > 0.0) || age < 0.0 ||
            age > input_timeout_s_ || !std::isfinite(input.steering) ||
            !std::isfinite(input.speed) || input.speed < 0.F ||
            !std::isfinite(input.target_accel)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Dropped invalid or stale raw control command");
            return;
        }

        const bool cap_is_fresh = have_cap_ &&
            steadySeconds() - cap_received_steady_seconds_ <= input_timeout_s_;
        const float applicable_cap = cap_is_fresh ? cap_mps_ : 0.F;
        interfaces::msg::ControlCommand output = input;
        output.speed = std::min(input.speed, applicable_cap);
        command_publisher_->publish(output);
        if (!cap_is_fresh) {
            std_msgs::msg::Float32 message;
            message.data = 0.F;
            cap_publisher_->publish(message);
        }
    }

    std::unique_ptr<hdmap::HdMap> map_;
    std::deque<interfaces::msg::EgoPose> ego_history_;
    interfaces::msg::DynamicStatus::ConstSharedPtr dynamic_;
    std::chrono::steady_clock::time_point dynamic_received_;
    std::chrono::steady_clock::time_point last_ego_received_;
    std::int64_t last_ego_stamp_{};
    std::int64_t last_cap_source_stamp_{};
    std::int64_t reset_cutoff_stamp_{};
    double input_timeout_s_{};
    double cap_received_steady_seconds_{};
    float cap_mps_{};
    bool have_cap_{false};
    std::string input_topic_;
    std::string output_topic_;
    rclcpp::Publisher<interfaces::msg::ControlCommand>::SharedPtr command_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cap_publisher_;
    rclcpp::Subscription<interfaces::msg::ControlCommand>::SharedPtr command_subscription_;
    rclcpp::Subscription<interfaces::msg::EgoPose>::SharedPtr ego_subscription_;
    rclcpp::Subscription<interfaces::msg::DynamicStatus>::SharedPtr dynamic_subscription_;
};

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<SpeedFilter>());
    } catch (const std::exception &error) {
        RCLCPP_FATAL(rclcpp::get_logger("speed_filter"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
