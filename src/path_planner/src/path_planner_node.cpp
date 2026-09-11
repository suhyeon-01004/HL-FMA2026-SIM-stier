#include "hdmap/hdmap.hpp"
#include "interfaces/msg/ego_status.hpp"
#include "interfaces/msg/search_tree.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>

#include <boost/geometry.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace path_planner {

using EgoStatus = interfaces::msg::EgoStatus;

static constexpr double kPi = 3.14159265358979323846;

static double wrap(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

static std::int64_t stamp(const EgoStatus& ego) {
    return rclcpp::Time(ego.header.stamp).nanoseconds();
}

struct PlanningSnapshot {
    EgoStatus ego;
    lanelet::Id current_lane{};
    bool intersection{};
    std::vector<lanelet::Id> global_path;
    std::vector<lanelet::Id> goal_lanes;
    std::vector<lanelet::Id> route_history;
    std::optional<lanelet::BasicPoint2d> terminal_goal;
};

class PlanningRegistry {
public:
    // The planner deliberately consumes Ego directly. DynamicStatus is no longer a
    // prerequisite for producing the geometric RDDF slice.
    bool onEgo(const EgoStatus& message) {
        if (!std::isfinite(message.x) || !std::isfinite(message.y) ||
            !std::isfinite(message.z) || !std::isfinite(message.heading) ||
            !std::isfinite(message.speed) || message.speed < 0.) {
            return false;
        }
        if (has_ego_ && stamp(message) <= stamp(latest_ego_)) return false;

        bool reset = false;
        if (has_ego_) {
            const double dt = (stamp(message) - stamp(latest_ego_)) * 1e-9;
            const double distance = std::hypot(
                message.x - latest_ego_.x, message.y - latest_ego_.y);
            const double heading = std::abs(wrap(message.heading - latest_ego_.heading));
            reset = dt > 1. || distance > 2. + 1.5 * latest_ego_.speed * dt ||
                std::abs(message.z - latest_ego_.z) > 1.5 + .3 * latest_ego_.speed * dt ||
                (heading > .8 && dt < .2);
        }

        latest_ego_ = message;
        has_ego_ = true;
        if (reset) {
            PlanningSnapshot cleared;
            snapshot_ = std::move(cleared);
        }
        snapshot_.ego = message;
        return reset;
    }

    bool hasEgo() const { return has_ego_; }
    EgoStatus latestEgo() const { return latest_ego_; }
    PlanningSnapshot snapshot() const { return snapshot_; }

    void updateRoute(lanelet::Id current, bool intersection,
        std::vector<lanelet::Id> route, std::vector<lanelet::Id> goals,
        std::vector<lanelet::Id> history = {},
        std::optional<lanelet::BasicPoint2d> terminal = {}) {
        snapshot_.current_lane = current;
        snapshot_.intersection = intersection;
        snapshot_.global_path = std::move(route);
        snapshot_.goal_lanes = std::move(goals);
        snapshot_.route_history = std::move(history);
        snapshot_.terminal_goal = terminal;
    }

private:
    PlanningSnapshot snapshot_;
    EgoStatus latest_ego_;
    bool has_ego_{};
};

struct PlannerConfig {
    double route_update_hz{};
    double rddf_lookahead_m{};
    double rddf_sample_distance_m{};
    double duplicate_point_epsilon_m{};
    double projection_heading_limit_rad{};
    double checkpoint_radius_m{};
    double heading_tolerance_rad{};
    double alignment_duration_s{};
    double rear_axle_to_front_m{};
    double rear_axle_to_rear_m{};
    double left_extent_m{};
    double right_extent_m{};
};

static lanelet::BasicPolygon2d footprint(double x, double y, double yaw,
    const PlannerConfig& config) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    lanelet::BasicPolygon2d polygon;
    for (const auto& corner : std::vector<std::pair<double, double>>{
             {config.rear_axle_to_front_m, config.left_extent_m},
             {config.rear_axle_to_front_m, -config.right_extent_m},
             {-config.rear_axle_to_rear_m, -config.right_extent_m},
             {-config.rear_axle_to_rear_m, config.left_extent_m}}) {
        polygon.emplace_back(x + c * corner.first - s * corner.second,
            y + s * corner.first + c * corner.second);
    }
    boost::geometry::correct(polygon);
    return polygon;
}

class IntersectionMonitor {
public:
    IntersectionMonitor(const lanelet::LaneletMap& map, const PlannerConfig& config)
        : map_(map), config_(config) {}

    std::pair<lanelet::ConstLanelet, bool> inspect(const EgoStatus& ego,
        const std::vector<lanelet::Id>& route = {}) const {
        const auto ego_polygon = footprint(ego.x, ego.y, ego.heading, config_);
        const auto box = lanelet::geometry::boundingBox2d(ego_polygon);
        double best_score = -std::numeric_limits<double>::infinity();
        lanelet::ConstLanelet current;

        for (const auto& lane : map_.laneletLayer.search(box)) {
            double nearest = std::numeric_limits<double>::infinity();
            double lane_yaw = 0.;
            double lane_z = 0.;
            const auto center = lane.centerline3d();
            for (std::size_t index = 1; index < center.size(); ++index) {
                const auto a = center[index - 1].basicPoint();
                const auto b = center[index].basicPoint();
                const lanelet::BasicPoint2d delta{b.x() - a.x(), b.y() - a.y()};
                if (delta.squaredNorm() < 1e-12) continue;
                const lanelet::BasicPoint2d error{ego.x - a.x(), ego.y - a.y()};
                const double ratio = std::clamp(
                    error.dot(delta) / delta.squaredNorm(), 0., 1.);
                const double distance = (error - ratio * delta).norm();
                if (distance < nearest) {
                    nearest = distance;
                    lane_yaw = std::atan2(delta.y(), delta.x());
                    lane_z = a.z() + ratio * (b.z() - a.z());
                }
            }
            const double angle = std::abs(wrap(ego.heading - lane_yaw));
            if (std::abs(ego.z - lane_z) > 1.5 || angle > 1.2) continue;

            auto lane_polygon = lane.polygon2d().basicPolygon();
            boost::geometry::correct(lane_polygon);
            std::vector<lanelet::BasicPolygon2d> intersections;
            boost::geometry::intersection(lane_polygon, ego_polygon, intersections);
            double overlap = 0.;
            for (const auto& part : intersections) {
                overlap += std::abs(boost::geometry::area(part));
            }
            if (overlap < 1e-6) continue;
            const bool on_route =
                std::find(route.begin(), route.end(), lane.id()) != route.end();
            const double score = overlap - 3. * angle - nearest + (on_route ? 2. : 0.);
            if (score > best_score) {
                best_score = score;
                current = lane;
            }
        }
        const bool intersection = current.id() != 0 &&
            current.attributeOr<std::string>("intersection", "") == "yes";
        return {current, intersection};
    }

private:
    const lanelet::LaneletMap& map_;
    const PlannerConfig& config_;
};

struct Checkpoint {
    double x{};
    double y{};
    lanelet::ConstLanelet lane;
};

class RouteUpdater {
public:
    using Publisher = rclcpp::Publisher<std_msgs::msg::Int64MultiArray>;

    RouteUpdater(const lanelet::LaneletMap& map,
        const lanelet::routing::RoutingGraph& graph, const PlannerConfig& config,
        const std::string& checkpoint_file, Publisher::SharedPtr publisher)
        : graph_(graph), config_(config), monitor_(map, config),
          publisher_(std::move(publisher)) {
        std::ifstream input(checkpoint_file);
        if (!input) {
            throw std::runtime_error("Unable to open checkpoint file: " + checkpoint_file);
        }
        std::string line;
        std::getline(input, line);
        std::size_t line_number = 1;
        while (std::getline(input, line)) {
            ++line_number;
            if (line.empty()) continue;
            std::istringstream row(line);
            std::string sequence;
            std::string x;
            std::string y;
            if (!std::getline(row, sequence, ',') || !std::getline(row, x, ',') ||
                !std::getline(row, y, ',')) {
                throw std::runtime_error("Malformed checkpoint row " +
                    std::to_string(line_number));
            }
            const double px = std::stod(x);
            const double py = std::stod(y);
            const auto nearest = lanelet::geometry::findNearest(
                map.laneletLayer, {px, py}, 1);
            if (nearest.empty()) {
                throw std::runtime_error("No lanelet near checkpoint row " +
                    std::to_string(line_number));
            }
            checkpoints_.push_back({px, py, nearest.front().second});
        }
        if (checkpoints_.empty()) {
            throw std::runtime_error("Checkpoint file contains no checkpoints");
        }
    }

    void setRegistry(PlanningRegistry& registry) { registry_ = &registry; }

    void reset() {
        checkpoint_index_ = 0;
        initialized_ = false;
        allow_lane_change_ = false;
        alignment_time_ = 0.;
        last_tick_time_ = -1.;
        last_search_time_ = -1.;
    }

    void tick(const PlanningSnapshot& input) {
        if (!registry_) throw std::logic_error("RouteUpdater registry is not set");
        const auto [current, intersection] =
            monitor_.inspect(input.ego, input.global_path);
        const double now = rclcpp::Time(input.ego.header.stamp).seconds();
        tick_dt_ = last_tick_time_ < 0. ? 0. : std::max(0., now - last_tick_time_);
        last_tick_time_ = now;

        auto ids = input.global_path;
        auto history = input.route_history;
        bool checkpoint_changed = false;
        while (checkpoint_index_ + 1 < checkpoints_.size() &&
            std::hypot(input.ego.x - checkpoints_[checkpoint_index_].x,
                input.ego.y - checkpoints_[checkpoint_index_].y) <=
                config_.checkpoint_radius_m) {
            ++checkpoint_index_;
            checkpoint_changed = true;
        }

        if (current.id() == 0) {
            registry_->updateRoute(0, false, {}, {});
            publish({});
            return;
        }

        const auto found = std::find(ids.begin(), ids.end(), current.id());
        const bool disconnected = found == ids.end();
        if (!disconnected) {
            history.insert(history.end(), ids.begin(), found);
            ids.erase(ids.begin(), found);
        }
        if (history.size() > 64) {
            history.erase(history.begin(), history.end() - 64);
        }

        const bool search_due = last_search_time_ < 0. ||
            now - last_search_time_ >= 1. / config_.route_update_hz;
        if (disconnected || checkpoint_changed || (search_due && !intersection)) {
            lanelet::ConstLanelets via;
            for (std::size_t index = checkpoint_index_;
                 index + 1 < checkpoints_.size(); ++index) {
                via.push_back(checkpoints_[index].lane);
            }
            const auto path = graph_.shortestPathVia(
                current, via, checkpoints_.back().lane);
            ids.clear();
            if (path) {
                for (const auto& lane : *path) ids.push_back(lane.id());
            }
            if (disconnected) history.clear();
            last_search_time_ = now;
        }

        const auto goals = ids.size() > 1
            ? updateGoals(input, current, intersection, ids)
            : ids;
        const auto& terminal = checkpoints_.back();
        registry_->updateRoute(current.id(), intersection, ids, goals, history,
            lanelet::BasicPoint2d{terminal.x, terminal.y});
        publish(ids);
    }

private:
    void publish(const std::vector<lanelet::Id>& ids) const {
        if (!publisher_) return;
        std_msgs::msg::Int64MultiArray message;
        message.data = ids;
        publisher_->publish(message);
    }

    std::vector<lanelet::Id> updateGoals(const PlanningSnapshot& input,
        const lanelet::ConstLanelet& current, bool intersection,
        const std::vector<lanelet::Id>& route) {
        if (!initialized_) {
            previous_current_ = route[0];
            previous_next_ = route[1];
            initialized_ = true;
        }
        const auto previous_position = std::find(
            input.global_path.begin(), input.global_path.end(), previous_current_);
        const auto new_position = std::find(
            input.global_path.begin(), input.global_path.end(), route[0]);
        const bool advanced = previous_position != input.global_path.end() &&
            new_position != input.global_path.end() && new_position > previous_position;
        const bool route_changed = previous_current_ != route[0] && !advanced;
        const bool next_changed =
            previous_current_ == route[0] && previous_next_ != route[1];

        const auto centerline = current.centerline2d();
        double nearest = std::numeric_limits<double>::infinity();
        double lane_heading = 0.;
        for (std::size_t index = 1; index < centerline.size(); ++index) {
            const auto a = centerline[index - 1].basicPoint();
            const auto b = centerline[index].basicPoint();
            const double distance = boost::geometry::distance(
                lanelet::BasicPoint2d(input.ego.x, input.ego.y),
                lanelet::BasicLineString2d{a, b});
            if (distance < nearest) {
                nearest = distance;
                lane_heading = std::atan2(b.y() - a.y(), b.x() - a.x());
            }
        }
        const double heading_error = wrap(input.ego.heading - lane_heading);
        if (intersection || std::abs(heading_error) > config_.heading_tolerance_rad ||
            route_changed || next_changed) {
            allow_lane_change_ = false;
            alignment_time_ = 0.;
        } else if (!allow_lane_change_ && !advanced) {
            alignment_time_ += tick_dt_;
            if (alignment_time_ > config_.alignment_duration_s) {
                allow_lane_change_ = true;
            }
        }
        previous_current_ = route[0];
        previous_next_ = route[1];

        if (allow_lane_change_) return {route[1]};
        const auto following = graph_.following(current, false);
        const auto selected = std::find_if(following.begin(), following.end(),
            [&](const auto& lane) { return lane.id() == route[1]; });
        if (selected == following.end()) return {route[0]};
        return {route[0], selected->id()};
    }

    const lanelet::routing::RoutingGraph& graph_;
    const PlannerConfig& config_;
    IntersectionMonitor monitor_;
    PlanningRegistry* registry_{};
    std::vector<Checkpoint> checkpoints_;
    std::size_t checkpoint_index_{};
    lanelet::Id previous_current_{};
    lanelet::Id previous_next_{};
    bool allow_lane_change_{};
    bool initialized_{};
    double alignment_time_{};
    double last_tick_time_{-1.};
    double last_search_time_{-1.};
    double tick_dt_{};
    Publisher::SharedPtr publisher_;
};

struct Rddf {
    lanelet::BasicPoints2d points;
    std::vector<double> heights;
    std::vector<double> station;
    std::vector<lanelet::Id> lane_ids;
    std::optional<double> terminal_s;
    bool lane_change{};

    double length() const { return station.empty() ? 0. : station.back(); }
};

struct RddfSample {
    lanelet::BasicPoint2d point;
    double z{};
    double yaw{};
};

struct Projection {
    double s{};
    double d{};
    double yaw{};
    double distance{};
};

static bool appendCenterline(Rddf& rddf, const lanelet::ConstLanelet& lane,
    double duplicate_epsilon_m) {
    const auto centerline = lane.centerline3d();
    if (centerline.size() < 2) return false;
    rddf.lane_ids.push_back(lane.id());
    for (const auto& point : centerline) {
        const lanelet::BasicPoint2d xy{point.x(), point.y()};
        if (!rddf.points.empty() &&
            (xy - rddf.points.back()).norm() < duplicate_epsilon_m) {
            continue;
        }
        rddf.station.push_back(rddf.points.empty() ? 0. :
            rddf.station.back() + (xy - rddf.points.back()).norm());
        rddf.points.push_back(xy);
        rddf.heights.push_back(point.z());
    }
    return rddf.points.size() >= 2;
}

static RddfSample sample(const Rddf& rddf, double station) {
    station = std::clamp(station, 0., rddf.length());
    const auto upper = std::upper_bound(
        rddf.station.begin(), rddf.station.end(), station);
    const auto raw_index = static_cast<std::size_t>(
        std::distance(rddf.station.begin(), upper));
    const auto index = std::clamp<std::size_t>(
        raw_index, 1, rddf.points.size() - 1);
    const double span = rddf.station[index] - rddf.station[index - 1];
    const double ratio = span > 0.
        ? (station - rddf.station[index - 1]) / span
        : 0.;
    const auto delta = rddf.points[index] - rddf.points[index - 1];
    return {
        rddf.points[index - 1] + ratio * delta,
        rddf.heights[index - 1] +
            ratio * (rddf.heights[index] - rddf.heights[index - 1]),
        std::atan2(delta.y(), delta.x())};
}

static Projection project(const Rddf& rddf, const lanelet::BasicPoint2d& point,
    std::optional<double> heading = {}) {
    double best_score = std::numeric_limits<double>::infinity();
    Projection best;
    for (std::size_t index = 1; index < rddf.points.size(); ++index) {
        const auto& a = rddf.points[index - 1];
        const auto& b = rddf.points[index];
        const auto delta = b - a;
        if (delta.squaredNorm() < 1e-12) continue;
        const double ratio = std::clamp(
            (point - a).dot(delta) / delta.squaredNorm(), 0., 1.);
        const auto error = point - a - ratio * delta;
        const double yaw = std::atan2(delta.y(), delta.x());
        const double angle = heading ? std::abs(wrap(*heading - yaw)) : 0.;
        const double distance = error.norm();
        const double score = distance + .5 * angle;
        if (score < best_score) {
            best_score = score;
            best.s = rddf.station[index - 1] +
                ratio * (rddf.station[index] - rddf.station[index - 1]);
            best.d = -std::sin(yaw) * error.x() + std::cos(yaw) * error.y();
            best.yaw = yaw;
            best.distance = distance;
        }
    }
    return best;
}

static bool follows(const lanelet::routing::RoutingGraph& graph,
    const lanelet::ConstLanelet& from, lanelet::Id to) {
    const auto following = graph.following(from, false);
    return std::any_of(following.begin(), following.end(),
        [&](const auto& lane) { return lane.id() == to; });
}

class RddfBuilder {
public:
    RddfBuilder(const lanelet::LaneletMap& map,
        const lanelet::routing::RoutingGraph& graph, const PlannerConfig& config)
        : map_(map), graph_(graph), config_(config) {}

    Rddf build(const PlanningSnapshot& input) const {
        Rddf result;
        if (input.current_lane == 0 || input.global_path.empty() ||
            input.global_path.front() != input.current_lane) {
            return result;
        }

        std::size_t start = 0;
        if (input.global_path.size() > 1 && input.goal_lanes.size() == 1 &&
            input.goal_lanes.front() == input.global_path[1]) {
            const auto current = map_.laneletLayer.get(input.current_lane);
            const auto left = graph_.left(current);
            const auto right = graph_.right(current);
            const lanelet::Id target = input.global_path[1];
            if ((left && left->id() == target) || (right && right->id() == target)) {
                start = 1;
                result.lane_change = true;
            }
        }

        lanelet::ConstLanelet previous;
        for (std::size_t index = start; index < input.global_path.size(); ++index) {
            const auto lane = map_.laneletLayer.get(input.global_path[index]);
            if (index > start && !follows(graph_, previous, lane.id())) break;
            if (!appendCenterline(result, lane,
                    config_.duplicate_point_epsilon_m)) {
                return Rddf{};
            }
            previous = lane;
        }

        if (result.points.size() < 2) return Rddf{};
        if (input.terminal_goal && !result.lane_ids.empty() &&
            result.lane_ids.back() == input.global_path.back()) {
            result.terminal_s = project(result, *input.terminal_goal).s;
        }
        return result;
    }

private:
    const lanelet::LaneletMap& map_;
    const lanelet::routing::RoutingGraph& graph_;
    const PlannerConfig& config_;
};

struct RddfSlice {
    std::vector<RddfSample> samples;
    double start_s{};
    double end_s{};
};

static std::optional<RddfSlice> slice(const Rddf& rddf, const EgoStatus& ego,
    const PlannerConfig& config) {
    if (rddf.points.size() < 2) return std::nullopt;
    const auto projection = project(
        rddf, {ego.x, ego.y}, ego.heading);
    if (std::abs(wrap(ego.heading - projection.yaw)) >
        config.projection_heading_limit_rad) {
        return std::nullopt;
    }
    const double end = std::min({
        projection.s + config.rddf_lookahead_m,
        rddf.length(),
        rddf.terminal_s.value_or(std::numeric_limits<double>::infinity())});
    if (end - projection.s < config.duplicate_point_epsilon_m) {
        return std::nullopt;
    }

    RddfSlice result;
    result.start_s = projection.s;
    result.end_s = end;
    for (double station = projection.s; station < end;
         station += config.rddf_sample_distance_m) {
        result.samples.push_back(sample(rddf, station));
    }
    result.samples.push_back(sample(rddf, end));

    // Recalculate yaw from neighboring sampled points so every pose orientation
    // describes the exact polyline that is sent to the controller.
    for (std::size_t index = 0; index < result.samples.size(); ++index) {
        const std::size_t before = index == 0 ? 0 : index - 1;
        const std::size_t after = std::min(index + 1, result.samples.size() - 1);
        const auto delta = result.samples[after].point -
            result.samples[before].point;
        if (delta.squaredNorm() > 1e-12) {
            result.samples[index].yaw = std::atan2(delta.y(), delta.x());
        }
    }
    return result;
}

static std::pair<double, double> toBaseLink(
    const EgoStatus& ego, double x, double y) {
    const double dx = x - ego.x;
    const double dy = y - ego.y;
    const double c = std::cos(ego.heading);
    const double s = std::sin(ego.heading);
    return {c * dx + s * dy, -s * dx + c * dy};
}

static nav_msgs::msg::Path stopPath(const EgoStatus& ego) {
    nav_msgs::msg::Path path;
    path.header = ego.header;
    path.header.frame_id = "base_link";
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.orientation.w = 1.;
    path.poses.push_back(std::move(pose));
    return path;
}

static nav_msgs::msg::Path makePath(
    const RddfSlice& selected, const EgoStatus& ego) {
    nav_msgs::msg::Path path;
    path.header = ego.header;
    path.header.frame_id = "base_link";
    for (const auto& sample_value : selected.samples) {
        const auto [x, y] = toBaseLink(
            ego, sample_value.point.x(), sample_value.point.y());
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = x;
        pose.pose.position.y = y;
        pose.pose.position.z = sample_value.z - ego.z;
        const double yaw = wrap(sample_value.yaw - ego.heading);
        pose.pose.orientation.z = std::sin(yaw / 2.);
        pose.pose.orientation.w = std::cos(yaw / 2.);
        path.poses.push_back(std::move(pose));
    }
    return path;
}

static interfaces::msg::SearchTree makeSearchTree(
    const RddfSlice& selected, const EgoStatus& ego) {
    interfaces::msg::SearchTree tree;
    tree.header = ego.header;
    tree.header.frame_id = "base_link";
    tree.final_node_index = -1;
    std::int32_t parent = -1;
    for (const auto& sample_value : selected.samples) {
        const auto [x, y] = toBaseLink(
            ego, sample_value.point.x(), sample_value.point.y());
        tree.x.push_back(static_cast<float>(x));
        tree.y.push_back(static_cast<float>(y));
        tree.yaw.push_back(static_cast<float>(wrap(sample_value.yaw - ego.heading)));
        tree.parent_index.push_back(parent);
        parent = static_cast<std::int32_t>(tree.x.size() - 1);
    }
    tree.final_node_index = parent;
    return tree;
}

class RddfPublisher {
public:
    using PathPublisher = rclcpp::Publisher<nav_msgs::msg::Path>;
    using TreePublisher = rclcpp::Publisher<interfaces::msg::SearchTree>;

    RddfPublisher(const lanelet::LaneletMap& map,
        const lanelet::routing::RoutingGraph& graph, const PlannerConfig& config,
        PathPublisher::SharedPtr path_publisher,
        TreePublisher::SharedPtr tree_publisher)
        : config_(config), builder_(map, graph, config),
          path_publisher_(std::move(path_publisher)),
          tree_publisher_(std::move(tree_publisher)) {}

    void invalidate(const EgoStatus& ego, const std::string& reason) {
        if (path_publisher_) path_publisher_->publish(stopPath(ego));
        if (tree_publisher_) {
            interfaces::msg::SearchTree tree;
            tree.header = ego.header;
            tree.header.frame_id = "base_link";
            tree.final_node_index = -1;
            tree_publisher_->publish(tree);
        }
        if (reason != last_failure_) {
            RCLCPP_WARN(rclcpp::get_logger("path_planner"),
                "RDDF local path unavailable: %s", reason.c_str());
            last_failure_ = reason;
        }
    }

    void tick(const PlanningSnapshot& input) {
        const auto rddf = builder_.build(input);
        if (rddf.points.size() < 2) {
            invalidate(input.ego, "missing route or continuous centerline");
            return;
        }
        const auto selected = slice(rddf, input.ego, config_);
        if (!selected || selected->samples.size() < 2) {
            invalidate(input.ego, "RDDF projection failed or route ended");
            return;
        }
        if (path_publisher_) path_publisher_->publish(makePath(*selected, input.ego));
        if (tree_publisher_) {
            tree_publisher_->publish(makeSearchTree(*selected, input.ego));
        }
        const auto active_lane = rddf.lane_ids.front();
        if (!last_lane_ || *last_lane_ != active_lane ||
            last_lane_change_ != rddf.lane_change) {
            RCLCPP_INFO(rclcpp::get_logger("path_planner"),
                "RDDF active lanelet=%lld mode=%s points=%zu",
                static_cast<long long>(active_lane),
                rddf.lane_change ? "lane-change target" : "route centerline",
                selected->samples.size());
            last_lane_ = active_lane;
            last_lane_change_ = rddf.lane_change;
        }
        last_failure_.clear();
    }

private:
    const PlannerConfig& config_;
    RddfBuilder builder_;
    PathPublisher::SharedPtr path_publisher_;
    TreePublisher::SharedPtr tree_publisher_;
    std::optional<lanelet::Id> last_lane_;
    bool last_lane_change_{};
    std::string last_failure_;
};

class PathPlannerNode : public rclcpp::Node {
public:
    PathPlannerNode() : Node("path_planner") {
        const double planner_hz =
            declare_parameter<double>("rddf_publish_hz", 20.);
        config_ = {
            declare_parameter<double>("route_update_hz", 10.),
            declare_parameter<double>("rddf_lookahead_m", 50.),
            declare_parameter<double>("rddf_sample_distance_m", .5),
            declare_parameter<double>("duplicate_point_epsilon_m", .02),
            declare_parameter<double>("projection_heading_limit_deg", 70.) * kPi / 180.,
            declare_parameter<double>("checkpoint_radius_m", 2.),
            declare_parameter<double>("heading_tolerance_deg", 10.) * kPi / 180.,
            declare_parameter<double>("alignment_duration_s", 1.),
            declare_parameter<double>("rear_axle_to_front_m", 3.808),
            declare_parameter<double>("rear_axle_to_rear_m", 1.040),
            declare_parameter<double>("left_extent_m", .943),
            declare_parameter<double>("right_extent_m", .943)};
        if (!std::isfinite(planner_hz) || planner_hz <= 0. ||
            !std::isfinite(config_.route_update_hz) || config_.route_update_hz <= 0. ||
            !std::isfinite(config_.rddf_lookahead_m) || config_.rddf_lookahead_m <= 0. ||
            !std::isfinite(config_.rddf_sample_distance_m) ||
                config_.rddf_sample_distance_m <= 0. ||
            !std::isfinite(config_.duplicate_point_epsilon_m) ||
                config_.duplicate_point_epsilon_m <= 0. ||
            !std::isfinite(config_.projection_heading_limit_rad) ||
                config_.projection_heading_limit_rad <= 0. ||
            !std::isfinite(config_.alignment_duration_s) ||
                config_.alignment_duration_s < 0.) {
            throw std::invalid_argument("RDDF planner parameters are invalid");
        }

        map_ = hdmap::hdmap_init(declare_parameter<std::string>("map_path", ""));
        rules_ = lanelet::traffic_rules::TrafficRulesFactory::create(
            lanelet::Locations::Germany, lanelet::Participants::Vehicle);
        graph_ = lanelet::routing::RoutingGraph::build(map_->laneletMap(), *rules_);

        const auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
            .best_effort().durability_volatile();
        global_publisher_ =
            create_publisher<std_msgs::msg::Int64MultiArray>("/global_path", qos);
        local_publisher_ = create_publisher<nav_msgs::msg::Path>("/local_path", qos);
        tree_publisher_ =
            create_publisher<interfaces::msg::SearchTree>("/search_tree", qos);
        route_updater_ = std::make_unique<RouteUpdater>(
            map_->laneletMap(), *graph_, config_,
            declare_parameter<std::string>("checkpoint_file", ""),
            global_publisher_);
        route_updater_->setRegistry(registry_);
        rddf_publisher_ = std::make_unique<RddfPublisher>(
            map_->laneletMap(), *graph_, config_, local_publisher_, tree_publisher_);

        ego_subscription_ = create_subscription<EgoStatus>(
            "/ego_status", qos, [this](const EgoStatus& message) {
                const bool reset = registry_.onEgo(message);
                if (reset) {
                    rddf_publisher_->invalidate(message, "pose discontinuity");
                    route_updater_->reset();
                    route_updater_->tick(registry_.snapshot());
                    last_planned_stamp_ = 0;
                }
            });

        planner_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(1. / planner_hz)), [this] {
                if (!registry_.hasEgo()) return;
                const auto input = registry_.snapshot();
                const double age = now().seconds() -
                    rclcpp::Time(input.ego.header.stamp).seconds();
                if (age < 0. || age > .5) {
                    rddf_publisher_->invalidate(
                        registry_.latestEgo(), "missing or stale EgoStatus");
                    return;
                }
                if (stamp(input.ego) <= last_planned_stamp_) return;
                route_updater_->tick(input);
                rddf_publisher_->tick(registry_.snapshot());
                last_planned_stamp_ = stamp(input.ego);
            });
    }

private:
    PlannerConfig config_{};
    PlanningRegistry registry_;
    std::unique_ptr<hdmap::HdMap> map_;
    lanelet::traffic_rules::TrafficRulesPtr rules_;
    lanelet::routing::RoutingGraphPtr graph_;
    std::unique_ptr<RouteUpdater> route_updater_;
    std::unique_ptr<RddfPublisher> rddf_publisher_;
    rclcpp::Subscription<EgoStatus>::SharedPtr ego_subscription_;
    rclcpp::Publisher<std_msgs::msg::Int64MultiArray>::SharedPtr global_publisher_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_publisher_;
    rclcpp::Publisher<interfaces::msg::SearchTree>::SharedPtr tree_publisher_;
    std::int64_t last_planned_stamp_{};
    rclcpp::TimerBase::SharedPtr planner_timer_;
};

}  // namespace path_planner

#ifndef PATH_PLANNER_NO_MAIN
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<path_planner::PathPlannerNode>());
    rclcpp::shutdown();
    return 0;
}
#endif
