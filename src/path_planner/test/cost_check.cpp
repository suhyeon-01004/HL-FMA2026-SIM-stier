#define PATH_PLANNER_NO_MAIN
#include "../src/path_planner_node.cpp"

#include <cassert>

namespace {

path_planner::PlannerConfig config() {
    return {
        10., 50., .5, .02, 70. * path_planner::kPi / 180.,
        2., 10. * path_planner::kPi / 180., 1.,
        3.808, 1.040, .943, .943};
}

interfaces::msg::EgoStatus ego(int second, double x, double y, double yaw = 0.) {
    interfaces::msg::EgoStatus result;
    result.header.stamp.sec = second;
    result.header.frame_id = "map";
    result.x = x;
    result.y = y;
    result.heading = yaw;
    result.speed = 2.;
    return result;
}

}  // namespace

int main() {
    using namespace path_planner;
    constexpr double tolerance = 1e-6;

    // EgoStatus alone advances the planner snapshot; a synchronized dynamic grid
    // is no longer required for geometric path publication.
    PlanningRegistry registry;
    const auto e0 = ego(10, 0., 0.);
    assert(!registry.onEgo(e0));
    assert(registry.hasEgo());
    assert(stamp(registry.snapshot().ego) == stamp(e0));
    registry.updateRoute(7, false, {7, 8}, {7, 8});
    const auto e1 = ego(11, .1, 0.);
    assert(!registry.onEgo(e1));
    assert(registry.snapshot().global_path.size() == 2);
    const auto respawn = ego(12, 100., 0.);
    assert(registry.onEgo(respawn));
    assert(registry.snapshot().global_path.empty());
    assert(stamp(registry.snapshot().ego) == stamp(respawn));

    const auto rules = lanelet::traffic_rules::TrafficRulesFactory::create(
        lanelet::Locations::Germany, lanelet::Participants::Vehicle);

    // A 10 cm lanelet remains part of one continuous RDDF and cannot collapse the
    // 50 m local-path horizon.
    lanelet::LaneletMap tiny_map;
    std::vector<lanelet::Point3d> left_edge;
    std::vector<lanelet::Point3d> right_edge;
    const std::vector<double> boundaries{0., 10., 10.1, 80.};
    lanelet::Id next_id = 1000;
    for (const double x : boundaries) {
        left_edge.emplace_back(next_id++, x, 1.8, .1 * x);
        right_edge.emplace_back(next_id++, x, -1.8, .1 * x);
    }
    std::vector<lanelet::Id> tiny_ids;
    for (std::size_t index = 1; index < boundaries.size(); ++index) {
        lanelet::LineString3d left(next_id++,
            {left_edge[index - 1], left_edge[index]});
        lanelet::LineString3d right(next_id++,
            {right_edge[index - 1], right_edge[index]});
        lanelet::Lanelet lane(next_id++, left, right);
        lane.attributes()["subtype"] = "road";
        lane.attributes()["location"] = "urban";
        lane.attributes()["one_way"] = "yes";
        tiny_ids.push_back(lane.id());
        tiny_map.add(lane);
    }
    const auto tiny_graph = lanelet::routing::RoutingGraph::build(tiny_map, *rules);
    PlanningSnapshot tiny_input;
    tiny_input.ego = ego(10, 8., 0.);
    tiny_input.ego.z = .8;
    tiny_input.current_lane = tiny_ids.front();
    tiny_input.global_path = tiny_ids;
    tiny_input.goal_lanes = {tiny_ids.front(), tiny_ids[1]};
    const auto planner_config = config();
    RddfBuilder tiny_builder(tiny_map, *tiny_graph, planner_config);
    const auto tiny_rddf = tiny_builder.build(tiny_input);
    assert(tiny_rddf.lane_ids == tiny_ids);
    assert(tiny_rddf.length() > 79.9);
    const auto tiny_slice = slice(tiny_rddf, tiny_input.ego, planner_config);
    assert(tiny_slice);
    assert(tiny_slice->end_s - tiny_slice->start_s > 49.9);
    assert(tiny_slice->samples.size() > 90);

    // When a lateral routing edge is gated open, the selected RDDF is the target
    // lane's existing centerline. There is no artificial cross-lane connector.
    lanelet::LaneletMap lateral_map;
    lanelet::LineString3d middle(2000, {
        lanelet::Point3d(2001, 0., 1.8, 0.),
        lanelet::Point3d(2002, 80., 1.8, 0.)});
    middle.attributes()["type"] = "line_thin";
    middle.attributes()["subtype"] = "dashed";
    lanelet::LineString3d outer_right(2003, {
        lanelet::Point3d(2004, 0., -1.8, 0.),
        lanelet::Point3d(2005, 80., -1.8, 0.)});
    lanelet::LineString3d outer_left(2006, {
        lanelet::Point3d(2007, 0., 5.4, 0.),
        lanelet::Point3d(2008, 80., 5.4, 0.)});
    lanelet::Lanelet right_lane(2009, middle, outer_right);
    lanelet::Lanelet left_lane(2010, outer_left, middle);
    for (auto* lane : {&right_lane, &left_lane}) {
        lane->attributes()["subtype"] = "road";
        lane->attributes()["location"] = "urban";
        lane->attributes()["one_way"] = "yes";
        lateral_map.add(*lane);
    }
    const auto lateral_graph =
        lanelet::routing::RoutingGraph::build(lateral_map, *rules);
    assert(lateral_graph->left(right_lane));
    PlanningSnapshot lateral_input;
    lateral_input.ego = ego(10, 8., 0.);
    lateral_input.current_lane = right_lane.id();
    lateral_input.global_path = {right_lane.id(), left_lane.id()};
    RddfBuilder lateral_builder(lateral_map, *lateral_graph, planner_config);

    lateral_input.goal_lanes = {right_lane.id()};
    auto active = lateral_builder.build(lateral_input);
    assert(!active.lane_change);
    assert(active.lane_ids == std::vector<lanelet::Id>{right_lane.id()});
    assert(std::abs(active.points.front().y()) < tolerance);

    lateral_input.goal_lanes = {left_lane.id()};
    active = lateral_builder.build(lateral_input);
    assert(active.lane_change);
    assert(active.lane_ids == std::vector<lanelet::Id>{left_lane.id()});
    assert(std::abs(active.points.front().y() - 3.6) < tolerance);
    const auto lane_change_slice = slice(active, lateral_input.ego, planner_config);
    assert(lane_change_slice);
    assert(std::abs(lane_change_slice->samples.front().point.y() - 3.6) < tolerance);
    assert(std::abs(lane_change_slice->samples.front().yaw) < tolerance);
    const auto local = makePath(*lane_change_slice, lateral_input.ego);
    assert(local.poses.size() > 2);
    assert(std::abs(local.poses.front().pose.position.y - 3.6) < tolerance);

    // Path yaw is derived from the sampled geometry and transformed into base_link.
    Rddf diagonal;
    diagonal.points = {{0., 0.}, {5., 5.}, {10., 10.}};
    diagonal.heights = {0., 0., 0.};
    diagonal.station = {0., std::sqrt(50.), 2. * std::sqrt(50.)};
    const auto diagonal_slice = slice(diagonal, ego(10, 1., 1.), planner_config);
    assert(diagonal_slice);
    assert(std::abs(diagonal_slice->samples.front().yaw - kPi / 4.) < tolerance);

    EgoStatus rotated = ego(10, 10., 20., kPi / 2.);
    const auto [base_x, base_y] = toBaseLink(rotated, 10., 22.);
    assert(std::abs(base_x - 2.) < tolerance);
    assert(std::abs(base_y) < tolerance);

    // A valid one-point origin Path is the controller's explicit stop contract.
    const auto stop = stopPath(rotated);
    assert(stop.header.frame_id == "base_link");
    assert(stop.poses.size() == 1);
    assert(stop.poses.front().pose.position.x == 0.);
    assert(stop.poses.front().pose.position.y == 0.);
    assert(stop.poses.front().pose.orientation.w == 1.);
}
