/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include <agv/internal_EasyTrafficLight.hpp>

#include <rmf_traffic/geometry/Circle.hpp>
#include <rmf_utils/catch.hpp>

//==============================================================================
SCENARIO("Planned heading of a traffic light robot at its checkpoints",
  "[easy_traffic_light]")
{
  using namespace rmf_traffic::agv;

  // Down, then right. Checkpoint 1 is on a straight line, 2 is the corner.
  const std::string map = "test_map";
  const std::vector<Eigen::Vector2d> path{
    {0.0, 0.0}, {0.0, -5.0}, {0.0, -10.0}, {10.0, -10.0}};
  const double down = -M_PI / 2.0;

  Graph graph;
  for (std::size_t i = 0; i < path.size(); ++i)
  {
    // As in follow_new_path: a checkpoint the robot may not wait at is a
    // passthrough point
    graph.add_waypoint(map, path[i]).set_passthrough_point(i == 1);
    if (i > 0)
      graph.add_lane(i-1, i);
  }

  const rmf_traffic::Profile profile{
    rmf_traffic::geometry::make_final_convex<rmf_traffic::geometry::Circle>(
      0.5)};
  const VehicleTraits traits({1.0, 0.5}, {1.0, 0.5}, profile);
  const Planner planner(
    Planner::Configuration(graph, traits), Planner::Options(nullptr));

  const auto now = std::chrono::steady_clock::now();
  const auto plan = planner.plan({now, 0, down}, Planner::Goal(3));
  REQUIRE(plan.success());

  const auto check = [&](const std::size_t checkpoint, const double expected)
    {
      CAPTURE(checkpoint);
      CHECK(rmf_fleet_adapter::agv::planned_heading(*plan, checkpoint)
        == Approx(expected).margin(1e-3));
    };

  check(0, down);
  // The planner leaves this one out
  for (const auto& wp : plan->get_waypoints())
    CHECK(wp.graph_index() != std::optional<std::size_t>(1));
  check(1, down);
  // It arrives at the corner facing down, and only then turns
  check(2, down);
  check(3, 0.0);
}
