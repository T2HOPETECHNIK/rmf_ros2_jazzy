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
#include <rmf_traffic/schedule/Database.hpp>
#include <rmf_utils/catch.hpp>

#include <thread>

#include "../thread_cooldown.hpp"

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

//==============================================================================
SCENARIO("A traffic light robot waits a long time with a path",
  "[easy_traffic_light]")
{
  using namespace rmf_fleet_adapter::agv;
  using namespace std::chrono_literals;
  using Shared = EasyTrafficLight::Implementation::Shared;
  using Waiting = EasyTrafficLight::WaitingInstruction;
  rmf_fleet_adapter_test::thread_cooldown = true;

  const auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  const auto worker = rxcpp::schedulers::make_event_loop().create_worker();
  const auto node = Node::make(
    worker, "test_easy_traffic_light", rclcpp::NodeOptions().context(context));

  const rmf_traffic::Profile profile{
    rmf_traffic::geometry::make_final_convex<rmf_traffic::geometry::Circle>(
      0.5)};

  const auto shared = std::make_shared<Shared>(
    EasyTrafficLight::Implementation::Hooks{
      []() {}, []() {}, [](auto) {},
      std::make_shared<rmf_traffic::schedule::Mirror>(),
      worker, node,
      rmf_traffic::agv::VehicleTraits({1.0, 0.5}, {1.0, 0.5}, profile),
      std::make_shared<rmf_traffic::Profile>(profile),
      nullptr, nullptr, std::make_shared<std::mutex>(), nullptr});

  shared->state.itinerary =
    std::make_shared<rmf_traffic::schedule::Participant>(
    rmf_traffic::schedule::make_participant(
      rmf_traffic::schedule::ParticipantDescription{
        "robot", "test_EasyTrafficLight",
        rmf_traffic::schedule::ParticipantDescription::Rx::Responsive,
        profile},
      std::make_shared<rmf_traffic::schedule::Database>()));

  const auto blockade_writer = rmf_traffic_ros2::blockade::Writer::make(*node);
  shared->state.blockade = std::make_shared<rmf_traffic::blockade::Participant>(
    blockade_writer->make_participant(
      shared->state.itinerary->id(), 0.5, [](const auto&, const auto&) {}));

  // Path searches finish on the worker's thread
  const auto wait_for = [&](const auto& condition)
    {
      for (std::size_t i = 0; i < 500; ++i)
      {
        {
          const auto l = shared->lock();
          if (condition())
            return true;
        }
        std::this_thread::sleep_for(10ms);
      }
      return false;
    };

  const std::string map = "test_map";
  {
    const auto l = shared->lock();
    shared->follow_new_path({
        {map, {0.0, 0.0, 0.0}}, {map, {5.0, 0.0, 0.0}},
        {map, {10.0, 0.0, 0.0}}});
  }
  REQUIRE(wait_for([&]() { return shared->state.proposal.has_value(); }));

  // The robot stands at the checkpoint, which it should have left long ago
  const auto wait_past_limit = [&](const std::size_t checkpoint)
    {
      const auto l = shared->lock();
      shared->state.range = {checkpoint, checkpoint};
      REQUIRE(shared->waiting_at(checkpoint) == Waiting::Wait);
      REQUIRE(shared->state.current_plan.has_value());
      // set_time only ever moves the time later, so start from a new tracker
      auto& dependency = shared->state.current_plan->dependencies[checkpoint];
      dependency = {};
      dependency.set_time(node->rmf_now() - 2min);
    };

  WHEN("It waits at the end of its path")
  {
    wait_past_limit(2);

    THEN("It stays on the schedule where it stands")
    {
      const auto hold = shared->state.itinerary->current_plan_id();
      for (std::size_t i = 0; i < 20; ++i)
      {
        CHECK(shared->waiting_at(2) == Waiting::Wait);
        std::this_thread::sleep_for(20ms);

        const auto l = shared->lock();
        CHECK(shared->state.itinerary->current_plan_id() == hold);
        const auto& itinerary = shared->state.itinerary->itinerary();
        REQUIRE(itinerary.size() == 1);
        const auto& trajectory = itinerary.front().trajectory();
        CHECK(trajectory.front().position().x() == Approx(10.0));
        CHECK(trajectory.back().position().x() == Approx(10.0));
        CHECK(*trajectory.finish_time() > node->rmf_now() + 1min);
      }
    }
  }

  WHEN("It waits at the end of its path with an outdated immediate stop")
  {
    wait_past_limit(2);
    {
      const auto l = shared->lock();
      shared->state.current_plan->dependencies[2] = {};
      auto& stop = shared->state.current_plan->immediate_stop_dependencies;
      stop = {};
      stop.set_time(node->rmf_now() - 2min);
    }

    THEN("It stays on the schedule where it stands")
    {
      for (std::size_t i = 0; i < 20; ++i)
      {
        CHECK(shared->waiting_at(2) == Waiting::Wait);
        std::this_thread::sleep_for(20ms);
        const auto l = shared->lock();
        REQUIRE(shared->state.itinerary->itinerary().size() == 1);
      }
    }
  }

  WHEN("It waits before the end of its path")
  {
    wait_past_limit(1);

    THEN("It still gets a new plan")
    {
      const auto old_plan = shared->state.current_plan->id;
      CHECK(shared->waiting_at(1) == Waiting::Wait);
      REQUIRE(wait_for([&]() { return shared->state.proposal.has_value(); }));
      CHECK(shared->state.proposal->id != old_plan);
      CHECK_FALSE(shared->state.itinerary->itinerary().empty());
    }
  }

  // Let a path search that is still running finish before the node goes
  wait_for([&]() { return !shared->state.find_path_service; });
}
