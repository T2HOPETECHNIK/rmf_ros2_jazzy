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

#include "../phases/MockAdapterFixture.hpp"

#include <events/WaitForTraffic.hpp>
#include <rmf_utils/catch.hpp>

#include <atomic>

using namespace std::chrono_literals;
using rmf_fleet_adapter::phases::test::MockAdapterFixture;
using rmf_fleet_adapter::events::WaitForTraffic;

namespace {
//==============================================================================
template<typename Predicate>
bool wait_for(Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  do
  {
    if (predicate())
      return true;
    std::this_thread::sleep_for(10ms);
  } while (std::chrono::steady_clock::now() < deadline);
  return false;
}

//==============================================================================
rmf_traffic::Route make_route(
  const Eigen::Vector3d& start,
  const Eigen::Vector3d& finish,
  const rmf_traffic::Time begin,
  const rmf_traffic::Duration duration)
{
  rmf_traffic::Trajectory trajectory;
  trajectory.insert(begin, start, Eigen::Vector3d::Zero());
  trajectory.insert(begin + duration, finish, Eigen::Vector3d::Zero());
  return rmf_traffic::Route("test_map", std::move(trajectory));
}
} // anonymous namespace

//==============================================================================
TEST_CASE_METHOD(MockAdapterFixture,
  "A replaced plan only ends a traffic wait if it is out of the way",
  "[wait_for_traffic]")
{
  const auto robot = add_robot("waiting_robot");
  const auto other = add_robot("other_robot");
  const auto context = robot.context;

  auto finished = std::make_shared<std::atomic<int>>(0);
  auto replans = std::make_shared<std::atomic<int>>(0);
  const auto replan_subscription = context->observe_replan_request().subscribe(
    [replans](const auto&) { ++*replans; });

  const Eigen::Vector3d in_the_way{0.0, -5.0, 0.0};
  const Eigen::Vector3d out_of_the_way{5.0, 5.0, 0.0};

  const auto publish_other = [&](const Eigen::Vector3d& position)
    {
      return other.schedule_and_wait<rmf_traffic::PlanId>([&]()
        {
          auto& itinerary = other.context->itinerary();
          const auto plan_id = itinerary.assign_plan_id();
          itinerary.set(
            plan_id,
            {make_route(position, position, other.context->now(), 120s)});
          return plan_id;
        });
    };

  const auto other_id = other.context->itinerary().id();
  const auto first_plan = publish_other(in_the_way);
  REQUIRE(wait_for([&]()
    {
      return robot.schedule_and_wait<bool>([&]()
      {
        return context->schedule()->get_current_plan_id(other_id) == first_plan;
      });
    }));

  rmf_traffic::PlanId plan_id = 0;
  auto event = robot.schedule_and_wait<std::shared_ptr<WaitForTraffic::Active>>(
    [&]()
    {
      const auto now = context->now();
      plan_id = context->itinerary().assign_plan_id();
      context->itinerary().set(
        plan_id,
        {make_route({0.0, -10.0, 0.0}, {0.0, 0.0, 0.0}, now, 60s)});

      return WaitForTraffic::Active::make(
        context,
        plan_id,
        {rmf_traffic::Dependency{other_id, first_plan, 0, 1}},
        now + 60s,
        rmf_task::events::SimpleEventState::make(
          0, "wait test", "", rmf_task::Event::Status::Standby,
          {}, context->clock()),
        []() {},
        [finished]() { ++*finished; });
    });

  // The dependency has not been reached, so nothing happens yet.
  std::this_thread::sleep_for(1500ms);
  CHECK(finished->load() == 0);
  CHECK(replans->load() == 0);

  SECTION("The new plan is still in the way")
  {
    publish_other(in_the_way);
    CHECK(wait_for([&]() { return replans->load() > 0; }));
    CHECK(finished->load() == 0);
  }

  // Publish a plan that is in the way, but waits for the given plan of the
  // waiting robot to finish.
  const auto publish_yielding = [&](const rmf_traffic::PlanId on_plan)
    {
      other.schedule_and_wait<bool>([&]()
        {
          auto& itinerary = other.context->itinerary();
          auto route = make_route(
            in_the_way, in_the_way, other.context->now(), 120s);
          route.add_dependency(
            0, rmf_traffic::Dependency{context->itinerary().id(), on_plan, 0, 1});
          return itinerary.set(itinerary.assign_plan_id(), {std::move(route)});
        });
    };

  SECTION("The new plan is in the way but yields to the waiting robot")
  {
    publish_yielding(plan_id);
    CHECK(wait_for([&]() { return finished->load() > 0; }));
    CHECK(replans->load() == 0);
  }

  SECTION("The new plan yields to an older plan of the waiting robot")
  {
    publish_yielding(plan_id - 1);
    CHECK(wait_for([&]() { return replans->load() > 0; }));
    CHECK(finished->load() == 0);
  }

  SECTION("The new plan is out of the way")
  {
    publish_other(out_of_the_way);
    CHECK(wait_for([&]() { return finished->load() > 0; }));
    CHECK(replans->load() == 0);
  }

  SECTION("The dependency is reached")
  {
    other.schedule_and_wait<bool>([&]()
      {
        other.context->itinerary().reached(first_plan, 0, 1);
        return true;
      });
    CHECK(wait_for([&]() { return finished->load() > 0; }));
    CHECK(replans->load() == 0);
  }

  // Release the event on the worker, where it runs
  robot.schedule_and_wait<bool>([&]() { event.reset(); return true; });
}

//==============================================================================
TEST_CASE_METHOD(MockAdapterFixture,
  "A robot is told to stop only if it has to wait for traffic",
  "[wait_for_traffic]")
{
  const auto robot = add_robot("waiting_robot");
  const auto other = add_robot("other_robot");
  const auto context = robot.context;
  const auto other_id = other.context->itinerary().id();
  auto finished = std::make_shared<std::atomic<int>>(0);

  const auto publish_other = [&]()
    {
      return other.schedule_and_wait<rmf_traffic::PlanId>([&]()
        {
          auto& itinerary = other.context->itinerary();
          const auto plan = itinerary.assign_plan_id();
          itinerary.set(
            plan,
            {make_route(
              {5.0, 5.0, 0.0}, {5.0, 9.0, 0.0}, other.context->now(), 120s)});
          return plan;
        });
    };

  // Wait until the schedule seen by the waiting robot satisfies the predicate
  const auto schedule_shows = [&](std::function<bool()> predicate)
    {
      return wait_for([&]() { return robot.schedule_and_wait(predicate); });
    };

  // Begin waiting and return how many times the robot was told to stop
  std::shared_ptr<WaitForTraffic::Active> event;
  const auto stops_when_waiting_for = [&](rmf_traffic::Dependencies deps)
    {
      return robot.schedule_and_wait<std::size_t>([&]()
        {
          const auto before = robot.command->stop_count();
          event = WaitForTraffic::Active::make(
            context,
            context->itinerary().assign_plan_id(),
            deps,
            context->now() + 60s,
            rmf_task::events::SimpleEventState::make(
              0, "stop test", "", rmf_task::Event::Status::Standby,
              {}, context->clock()),
            []() {},
            [finished]() { ++*finished; });
          return robot.command->stop_count() - before;
        });
    };

  const auto plan = publish_other();
  const rmf_traffic::Dependency dependency{other_id, plan, 0, 1};
  REQUIRE(schedule_shows([&]()
    {
      return context->schedule()->get_current_plan_id(other_id) == plan;
    }));

  SECTION("The other robot has not reached the checkpoint")
  {
    CHECK(stops_when_waiting_for({dependency}) == 1);
    std::this_thread::sleep_for(1500ms);
    CHECK(finished->load() == 0);
  }

  SECTION("There is nothing to wait for")
  {
    CHECK(stops_when_waiting_for({}) == 0);
    CHECK(wait_for([&]() { return finished->load() > 0; }));
  }

  SECTION("The other robot has already reached the checkpoint")
  {
    other.schedule_and_wait<bool>([&]()
      {
        other.context->itinerary().reached(plan, 0, 1);
        return true;
      });
    REQUIRE(schedule_shows([&]()
      {
        return context->schedule()->watch_dependency(
          dependency, []() {}, []() {}).reached();
      }));
    CHECK(stops_when_waiting_for({dependency}) == 0);
    CHECK(wait_for([&]() { return finished->load() > 0; }));
  }

  SECTION("The other robot has replaced the plan")
  {
    publish_other();
    REQUIRE(schedule_shows([&]()
      {
        return context->schedule()->watch_dependency(
          dependency, []() {}, []() {}).deprecated();
      }));
    CHECK(stops_when_waiting_for({dependency}) == 0);
    CHECK(wait_for([&]() { return finished->load() > 0; }));
  }

  // Release the event on the worker, where it runs
  robot.schedule_and_wait<bool>([&]() { event.reset(); return true; });
}
