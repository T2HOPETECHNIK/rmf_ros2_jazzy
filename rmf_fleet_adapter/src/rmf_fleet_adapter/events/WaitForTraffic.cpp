/*
 * Copyright (C) 2022 Open Source Robotics Foundation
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

#include "WaitForTraffic.hpp"

#include <rmf_traffic/DetectConflict.hpp>
#include <rmf_traffic/Motion.hpp>

#include <mutex>
#include <unordered_map>
#include <unordered_set>

namespace rmf_fleet_adapter {
namespace events {

namespace {
//==============================================================================
// Which participants each robot of this adapter is currently waiting for. Two
// robots that wait for each other would otherwise sit still until the 30s
// excessive delay replan, and replanning both at once can rebuild the cycle.
std::mutex waiting_for_mutex;
std::unordered_map<
  rmf_traffic::ParticipantId,
  std::unordered_set<rmf_traffic::ParticipantId>> waiting_for;

//==============================================================================
// The part of a trajectory from now on. Empty if there is none.
rmf_traffic::Trajectory remaining_trajectory(
  const rmf_traffic::Trajectory& trajectory,
  const rmf_traffic::Time now)
{
  rmf_traffic::Trajectory ahead;
  if (trajectory.size() < 2 || *trajectory.finish_time() <= now)
    return ahead;

  if (now <= *trajectory.start_time())
    return trajectory;

  const auto motion = rmf_traffic::Motion::compute_cubic_splines(trajectory);
  ahead.insert(
    now, motion->compute_position(now), motion->compute_velocity(now));
  for (auto it = trajectory.lower_bound(now); it != trajectory.end(); ++it)
  {
    if (it->time() > now)
      ahead.insert(*it);
  }

  return ahead;
}

//==============================================================================
// A dependency is deprecated once the participant it is on publishes a newer
// plan, on the assumption that the newer plan was made with this robot's
// itinerary in view. That does not hold for every new plan: a traffic light
// robot publishes the plan it already had again to show that it has stopped, or
// that it has moved on. So check what is left of this robot's itinerary against
// the current itineraries of the participants that replaced their plans. A route
// that depends on this robot's route yields to it, so an overlap with it is not
// a conflict (the schedule node uses the same rule).
// Returns the first participant that is still in the way.
std::optional<rmf_traffic::ParticipantId> find_conflict_with_replaced(
  const agv::RobotContext& context,
  const std::unordered_set<rmf_traffic::ParticipantId>& replaced)
{
  struct Other
  {
    rmf_traffic::ParticipantId id;
    rmf_traffic::Profile profile;
    rmf_traffic::schedule::ItineraryView itinerary;
  };

  std::vector<Other> others;
  {
    // The mirror is updated on another thread
    const std::lock_guard<std::mutex> lock(*context.node()->schedule_mutex());
    for (const auto id : replaced)
    {
      const auto participant = context.schedule()->get_participant(id);
      auto itinerary = context.schedule()->get_itinerary(id);
      if (participant && itinerary.has_value())
      {
        others.push_back(
          Other{id, participant->profile(), std::move(*itinerary)});
      }
    }
  }

  const auto now = context.now();
  const auto self = context.itinerary().id();
  const auto plan_id = context.itinerary().current_plan_id();
  const auto& itinerary = context.itinerary().itinerary();
  for (std::size_t route_id = 0; route_id < itinerary.size(); ++route_id)
  {
    const auto& route = itinerary[route_id];
    const auto ahead = remaining_trajectory(route.trajectory(), now);
    if (ahead.size() < 2)
      continue;

    for (const auto& other : others)
    {
      for (const auto& other_route : other.itinerary)
      {
        if (!other_route || other_route->map() != route.map()
          || other_route->trajectory().size() < 2)
          continue;

        if (other_route->check_dependencies(self, plan_id, route_id))
          continue;

        if (rmf_traffic::DetectConflict::between(
            *context.profile(), ahead, nullptr,
            other.profile, other_route->trajectory(), nullptr).has_value())
          return other.id;
      }
    }
  }

  return std::nullopt;
}
} // anonymous namespace

//==============================================================================
auto WaitForTraffic::Standby::make(
  agv::RobotContextPtr context,
  PlanIdPtr plan_id,
  rmf_traffic::Dependencies dependencies,
  rmf_traffic::Time expected_time,
  const AssignIDPtr& id,
  std::function<void()> update) -> std::shared_ptr<Standby>
{
  auto standby = std::make_shared<Standby>();
  standby->_context = std::move(context);
  standby->_plan_id = plan_id;
  standby->_dependencies = std::move(dependencies);
  standby->_expected_time = expected_time;
  standby->_state = rmf_task::events::SimpleEventState::make(
    id->assign(), "Wait for traffic", "",
    rmf_task::Event::Status::Standby, {}, standby->_context->clock());
  standby->_update = std::move(update);

  return standby;
}

//==============================================================================
auto WaitForTraffic::Standby::state() const -> ConstStatePtr
{
  return _state;
}

//==============================================================================
rmf_traffic::Duration WaitForTraffic::Standby::duration_estimate() const
{
  return rmf_traffic::Duration(0);
}

//==============================================================================
auto WaitForTraffic::Standby::begin(
  std::function<void()>,
  std::function<void()> finished) -> ActivePtr
{
  RCLCPP_INFO(
    _context->node()->get_logger(),
    "[%s] waiting for traffic",
    _context->requester_id().c_str());
  rmf_traffic::PlanId plan_id = 0;
  if (_plan_id)
  {
    plan_id = *_plan_id;
  }
  else
  {
    RCLCPP_ERROR(
      _context->node()->get_logger(),
      "No plan_id was provided for WaitForTraffic action for robot [%s]. This "
      "is a critical internal error, please report this bug to the RMF "
      "maintainers.",
      _context->requester_id().c_str());
  }

  return Active::make(
    _context,
    plan_id,
    _dependencies,
    _expected_time,
    _state,
    _update,
    std::move(finished));
}

//==============================================================================
auto WaitForTraffic::Active::make(
  agv::RobotContextPtr context,
  const rmf_traffic::PlanId plan_id,
  const rmf_traffic::Dependencies& dependencies,
  rmf_traffic::Time expected_time,
  rmf_task::events::SimpleEventStatePtr state,
  std::function<void()> update,
  std::function<void()> finished) -> std::shared_ptr<Active>
{
  using MutexGroupRequestPtr =
    std::shared_ptr<rmf_fleet_msgs::msg::MutexGroupRequest>;

  auto active = std::make_shared<Active>();
  active->_context = std::move(context);
  active->_plan_id = plan_id;
  active->_expected_time = expected_time;
  active->_state = std::move(state);
  active->_update = std::move(update);
  active->_finished = std::move(finished);

  active->_mutex_group_listener = active->_context->node()
    ->mutex_group_request_obs()
    .observe_on(rxcpp::identity_same_worker(active->_context->worker()))
    .subscribe([w = active->weak_from_this()](const MutexGroupRequestPtr& msg)
      {
        const auto self = w.lock();
        if (!self)
          return;

        if (msg->claimant == self->_context->participant_id())
        {
          // We can ignore our own mutex group requests
          return;
        }

        if (self->_context->locked_mutex_groups().count(msg->group) > 0)
        {
          // If another participant is waiting to lock a mutex that we have
          // already locked, then we must delete any dependencies related to
          // that participant.
          auto r_it = std::remove_if(
            self->_dependencies.begin(),
            self->_dependencies.end(),
            [&](const DependencySubscription& d)
            {
              return d.dependency().on_participant == msg->claimant;
            });
          self->_dependencies.erase(r_it, self->_dependencies.end());
        }
      });

  const auto consider_going = [w = active->weak_from_this()]()
    {
      if (const auto self = w.lock())
      {
        self->_context->worker().schedule(
          [w = self->weak_from_this()](const auto&)
          {
            if (const auto self = w.lock())
              self->_consider_going();
          });
      }
    };

  active->_dependencies.reserve(dependencies.size());
  bool one_deprecated = false;
  bool must_wait = false;
  std::unordered_set<rmf_traffic::ParticipantId> waiting_for_participants;
  for (const auto& dep : dependencies)
  {
    active->_dependencies.push_back(
      active->_context->schedule()->watch_dependency(
        dep, consider_going, consider_going));

    const auto& sub = active->_dependencies.back();
    if (!sub.reached())
    {
      waiting_for_participants.insert(dep.on_participant);
      if (!sub.deprecated())
        must_wait = true;
    }

    if (sub.deprecated())
      one_deprecated = true;
  }

  for (const auto p : waiting_for_participants)
  {
    const auto participant = active->_context->schedule()->get_participant(p);
    if (participant)
    {
      active->_state->update_log().info(
        "Waiting for [robot:" + participant->name() + "]");
    }
  }

  if (must_wait)
  {
    // A new plan can begin with this wait while the robot is still following
    // the path of the plan it replaced. Nothing else stops that path, so the
    // robot could drive into the robot that it is supposed to wait for.
    // For a wait in the middle of a plan the robot has already finished its
    // path, and stopping it again is harmless.
    if (const auto command = active->_context->command())
    {
      RCLCPP_INFO(
        active->_context->node()->get_logger(),
        "[%s] stopping to wait for traffic",
        active->_context->requester_id().c_str());
      command->stop();
    }
  }

  if (!must_wait || one_deprecated)
    consider_going();

  active->_timer = active->_context->node()->try_create_wall_timer(
    std::chrono::seconds(1), consider_going);

  return active;
}

//==============================================================================
auto WaitForTraffic::Active::state() const -> ConstStatePtr
{
  return _state;
}

//==============================================================================
rmf_traffic::Duration WaitForTraffic::Active::remaining_time_estimate() const
{
  const auto estimate = _expected_time - _context->now();
  if (estimate.count() > 0)
    return estimate;

  return rmf_traffic::Duration(0);
}

//==============================================================================
auto WaitForTraffic::Active::backup() const -> Backup
{
  // WaitForTraffic does not do backups
  return Backup::make(0, nlohmann::json());
}

//==============================================================================
auto WaitForTraffic::Active::interrupt(std::function<void()>) -> Resume
{
  _clear_waiting();
  _decision_made = std::chrono::steady_clock::now();
  // WaitForTraffic is not designed to resume after interrupting.
  // That is handled by GoToPlace.
  return Resume::make([]() { /* do nothing */ });
}

//==============================================================================
void WaitForTraffic::Active::cancel()
{
  _clear_waiting();
  _decision_made = std::chrono::steady_clock::now();
  _state->update_log().info("Received signal to cancel");
  _state->update_status(Status::Canceled);
  _finished();
}

//==============================================================================
void WaitForTraffic::Active::kill()
{
  _clear_waiting();
  _decision_made = std::chrono::steady_clock::now();
  _state->update_log().info("Received signal to kill");
  _state->update_status(Status::Killed);
  _finished();
}

//==============================================================================
void WaitForTraffic::Active::_consider_going()
{
  if (_decision_made)
  {
    const auto time_lapse = std::chrono::steady_clock::now() - *_decision_made;
    if (time_lapse > std::chrono::seconds(10))
    {
      RCLCPP_WARN(
        _context->node()->get_logger(),
        "[WaitForTraffic] excessive time lapse of %fs after a decision should "
        "have been made. Triggering a replan to recover.",
        rmf_traffic::time::to_seconds(time_lapse));
      _replan();
    }

    return;
  }

  bool all_dependencies_reached = true;
  for (const auto& dep : _dependencies)
  {
    if (!dep.reached() && !dep.deprecated())
      all_dependencies_reached = false;
  }

  if (all_dependencies_reached)
  {
    std::unordered_set<rmf_traffic::ParticipantId> replaced;
    for (const auto& dep : _dependencies)
    {
      if (!dep.reached() && dep.deprecated())
        replaced.insert(dep.dependency().on_participant);
    }

    if (!replaced.empty())
    {
      if (const auto other = find_conflict_with_replaced(*_context, replaced))
      {
        _state->update_log().info(
          "Replanning because the traffic it was waiting for has a new plan "
          "that is still in the way");
        RCLCPP_INFO(
          _context->node()->get_logger(),
          "Replanning for [%s] because participant [%lu] replaced the plan it "
          "was waiting for and is still in the way",
          _context->requester_id().c_str(),
          *other);
        return _replan();
      }
    }

    _clear_waiting();
    _decision_made = std::chrono::steady_clock::now();
    _state->update_status(Status::Completed);
    _state->update_log().info("All traffic dependencies satisfied");
    RCLCPP_INFO(
      _context->node()->get_logger(),
      "[%s] done waiting for traffic",
      _context->requester_id().c_str());
    return _finished();
  }

  const auto me = _context->participant_id();
  std::optional<rmf_traffic::ParticipantId> mutual;
  {
    std::unordered_set<rmf_traffic::ParticipantId> others;
    for (const auto& dep : _dependencies)
    {
      if (!dep.reached() && !dep.deprecated())
        others.insert(dep.dependency().on_participant);
    }

    std::lock_guard<std::mutex> lock(waiting_for_mutex);
    for (const auto other : others)
    {
      const auto it = waiting_for.find(other);
      if (it != waiting_for.end() && it->second.count(me) > 0)
      {
        mutual = other;
        break;
      }
    }
    waiting_for[me] = std::move(others);
  }

  // Only the robot with the higher ID replans, so the other one keeps its plan
  // and can go once the dependency on the replaced plan is deprecated.
  if (mutual.has_value() && me > *mutual)
  {
    _state->update_log().info(
      "Replanning because of a mutual traffic wait");
    RCLCPP_INFO(
      _context->node()->get_logger(),
      "Replanning for [%s] because it and participant [%lu] are waiting for "
      "each other",
      _context->requester_id().c_str(),
      *mutual);
    return _replan();
  }

  using namespace std::chrono_literals;
  const auto now = _context->now();
  const auto cumulative_delay = now - _expected_time;
  if (30s < cumulative_delay)
  {
    // TODO(MXG): Make the max waiting time configurable
    _state->update_status(Status::Delayed);
    _state->update_log().info(
      "Replanning because a traffic dependency is excessively delayed");
    RCLCPP_INFO(
      _context->node()->get_logger(),
      "Replanning for [%s] because a traffic dependency is excessively delayed",
      _context->requester_id().c_str());
    return _replan();
  }

  const auto current_delay = _context->itinerary().cumulative_delay(_plan_id);
  if (current_delay.has_value() && *current_delay < cumulative_delay)
  {
    _context->itinerary().cumulative_delay(_plan_id, cumulative_delay, 500ms);
  }
}

//==============================================================================
void WaitForTraffic::Active::_replan()
{
  _clear_waiting();
  _decision_made = std::chrono::steady_clock::now();
  _context->request_replan();
}

//==============================================================================
void WaitForTraffic::Active::_clear_waiting()
{
  std::lock_guard<std::mutex> lock(waiting_for_mutex);
  waiting_for.erase(_context->participant_id());
}

//==============================================================================
WaitForTraffic::Active::~Active()
{
  _clear_waiting();
}

} // namespace events
} // namespace rmf_fleet_adapter
