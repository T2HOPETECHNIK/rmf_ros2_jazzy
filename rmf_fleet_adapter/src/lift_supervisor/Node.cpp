/*
 * Copyright (C) 2019 Open Source Robotics Foundation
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

#include "Node.hpp"

#include <rmf_fleet_adapter/StandardNames.hpp>
#include <rmf_traffic_ros2/StandardNames.hpp>

namespace rmf_fleet_adapter {
namespace lift_supervisor {
namespace {
// Number of requests from waiting sessions after which the current owner of a
// lift is assumed to have abandoned its session and is released.
constexpr int ForeignRequestReleaseThreshold = 10;

// Requests from the owner closer together than this are copies of one request
// rather than a client that keeps repeating it.
constexpr auto MinRepeatInterval = std::chrono::milliseconds(500);

// Fleet adapters repeat their request about every second. Requests further
// apart than this are separate requests from a client that sends each one only
// once (e.g. a vendor server asking again when its robot reaches the lift).
constexpr auto MaxRepeatInterval = std::chrono::seconds(3);
} // anonymous namespace

//==============================================================================
void Node::_publish_end_session(LiftRequest::UniquePtr& request)
{
  if (!request)
    return;

  if (request->request_type != LiftRequest::REQUEST_END_SESSION)
  {
    auto end_request = std::make_unique<LiftRequest>();
    end_request->lift_name = request->lift_name;
    end_request->destination_floor = request->destination_floor;
    end_request->session_id = request->session_id;
    end_request->request_type = LiftRequest::REQUEST_END_SESSION;
    request = std::move(end_request);
  }

  request->request_time = this->now();
  _lift_request_pub->publish(*request);
}

//==============================================================================
void Node::_enqueue_pending(LiftRequest::UniquePtr msg)
{
  auto& queue = _pending_sessions[msg->lift_name];
  msg->request_time = this->now();
  for (auto& queued : queue)
  {
    if (queued && queued->session_id == msg->session_id)
    {
      // Keep the session's place in the queue, but use its latest request.
      queued = std::move(msg);
      return;
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "[%s] Queued lift request for [%s] to [%s] at position [%zu]",
    msg->session_id.c_str(), msg->lift_name.c_str(),
    msg->destination_floor.c_str(), queue.size() + 1);
  queue.push_back(std::move(msg));
}

//==============================================================================
bool Node::_remove_pending(
  const std::string& lift_name,
  const std::string& session_id)
{
  const auto queue_it = _pending_sessions.find(lift_name);
  if (queue_it == _pending_sessions.end())
    return false;

  auto& queue = queue_it->second;
  for (auto it = queue.begin(); it != queue.end(); ++it)
  {
    if (*it && (*it)->session_id == session_id)
    {
      queue.erase(it);
      return true;
    }
  }

  return false;
}

//==============================================================================
void Node::_publish_pending_session(
  const std::string& lift_name,
  LiftRequest::UniquePtr& request)
{
  const auto queue_it = _pending_sessions.find(lift_name);
  if (queue_it == _pending_sessions.end())
    return;

  auto& queue = queue_it->second;
  while (!queue.empty() && !queue.front())
    queue.pop_front();

  if (queue.empty())
    return;

  request = std::move(queue.front());
  queue.pop_front();
  _foreign_request_counts[lift_name] = 0;
  _owner_repeats[lift_name] = false;
  _owner_last_request[lift_name] = std::chrono::steady_clock::now();

  request->request_time = this->now();
  _lift_request_pub->publish(*request);

  RCLCPP_INFO(
    this->get_logger(),
    "[%s] Published pending lift request to [%s] from lift supervisor "
    "([%zu] still waiting for [%s])",
    request->session_id.c_str(),
    request->destination_floor.c_str(),
    queue.size(),
    lift_name.c_str());
}

//==============================================================================
Node::Node()
: rclcpp::Node("rmf_lift_supervisor")
{
  const auto default_qos =
    rclcpp::SystemDefaultsQoS().durability_volatile().keep_last(100).reliable();
  const auto transient_qos = rclcpp::SystemDefaultsQoS()
    .reliable().keep_last(100).transient_local();



  _lift_request_pub = create_publisher<LiftRequest>(
    FinalLiftRequestTopicName, transient_qos);

  _adapter_lift_request_sub = create_subscription<LiftRequest>(
    AdapterLiftRequestTopicName, transient_qos,
    [&](LiftRequest::UniquePtr msg)
    {
      _adapter_lift_request_update(std::move(msg));
    });

  _lift_state_sub = create_subscription<LiftState>(
    LiftStateTopicName, default_qos,
    [&](LiftState::UniquePtr msg)
    {
      _lift_state_update(std::move(msg));
    });

  _emergency_notice_pub = create_publisher<EmergencyNotice>(
    rmf_traffic_ros2::EmergencyTopicName, default_qos);
}

//==============================================================================
void Node::_adapter_lift_request_update(LiftRequest::UniquePtr msg)
{

  RCLCPP_INFO(
    this->get_logger(),
    "[%s] Received adapter lift request to [%s] with request type [%d]",
    msg->session_id.c_str(), msg->destination_floor.c_str(), msg->request_type
  );
  const std::string lift_name = msg->lift_name;
  auto& curr_request = _active_sessions.insert(
    std::make_pair(lift_name, nullptr)).first->second;
  auto& foreign_count = _foreign_request_counts[lift_name];

  // Preserve first-come-first-served order if the lift is free but sessions
  // are still waiting for it.
  if (!curr_request)
    _publish_pending_session(lift_name, curr_request);

  if (curr_request)
  {
    if (curr_request->session_id == msg->session_id)
    {
      if (curr_request->request_type == LiftRequest::REQUEST_END_SESSION &&
        msg->request_type != LiftRequest::REQUEST_END_SESSION)
      {
        _publish_end_session(curr_request);
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Ignored lift request because the session is being released",
          curr_request->session_id.c_str());
        return;
      }

      // Fleet adapters repeat their request for as long as they want the
      // lift. Clients that send each request only once (e.g. a robot vendor's
      // own server) never do, so they must never be taken for having abandoned
      // their session. A copy that arrives within a moment of the original
      // (some gateways publish a request twice) is not a repeat, and neither
      // is the same request sent again much later.
      //
      // Requests closer together than MinRepeatInterval do not move the time
      // the interval is measured from. Fleet adapters republish on every lift
      // state of every lift, which can be many times a second; if each of
      // those restarted the interval, it would never reach the minimum and
      // such an adapter would never be recognised as repeating.
      const auto now = std::chrono::steady_clock::now();
      const auto last_it = _owner_last_request.find(lift_name);
      if (last_it == _owner_last_request.end())
      {
        _owner_last_request[lift_name] = now;
      }
      else if (now - last_it->second >= MinRepeatInterval)
      {
        if (now - last_it->second <= MaxRepeatInterval &&
          curr_request->request_type == msg->request_type &&
          curr_request->destination_floor == msg->destination_floor &&
          curr_request->door_state == msg->door_state)
        {
          _owner_repeats[lift_name] = true;
        }
        last_it->second = now;
      }

      foreign_count = 0;
      msg->request_time = this->now();
      _lift_request_pub->publish(*msg);
      if (msg->request_type == LiftRequest::REQUEST_END_SESSION)
      {
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Published end lift session from lift supervisor",
          msg->session_id.c_str());
      }
      curr_request = std::move(msg);
    }
    else if (msg->request_type == LiftRequest::REQUEST_END_SESSION)
    {
      // A session that does not own the lift is giving up its place in the
      // queue. This must not affect the current owner.
      if (_remove_pending(lift_name, msg->session_id))
      {
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Removed waiting lift request for [%s]",
          msg->session_id.c_str(), lift_name.c_str());
      }
    }
    else
    {
      _enqueue_pending(std::move(msg));

      // Only an owner that repeats its request can be judged by silence. An
      // owner that sends each request once keeps the lift until it ends its
      // session, otherwise it could lose the lift while riding it.
      if (!_owner_repeats[lift_name])
      {
        foreign_count = 0;
      }
      else if (++foreign_count > ForeignRequestReleaseThreshold)
      {
        foreign_count = 0;
        _publish_end_session(curr_request);
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Published end lift session from lift supervisor because "
          "more than [%d] requests from waiting sessions were received for "
          "[%s]",
          curr_request->session_id.c_str(),
          ForeignRequestReleaseThreshold,
          lift_name.c_str());
      }
    }
  }
  else
  {
    RCLCPP_INFO(
      this->get_logger(),
      "[%s] Published adapter lift request to [%s] with request type [%d]",
      msg->session_id.c_str(), msg->destination_floor.c_str(),
      msg->request_type);
    foreign_count = 0;
    _owner_repeats[lift_name] = false;
    _owner_last_request[lift_name] = std::chrono::steady_clock::now();
    msg->request_time = this->now();
    _lift_request_pub->publish(*msg);
    if (msg->request_type != LiftRequest::REQUEST_END_SESSION)
    {
      curr_request = std::move(msg);
    }
  }

  // TODO(MXG): Make this more intelligent by scheduling the lift
}

//==============================================================================
void Node::_lift_state_update(LiftState::UniquePtr msg)
{
  auto& lift_request = _active_sessions.insert(
    std::make_pair(msg->lift_name, nullptr)).first->second;

  if (lift_request)
  {
    if (lift_request->request_type == LiftRequest::REQUEST_END_SESSION)
    {
      if (msg->session_id == lift_request->session_id)
      {
        _publish_end_session(lift_request);
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Republished end lift session from lift supervisor",
          lift_request->session_id.c_str());
      }
      else
      {
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Lift session released from lift supervisor",
          lift_request->session_id.c_str());
        lift_request = nullptr;
        _publish_pending_session(msg->lift_name, lift_request);
      }

      return;
    }

    if ((lift_request->destination_floor != msg->current_floor) ||
      (lift_request->door_state != msg->door_state))
      lift_request->request_time = this->now();
    _lift_request_pub->publish(*lift_request);
    RCLCPP_INFO(
      this->get_logger(),
      "[%s] Published lift request to [%s] from lift supervisor",
      msg->session_id.c_str(), lift_request->destination_floor.c_str()
    );
  }
  else
  {
    // If there are no active sessions going on, we keep publishing session
    // end requests to ensure that the lift is released
    LiftRequest request;
    request.lift_name = msg->lift_name;
    request.destination_floor = msg->current_floor;
    request.session_id = msg->session_id;
    request.request_time = this->now();
    request.request_type = LiftRequest::REQUEST_END_SESSION;

    _lift_request_pub->publish(request);
    RCLCPP_INFO(
      this->get_logger(),
      "No active session and published end session, releasing lift"
    );

    //_lift_request_pub->publish(request);

  }

  // For now, we do not need to publish this.

//  std_msgs::msg::Bool emergency_msg;
//  emergency_msg.data = false;

//  if (LiftState::MODE_FIRE == msg->current_mode
//      || LiftState::MODE_EMERGENCY == msg->current_mode)
//  {
//    emergency_msg.data = true;
//  }

//  _emergency_notice_pub->publish(emergency_msg);
}

} // namespace lift_supervisor
} // namespace rmf_fleet_adapter
