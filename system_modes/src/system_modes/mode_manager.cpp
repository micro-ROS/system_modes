// Copyright (c) 2018 - for information on the respective copyright owner
// see the NOTICE file and/or the repository https://github.com/microros/system_modes
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include "system_modes/mode_manager.hpp"

#include <map>
#include <string>
#include <chrono>
#include <vector>
#include <memory>
#include <iomanip>
#include <utility>
#include <iostream>
#include <algorithm>
#include <functional>
#include <future>
#include <set>

#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/msg/transition_event.hpp>

#include "system_modes_msgs/msg/mode_event.hpp"

using std::string;
using std::out_of_range;
using std::chrono::seconds;

using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;

using rcl_interfaces::srv::GetParameters;
using rcl_interfaces::srv::SetParametersAtomically;
using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;
using lifecycle_msgs::msg::TransitionEvent;
using lifecycle_msgs::srv::GetState;
using lifecycle_msgs::srv::ChangeState;
using lifecycle_msgs::srv::GetAvailableStates;

using system_modes_msgs::msg::ModeEvent;
using system_modes_msgs::srv::GetMode;
using system_modes_msgs::srv::ChangeMode;
using system_modes_msgs::srv::GetAvailableModes;

using namespace std::chrono_literals;

namespace system_modes
{
namespace
{

template<typename Service, typename Callback>
std::function<bool()> poll_response(
  const std::shared_ptr<rclcpp::Client<Service>> & client,
  const std::shared_ptr<typename Service::Request> & request,
  Callback callback)
{
  auto pending = client->async_send_request(request);
  auto future = pending.future.share();
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  return [client, future, id = pending.request_id, deadline, callback]() {
           if (future.wait_for(0s) == std::future_status::ready) {
             callback(future.get());
             return true;
           }
           if (std::chrono::steady_clock::now() >= deadline) {
             client->remove_pending_request(id);
             callback(nullptr);
             return true;
           }
           return false;
         };
}

}  // namespace

ModeManager::ModeManager()
: Node("__mode_manager"),
  mode_inference_(nullptr),
  mode_handling_(nullptr),
  state_change_srv_(), get_state_srv_(), states_srv_(),
  mode_change_srv_(), get_mode_srv_(), modes_srv_(),
  state_change_clients_(),
  transition_pub_(), state_request_pub_(),
  mode_transition_pub_(), mode_request_pub_()
{
  declare_parameter("modelfile", rclcpp::ParameterValue(std::string("")));
  std::string model_path = get_parameter("modelfile").as_string();
  if (model_path.empty()) {
    throw std::invalid_argument("Need path to model file.");
  }
  mode_inference_ = std::make_shared<ModeInference>(model_path);
  mode_handling_ = std::make_shared<ModeHandling>(model_path);

  for (auto system : this->mode_inference_->get_systems()) {
    this->add_system(system);

    RCLCPP_INFO(get_logger(), "- system '%s'", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/change_state", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_state", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_available_states", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/change_mode", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_mode", system.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_available_modes", system.c_str());
  }
  for (auto node : this->mode_inference_->get_nodes()) {
    this->add_node(node);

    RCLCPP_INFO(get_logger(), "- node '%s'", node.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/change_mode", node.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_mode", node.c_str());
    RCLCPP_INFO(get_logger(), "  - %s/get_available_modes", node.c_str());
  }

  change_timer_ = this->create_wall_timer(20ms, [this]() {process_changes();});
  change_timer_->cancel();

  transition_timer_ = this->create_wall_timer(
    1s,
    [this]() {
      this->read_initial_observations();
      this->publish_transitions();
    });
}

std::shared_ptr<ModeInference>
ModeManager::inference()
{
  return this->mode_inference_;
}

void
ModeManager::add_system(const std::string & system)
{
  string topic_name;

  // Lifecycle services
  topic_name = system + "/change_state";
  this->state_change_srv_[system] = this->create_service<ChangeState>(
    topic_name,
    [this, system](std::shared_ptr<rmw_request_id_t> header,
    std::shared_ptr<ChangeState::Request> request) {
      change_state(
        system, request->transition.id, [this, system, header](bool success) {
          ChangeState::Response response;
          response.success = success;
          state_change_srv_.at(system)->send_response(*header, response);
        });
    });

  topic_name = system + "/get_state";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetState::Request>,
    std::shared_ptr<GetState::Response>)> state_get_callback =
    std::bind(&ModeManager::on_get_state, this, system, _3);
  this->get_state_srv_[system] = this->create_service<GetState>(
    topic_name,
    state_get_callback);

  topic_name = system + "/get_available_states";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetAvailableStates::Request>,
    std::shared_ptr<GetAvailableStates::Response>)> state_avail_callback =
    std::bind(&ModeManager::on_get_available_states, this, system, _3);
  this->states_srv_[system] = this->create_service<GetAvailableStates>(
    topic_name,
    state_avail_callback);

  // Mode services
  topic_name = system + "/change_mode";
  this->mode_change_srv_[system] = this->create_service<ChangeMode>(
    topic_name,
    [this, system](std::shared_ptr<rmw_request_id_t> header,
    std::shared_ptr<ChangeMode::Request> request) {
      change_mode(
        system, request->mode_name, [this, system, header](bool success) {
          ChangeMode::Response response;
          response.success = success;
          mode_change_srv_.at(system)->send_response(*header, response);
        });
    });

  topic_name = system + "/get_mode";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetMode::Request>,
    std::shared_ptr<GetMode::Response>)> mode_get_callback =
    std::bind(&ModeManager::on_get_mode, this, system, _3);
  this->get_mode_srv_[system] =
    this->create_service<system_modes_msgs::srv::GetMode>(
    topic_name,
    mode_get_callback);

  topic_name = system + "/get_available_modes";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetAvailableModes::Request>,
    std::shared_ptr<GetAvailableModes::Response>)> mode_avail_callback =
    std::bind(&ModeManager::on_get_available_modes, this, system, _3);
  this->modes_srv_[system] = this->create_service<GetAvailableModes>(
    topic_name,
    mode_avail_callback);

  // Lifecycle transition publisher
  topic_name = system + "/transition_event";
  this->transition_pub_[system] = this->create_publisher<TransitionEvent>(
    topic_name, rclcpp::QoS(1).transient_local());
  topic_name = system + "/transition_request_info";
  this->state_request_pub_[system] = this->create_publisher<TransitionEvent>(topic_name, 1);

  // Mode transition publisher
  topic_name = system + "/mode_event";
  this->mode_transition_pub_[system] = this->create_publisher<ModeEvent>(
    topic_name, rclcpp::QoS(1).transient_local());
  topic_name = system + "/mode_request_info";
  this->mode_request_pub_[system] = this->create_publisher<ModeEvent>(topic_name, 1);
}

void
ModeManager::add_node(const std::string & node)
{
  string topic_name;

  // Mode services
  topic_name = node + "/change_mode";
  this->mode_change_srv_[node] = this->create_service<ChangeMode>(
    topic_name,
    [this, node](std::shared_ptr<rmw_request_id_t> header,
    std::shared_ptr<ChangeMode::Request> request) {
      change_mode(
        node, request->mode_name, [this, node, header](bool success) {
          ChangeMode::Response response;
          response.success = success;
          mode_change_srv_.at(node)->send_response(*header, response);
        });
    });

  topic_name = node + "/get_mode";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetMode::Request>,
    std::shared_ptr<GetMode::Response>)> mode_get_callback =
    std::bind(&ModeManager::on_get_mode, this, node, _3);
  this->get_mode_srv_[node] =
    this->create_service<system_modes_msgs::srv::GetMode>(
    topic_name,
    mode_get_callback);

  topic_name = node + "/get_available_modes";
  std::function<void(const std::shared_ptr<rmw_request_id_t>,
    const std::shared_ptr<GetAvailableModes::Request>,
    std::shared_ptr<GetAvailableModes::Response>)> mode_avail_callback =
    std::bind(&ModeManager::on_get_available_modes, this, node, _3);
  this->modes_srv_[node] = this->create_service<GetAvailableModes>(
    topic_name,
    mode_avail_callback);

  // Lifecycle change clients
  topic_name = node + "/change_state";
  this->state_change_clients_[node] = this->create_client<ChangeState>(topic_name);

  // Parameter change clients
  this->param_change_clients_[node] =
    this->create_client<SetParametersAtomically>(node + "/set_parameters_atomically");

  auto & observation = initial_observations_[node];
  observation.state_client = this->create_client<GetState>(node + "/get_state");
  observation.parameter_client = this->create_client<GetParameters>(node + "/get_parameters");
  std::set<std::string> parameter_names;
  for (const auto & mode : mode_inference_->get_available_modes(node)) {
    const auto names = mode_inference_->get_mode(node, mode)->get_parameter_names();
    parameter_names.insert(names.begin(), names.end());
  }
  observation.parameter_names.assign(parameter_names.begin(), parameter_names.end());

  // State request publisher
  topic_name = node + "/transition_request_info";
  this->state_request_pub_[node] = this->create_publisher<TransitionEvent>(topic_name, 1);

  // Mode request publisher
  topic_name = node + "/mode_event";
  this->mode_transition_pub_[node] = this->create_publisher<ModeEvent>(
    topic_name, rclcpp::QoS(1).transient_local());
  topic_name = node + "/mode_request_info";
  this->mode_request_pub_[node] = this->create_publisher<ModeEvent>(topic_name, 1);
}

void
ModeManager::observe_state(const std::string & node, unsigned int state)
{
  initial_observations_.at(node).state_received = true;
  mode_inference_->update_state(node, state);
}

void
ModeManager::observe_parameter(const std::string & node, rclcpp::Parameter & parameter)
{
  const auto first = node.find_first_not_of('/');
  if (first == std::string::npos) {
    return;
  }
  const auto part = node.substr(first);
  const auto it = initial_observations_.find(part);
  if (it != initial_observations_.end()) {
    auto & observation = it->second;
    if (std::binary_search(
        observation.parameter_names.begin(), observation.parameter_names.end(),
        parameter.get_name()))
    {
      ++observation.parameter_revision;
      mode_inference_->update_param(part, parameter);
    }
  }
}

void
ModeManager::observe_state_request(
  const std::string & part, unsigned int state, const rmw_gid_t & publisher)
{
  if (!(*state_request_pub_.at(part) == publisher)) {
    mode_inference_->update_target(part, StateAndMode(state, ""));
  }
}

void
ModeManager::observe_mode_request(
  const std::string & part, const std::string & mode, const rmw_gid_t & publisher)
{
  if (!(*mode_request_pub_.at(part) == publisher)) {
    mode_inference_->update_target(part, StateAndMode(State::PRIMARY_STATE_ACTIVE, mode));
  }
}

void
ModeManager::read_initial_observations()
{
  for (auto & entry : initial_observations_) {
    const auto & node = entry.first;
    auto & observation = entry.second;
    if (observation.poll_state) {
      if (observation.poll_state()) {
        observation.poll_state = {};
      }
    } else if (!observation.state_received && observation.state_client->service_is_ready()) {
      observation.poll_state = poll_response(
        observation.state_client, std::make_shared<GetState::Request>(),
        [this, node, &observation](GetState::Response::SharedPtr response) {
          if (response && !observation.state_received) {
            observe_state(node, response->current_state.id);
          }
        });
    }

    if (observation.poll_parameters) {
      if (observation.poll_parameters()) {
        observation.poll_parameters = {};
      }
    }
    if (!observation.poll_parameters && !observation.parameters_received &&
      observation.parameter_client->service_is_ready())
    {
      auto request = std::make_shared<GetParameters::Request>();
      request->names = observation.parameter_names;
      observation.poll_parameters = poll_response(
        observation.parameter_client, request,
        [this, node, &observation, revision = observation.parameter_revision](
          GetParameters::Response::SharedPtr response)
        {
          if (!response || response->values.size() != observation.parameter_names.size() ||
          revision != observation.parameter_revision)
          {
            return;
          }
          for (size_t i = 0; i < response->values.size(); ++i) {
            rclcpp::Parameter parameter(
              observation.parameter_names[i], rclcpp::ParameterValue(response->values[i]));
            mode_inference_->update_param(node, parameter);
          }
          observation.parameters_received = true;
        });
    }
  }
}

void
ModeManager::on_get_state(
  const std::string & system,
  std::shared_ptr<GetState::Response> response)
{
  // TODO(anordman): to be on the safe side, don't use the node name from
  //       the request, but bind it to the callback instead
  RCLCPP_INFO(this->get_logger(), "-> callback get_state of %s", system.c_str());
  try {
    auto stateAndMode = this->mode_inference_->infer(system);
    if (stateAndMode.state == 0) {
      response->current_state.id = State::PRIMARY_STATE_UNCONFIGURED;
      response->current_state.label = "unconfigured";
    } else {
      response->current_state.id = stateAndMode.state;
      response->current_state.label = state_label_(stateAndMode.state);
    }
  } catch (std::exception & ex) {
    response->current_state.id = State::PRIMARY_STATE_UNKNOWN;
    response->current_state.label = "unknown";
  }
  RCLCPP_INFO(
    this->get_logger(),
    " state %s(%d)",
    response->current_state.label.c_str(),
    response->current_state.id);
}

void
ModeManager::on_get_available_states(
  const std::string & system,
  std::shared_ptr<GetAvailableStates::Response> response)
{
  // TODO(anordman): to be on the safe side, don't use the node name from
  //       the request, but bind it to the callback instead
  RCLCPP_INFO(
    this->get_logger(),
    "-> callback get_available_states of %s",
    system.c_str());

  // TODO(anordman): Don't hard-code: Which are the available states for systems, though?
  State inactive;
  inactive.id = State::PRIMARY_STATE_INACTIVE;
  inactive.label = "inactive";
  response->available_states.push_back(inactive);
  State active;
  active.id = State::PRIMARY_STATE_ACTIVE;
  active.label = "active";
  response->available_states.push_back(active);
}

void
ModeManager::on_get_mode(
  const std::string & node_name,
  std::shared_ptr<system_modes_msgs::srv::GetMode::Response> response)
{
  // TODO(anordman): to be on the safe side, don't use the node name from
  //       the request, but bind it to the callback instead
  RCLCPP_INFO(this->get_logger(), "-> callback get_mode of %s", node_name.c_str());
  try {
    auto stateAndMode = this->mode_inference_->infer(node_name);
    response->current_mode = stateAndMode.mode;
  } catch (std::exception & ex) {
    response->current_mode = "unknown";
  }
  RCLCPP_INFO(this->get_logger(), " mode %s", response->current_mode.c_str());
}

void
ModeManager::on_get_available_modes(
  const std::string & node_name,
  std::shared_ptr<GetAvailableModes::Response> response)
{
  // TODO(anordman): to be on the safe side, don't use the node name from
  //       the request, but bind it to the callback instead
  RCLCPP_INFO(
    this->get_logger(),
    "-> callback get_available_modes of %s",
    node_name.c_str());
  try {
    response->available_modes = mode_inference_->get_available_modes(node_name);
  } catch (std::exception & ex) {
    RCLCPP_INFO(this->get_logger(), " unknown");
  }
}

void
ModeManager::change_state(const std::string & part, unsigned int transition, ChangeResult respond)
{
  ChangeRequest request;
  try {
    plan_state(request, part, transition);
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "State change for %s rejected: %s", part.c_str(), error.what());
    if (respond) {
      respond(false);
    }
    return;
  }
  request.respond = std::move(respond);
  if (changes_.empty()) {
    change_timer_->reset();
  }
  changes_.push_back(std::move(request));
}

void
ModeManager::change_mode(const std::string & part, const std::string & mode, ChangeResult respond)
{
  ChangeRequest request;
  try {
    plan_mode(request, part, mode);
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "Mode change for %s rejected: %s", part.c_str(), error.what());
    if (respond) {
      respond(false);
    }
    return;
  }
  request.respond = std::move(respond);
  if (changes_.empty()) {
    change_timer_->reset();
  }
  changes_.push_back(std::move(request));
}

void
ModeManager::plan_state(
  ChangeRequest & request, const std::string & part, unsigned int transition, bool optional)
{
  const auto goal = goal_state_(transition);
  Change change{part, transition, "", optional};
  request.notifications.push_back(change);
  if (state_change_clients_.count(part)) {
    request.commands.push_back(change);
  } else if (goal == State::PRIMARY_STATE_ACTIVE) {
    plan_mode(request, part, DEFAULT_MODE);
  } else {
    for (const auto & child : mode_inference_->get_all_parts_of(part)) {
      plan_state(request, child, transition, optional);
    }
  }
}

void
ModeManager::plan_mode(
  ChangeRequest & request, const std::string & part, const std::string & mode)
{
  const auto target = mode_inference_->get_mode(part, mode);
  if (!target) {
    throw std::invalid_argument("Unknown mode " + mode + " of " + part);
  }

  Change change{part, 0, mode};
  request.notifications.push_back(change);
  if (param_change_clients_.count(part)) {
    request.commands.push_back(change);
    return;
  }
  for (const auto & child : target->get_parts()) {
    const auto desired = target->get_part_mode(child);
    if (desired.state != State::PRIMARY_STATE_ACTIVE) {
      plan_state(request, child, Transition::TRANSITION_DEACTIVATE, true);
    } else {
      if (state_change_clients_.count(child)) {
        plan_state(request, child, Transition::TRANSITION_ACTIVATE, true);
      }
      plan_mode(request, child, desired.mode.empty() ? DEFAULT_MODE : desired.mode);
    }
  }
}

void
ModeManager::process_changes()
{
  if (changes_.empty()) {
    return;
  }
  auto & request = changes_.front();
  if (request.poll) {
    if (!request.poll()) {
      return;
    }
    if (!request.accepted) {
      complete_change(false);
      return;
    }
    request.poll = {};
    if (!request.forward_after_probe) {
      request.commands.pop_front();
      request.discovery_deadline = {};
    }
  }
  if (request.commands.empty()) {
    complete_change(true);
    return;
  }

  if (request.discovery_deadline == std::chrono::steady_clock::time_point{}) {
    request.discovery_deadline = std::chrono::steady_clock::now() + 2s;
  }
  bool sent = false;
  try {
    sent = send_change(request, request.commands.front());
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "Could not forward request: %s", error.what());
  }
  if (!sent) {
    complete_change(false);
  }
}

bool
ModeManager::send_change(ChangeRequest & request, const Change & change)
{
  const auto expired = std::chrono::steady_clock::now() >= request.discovery_deadline;
  const auto probe = !request.forward_after_probe;
  const auto & observation = initial_observations_.at(change.part);
  if (change.mode.empty()) {
    const auto & client = state_change_clients_.at(change.part);
    if (!client->service_is_ready()) {
      if (!expired) {
        return true;
      }
      // A regular node can participate in a system mode through parameters.
      if (!observation.state_received && !observation.state_client->service_is_ready() &&
        param_change_clients_.at(change.part)->service_is_ready())
      {
        request.commands.pop_front();
        request.discovery_deadline = {};
        return true;
      }
      return false;
    }
    if (probe && change.optional_transition && observation.state_client->service_is_ready()) {
      const auto goal = goal_state_(change.transition);
      request.poll = poll_response(
        observation.state_client, std::make_shared<GetState::Request>(),
        [&request, goal](GetState::Response::SharedPtr result) {
          request.accepted = static_cast<bool>(result);
          if (result) {
            const auto state = result->current_state.id;
            request.forward_after_probe = state != goal &&
            !(goal == State::PRIMARY_STATE_INACTIVE &&
            state == State::PRIMARY_STATE_UNCONFIGURED);
          }
        });
      return true;
    }
    request.forward_after_probe = false;
    auto message = std::make_shared<ChangeState::Request>();
    message->transition.id = change.transition;
    message->transition.label = transition_label_(change.transition);
    request.poll = poll_response(
      client, message, [&request](ChangeState::Response::SharedPtr result) {
        request.accepted = result && result->success;
      });
    return true;
  }

  const auto & client = param_change_clients_.at(change.part);
  if (!client->service_is_ready()) {
    return !expired;
  }

  const auto mode = mode_inference_->get_mode(change.part, change.mode);
  const auto parameters = mode->get_parameters();
  bool redundant = false;
  if (probe && request.notifications.size() == 1) {
    try {
      redundant = mode_inference_->get_or_infer(change.part).mode == change.mode;
    } catch (const std::runtime_error &) {
      // The parameters can still be set if the current mode is unknown.
    }
  }
  if (redundant && observation.parameter_client->service_is_ready()) {
    auto message = std::make_shared<GetParameters::Request>();
    for (const auto & parameter : parameters) {
      message->names.push_back(parameter.get_name());
    }
    request.poll = poll_response(
      observation.parameter_client, message,
      [&request, parameters](GetParameters::Response::SharedPtr result) {
        request.accepted = result && result->values.size() == parameters.size();
        if (request.accepted) {
          request.forward_after_probe = !std::equal(
            parameters.begin(), parameters.end(), result->values.begin(),
            [](const rclcpp::Parameter & parameter,
            const rcl_interfaces::msg::ParameterValue & observed) {
              return parameter.get_parameter_value() == rclcpp::ParameterValue(observed);
            });
        }
      });
    return true;
  }
  request.forward_after_probe = false;
  auto message = std::make_shared<SetParametersAtomically::Request>();
  for (const auto & parameter : parameters) {
    message->parameters.push_back(parameter.to_parameter_msg());
  }
  request.poll = poll_response(
    client, message,
    [this, &request, part = change.part](SetParametersAtomically::Response::SharedPtr result) {
      request.accepted = result && result->result.successful;
      if (result && !request.accepted) {
        RCLCPP_WARN(
          get_logger(), "Parameter change for %s rejected: %s",
          part.c_str(), result->result.reason.c_str());
      }
    });
  return true;
}

void
ModeManager::complete_change(bool success)
{
  auto request = std::move(changes_.front());
  changes_.pop_front();
  if (changes_.empty()) {
    change_timer_->cancel();
  }
  if (success) {
    for (const auto & change : request.notifications) {
      publish_change(change);
    }
  } else {
    RCLCPP_WARN(
      get_logger(), "Change for %s failed at %s",
      request.notifications.front().part.c_str(), request.commands.front().part.c_str());
  }
  if (request.respond) {
    request.respond(success);
  }
  if (changes_.empty() && deviation_pending_) {
    handle_system_deviation("change complete");
  }
}

void
ModeManager::publish_change(const Change & change)
{
  if (change.mode.empty()) {
    TransitionEvent info;
    const auto current = current_modes_.find(change.part);
    if (current != current_modes_.end()) {
      info.start_state.id = current->second.state;
      info.start_state.label = state_label_(info.start_state.id);
    }
    info.transition.id = change.transition;
    info.transition.label = transition_label_(change.transition);
    info.goal_state.id = goal_state_(change.transition);
    info.goal_state.label = state_label_(info.goal_state.id);
    mode_inference_->update_target(change.part, StateAndMode(info.goal_state.id, ""));
    state_request_pub_.at(change.part)->publish(info);
  } else {
    ModeEvent info;
    info.goal_mode.label = change.mode;
    current_modes_[change.part] = StateAndMode(State::PRIMARY_STATE_ACTIVE, change.mode);
    mode_inference_->update_target(change.part, current_modes_.at(change.part));
    mode_request_pub_.at(change.part)->publish(info);
  }
}

void
ModeManager::handle_system_deviation(const std::string &)
{
  if (!changes_.empty()) {
    deviation_pending_ = true;
    return;
  }
  deviation_pending_ = false;
  auto deviation = this->mode_inference_->get_deviation();
  if (deviation.empty()) {return;}

  // handle deviation
  for (auto const & dev : deviation) {
    RCLCPP_WARN(
      this->get_logger(),
      "Deviation detected in system or part '%s': should be %s, but is %s.",
      dev.first.c_str(),
      dev.second.first.as_string().c_str(),
      dev.second.second.as_string().c_str());

    auto rules = this->mode_handling_->get_rules_for(dev.first, dev.second.first);
    for (auto const & rule : rules) {
      try {
        auto part_actual = mode_inference_->get_or_infer(rule.part);
        if (rule.part_actual == part_actual) {
          RCLCPP_INFO(this->get_logger(), " applying rule %s...", rule.name.c_str());

          auto system_actual = mode_inference_->get_or_infer(rule.system);
          if (system_actual.state != rule.new_system_target.state) {
            // TODO(anordman): this is hacky and needs lifecycle servicing
            if ((system_actual.state == State::PRIMARY_STATE_ACTIVE ||
              system_actual.state == State::TRANSITION_STATE_ACTIVATING) &&
              rule.new_system_target.state == State::PRIMARY_STATE_INACTIVE)
            {
              change_state(rule.system, transition_id_("deactivate"));
            } else if (system_actual.state == State::PRIMARY_STATE_INACTIVE &&  // NOLINT
              rule.new_system_target.state == State::PRIMARY_STATE_ACTIVE)    // NOLINT
            {
              change_state(rule.system, transition_id_("activate"));
            }
            if (!rule.new_system_target.mode.empty()) {
              change_mode(rule.system, rule.new_system_target.mode);
            }
          } else {
            change_mode(rule.system, rule.new_system_target.mode);
          }
        }
      } catch (...) {
        // If we can't infer anything about the system, it's okay to wait
      }
    }
  }
}

void
ModeManager::publish_transitions()
{
  auto transitions = mode_inference_->infer_transitions();
  auto systems = mode_inference_->get_systems();

  for (auto dev = transitions.begin(); dev != transitions.end(); dev++) {
    auto part = dev->first;
    auto from = dev->second.first;
    auto to = dev->second.second;
    RCLCPP_DEBUG(
      this->get_logger(),
      "publish transition of %s from %s to %s.\n",
      part.c_str(), from.as_string().c_str(), to.as_string().c_str());

    if (std::find(systems.begin(), systems.end(), part) != systems.end() &&
      from.state != to.state)
    {
      auto info = std::make_shared<TransitionEvent>();
      info->start_state.id = from.state;
      info->start_state.label = state_label_(from.state);
      info->goal_state.id = to.state;
      info->goal_state.label = state_label_(to.state);
      this->transition_pub_[part]->publish(*info);
    }
    if (from.mode.compare(to.mode) != 0) {
      auto info = std::make_shared<ModeEvent>();
      info->start_mode.label = from.mode;
      info->goal_mode.label = to.mode;
      this->mode_transition_pub_[part]->publish(*info);
    }
  }
}

}  // namespace system_modes
