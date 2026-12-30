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
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition_event.hpp>

#include "system_modes/mode_manager.hpp"

using std::string;
using std::vector;
using std::function;
using std::shared_ptr;

using system_modes::ModeManager;
using system_modes_msgs::msg::ModeEvent;

using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::TransitionEvent;

using rcl_interfaces::msg::ParameterEvent;

shared_ptr<ModeManager> manager;

void transition_callback(
  const TransitionEvent::ConstSharedPtr msg,
  const string & node_name)
{
  manager->observe_state(node_name, msg->goal_state.id);
  manager->handle_system_deviation("transition");
}

void mode_change_callback(
  const ModeEvent::ConstSharedPtr msg,
  const string & node_name)
{
  try {
    // A mode event can arrive after the node was deactivated, so it must not
    // override a known state.
    manager->inference()->get(node_name);
  } catch (const std::runtime_error &) {
    manager->inference()->update_state(node_name, State::PRIMARY_STATE_ACTIVE);
  }
  manager->inference()->update_mode(node_name, msg->goal_mode.label.c_str());
  manager->handle_system_deviation("mode change");
}

void transition_request_callback(
  TransitionEvent::ConstSharedPtr msg, const rclcpp::MessageInfo & info, const string & part)
{
  manager->observe_state_request(
    part, msg->goal_state.id,
    info.get_rmw_message_info().publisher_gid);
}

void mode_request_callback(
  ModeEvent::ConstSharedPtr msg, const rclcpp::MessageInfo & info, const string & part)
{
  manager->observe_mode_request(
    part, msg->goal_mode.label, info.get_rmw_message_info().publisher_gid);
}

void
parameter_event_callback(const ParameterEvent::ConstSharedPtr event)
{
  for (auto p : event->new_parameters) {
    auto param = rclcpp::Parameter::from_parameter_msg(p);
    manager->observe_parameter(event->node, param);
  }
  for (auto p : event->changed_parameters) {
    auto param = rclcpp::Parameter::from_parameter_msg(p);
    manager->observe_parameter(event->node, param);
  }
  for (auto p : event->deleted_parameters) {
    auto param = rclcpp::Parameter::from_parameter_msg(p);
    manager->observe_parameter(event->node, param);
  }
  manager->handle_system_deviation("parameter event");
}

int main(int argc, char * argv[])
{
  using namespace std::placeholders;

  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);

  try {
    manager = std::make_shared<ModeManager>();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("mode_manager"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  vector<shared_ptr<rclcpp::Subscription<TransitionEvent>>>
  state_sub_;
  vector<shared_ptr<rclcpp::Subscription<ModeEvent>>> mode_sub_;

  vector<shared_ptr<rclcpp::Subscription<TransitionEvent>>>
  state_request_sub_;
  vector<shared_ptr<rclcpp::Subscription<ModeEvent>>>
  mode_request_sub_;

  // Subscribe to lifecycle messages of each node
  for (auto node : manager->inference()->get_nodes()) {
    string lifecycle_topic = "/" + node + "/transition_event";
    string mode_topic = "/" + node + "/mode_event";

    // Callback for lifecycle transitions
    function<void(TransitionEvent::ConstSharedPtr)> state_callback =
      bind(transition_callback, _1, node);
    auto state_sub = manager->create_subscription<TransitionEvent>(
      lifecycle_topic,
      rclcpp::SystemDefaultsQoS(),
      state_callback);
    state_sub_.push_back(state_sub);

    // Callback for mode transitions
    function<void(ModeEvent::ConstSharedPtr)> mode_callback =
      bind(mode_change_callback, _1, node);
    auto mode_sub = manager->create_subscription<ModeEvent>(
      mode_topic,
      rclcpp::SystemDefaultsQoS(),
      mode_callback);
    mode_sub_.push_back(mode_sub);
  }

  for (const auto & part : manager->inference()->get_all_parts()) {
    auto state_sub = manager->create_subscription<TransitionEvent>(
      "/" + part + "/transition_request_info", rclcpp::SystemDefaultsQoS(),
      [part](TransitionEvent::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        transition_request_callback(msg, info, part);
      });
    state_request_sub_.push_back(state_sub);

    auto mode_sub = manager->create_subscription<ModeEvent>(
      "/" + part + "/mode_request_info", rclcpp::SystemDefaultsQoS(),
      [part](ModeEvent::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        mode_request_callback(msg, info, part);
      });
    mode_request_sub_.push_back(mode_sub);
  }

  // Listen for parameter changes
  auto param_sub = manager->create_subscription<ParameterEvent>(
    "/parameter_events",
    rclcpp::ParameterEventsQoS(),
    parameter_event_callback);

  rclcpp::executors::SingleThreadedExecutor exe;
  exe.add_node(manager);
  exe.spin();

  rclcpp::shutdown();

  return 0;
}
