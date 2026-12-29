// Copyright (c) 2021 - for information on the respective copyright owner
// see the NOTICE file and/or the repository https://github.com/microros/system_modes
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//   http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>

#include "system_modes/modefiles.h"
#include "system_modes/mode_manager.hpp"

using system_modes::ModeManager;
using system_modes::StateAndMode;
using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;
using lifecycle_msgs::msg::TransitionEvent;
using namespace std::chrono_literals;

TEST(TestModeManager, initialization) {
  ModeManager * manager;

  EXPECT_THROW(manager = new ModeManager(), std::invalid_argument);

  (void) manager;
}

class TestableModeManager : public ModeManager
{
public:
  using ModeManager::change_mode;

  void change_part_state(const std::string & part, unsigned int transition) override
  {
    part_state_requests.emplace_back(part, transition);
    ModeManager::change_part_state(part, transition);
  }

  void change_part_mode(const std::string & part, const std::string & mode) override
  {
    part_mode_requests.emplace_back(part, mode);
    ModeManager::change_part_mode(part, mode);
  }

  bool change_state(
    const std::string & part, unsigned int transition, bool transitive = true) override
  {
    state_requests.emplace_back(part, transition);
    return ModeManager::change_state(part, transition, transitive);
  }

  std::vector<std::pair<std::string, unsigned int>> state_requests;
  std::vector<std::pair<std::string, unsigned int>> part_state_requests;
  std::vector<std::pair<std::string, std::string>> part_mode_requests;
};

class TestModeManagerRequests : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const std::string parameter = "modelfile:=" + modelfile();
    const char * args[] = {"test_mode_manager", "--ros-args", "-p", parameter.c_str()};
    rclcpp::init(4, args);
    manager = std::make_shared<TestableModeManager>();
  }

  void TearDown() override
  {
    manager.reset();
    rclcpp::shutdown();
  }

  virtual std::string modelfile() const {return MODE_FILE_RULES;}

  std::shared_ptr<TestableModeManager> manager;
};

class TestModeManagerNestedRequests : public TestModeManagerRequests
{
protected:
  std::string modelfile() const override {return MODE_FILE_NESTED;}
};

TEST_F(TestModeManagerRequests, state_request_start_state) {
  // Request different modes before sending state transitions.
  ASSERT_TRUE(manager->change_mode("system", "AA"));
  ASSERT_TRUE(manager->change_mode("system", "BB"));
  ASSERT_TRUE(manager->change_mode("part0", "FOO"));
  ASSERT_TRUE(manager->change_mode("part0", "BAR"));

  auto system_sub = manager->create_subscription<TransitionEvent>(
    "system/transition_request_info", 1, [](TransitionEvent::ConstSharedPtr) {});
  auto part_sub = manager->create_subscription<TransitionEvent>(
    "part0/transition_request_info", 1, [](TransitionEvent::ConstSharedPtr) {});

  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (system_sub->get_publisher_count() == 0 || part_sub->get_publisher_count() == 0) {
    ASSERT_LT(std::chrono::steady_clock::now(), deadline);
    std::this_thread::sleep_for(10ms);
  }

  ASSERT_TRUE(manager->change_state("system", Transition::TRANSITION_DEACTIVATE, false));
  manager->change_part_state("part0", Transition::TRANSITION_DEACTIVATE);

  const auto context = manager->get_node_base_interface()->get_context();
  TransitionEvent system_event;
  ASSERT_TRUE(rclcpp::wait_for_message(system_event, system_sub, context, 5s));
  EXPECT_EQ(State::PRIMARY_STATE_ACTIVE, system_event.start_state.id);
  EXPECT_EQ("active", system_event.start_state.label);

  TransitionEvent part_event;
  ASSERT_TRUE(rclcpp::wait_for_message(part_event, part_sub, context, 5s));
  EXPECT_EQ(State::PRIMARY_STATE_ACTIVE, part_event.start_state.id);
  EXPECT_EQ("active", part_event.start_state.label);
}

TEST_F(TestModeManagerRequests, rule_deactivates_only_active_or_activating_system) {
  auto inference = manager->inference();
  inference->update_target("system", StateAndMode(State::PRIMARY_STATE_ACTIVE, "AA"));
  inference->update("part1", StateAndMode(State::PRIMARY_STATE_INACTIVE, ""));
  inference->update("part0", StateAndMode(State::TRANSITION_STATE_ERRORPROCESSING, ""));

  ASSERT_EQ(State::TRANSITION_STATE_ERRORPROCESSING, inference->infer("system").state);
  manager->handle_system_deviation("test");
  EXPECT_TRUE(manager->state_requests.empty());

  inference->update("part0", StateAndMode(State::PRIMARY_STATE_ACTIVE, "FOO"));

  ASSERT_EQ(State::TRANSITION_STATE_ACTIVATING, inference->infer("system").state);
  manager->handle_system_deviation("test");
  ASSERT_EQ(1u, manager->state_requests.size());
  EXPECT_EQ("system", manager->state_requests.front().first);
  EXPECT_EQ(Transition::TRANSITION_DEACTIVATE, manager->state_requests.front().second);
}

TEST_F(TestModeManagerNestedRequests, mode_change_requests_only_mode_of_sub_system) {
  ASSERT_TRUE(manager->change_mode("robot", "HEAVY"));

  // The activation of a sub-system would request its default mode
  const std::vector<std::pair<std::string, unsigned int>> state_requests =
  {{"part2", Transition::TRANSITION_ACTIVATE}};
  EXPECT_EQ(state_requests, manager->part_state_requests);

  const std::vector<std::pair<std::string, std::string>> mode_requests =
  {{"part2", "STRONG"}, {"system", "AA"}};
  EXPECT_EQ(mode_requests, manager->part_mode_requests);
}
