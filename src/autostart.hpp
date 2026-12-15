/*
 * Copyright (c) 2018, Locus Robotics
 * Copyright (c) 2019, Steve Macenski
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following
 * disclaimer in the documentation and/or other materials provided
 * with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its
 * contributors may be used to endorse or promote products derived
 * from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef AUTOSTART_HPP_
#define AUTOSTART_HPP_

#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace robot_localization
{

/**
 * @brief Configures and activates the node if its autostart parameter is set
 *
 * @return false if the node was to start but did not become active
 */
inline bool autostart(rclcpp_lifecycle::LifecycleNode & node)
{
  if (!node.declare_parameter("autostart", false)) {
    RCLCPP_INFO(
      node.get_logger(),
      "Lifecycle node initialized; use lifecycle transitions to configure/activate.");
    return true;
  }

  using lifecycle_msgs::msg::State;
  if (node.configure().id() == State::PRIMARY_STATE_INACTIVE &&
    node.activate().id() == State::PRIMARY_STATE_ACTIVE)
  {
    return true;
  }
  RCLCPP_FATAL(node.get_logger(), "Could not configure and activate the node");
  return false;
}

}  // namespace robot_localization

#endif  // AUTOSTART_HPP_
