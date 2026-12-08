// Copyright (c) 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#ifndef NAV2_SHARED_TF_BUFFER__SHARED_BUFFER_HPP_
#define NAV2_SHARED_TF_BUFFER__SHARED_BUFFER_HPP_

#include <memory>
#include <string>

#include "rclcpp/context.hpp"
#include "tf2_ros/buffer.hpp"

namespace nav2_shared_tf_buffer
{

bool enabled();

/**
 * @brief Acquire the opt-in shared TF buffer and retain its listener and executor.
 * @return An empty pointer when sharing is disabled or the live buffer uses a different clock
 *   or context. The caller can then create a private buffer.
 */
std::shared_ptr<tf2_ros::Buffer> acquire(
  const rclcpp::Context::SharedPtr & context, bool use_sim_time, const std::string & clock_topic);

}  // namespace nav2_shared_tf_buffer

#endif  // NAV2_SHARED_TF_BUFFER__SHARED_BUFFER_HPP_
