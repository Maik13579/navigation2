// Copyright (c) 2025 Open Navigation LLC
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

#ifndef NAV2_ROS_COMMON__MESSAGE_FILTER_HPP_
#define NAV2_ROS_COMMON__MESSAGE_FILTER_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/create_timer.hpp"
#include "rclcpp/version.h"
#include "nav2_ros_common/tf_manager.hpp"
#include "nav2_ros_common/detail/message_filter_buffer.hpp"

#include "tf2/time.hpp"
#include "tf2_ros/message_filter.hpp"

namespace nav2
{

/**
 * @brief Nav2 type wrapper for tf2_ros::MessageFilter
 */
template<typename MessageT>
struct MessageFilter : tf2_ros::MessageFilter<MessageT, detail::MessageFilterBuffer>
{
  using Base = tf2_ros::MessageFilter<MessageT, detail::MessageFilterBuffer>;
  using Base::Base;
  using SharedPtr = std::shared_ptr<MessageFilter<MessageT>>;

  void setDispatch(
    detail::MessageFilterBuffer & buffer, rclcpp::TimerBase::SharedPtr timer)
  {
    dispatch_buffer_ = &buffer;
    timer_ = std::move(timer);
  }

  void clear() override
  {
    if (dispatch_buffer_) {
      dispatch_buffer_->clearWaits();
    }
    Base::clear();
  }

  void setQueueSize(uint32_t queue_size) override
  {
    Base::setQueueSize(queue_size);
    if (dispatch_buffer_) {
      dispatch_buffer_->setDispatchCapacity(2 * static_cast<std::size_t>(queue_size));
    }
  }

private:
  detail::MessageFilterBuffer * dispatch_buffer_{nullptr};
  rclcpp::TimerBase::SharedPtr timer_;
};

/**
 * @brief Create a message filter for transform-aware message subscription
 * @param sub Subscriber to filter
 * @param tf_manager Transform manager reference
 * @param target_frame Target frame for transforms
 * @param queue_size Queue size for the filter
 * @param node Pointer-like node (shared_ptr or raw pointer)
 * @param tolerance Transform tolerance in seconds
 * @return Shared pointer to the MessageFilter
 */
template<typename MessageT, typename SubscriberT, typename NodeT>
inline typename nav2::MessageFilter<MessageT>::SharedPtr create_message_filter(
  SubscriberT & sub, nav2::TransformManager & tf_manager,
  const std::string & target_frame, uint32_t queue_size,
  const NodeT & node, double tolerance)
{
  using Filter = nav2::MessageFilter<MessageT>;
  std::shared_ptr<detail::MessageFilterDispatch> dispatch;
  if (tf_manager.usesSharedBuffer()) {
    dispatch = std::make_shared<detail::MessageFilterDispatch>(
      2 * static_cast<std::size_t>(queue_size));
  }
  auto buffer = std::make_shared<detail::MessageFilterBuffer>(tf_manager.getRawBuffer(), dispatch);
  // The buffer must outlive the TF message filter's base destructor.
  auto delete_filter = [buffer](Filter * filter) mutable {
      buffer->clearWaits();
      delete filter;
      buffer.reset();
    };
#if RCLCPP_VERSION_GTE(30, 0, 0)
  auto filter = typename Filter::SharedPtr(
    new Filter(
      *buffer, target_frame, queue_size, *node,
      tf2::durationFromSec(tolerance)), delete_filter);
#else
  auto filter = typename Filter::SharedPtr(
    new Filter(
      *buffer, target_frame, queue_size,
      node->get_node_logging_interface(), node->get_node_clock_interface(),
      tf2::durationFromSec(tolerance)), delete_filter);
#endif
  if (dispatch) {
    // Keep the filter alive for the entire completion, including the consumer's callback.
    auto timer = rclcpp::create_wall_timer(
      std::chrono::nanoseconds(1),
      [weak_filter = std::weak_ptr<Filter>(filter), dispatch]() {
        if (auto active = weak_filter.lock()) {
          if (auto callback = dispatch->take()) {
            callback();
          }
        }
      }, tf_manager.getCallbackGroup(), node->get_node_base_interface().get(),
      node->get_node_timers_interface().get(), false);
    dispatch->setTimer(timer);
    filter->setDispatch(*buffer, timer);
  }
  filter->connectInput(sub);
  return filter;
}

}  // namespace nav2

#endif  // NAV2_ROS_COMMON__MESSAGE_FILTER_HPP_
