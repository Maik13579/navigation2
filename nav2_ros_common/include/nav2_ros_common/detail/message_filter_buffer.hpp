// Copyright (c) 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#ifndef NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_
#define NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_

#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/timer.hpp"
#include "tf2_ros/buffer.hpp"

namespace nav2::detail
{

// A canceled wall timer is woken on demand, in the consumer's callback group.
class MessageFilterDispatch
{
public:
  explicit MessageFilterDispatch(std::size_t capacity)
  : capacity_(capacity) {}

  void setTimer(const rclcpp::TimerBase::SharedPtr & timer)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_ = timer;
  }

  std::size_t generation()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return generation_;
  }

  void enqueue(std::size_t generation, std::function<void()> callback)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto timer = timer_.lock();
    if (!timer || generation != generation_ || overflow_) {
      return;
    }
    if (queue_.size() == capacity_) {
      // Discard the pending scans together with their completions on the consumer's executor.
      queue_.clear();
      overflow_ = true;
    } else {
      queue_.push_back(std::move(callback));
    }
    timer->reset();
  }

  std::pair<std::function<void()>, bool> take()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::function<void()> callback;
    if (!queue_.empty()) {
      callback = std::move(queue_.front());
      queue_.pop_front();
    }
    if (queue_.empty()) {
      if (auto timer = timer_.lock()) {
        timer->cancel();
      }
    }
    return {std::move(callback), std::exchange(overflow_, false)};
  }

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    queue_.clear();
    overflow_ = false;
    if (auto timer = timer_.lock()) {
      timer->cancel();
    }
  }

private:
  std::mutex mutex_;
  std::deque<std::function<void()>> queue_;
  std::weak_ptr<rclcpp::TimerBase> timer_;
  std::size_t capacity_;
  std::size_t generation_{0};
  bool overflow_{false};
};

// This adapter shares the transform cache, with a separate completion queue per filter.
class MessageFilterBuffer : public tf2::BufferCoreInterface, public tf2_ros::AsyncBufferInterface
{
public:
  MessageFilterBuffer(
    tf2_ros::Buffer::SharedPtr buffer, std::shared_ptr<MessageFilterDispatch> dispatch)
  : buffer_(std::move(buffer)), dispatch_(std::move(dispatch)) {}

  void clear() override {buffer_->clear();}

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const std::string & source,
    const tf2::TimePoint & time) const override
  {
    return buffer_->lookupTransform(target, source, time);
  }

  geometry_msgs::msg::TransformStamped lookupTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed) const override
  {
    return buffer_->lookupTransform(target, target_time, source, source_time, fixed);
  }

  bool canTransform(
    const std::string & target, const std::string & source, const tf2::TimePoint & time,
    std::string * error) const override
  {
    return buffer_->canTransform(target, source, time, error);
  }

  bool canTransform(
    const std::string & target, const tf2::TimePoint & target_time,
    const std::string & source, const tf2::TimePoint & source_time,
    const std::string & fixed, std::string * error) const override
  {
    return buffer_->canTransform(target, target_time, source, source_time, fixed, error);
  }

  std::vector<std::string> getAllFrameNames() const override {return buffer_->getAllFrameNames();}

  tf2_ros::TransformStampedFuture waitForTransform(
    const std::string & target, const std::string & source, const tf2::TimePoint & time,
    const tf2::Duration & timeout, tf2_ros::TransformReadyCallback callback) override
  {
    if (!dispatch_) {
      return buffer_->waitForTransform(target, source, time, timeout, std::move(callback));
    }
    return buffer_->waitForTransform(
      target, source, time, timeout,
      [dispatch = std::weak_ptr<MessageFilterDispatch>(dispatch_),
      generation = dispatch_->generation(), callback = std::move(callback)](
        const tf2_ros::TransformStampedFuture & future) {
        if (auto queue = dispatch.lock()) {
          queue->enqueue(generation, [callback, future]() {callback(future);});
        }
      });
  }

  void cancel(const tf2_ros::TransformStampedFuture & future) override {buffer_->cancel(future);}

private:
  tf2_ros::Buffer::SharedPtr buffer_;
  std::shared_ptr<MessageFilterDispatch> dispatch_;
};

}  // namespace nav2::detail

#endif  // NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_
