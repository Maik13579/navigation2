// Copyright (c) 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#ifndef NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_
#define NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_

#include <chrono>
#include <cstddef>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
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
  struct Wait
  {
    std::size_t id;
    std::size_t generation;
  };

  explicit MessageFilterDispatch(std::size_t capacity)
  : capacity_(capacity) {}

  void setTimer(const rclcpp::TimerBase::SharedPtr & timer)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    timer_ = timer;
  }

  void setCapacity(std::size_t capacity)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    capacity_ = capacity;
    while (capacity_ != 0 && queue_.size() > capacity_) {
      queue_.pop_front();
    }
  }

  Wait beginWait()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return {next_wait_id_++, generation_};
  }

  bool trackPending(Wait wait, const tf2_ros::TransformStampedFuture & future)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // TF can resolve the wait before waitForTransform returns.
    if (future.wait_for(std::chrono::seconds::zero()) == std::future_status::ready) {
      return true;
    }
    if (wait.generation != generation_) {
      return false;
    }
    pending_.emplace(wait.id, future);
    return true;
  }

  void enqueue(Wait wait, std::function<void()> callback)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (wait.generation != generation_) {
      return;
    }
    pending_.erase(wait.id);
    auto timer = timer_.lock();
    if (!timer) {
      return;
    }
    if (capacity_ != 0 && queue_.size() == capacity_) {
      queue_.pop_front();
    }
    queue_.push_back(std::move(callback));
    timer->reset();
  }

  std::function<void()> take()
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
    return callback;
  }

  auto clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    queue_.clear();
    if (auto timer = timer_.lock()) {
      timer->cancel();
    }
    return std::exchange(pending_, {});
  }

private:
  std::mutex mutex_;
  std::deque<std::function<void()>> queue_;
  std::unordered_map<std::size_t, tf2_ros::TransformStampedFuture> pending_;
  std::weak_ptr<rclcpp::TimerBase> timer_;
  std::size_t capacity_;
  std::size_t generation_{0};
  std::size_t next_wait_id_{0};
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
    const auto wait = dispatch_->beginWait();
    auto future = buffer_->waitForTransform(
      target, source, time, timeout,
      [dispatch = std::weak_ptr<MessageFilterDispatch>(dispatch_), wait,
      callback = std::move(callback)](
        const tf2_ros::TransformStampedFuture & resolved) {
        if (auto queue = dispatch.lock()) {
          queue->enqueue(wait, [callback, resolved]() {callback(resolved);});
        }
      });
    if (!dispatch_->trackPending(wait, future)) {
      buffer_->cancel(future);
    }
    // Handle zero skips the TF2 filter's future map. The dispatch owns cancellation,
    // so evicting a ready completion leaves no future for the base callback to erase.
    future.setHandle(0);
    return future;
  }

  void setDispatchCapacity(std::size_t capacity)
  {
    dispatch_->setCapacity(capacity);
  }

  void clearWaits()
  {
    if (dispatch_) {
      // Cancel without holding the dispatch mutex. TF can call enqueue while cancel waits.
      for (const auto & entry : dispatch_->clear()) {
        buffer_->cancel(entry.second);
      }
    }
  }

  void cancel(const tf2_ros::TransformStampedFuture & future) override {buffer_->cancel(future);}

private:
  tf2_ros::Buffer::SharedPtr buffer_;
  std::shared_ptr<MessageFilterDispatch> dispatch_;
};

}  // namespace nav2::detail

#endif  // NAV2_ROS_COMMON__DETAIL__MESSAGE_FILTER_BUFFER_HPP_
