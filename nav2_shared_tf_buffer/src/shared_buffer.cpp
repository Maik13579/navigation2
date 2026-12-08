// Copyright (c) 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "nav2_shared_tf_buffer/shared_buffer.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "tf2_ros/create_timer_ros.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace nav2_shared_tf_buffer
{
namespace
{

std::string topic_from_environment(const char * variable, const char * fallback)
{
  const auto * value = std::getenv(variable);
  if (!value || !*value) {
    return fallback;
  }
  if (value[0] != '/') {
    throw std::invalid_argument(std::string(variable) + " must be an absolute ROS topic");
  }
  return value;
}

struct ListenerRuntime
{
  ListenerRuntime(
    const rclcpp::Context::SharedPtr & context, bool use_sim_time,
    const std::string & clock_topic)
  {
    rclcpp::NodeOptions options;
    options.context(context).use_global_arguments(false);
    options.start_parameter_services(false).start_parameter_event_publisher(false);
    options.append_parameter_override("use_sim_time", use_sim_time);
    const auto tf_topic = topic_from_environment("NAV2_SHARED_TF_BUFFER_TF_TOPIC", "/tf");
    const auto tf_static_topic =
      topic_from_environment("NAV2_SHARED_TF_BUFFER_TF_STATIC_TOPIC", "/tf_static");
    options.arguments(
      {"--ros-args", "-r", "/tf:=" + tf_topic, "-r", "/tf_static:=" + tf_static_topic,
        "-r", "/clock:=" + clock_topic});
    const auto name = "nav2_shared_tf_buffer_" +
      std::to_string(reinterpret_cast<std::uintptr_t>(this));
    node = std::make_shared<rclcpp::Node>(name, options);
    buffer = std::make_unique<tf2_ros::Buffer>(node->get_clock());
#if RCLCPP_VERSION_MAJOR >= 30
    buffer->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(*node));
    listener = std::make_unique<tf2_ros::TransformListener>(*buffer, *node, false);
#else
    buffer->setCreateTimerInterface(std::make_shared<tf2_ros::CreateTimerROS>(
        node->get_node_base_interface(), node->get_node_timers_interface()));
    listener = std::make_unique<tf2_ros::TransformListener>(*buffer, node, false);
#endif
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor->add_node(node);
    buffer->setUsingDedicatedThread(true);
  }

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<tf2_ros::Buffer> buffer;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::atomic<bool> stopping{false};
};

struct SharedBuffer
{
  SharedBuffer(
    const rclcpp::Context::SharedPtr & context, bool simulation_clock,
    const std::string & clock_source)
  : runtime(std::make_shared<ListenerRuntime>(context, simulation_clock, clock_source)),
    use_sim_time(simulation_clock),
    clock_topic(clock_source),
    worker([state = runtime, context]() {
        try {
          while (!state->stopping.load() && context->is_valid()) {
            // A finite wait also covers cancellation between two spin_once() calls.
            state->executor->spin_once(std::chrono::milliseconds(100));
          }
        } catch (const std::exception & error) {
          RCLCPP_ERROR(state->node->get_logger(), "Shared TF executor stopped: %s", error.what());
        }
        state->stopping.store(true);
      }) {}

  ~SharedBuffer()
  {
    runtime->stopping.store(true);
    try {
      runtime->executor->cancel();
    } catch (const std::exception &) {
      // The bounded spin wait still lets the worker exit if the context has shut down.
    }
    if (worker.get_id() == std::this_thread::get_id()) {
      // A TF callback can release the last buffer reference. The worker keeps its state alive.
      worker.detach();
    } else {
      worker.join();
    }
  }

  std::shared_ptr<ListenerRuntime> runtime;
  bool use_sim_time;
  std::string clock_topic;
  std::thread worker;
};

}  // namespace

bool enabled()
{
  const char * value = std::getenv("NAV2_USE_SHARED_TF_BUFFER");
  return value && (std::string_view(value) == "true" || std::string_view(value) == "1");
}

std::shared_ptr<tf2_ros::Buffer> acquire(
  const rclcpp::Context::SharedPtr & context, bool use_sim_time, const std::string & clock_topic)
{
  if (!enabled()) {
    return {};
  }
  // The registry is defined in this shared library so composed plugins use the same instance.
  static std::mutex mutex;
  static std::weak_ptr<SharedBuffer> instance;
  std::shared_ptr<SharedBuffer> owner;
  {
    std::lock_guard<std::mutex> lock(mutex);
    owner = instance.lock();
    if (!owner) {
      owner = std::make_shared<SharedBuffer>(context, use_sim_time, clock_topic);
      instance = owner;
    }
  }
  if (owner->runtime->node->get_node_base_interface()->get_context() != context ||
    owner->use_sim_time != use_sim_time || owner->clock_topic != clock_topic ||
    owner->runtime->stopping.load())
  {
    return {};
  }
  return std::shared_ptr<tf2_ros::Buffer>(owner, owner->runtime->buffer.get());
}

}  // namespace nav2_shared_tf_buffer
