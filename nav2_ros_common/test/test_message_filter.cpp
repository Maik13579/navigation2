// Copyright (c) 2026 Open Navigation LLC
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

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/message_filter.hpp"
#include "rcutils/env.h"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

TEST(MessageFilterTest, PendingScanCanBeDestroyedAfterManager)
{
  auto node = std::make_shared<nav2::LifecycleNode>("message_filter_cleanup_test");
  auto manager = nav2::create_transform_manager(node);
  std::weak_ptr<nav2::TransformManager> weak_manager = manager;
  std::weak_ptr<tf2_ros::Buffer> weak_buffer = manager->getRawBuffer();
  message_filters::SimpleFilter<sensor_msgs::msg::LaserScan> input;
  auto filter = nav2::create_message_filter<sensor_msgs::msg::LaserScan>(
    input, *manager, "odom", 10, node, 30.0);
  std::weak_ptr<nav2::MessageFilter<sensor_msgs::msg::LaserScan>> weak_filter = filter;

  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.frame_id = "missing_sensor";
  scan->header.stamp = node->now();
  std::weak_ptr<sensor_msgs::msg::LaserScan> weak_scan = scan;
  filter->add(scan);
  scan.reset();
  ASSERT_FALSE(weak_scan.expired());

  manager.reset();
  EXPECT_TRUE(weak_manager.expired());
  ASSERT_FALSE(weak_buffer.expired());
  EXPECT_FALSE(weak_scan.expired());

  // The base destructor must still be able to cancel the pending TF request.
  filter.reset();
  EXPECT_TRUE(weak_filter.expired());
  EXPECT_TRUE(weak_scan.expired());
  EXPECT_TRUE(weak_buffer.expired());
}

TEST(MessageFilterTest, BufferSurvivesUntilLastFilterIsDestroyed)
{
  auto node = std::make_shared<nav2::LifecycleNode>("shared_message_filter_cleanup_test");
  auto manager = nav2::create_transform_manager(node);
  std::weak_ptr<tf2_ros::Buffer> weak_buffer = manager->getRawBuffer();
  message_filters::SimpleFilter<sensor_msgs::msg::LaserScan> scans;
  message_filters::SimpleFilter<sensor_msgs::msg::PointCloud2> clouds;
  auto scan_filter = nav2::create_message_filter<sensor_msgs::msg::LaserScan>(
    scans, *manager, "odom", 10, node, 30.0);
  auto cloud_filter = nav2::create_message_filter<sensor_msgs::msg::PointCloud2>(
    clouds, *manager, "odom", 10, node, 30.0);

  auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
  cloud->header.frame_id = "missing_sensor";
  cloud->header.stamp = node->now();
  cloud_filter->add(cloud);

  manager.reset();
  scan_filter.reset();
  EXPECT_FALSE(weak_buffer.expired());
  cloud_filter.reset();
  EXPECT_TRUE(weak_buffer.expired());
}

class SharedTfTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * value = std::getenv("NAV2_USE_SHARED_TF_BUFFER");
    if (value) {
      saved_ = value;
    }
    ASSERT_TRUE(rcutils_set_env("NAV2_USE_SHARED_TF_BUFFER", "true"));
  }

  void TearDown() override
  {
    EXPECT_TRUE(rcutils_set_env("NAV2_USE_SHARED_TF_BUFFER", saved_ ? saved_->c_str() : nullptr));
  }

  std::optional<std::string> saved_;
};

TEST_F(SharedTfTest, SharesReceptionAndDispatchesPendingScanOnConsumerExecutor)
{
  using namespace std::chrono_literals;
  auto node = std::make_shared<nav2::LifecycleNode>("shared_tf_scan_test");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto manager = nav2::create_transform_manager(node, true, true, group);
  auto other = nav2::create_transform_manager(node);
  ASSERT_TRUE(manager->usesSharedBuffer());
  ASSERT_EQ(manager->getRawBuffer(), other->getRawBuffer());
  EXPECT_FALSE(nav2::create_transform_manager(node, false)->usesSharedBuffer());

  message_filters::SimpleFilter<sensor_msgs::msg::LaserScan> input;
  auto filter = nav2::create_message_filter<sensor_msgs::msg::LaserScan>(
    input, *manager, "odom", 10, node, 2.0);
  std::atomic<bool> delivered{false};
  std::thread::id callback_thread;
  filter->registerCallback([&](sensor_msgs::msg::LaserScan::ConstSharedPtr) {
      callback_thread = std::this_thread::get_id();
      delivered = true;
    });
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->header.frame_id = "shared_tf_sensor";
  scan->header.stamp = node->now();
  filter->add(scan);

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = scan->header.stamp;
  tf.header.frame_id = "odom";
  tf.child_frame_id = scan->header.frame_id;
  tf.transform.rotation.w = 1.0;
  std::thread producer([&]() {
      EXPECT_TRUE(other->getRawBuffer()->setTransform(tf, "test", true));
    });
  producer.join();
  EXPECT_FALSE(delivered.load());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_callback_group(group, node->get_node_base_interface());
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!delivered.load() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(10ms);
  }
  EXPECT_TRUE(delivered.load());
  EXPECT_EQ(callback_thread, std::this_thread::get_id());

  // A ready completion queued before cleanup must not run after the filter is gone.
  auto pending = std::make_shared<sensor_msgs::msg::LaserScan>(*scan);
  pending->header.frame_id = "shared_tf_pending_sensor";
  filter->add(pending);
  tf.child_frame_id = pending->header.frame_id;
  delivered = false;
  ASSERT_TRUE(other->getRawBuffer()->setTransform(tf, "test", true));
  manager.reset();
  filter.reset();
  executor.spin_some();
  EXPECT_FALSE(delivered.load());
  EXPECT_TRUE(other->getRawBuffer()->isUsingDedicatedThread());
  EXPECT_TRUE(other->getRawBuffer()->canTransform("odom", tf.child_frame_id, tf2::TimePointZero));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
