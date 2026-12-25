/*
 * Copyright (c) 2018-2019, the neonavigation authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef TEST_SAFETY_LIMITER_BASE_ROS2_H
#define TEST_SAFETY_LIMITER_BASE_ROS2_H

#include <gtest/gtest.h>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <functional>
#include <geometry_msgs/msg/twist.hpp>
#include <memory>
#include <safety_limiter_msgs/msg/safety_limiter_status.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/empty.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "rclcpp/rclcpp.hpp"

namespace
{
inline void GenerateEmptyPointcloud2(sensor_msgs::msg::PointCloud2 & cloud)
{
  cloud.height = 1;
  cloud.width = 0;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
}
inline void GenerateSinglePointPointcloud2(
  sensor_msgs::msg::PointCloud2 & cloud, const float x, const float y, const float z)
{
  cloud.height = 1;
  cloud.width = 1;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  modifier.resize(1);
  *iter_x = x;
  *iter_y = y;
  *iter_z = z;
}
}  // namespace

class SafetyLimiterTest : public ::testing::Test, public rclcpp::Node
{
protected:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_watchdog_;
  rclcpp::SubscriptionBase::SharedPtr sub_diag_;
  rclcpp::SubscriptionBase::SharedPtr sub_status_;
  rclcpp::SubscriptionBase::SharedPtr sub_cmd_vel_;

  tf2_ros::TransformBroadcaster tfb_;

  static constexpr std::chrono::seconds CONNECTION_TIMEOUT{10};
  // At 10 Hz, longer than watchdog_interval and cloud_timeout, so that data
  // left in safety_limiter by the previous test case is not taken for a
  // connection.
  static constexpr int CONNECTED_CYCLES = 5;

  bool diag_received_ = false;
  bool cmd_vel_received_ = false;
  bool status_received_ = false;

  // Discovery of the endpoints created by each test case can take seconds.
  void SetUp() override
  {
    const auto deadline = std::chrono::steady_clock::now() + CONNECTION_TIMEOUT;
    rclcpp::Rate wait(10.0);
    int connected_cycles = 0;
    while (connected_cycles < CONNECTED_CYCLES) {
      ASSERT_TRUE(rclcpp::ok());
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Not connected to safety_limiter: diagnostics " << hasDiag() << ", status "
        << hasStatus() << ", cmd_vel " << cmd_vel_received_ << ", cloud available "
        << status_.is_cloud_available << ", watchdog timed out " << status_.has_watchdog_timed_out;

      resetMessages();
      publishEmptyPointPointcloud2("base_link", now());
      publishWatchdogReset();
      publishTwist(0.0, 0.0);
      broadcastTF("odom", "base_link", 0.0, 0.0);

      wait.sleep();
      rclcpp::spin_some(get_node_base_interface());

      const bool connected = hasDiag() && hasStatus() && cmd_vel_received_ &&
                             status_.is_cloud_available && !status_.has_watchdog_timed_out;
      connected_cycles = connected ? connected_cycles + 1 : 0;
    }
  }

  void resetMessages()
  {
    diag_received_ = false;
    cmd_vel_received_ = false;
    status_received_ = false;
  }

  inline void cbDiag(const diagnostic_msgs::msg::DiagnosticArray & msg)
  {
    diag_received_ = true;
    diag_ = msg;
  }

  inline void cbStatus(const safety_limiter_msgs::msg::SafetyLimiterStatus & msg)
  {
    status_received_ = true;
    status_ = msg;
  }

  inline void cbCmdVel(const geometry_msgs::msg::Twist & msg)
  {
    cmd_vel_received_ = true;
    cmd_vel_ = msg;
  }

public:
  diagnostic_msgs::msg::DiagnosticArray diag_;
  safety_limiter_msgs::msg::SafetyLimiterStatus status_;
  geometry_msgs::msg::Twist cmd_vel_;

  inline SafetyLimiterTest() : Node("safety_limiter_test"), tfb_(*this)
  {
    pub_cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_in", 1);
    pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("cloud", 1);
    pub_watchdog_ = create_publisher<std_msgs::msg::Empty>("watchdog_reset", 1);
    sub_diag_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "diagnostics", 1, std::bind(&SafetyLimiterTest::cbDiag, this, std::placeholders::_1));
    sub_status_ = create_subscription<safety_limiter_msgs::msg::SafetyLimiterStatus>(
      "/safety_limiter/status", 1,
      std::bind(&SafetyLimiterTest::cbStatus, this, std::placeholders::_1));
    sub_cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 1, std::bind(&SafetyLimiterTest::cbCmdVel, this, std::placeholders::_1));
  }
  inline void publishWatchdogReset()
  {
    std_msgs::msg::Empty watchdog_reset;
    pub_watchdog_->publish(watchdog_reset);
  }
  inline void publishEmptyPointPointcloud2(const std::string frame_id, const rclcpp::Time stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id;
    cloud.header.stamp = stamp;
    GenerateEmptyPointcloud2(cloud);
    pub_cloud_->publish(cloud);
  }
  inline void publishSinglePointPointcloud2(
    const float x, const float y, const float z, const std::string frame_id,
    const rclcpp::Time stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id;
    cloud.header.stamp = stamp;
    GenerateSinglePointPointcloud2(cloud, x, y, z);
    pub_cloud_->publish(cloud);
  }
  inline void publishTwist(const float lin, const float ang, const float lin_y = 0.0)
  {
    geometry_msgs::msg::Twist cmd_vel_out;
    cmd_vel_out.linear.x = lin;
    cmd_vel_out.linear.y = lin_y;
    cmd_vel_out.angular.z = ang;
    pub_cmd_vel_->publish(cmd_vel_out);
  }
  inline void broadcastTF(
    const std::string parent_frame_id, const std::string child_frame_id, const float lin,
    const float ang)
  {
    geometry_msgs::msg::TransformStamped trans;
    trans.header.stamp = now();
    trans.transform = tf2::toMsg(
      tf2::Transform(tf2::Quaternion(tf2::Vector3(0, 0, 1), ang), tf2::Vector3(lin, 0, 0)));
    trans.header.frame_id = parent_frame_id;
    trans.child_frame_id = child_frame_id;
    tfb_.sendTransform(trans);
  }
  inline bool hasDiag() const
  {
    if (!diag_received_) return false;
    if (diag_.status.size() == 0) return false;
    return true;
  }
  inline bool hasStatus() const { return status_received_; }
};

#endif  // TEST_SAFETY_LIMITER_BASE_ROS2_H
