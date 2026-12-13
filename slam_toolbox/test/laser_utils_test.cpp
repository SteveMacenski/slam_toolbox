// Copyright 2026 Anish Mathew Oommen
// SPDX-License-Identifier: LGPL-2.1-only

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "slam_toolbox/laser_utils.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace
{

class LaserUtilsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("laser_utils_test");
    assistant_ = std::make_unique<laser_utils::LaserAssistant>(node_, nullptr, "base_link");
  }

  static sensor_msgs::msg::LaserScan makeScan(
    const std::string & frame, double angle_min, double angle_max, double increment)
  {
    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = frame;
    scan.angle_min = angle_min;
    scan.angle_max = angle_max;
    scan.angle_increment = increment;
    scan.range_min = 0.1;
    scan.range_max = 30.0;
    const int count = static_cast<int>(std::round((angle_max - angle_min) / increment)) + 1;
    for (int i = 0; i < count; ++i) {
      scan.ranges.push_back(2.0f + 0.01f * i);
    }
    return scan;
  }

  static geometry_msgs::msg::TransformStamped makeMount(
    double x, double y, double roll, double yaw)
  {
    geometry_msgs::msg::TransformStamped mount;
    mount.header.frame_id = "base_link";
    mount.transform.translation.x = x;
    mount.transform.translation.y = y;
    tf2::Quaternion q;
    q.setRPY(roll, 0.0, yaw);
    mount.transform.rotation = tf2::toMsg(q);
    return mount;
  }

  // Projects the scan with the laser slam_toolbox builds for it and checks
  // every point against the same beam transformed through the mounting pose.
  void expectPointsMatchMount(
    const sensor_msgs::msg::LaserScan & scan,
    const geometry_msgs::msg::TransformStamped & mount)
  {
    laser_utils::LaserMetadata meta = assistant_->toLaserMetadata(scan, mount);
    karto::LaserRangeFinder * laser = meta.getLaser();
    karto::SensorManager::GetInstance()->RegisterSensor(laser, true);

    karto::LocalizedRangeScan range_scan(
      laser->GetName(), laser_utils::scanToReadings(scan, meta.isInverted()));
    range_scan.SetCorrectedPose(karto::Pose2(0.0, 0.0, 0.0));
    const karto::PointVectorDouble & points = range_scan.GetPointReadings(false);

    tf2::Transform mount_tf;
    tf2::fromMsg(mount.transform, mount_tf);

    ASSERT_EQ(points.size(), scan.ranges.size());
    const size_t n = scan.ranges.size();
    for (size_t i = 0; i < n; ++i) {
      const double angle = scan.angle_min + i * scan.angle_increment;
      const tf2::Vector3 expected = mount_tf * tf2::Vector3(
        scan.ranges[i] * std::cos(angle), scan.ranges[i] * std::sin(angle), 0.0);
      const size_t k = meta.isInverted() ? n - 1 - i : i;
      EXPECT_NEAR(points[k].GetX(), expected.x(), 1e-4) << "beam " << i;
      EXPECT_NEAR(points[k].GetY(), expected.y(), 1e-4) << "beam " << i;
    }

    karto::SensorManager::GetInstance()->UnregisterSensor(laser);
    delete laser;
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<laser_utils::LaserAssistant> assistant_;
};

TEST_F(LaserUtilsTest, UprightAsymmetricScan)
{
  expectPointsMatchMount(
    makeScan("upright", -0.4, 1.6, 0.01), makeMount(0.2, -0.1, 0.0, 0.3));
}

TEST_F(LaserUtilsTest, UpsideDownSymmetricScan)
{
  expectPointsMatchMount(
    makeScan("inverted_symmetric", -1.0, 1.0, 0.01), makeMount(0.2, -0.1, M_PI, 0.3));
}

TEST_F(LaserUtilsTest, UpsideDownAsymmetricScan)
{
  expectPointsMatchMount(
    makeScan("inverted_asymmetric", -0.4, 1.6, 0.01), makeMount(0.2, -0.1, M_PI, 0.3));
}

TEST_F(LaserUtilsTest, InvertScanMirrorsAngles)
{
  auto scan = makeScan("inverted", -0.4, 1.6, 0.01);
  laser_utils::LaserMetadata meta(nullptr, true, 0.0);
  meta.invertScan(scan);
  EXPECT_FLOAT_EQ(scan.angle_min, -1.6f);
  EXPECT_FLOAT_EQ(scan.angle_max, 0.4f);
  EXPECT_FLOAT_EQ(scan.ranges.front(), 2.0f + 0.01f * (scan.ranges.size() - 1));
}

}  // namespace
