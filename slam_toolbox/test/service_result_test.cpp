// Copyright 2026 iam-shanmukha
// SPDX-License-Identifier: LGPL-2.1-only

#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "slam_toolbox/slam_toolbox_async.hpp"
#include "slam_toolbox/slam_toolbox_decentralized_multirobot.hpp"
#include "slam_toolbox/slam_toolbox_localization.hpp"
#include "slam_toolbox/slam_toolbox_sync.hpp"
#include "slam_toolbox/experimental/slam_toolbox_lifelong.hpp"

namespace slam_toolbox
{

using DeserializeSrv = slam_toolbox::srv::DeserializePoseGraph;
using SerializeSrv = slam_toolbox::srv::SerializePoseGraph;

// Exposes the protected service callbacks of a toolbox node.
// The namespace is required by DecentralizedMultiRobotSlamToolbox.
template<class Base>
class ServiceProbe : public Base
{
public:
  explicit ServiceProbe(const std::string & name)
  : Base(rclcpp::NodeOptions().arguments(
        {"--ros-args", "-r", "__node:=" + name, "-r", "__ns:=/robot1"})) {}

  uint8_t deserialize(int8_t match_type)
  {
    auto req = std::make_shared<DeserializeSrv::Request>();
    req->filename = "unused";
    req->match_type = match_type;
    auto resp = std::make_shared<DeserializeSrv::Response>();
    this->deserializePoseGraphCallback(nullptr, req, resp);
    return resp->result;
  }

  uint8_t serialize()
  {
    auto req = std::make_shared<SerializeSrv::Request>();
    req->filename = "unused";
    auto resp = std::make_shared<SerializeSrv::Response>();
    this->serializePoseGraphCallback(nullptr, req, resp);
    return resp->result;
  }
};

class ServiceResultTest : public ::testing::Test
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
};

TEST_F(ServiceResultTest, AsyncRejectsLocalizeAtPose)
{
  ServiceProbe<AsynchronousSlamToolbox> node("async_probe");
  EXPECT_EQ(
    node.deserialize(procType::LOCALIZE_AT_POSE),
    DeserializeSrv::Response::RESULT_INVALID_PROCESSOR_TYPE);
}

TEST_F(ServiceResultTest, SyncRejectsLocalizeAtPose)
{
  ServiceProbe<SynchronousSlamToolbox> node("sync_probe");
  EXPECT_EQ(
    node.deserialize(procType::LOCALIZE_AT_POSE),
    DeserializeSrv::Response::RESULT_INVALID_PROCESSOR_TYPE);
}

TEST_F(ServiceResultTest, LifelongRejectsLocalizeAtPose)
{
  ServiceProbe<LifelongSlamToolbox> node("lifelong_probe");
  EXPECT_EQ(
    node.deserialize(procType::LOCALIZE_AT_POSE),
    DeserializeSrv::Response::RESULT_INVALID_PROCESSOR_TYPE);
}

TEST_F(ServiceResultTest, MultiRobotRejectsLocalizeAtPose)
{
  ServiceProbe<DecentralizedMultiRobotSlamToolbox> node("multirobot_probe");
  EXPECT_EQ(
    node.deserialize(procType::LOCALIZE_AT_POSE),
    DeserializeSrv::Response::RESULT_INVALID_PROCESSOR_TYPE);
}

TEST_F(ServiceResultTest, LocalizationRejectsMappingDeserialize)
{
  ServiceProbe<LocalizationSlamToolbox> node("localization_probe");
  for (auto match_type : {procType::START_AT_FIRST_NODE, procType::START_AT_GIVEN_POSE}) {
    EXPECT_EQ(
      node.deserialize(match_type),
      DeserializeSrv::Response::RESULT_INVALID_PROCESSOR_TYPE);
  }
}

TEST_F(ServiceResultTest, LocalizationRejectsSerialize)
{
  ServiceProbe<LocalizationSlamToolbox> node("localization_serialize_probe");
  EXPECT_NE(node.serialize(), SerializeSrv::Response::RESULT_SUCCESS);
}

}  // namespace slam_toolbox
