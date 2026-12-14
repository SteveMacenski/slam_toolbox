// Copyright 2026 Anish Mathew Oommen
// SPDX-License-Identifier: LGPL-2.1-only

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "karto_sdk/Mapper.h"
#include "rclcpp/rclcpp.hpp"
#include "slam_toolbox/serialization.hpp"

namespace
{

class NullSolver : public karto::ScanSolver
{
public:
  void Compute() override {}
  void Configure(rclcpp_lifecycle::LifecycleNode::SharedPtr) override {}
  const IdPoseVector & GetCorrections() const override {return corrections_;}

private:
  IdPoseVector corrections_;
};

class SerializationTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("serialization_test");
    char dir[] = "/tmp/serialization_test_XXXXXX";
    ASSERT_NE(mkdtemp(dir), nullptr);
    dir_ = dir;
    filename_ = dir_ + "/map";
  }

  void TearDown() override
  {
    std::remove((filename_ + ".posegraph").c_str());
    std::remove((filename_ + ".data").c_str());
    rmdir(dir_.c_str());
  }

  // Maps a few scans the way slam_toolbox does (the dataset owns the laser
  // and every processed scan) and serializes the result.
  void writeMap(int count)
  {
    auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, karto::Name("serialization_test_laser"));
    laser->SetMinimumRange(0.0);
    laser->SetMaximumRange(30.0);
    laser->SetMinimumAngle(-M_PI);
    laser->SetMaximumAngle(M_PI - M_PI / 180.0);
    laser->SetAngularResolution(M_PI / 180.0);
    laser->SetIs360Laser(true);
    laser->SetRangeThreshold(20.0);

    auto dataset = std::make_unique<karto::Dataset>();
    dataset->Add(laser, true);

    NullSolver solver;
    auto mapper = std::make_unique<karto::Mapper>();
    mapper->setParamDoLoopClosing(false);
    mapper->SetScanSolver(&solver);
    mapper->Initialize(laser->GetRangeThreshold());

    for (int i = 0; i < count; ++i) {
      auto * scan = new karto::LocalizedRangeScan(
        laser->GetName(),
        std::vector<kt_double>(laser->GetNumberOfRangeReadings(), 5.0));
      const karto::Pose2 pose(static_cast<double>(i), 0.0, 0.0);
      scan->SetOdometricPose(pose);
      scan->SetCorrectedPose(pose);
      scan->SetTime(static_cast<double>(i));
      ASSERT_TRUE(mapper->Process(scan));
      dataset->Add(scan);
    }

    ASSERT_TRUE(serialization::write(filename_, *mapper, *dataset, node_));
  }

  rclcpp::Node::SharedPtr node_;
  std::string dir_;
  std::string filename_;
};

// The pose graph and the dataset are separate archives. After loading, the
// dataset has to hold the mapper's scans (as when mapping live), so that
// freeing the dataset frees every scan the mapper uses.
TEST_F(SerializationTest, DatasetOwnsMapperScansAfterRead)
{
  constexpr int kScans = 5;
  writeMap(kScans);

  auto mapper = std::make_unique<karto::Mapper>();
  auto dataset = std::make_unique<karto::Dataset>();
  ASSERT_TRUE(serialization::read(filename_, *mapper, *dataset, node_));
  // as SlamToolbox::loadSerializedPoseGraph does
  ASSERT_EQ(dataset->GetLasers().size(), 1u);
  karto::SensorManager::GetInstance()->RegisterSensor(
    dynamic_cast<karto::Sensor *>(dataset->GetLasers()[0]));

  const karto::LocalizedRangeScanVector scans = mapper->GetAllProcessedScans();
  ASSERT_EQ(scans.size(), static_cast<size_t>(kScans));

  const karto::DataMap & data = dataset->GetData();
  EXPECT_EQ(data.size(), static_cast<size_t>(kScans));
  for (karto::LocalizedRangeScan * scan : scans) {
    auto it = data.find(scan->GetUniqueId());
    ASSERT_NE(it, data.end()) << "scan " << scan->GetUniqueId() << " missing from dataset";
    EXPECT_EQ(it->second, scan) << "dataset holds a separate copy of scan " <<
      scan->GetUniqueId();
  }

  mapper.reset();
  dataset.reset();
}

}  // namespace
