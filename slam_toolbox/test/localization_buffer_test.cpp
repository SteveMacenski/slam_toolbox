// Copyright 2026 Anish Mathew Oommen
// SPDX-License-Identifier: LGPL-2.1-only

#include <cmath>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "karto_sdk/Mapper.h"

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

class LocalizationBufferTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    laser_ = karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, karto::Name("localization_buffer_test_laser"));
    laser_->SetMinimumRange(0.0);
    laser_->SetMaximumRange(30.0);
    laser_->SetMinimumAngle(-M_PI);
    laser_->SetMaximumAngle(M_PI - M_PI / 180.0);
    laser_->SetAngularResolution(M_PI / 180.0);
    laser_->SetIs360Laser(true);
    laser_->SetRangeThreshold(20.0);
    karto::SensorManager::GetInstance()->RegisterSensor(laser_, true);

    mapper_ = std::make_unique<karto::Mapper>();
    mapper_->setParamDoLoopClosing(false);
    mapper_->setParamScanBufferSize(kBufferSize);
    mapper_->SetScanSolver(&solver_);
    mapper_->Initialize(laser_->GetRangeThreshold());
  }

  void TearDown() override
  {
    mapper_.reset();
    karto::SensorManager::GetInstance()->UnregisterSensor(laser_);
    delete laser_;
  }

  // Feeds scans 1 m apart so every one passes the minimum travel distance.
  void localize(int count)
  {
    for (int i = 0; i < count; ++i) {
      auto * scan = new karto::LocalizedRangeScan(
        laser_->GetName(),
        std::vector<kt_double>(laser_->GetNumberOfRangeReadings(), 5.0));
      const karto::Pose2 pose(static_cast<double>(i), 0.0, 0.0);
      scan->SetOdometricPose(pose);
      scan->SetCorrectedPose(pose);
      scan->SetTime(static_cast<double>(i));
      ASSERT_TRUE(mapper_->ProcessLocalization(scan, nullptr));
    }
  }

  static constexpr int kBufferSize = 3;
  NullSolver solver_;
  karto::LaserRangeFinder * laser_ = nullptr;
  std::unique_ptr<karto::Mapper> mapper_;
};

// With scan matching disabled no graph vertex is created for a localization
// scan, so trimming the buffer must not try to remove one from the graph.
TEST_F(LocalizationBufferTest, BufferTrimsWithoutScanMatching)
{
  mapper_->setParamUseScanMatching(false);

  localize(kBufferSize + 5);

  EXPECT_EQ(mapper_->GetLocalizationVertices().size(), static_cast<size_t>(kBufferSize));
  EXPECT_EQ(
    mapper_->GetMapperSensorManager()->GetAllScans().size(),
    static_cast<size_t>(kBufferSize));
  EXPECT_TRUE(mapper_->GetGraph()->GetVertices().empty());

  mapper_->ClearLocalizationBuffer();
  EXPECT_TRUE(mapper_->GetLocalizationVertices().empty());
  EXPECT_TRUE(mapper_->GetMapperSensorManager()->GetAllScans().empty());
}

TEST_F(LocalizationBufferTest, BufferTrimsWithScanMatching)
{
  localize(kBufferSize + 5);

  EXPECT_EQ(mapper_->GetLocalizationVertices().size(), static_cast<size_t>(kBufferSize));
  EXPECT_EQ(
    mapper_->GetMapperSensorManager()->GetAllScans().size(),
    static_cast<size_t>(kBufferSize));

  mapper_->ClearLocalizationBuffer();
  EXPECT_TRUE(mapper_->GetLocalizationVertices().empty());
  EXPECT_TRUE(mapper_->GetMapperSensorManager()->GetAllScans().empty());
}

}  // namespace
