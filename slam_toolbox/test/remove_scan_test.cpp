// Copyright 2026 Anish Mathew Oommen
// SPDX-License-Identifier: LGPL-2.1-only

#include <algorithm>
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

// Ranges seen from (x, y) inside an empty 10 x 8 m room.
std::vector<kt_double> roomRanges(const karto::LaserRangeFinder & laser, double x, double y)
{
  std::vector<kt_double> ranges;
  for (unsigned int i = 0; i < laser.GetNumberOfRangeReadings(); ++i) {
    const double angle = laser.GetMinimumAngle() + i * laser.GetAngularResolution();
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);
    double range = laser.GetRangeThreshold();
    if (dx > 1e-9) {range = std::min(range, (10.0 - x) / dx);}
    if (dx < -1e-9) {range = std::min(range, -x / dx);}
    if (dy > 1e-9) {range = std::min(range, (8.0 - y) / dy);}
    if (dy < -1e-9) {range = std::min(range, -y / dy);}
    ranges.push_back(range);
  }
  return ranges;
}

class RemoveScanTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    laser_ = karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, karto::Name("remove_scan_test_laser"));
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
    mapper_->SetScanSolver(&solver_);
    mapper_->Initialize(laser_->GetRangeThreshold());
  }

  void TearDown() override
  {
    mapper_.reset();
    for (karto::LocalizedRangeScan * scan : scans_) {
      delete scan;
    }
    karto::SensorManager::GetInstance()->UnregisterSensor(laser_);
    delete laser_;
  }

  karto::LocalizedRangeScan * process(double x)
  {
    auto * scan = new karto::LocalizedRangeScan(
      laser_->GetName(), roomRanges(*laser_, x, kY));
    scans_.push_back(scan);
    scan->SetOdometricPose(karto::Pose2(x, kY, 0.0));
    scan->SetCorrectedPose(scan->GetOdometricPose());
    scan->SetTime(x);
    EXPECT_TRUE(mapper_->Process(scan));
    return scan;
  }

  // what LifelongSlamToolbox::removeFromSlamGraph does, minus freeing the scan
  void removeFromSlamGraph(karto::LocalizedRangeScan * scan)
  {
    karto::Vertex<karto::LocalizedRangeScan> * vertex =
      mapper_->GetGraph()->GetVertices().at(scan->GetSensorName()).at(scan->GetStateId());
    mapper_->RemoveNodeFromGraph(vertex);
    mapper_->GetMapperSensorManager()->RemoveScan(scan);
    vertex->RemoveObject();
    delete vertex;
  }

  static constexpr double kY = 4.0;
  NullSolver solver_;
  karto::LaserRangeFinder * laser_ = nullptr;
  std::unique_ptr<karto::Mapper> mapper_;
  std::vector<karto::LocalizedRangeScan *> scans_;
};

// Callers free a scan once it is removed (lifelong mode through the dataset),
// so the mapper must not keep using it as the last scan.
TEST_F(RemoveScanTest, RemovedScanIsNoLongerTheLastScan)
{
  for (int i = 0; i < 4; ++i) {
    process(2.0 + 0.6 * i);
  }
  karto::LocalizedRangeScan * removed = scans_.back();
  removeFromSlamGraph(removed);

  // were the removed scan still used, the next pose would be offset by this
  removed->SetCorrectedPose(karto::Pose2(100.0, 100.0, 0.0));

  karto::LocalizedRangeScan * next = process(2.0 + 0.6 * 4);
  EXPECT_NEAR(next->GetCorrectedPose().GetX(), 2.0 + 0.6 * 4, 0.1);
  EXPECT_NEAR(next->GetCorrectedPose().GetY(), kY, 0.1);
}

}  // namespace
