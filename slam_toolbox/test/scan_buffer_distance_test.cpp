// Copyright 2027 aarontran321
// SPDX-License-Identifier: LGPL-2.1-only

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "karto_sdk/Mapper.h"

namespace
{

const double kRoomLength = 12.0;
const double kRoomWidth = 8.0;
const double kStep = 0.3;  // distance between two scans

// Ranges seen from (x, kRoomWidth / 2) inside an empty rectangular room.
std::vector<kt_double> roomRanges(const karto::LaserRangeFinder & laser, double x)
{
  std::vector<kt_double> ranges;
  for (unsigned int i = 0; i < laser.GetNumberOfRangeReadings(); ++i) {
    const double angle = laser.GetMinimumAngle() + i * laser.GetAngularResolution();
    const double dx = std::cos(angle);
    const double dy = std::fabs(std::sin(angle));
    double range = laser.GetRangeThreshold();
    if (dx > 1e-9) {range = std::min(range, (kRoomLength - x) / dx);}
    if (dx < -1e-9) {range = std::min(range, -x / dx);}
    if (dy > 1e-9) {range = std::min(range, kRoomWidth / 2.0 / dy);}
    ranges.push_back(range);
  }
  return ranges;
}

// The parameter is the value of scan_buffer_maximum_scan_distance.
class ScanBufferDistanceTest : public ::testing::TestWithParam<double>
{
protected:
  void SetUp() override
  {
    laser_ = karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, karto::Name("scan_buffer_test_laser"));
    laser_->SetMinimumRange(0.0);
    laser_->SetMaximumRange(30.0);
    laser_->SetMinimumAngle(-M_PI);
    laser_->SetMaximumAngle(M_PI - M_PI / 180.0);
    laser_->SetAngularResolution(M_PI / 180.0);
    laser_->SetIs360Laser(true);
    laser_->SetRangeThreshold(20.0);
    karto::SensorManager::GetInstance()->RegisterSensor(laser_, true);
  }

  void TearDown() override
  {
    karto::SensorManager::GetInstance()->UnregisterSensor(laser_);
    delete laser_;
  }

  void configure(karto::Mapper & mapper) const
  {
    mapper.setParamDoLoopClosing(false);
    mapper.setParamScanBufferMaximumScanDistance(GetParam());
  }

  // Drives ten steps along the room and returns how many scans stay in the buffer.
  size_t drive(karto::Mapper & mapper)
  {
    for (int i = 0; i < 10; ++i) {
      const double x = 2.0 + kStep * step_++;
      auto * scan = new karto::LocalizedRangeScan(laser_->GetName(), roomRanges(*laser_, x));
      const karto::Pose2 pose(x, kRoomWidth / 2.0, 0.0);
      scan->SetOdometricPose(pose);
      scan->SetCorrectedPose(pose);
      scan->SetTime(static_cast<double>(step_));
      EXPECT_TRUE(mapper.Process(scan));
    }
    return mapper.GetMapperSensorManager()->GetRunningScans(laser_->GetName()).size();
  }

  karto::LaserRangeFinder * laser_ = nullptr;
  int step_ = 0;
};

// A map that was saved and loaded has to keep as many scans as a new one.
TEST_P(ScanBufferDistanceTest, IsTheSameAfterLoadingAMap)
{
  const std::string file = ::testing::TempDir() + "scan_buffer_distance_test.posegraph";
  const size_t expected = static_cast<size_t>(GetParam() / kStep) + 1;

  karto::Mapper mapper;
  configure(mapper);
  EXPECT_EQ(drive(mapper), expected);
  mapper.SaveToFile(file);

  karto::Mapper loaded;
  loaded.LoadFromFile(file);
  std::remove(file.c_str());
  configure(loaded);
  EXPECT_EQ(drive(loaded), expected);
}

INSTANTIATE_TEST_SUITE_P(
  Distances, ScanBufferDistanceTest, ::testing::Values(2.0, 1.7, 0.5));

}  // namespace
