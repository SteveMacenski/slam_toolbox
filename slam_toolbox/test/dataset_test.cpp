// Copyright 2026 Anish Mathew Oommen
// SPDX-License-Identifier: LGPL-2.1-only

#include <memory>

#include "gtest/gtest.h"
#include "karto_sdk/Karto.h"

namespace
{

karto::LaserRangeFinder * makeLaser()
{
  return karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("dataset_test_laser"));
}

bool isRegistered(karto::Sensor * sensor)
{
  for (karto::Sensor * registered : karto::SensorManager::GetInstance()->GetAllSensors()) {
    if (registered == sensor) {
      return true;
    }
  }
  return false;
}

// Several datasets can hold a sensor with the same name, e.g. submaps of one
// robot in merge_maps_kinematic. The last one added is the registered one, and
// destroying the others must neither unregister it nor throw.
TEST(DatasetTest, SensorsSharingANameAreUnregisteredByTheirOwnDataset)
{
  auto first = std::make_unique<karto::Dataset>();
  auto second = std::make_unique<karto::Dataset>();
  karto::LaserRangeFinder * first_laser = makeLaser();
  karto::LaserRangeFinder * second_laser = makeLaser();
  first->Add(first_laser, true);
  second->Add(second_laser, true);
  ASSERT_TRUE(isRegistered(second_laser));

  EXPECT_NO_THROW(first.reset());
  EXPECT_TRUE(isRegistered(second_laser));

  EXPECT_NO_THROW(second.reset());
  EXPECT_FALSE(isRegistered(second_laser));
}

}  // namespace
