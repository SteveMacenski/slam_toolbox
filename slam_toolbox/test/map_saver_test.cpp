// Copyright 2026 iam-shanmukha
// SPDX-License-Identifier: LGPL-2.1-only

#include <string>

#include "gtest/gtest.h"
#include "slam_toolbox/map_saver.hpp"

using map_saver::MapSaver;

TEST(MapSaverNameTest, EmptyNameSavesInCurrentDirectory)
{
  EXPECT_TRUE(MapSaver::isValidMapName(""));
}

TEST(MapSaverNameTest, AcceptsFilePaths)
{
  EXPECT_TRUE(MapSaver::isValidMapName("map"));
  EXPECT_TRUE(MapSaver::isValidMapName("my_map-2"));
  EXPECT_TRUE(MapSaver::isValidMapName("/home/user/maps/office.v2"));
  EXPECT_TRUE(MapSaver::isValidMapName("../maps/office"));
}

TEST(MapSaverNameTest, RejectsShellCharacters)
{
  EXPECT_FALSE(MapSaver::isValidMapName("map; rm -rf ~"));
  EXPECT_FALSE(MapSaver::isValidMapName("my map"));
  EXPECT_FALSE(MapSaver::isValidMapName("$(whoami)"));
  EXPECT_FALSE(MapSaver::isValidMapName("map\n"));
}

TEST(MapSaverNameTest, RejectsNamesParsedAsOptions)
{
  EXPECT_FALSE(MapSaver::isValidMapName("-h"));
  EXPECT_FALSE(MapSaver::isValidMapName("--ros-args"));
}
