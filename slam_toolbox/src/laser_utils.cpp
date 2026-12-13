/*
 * laser_utils
 * Copyright (c) 2019, Samsung Research America
 *
 * THE WORK (AS DEFINED BELOW) IS PROVIDED UNDER THE TERMS OF THIS CREATIVE
 * COMMONS PUBLIC LICENSE ("CCPL" OR "LICENSE"). THE WORK IS PROTECTED BY
 * COPYRIGHT AND/OR OTHER APPLICABLE LAW. ANY USE OF THE WORK OTHER THAN AS
 * AUTHORIZED UNDER THIS LICENSE OR COPYRIGHT LAW IS PROHIBITED.
 *
 * BY EXERCISING ANY RIGHTS TO THE WORK PROVIDED HERE, YOU ACCEPT AND AGREE TO
 * BE BOUND BY THE TERMS OF THIS LICENSE. THE LICENSOR GRANTS YOU THE RIGHTS
 * CONTAINED HERE IN CONSIDERATION OF YOUR ACCEPTANCE OF SUCH TERMS AND
 * CONDITIONS.
 *
 */

/* Author: Steven Macenski */

#include <cmath>
#include <string>
#include <map>
#include <vector>
#include <memory>
#include "slam_toolbox/laser_utils.hpp"

namespace laser_utils
{

LaserMetadata::LaserMetadata()
{
}

LaserMetadata::~LaserMetadata()
{
}

LaserMetadata::LaserMetadata(karto::LaserRangeFinder * lsr, bool invert, double mount_yaw)
{
  laser = lsr;
  inverted = invert;
  mounting_yaw = mount_yaw;
}

bool LaserMetadata::isInverted() const
{
  return inverted;
}

double LaserMetadata::getMountingYaw() const
{
  return mounting_yaw;
}

karto::LaserRangeFinder * LaserMetadata::getLaser()
{
  return laser;
}

void LaserMetadata::invertScan(sensor_msgs::msg::LaserScan & scan) const
{
  sensor_msgs::msg::LaserScan temp;
  temp.intensities.reserve(scan.intensities.size());
  temp.ranges.reserve(scan.ranges.size());
  const bool has_intensities = scan.intensities.size() > 0 ? true : false;

  for (int i = static_cast<int>(scan.ranges.size()) - 1; i >= 0; i--) {
    temp.ranges.push_back(scan.ranges[i]);
    if (has_intensities) {
      temp.intensities.push_back(scan.intensities[i]);
    }
  }

  scan.ranges = temp.ranges;
  scan.intensities = temp.intensities;

  // mirror the angles to match the reversed readings
  const float angle_min = scan.angle_min;
  scan.angle_min = -scan.angle_max;
  scan.angle_max = -angle_min;
}

template<class NodeT>
LaserAssistant::LaserAssistant(
  NodeT node,
  tf2_ros::Buffer * tf, const std::string & base_frame)
: logger_(node->get_logger()), parameters_interface_(node->get_node_parameters_interface()),
  tf_(tf), base_frame_(base_frame)
{
}

LaserAssistant::~LaserAssistant()
{
}


LaserMetadata LaserAssistant::toLaserMetadata(
  sensor_msgs::msg::LaserScan scan,
  std::optional<geometry_msgs::msg::TransformStamped> laser_pose)
{
  scan_ = scan;
  frame_ = scan_.header.frame_id;

  // If laser pose passed explicitly, use it. Otherwise extract pose from TF data
  laser_pose_ = laser_pose ? *laser_pose : readLaserPose();

  double mountingYaw;
  bool inverted = isInverted(mountingYaw);
  karto::LaserRangeFinder * laser = makeLaser(mountingYaw, inverted);
  LaserMetadata laserMeta(laser, inverted, mountingYaw);
  return laserMeta;
}

karto::LaserRangeFinder * LaserAssistant::makeLaser(const double & mountingYaw, bool inverted)
{
  std::string laser_name = scan_.header.frame_id;
  std::replace(laser_name.begin(), laser_name.end(), '/', ' ');
  karto::LaserRangeFinder * laser =
    karto::LaserRangeFinder::CreateLaserRangeFinder(
    karto::LaserRangeFinder_Custom, karto::Name("Custom Described Lidar : " + laser_name));
  laser->SetOffsetPose(karto::Pose2(laser_pose_.transform.translation.x,
    laser_pose_.transform.translation.y, mountingYaw));
  
  double min_laser_range = 0.0;
  if (!parameters_interface_->has_parameter("min_laser_range")) {
    parameters_interface_->declare_parameter(
      "min_laser_range",
      rclcpp::ParameterValue(min_laser_range));
  }
  min_laser_range = parameters_interface_->get_parameter("min_laser_range").as_double();

  if (min_laser_range < 0) {
    RCLCPP_WARN(
      logger_,
      "You've set minimum laser range to be negative,"
      "this isn't allowed so it will be set to (%.1f).", scan_.range_min);
    min_laser_range = scan_.range_min;
  }

  if (min_laser_range < scan_.range_min) {
    RCLCPP_WARN(
      logger_,
      "minimum laser range setting (%.1f m) exceeds the capabilities "
      "of the used Lidar (%.1f m)", min_laser_range, scan_.range_min);
    min_laser_range = scan_.range_min;
  }

  laser->SetMinimumRange(min_laser_range);
  laser->SetMaximumRange(scan_.range_max);
  // An upside-down laser sweeps clockwise in the base frame. Its readings are
  // reversed (see scanToReadings), so the angles have to be mirrored as well,
  // otherwise a scan that is not symmetric about 0 ends up rotated.
  if (inverted) {
    laser->SetMinimumAngle(-scan_.angle_max);
    laser->SetMaximumAngle(-scan_.angle_min);
  } else {
    laser->SetMinimumAngle(scan_.angle_min);
    laser->SetMaximumAngle(scan_.angle_max);
  }
  laser->SetAngularResolution(scan_.angle_increment);

  bool is_360_lidar = false;
  const float angular_range = std::fabs(scan_.angle_max - scan_.angle_min);
  if (std::fabs(angular_range - 2.0 * M_PI) < (scan_.angle_increment - (std::numeric_limits<float>::epsilon() * 2.0f*M_PI))) {
    is_360_lidar = true;
  }

  // Check if we have a 360 laser, but incorrectly setup as to produce
  // measurements in range [0, 360] rather than appropriately as [0, 360)
  if (angular_range > 6.10865 /*350 deg*/ && std::round(angular_range / scan_.angle_increment) + 1 == scan_.ranges.size()) {
    is_360_lidar = false;
  }

  laser->SetIs360Laser(is_360_lidar);

  double max_laser_range = 25;
  if (!parameters_interface_->has_parameter("max_laser_range")) {
    parameters_interface_->declare_parameter(
      "max_laser_range",
      rclcpp::ParameterValue(max_laser_range));
  }
  max_laser_range = parameters_interface_->get_parameter("max_laser_range").as_double();

  if (max_laser_range <= 0) {
    RCLCPP_WARN(
      logger_,
      "You've set maximum_laser_range to be negative,"
      "this isn't allowed so it will be set to (%.1f).", scan_.range_max);
    max_laser_range = scan_.range_max;
  }

  if (max_laser_range > scan_.range_max) {
    RCLCPP_WARN(
      logger_,
      "maximum laser range setting (%.1f m) exceeds the capabilities "
      "of the used Lidar (%.1f m)", max_laser_range, scan_.range_max);
    max_laser_range = scan_.range_max;
  }
  laser->SetRangeThreshold(max_laser_range);
  return laser;
}

bool LaserAssistant::isInverted(double & mountingYaw)
{
  mountingYaw = tf2::getYaw(laser_pose_.transform.rotation);

  RCLCPP_DEBUG(
    logger_, "laser %s's pose wrt base: %.3f %.3f %.3f %.3f",
    frame_.c_str(), laser_pose_.transform.translation.x,
    laser_pose_.transform.translation.y,
    laser_pose_.transform.translation.z, mountingYaw);
  
  // For external scanners, we cannot query tf topic. Hence using laser_pose_
  tf2::Quaternion mount_rotation;
  tf2::convert(laser_pose_.transform.rotation, mount_rotation);
  const tf2::Vector3 laser_z_in_base = tf2::Matrix3x3(mount_rotation).getColumn(2);

  if (laser_z_in_base.z() <= 0) {
    RCLCPP_DEBUG(
      logger_, "laser is mounted upside-down");
    return true;
  }

  return false;
}

geometry_msgs::msg::TransformStamped LaserAssistant::readLaserPose()
{
  geometry_msgs::msg::TransformStamped laser_ident;
  laser_ident.header.stamp = scan_.header.stamp;
  laser_ident.header.frame_id = frame_;
  laser_ident.transform.rotation.w = 1.0;

  return tf_->transform(laser_ident, base_frame_);
}

ScanHolder::ScanHolder(std::map<std::string, laser_utils::LaserMetadata> & lasers)
: lasers_(lasers)
{
  current_scans_ = std::make_unique<std::vector<sensor_msgs::msg::LaserScan>>();
}

ScanHolder::~ScanHolder()
{
  current_scans_.reset();
}

sensor_msgs::msg::LaserScan ScanHolder::getCorrectedScan(const int & id)
{
  sensor_msgs::msg::LaserScan scan = current_scans_->at(id);
  const laser_utils::LaserMetadata & laser = lasers_[scan.header.frame_id];
  if (laser.isInverted()) {
    laser.invertScan(scan);
  }
  return scan;
}

double ScanHolder::getMountingYaw(const std::string & frame_id)
{
  return lasers_[frame_id].getMountingYaw();
}

void ScanHolder::addScan(const sensor_msgs::msg::LaserScan scan)
{
  current_scans_->push_back(scan);
}

// explicit instantiation for the supported template types
template LaserAssistant::LaserAssistant(
  rclcpp::Node::SharedPtr, tf2_ros::Buffer *, const std::string &);
template LaserAssistant::LaserAssistant(
  rclcpp_lifecycle::LifecycleNode::SharedPtr, tf2_ros::Buffer *, const std::string &);

}  // namespace laser_utils
