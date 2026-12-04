#include <iostream>
#include <ros/ros.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <tdfloc/util/ros_cloud_converter.hpp>
#include <tdfloc/util/data_validator.hpp>

int main(int argc, char** argv) {
  ros::init(argc, argv, "validator_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  bool debug = false;
  pnh.param<bool>("debug", debug, false);

  auto validator = std::make_unique<tdfloc::DataValidator>(debug);

  auto imu_sub = nh.subscribe<sensor_msgs::Imu>("imu", 1000, [&](const sensor_msgs::Imu::ConstPtr& msg) {
    const double stamp = msg->header.stamp.toSec();
    const auto& a = msg->linear_acceleration;
    const auto& w = msg->angular_velocity;
    validator->imu_callback(stamp, {a.x, a.y, a.z}, {w.x, w.y, w.z});
  });

  auto points_sub = nh.subscribe<sensor_msgs::PointCloud2>("points", 10, [&](const sensor_msgs::PointCloud2::ConstPtr& msg) {
    const double stamp = msg->header.stamp.toSec();
    auto raw_points = tdfloc::extract_raw_points(msg);
    validator->points_callback(stamp, raw_points);
  });

  auto timer = nh.createWallTimer(ros::WallDuration(1.0), [&](const ros::WallTimerEvent&) { validator->timer_callback(); });

  ros::spin();

  return 0;
}
