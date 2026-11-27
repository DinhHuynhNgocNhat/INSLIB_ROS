// SPDX-License-Identifier: AGPL-3.0-or-later
// inslib_node.hpp - thin ROS 2 adapter around FilterCore.
#pragma once

#include <memory>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "inslib_ros/filter_core.hpp"
#include "inslib_ros/params.hpp"

namespace inslib_ros
{

class InslibNode : public rclcpp::Node
{
public:
    explicit InslibNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg);
    void onFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg);
    void onVel(const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr& msg);
    void publish(const builtin_interfaces::msg::Time& stamp);

    CoreConfig core_cfg_;
    RosConfig ros_cfg_;
    std::unique_ptr<FilterCore> core_;

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_fix_;
    rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_vel_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_fix_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;

    nav_msgs::msg::Path path_;
    long long n_published_{0};
    int last_mode_{-1};
    int last_resets_{0};
};

} // namespace inslib_ros