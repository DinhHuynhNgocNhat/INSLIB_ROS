// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/inslib_node.hpp"

namespace inslib_ros
{

namespace
{
const char* modeName(int m)
{
    switch (m)
    {
    case NAV_SUITE_MODE_NONE: return "NONE";
    case NAV_SUITE_MODE_ATTITUDE_ONLY: return "ATTITUDE_ONLY";
    case NAV_SUITE_MODE_COASTING: return "COASTING";
    case NAV_SUITE_MODE_FULL: return "FULL";
    default: return "?";
    }
}
} // namespace

InslibNode::InslibNode(const rclcpp::NodeOptions& options) : rclcpp::Node("inslib_node", options)
{
    declareAndLoad(*this, core_cfg_, ros_cfg_);
    logConfig(get_logger(), core_cfg_, ros_cfg_);
    core_ = std::make_unique<FilterCore>(core_cfg_);

    // Best-effort is compatible with both reliable (rosbag) and best-effort
    // (most drivers) publishers. Deep queue: do not drop IMU samples.
    const auto qos = rclcpp::SensorDataQoS().keep_last(static_cast<size_t>(ros_cfg_.qos_depth));

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        ros_cfg_.imu_topic, qos, [this](const sensor_msgs::msg::Imu::ConstSharedPtr& m) { onImu(m); });
    sub_fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        ros_cfg_.gnss_fix_topic, qos,
        [this](const sensor_msgs::msg::NavSatFix::ConstSharedPtr& m) { onFix(m); });
    if (core_cfg_.use_gnss_vel)
    {
        sub_vel_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
            ros_cfg_.gnss_vel_topic, qos,
            [this](const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr& m) { onVel(m); });
    }
}

void InslibNode::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg)
{
    const int64_t t_us = stampToUs(msg->header.stamp.sec, msg->header.stamp.nanosec);
    // sensor_msgs/Imu: FLU body, linear_acceleration = specific force (+g up at rest)
    const double acc[3] = {msg->linear_acceleration.x, msg->linear_acceleration.y,
                           msg->linear_acceleration.z};
    const double gyr[3] = {msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
    if (!core_->onImu(t_us, acc, gyr)) return;

    if (core_->resets() != last_resets_)
    {
        last_resets_ = core_->resets();
        path_.poses.clear();
        RCLCPP_WARN(get_logger(), "IMU time went backwards -> filter reset (#%d)", last_resets_);
    }
    publish(msg->header.stamp);
}

void InslibNode::onFix(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg)
{
    const int64_t t_us = stampToUs(msg->header.stamp.sec, msg->header.stamp.nanosec);
    double cov[9];
    for (int i = 0; i < 9; ++i) cov[i] = msg->position_covariance[i];
    core_->onGnssFix(t_us, msg->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX,
                     msg->latitude, msg->longitude, msg->altitude, cov,
                     msg->position_covariance_type);
}

void InslibNode::onVel(const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr& msg)
{
    const int64_t t_us = stampToUs(msg->header.stamp.sec, msg->header.stamp.nanosec);
    const double v[3] = {msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z};
    double cov[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) cov[i * 3 + j] = msg->twist.covariance[i * 6 + j]; // 6x6 row-major
    core_->onGnssVel(t_us, v, cov);
}

// Step 7 version: only log the mode (publishing comes in step 8)
void InslibNode::publish(const builtin_interfaces::msg::Time& stamp)
{
    (void)stamp; // used in step 8
    CoreOutput o;
    core_->getOutput(o);

    if (static_cast<int>(o.mode) != last_mode_)
    {
        RCLCPP_INFO(get_logger(), "nav_suite mode: %s -> %s", modeName(last_mode_), modeName(o.mode));
        last_mode_ = static_cast<int>(o.mode);
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "%s  epochs %lld  gnss %lld",
                         modeName(o.mode), core_->epochs(), core_->gnssUsed());
}

} // namespace inslib_ros