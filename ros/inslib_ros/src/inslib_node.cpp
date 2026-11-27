// SPDX-License-Identifier: AGPL-3.0-or-later
#include "inslib_ros/inslib_node.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>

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

void toRos(const Quat& q, geometry_msgs::msg::Quaternion& out)
{
    out.w = q.w;
    out.x = q.x;
    out.y = q.y;
    out.z = q.z;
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

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);
    pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("~/path", rclcpp::QoS(1).transient_local());
    pub_fix_ = create_publisher<sensor_msgs::msg::NavSatFix>("~/fix", 10);
    if (ros_cfg_.publish_tf) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    path_.header.frame_id = ros_cfg_.map_frame;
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

void InslibNode::publish(const builtin_interfaces::msg::Time& stamp)
{
    CoreOutput o;
    core_->getOutput(o);

    if (static_cast<int>(o.mode) != last_mode_)
    {
        RCLCPP_INFO(get_logger(), "nav_suite mode: %s -> %s", modeName(last_mode_), modeName(o.mode));
        last_mode_ = static_cast<int>(o.mode);
    }
    if (!o.ins_ready) return; // no position yet (or coasting too long)

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = ros_cfg_.map_frame;
    odom.child_frame_id = ros_cfg_.base_frame;
    odom.pose.pose.position.x = o.pos_enu[0];
    odom.pose.pose.position.y = o.pos_enu[1];
    odom.pose.pose.position.z = o.pos_enu[2];
    toRos(o.q_enu_flu, odom.pose.pose.orientation);
    // M1: attitude variance only; position covariance (from UDU) is future work
    odom.pose.covariance[21] = o.rpy_var[0];
    odom.pose.covariance[28] = o.rpy_var[1];
    odom.pose.covariance[35] = o.rpy_var[2];
    odom.twist.twist.linear.x = o.vel_flu[0]; // REP-105: twist in child frame
    odom.twist.twist.linear.y = o.vel_flu[1];
    odom.twist.twist.linear.z = o.vel_flu[2];
    odom.twist.twist.angular.x = o.omega_flu[0];
    odom.twist.twist.angular.y = o.omega_flu[1];
    odom.twist.twist.angular.z = o.omega_flu[2];
    pub_odom_->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    pub_pose_->publish(pose);

    if (tf_)
    {
        geometry_msgs::msg::TransformStamped tf;
        tf.header = odom.header;
        tf.child_frame_id = ros_cfg_.base_frame;
        tf.transform.translation.x = o.pos_enu[0];
        tf.transform.translation.y = o.pos_enu[1];
        tf.transform.translation.z = o.pos_enu[2];
        tf.transform.rotation = odom.pose.pose.orientation;
        tf_->sendTransform(tf);
    }

    if (ros_cfg_.path_decimation > 0 && (n_published_ % ros_cfg_.path_decimation) == 0)
    {
        path_.header.stamp = stamp;
        path_.poses.push_back(pose);
        if (static_cast<int>(path_.poses.size()) > ros_cfg_.path_max_len)
            path_.poses.erase(path_.poses.begin());
        pub_path_->publish(path_);

        sensor_msgs::msg::NavSatFix fix; // fused lat/lon/h, decimated like the path
        fix.header = odom.header;
        fix.header.frame_id = ros_cfg_.base_frame;
        fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
        fix.latitude = o.llh_deg[0];
        fix.longitude = o.llh_deg[1];
        fix.altitude = o.llh_deg[2];
        fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
        pub_fix_->publish(fix);
    }
    ++n_published_;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "%s  pos ENU [%.2f %.2f %.2f] m  epochs %lld  gnss %lld", modeName(o.mode),
                         o.pos_enu[0], o.pos_enu[1], o.pos_enu[2], core_->epochs(), core_->gnssUsed());
}

} // namespace inslib_ros