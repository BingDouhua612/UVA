/**
 * @file odom_adapter.cpp
 * @brief Lightweight ROS node that bridges FAST-LIO2 Odometry → MAVROS vision_pose.
 *
 * Subscribes to FAST-LIO2's nav_msgs/Odometry (default: /Odometry),
 * extracts the pose, and republishes as geometry_msgs/PoseStamped
 * to /mavros/vision_pose/pose for PX4 external vision fusion.
 *
 * Also publishes the odometry covariance to /mavros/vision_pose/odom_covariance
 * for proper EKF fusion weighting.
 *
 * This node must be running and publishing before switching to OFFBOARD mode
 * so that PX4 has a valid vision pose estimate.
 */

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>

class OdomAdapter
{
public:
  explicit OdomAdapter(const ros::NodeHandle& nh)
    : nh_(nh)
    , odom_received_(false)
  {
    // ---- Parameters ----
    nh_.param<std::string>("input_odom_topic", input_odom_topic_, "/Odometry");
    nh_.param<std::string>("output_pose_topic", output_pose_topic_,
                           "/mavros/vision_pose/pose");
    nh_.param<std::string>("output_cov_topic", output_cov_topic_,
                           "/mavros/vision_pose/odom_covariance");
    nh_.param<std::string>("frame_id", frame_id_, "map");

    // ---- Subscriber ----
    odom_sub_ = nh_.subscribe(input_odom_topic_, 10,
                              &OdomAdapter::odomCallback, this);

    // ---- Publishers ----
    pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>(output_pose_topic_, 10);
    cov_pub_  = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>(
                  output_cov_topic_, 10);

    ROS_INFO("[OdomAdapter] Subscribing to '%s' → publishing to '%s' and '%s'",
             input_odom_topic_.c_str(),
             output_pose_topic_.c_str(),
             output_cov_topic_.c_str());
    ROS_INFO("[OdomAdapter] frame_id = '%s'", frame_id_.c_str());
  }

  bool isOdomReceived() const { return odom_received_; }

private:
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
  {
    odom_received_ = true;

    // ---- 1. Publish PoseStamped (for MAVROS vision_pose) ----
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp    = msg->header.stamp;
    pose_msg.header.frame_id = frame_id_;
    pose_msg.pose            = msg->pose.pose;   // copy position + orientation
    pose_pub_.publish(pose_msg);

    // ---- 2. Publish PoseWithCovarianceStamped (for EKF covariance) ----
    geometry_msgs::PoseWithCovarianceStamped cov_msg;
    cov_msg.header.stamp    = msg->header.stamp;
    cov_msg.header.frame_id = frame_id_;
    cov_msg.pose.pose       = msg->pose.pose;
    cov_msg.pose.covariance = msg->pose.covariance;
    cov_pub_.publish(cov_msg);

    ROS_DEBUG("[OdomAdapter] Published pose: (%.2f, %.2f, %.2f)",
              msg->pose.pose.position.x,
              msg->pose.pose.position.y,
              msg->pose.pose.position.z);
  }

  // ---- ROS ----
  ros::NodeHandle nh_;
  ros::Subscriber odom_sub_;
  ros::Publisher  pose_pub_;
  ros::Publisher  cov_pub_;

  // ---- Parameters ----
  std::string input_odom_topic_;
  std::string output_pose_topic_;
  std::string output_cov_topic_;
  std::string frame_id_;

  // ---- Status ----
  bool odom_received_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "odom_adapter");
  ros::NodeHandle nh("~");

  OdomAdapter adapter(nh);

  // Publish at the same rate as FAST-LIO2 (~100-200 Hz is common, but we
  // throttle to a modest rate to avoid flooding MAVROS)
  double pub_rate_hz = 50.0;
  nh.param<double>("pub_rate", pub_rate_hz, 50.0);
  ros::Rate rate(pub_rate_hz);

  ROS_INFO("[OdomAdapter] Node started. Publishing at %.0f Hz.", pub_rate_hz);

  while (ros::ok())
  {
    ros::spinOnce();

    if (!adapter.isOdomReceived())
    {
      ROS_INFO_THROTTLE(2.0, "[OdomAdapter] Waiting for odometry on '%s' ...",
                        nh.resolveName("input_odom_topic").c_str());
    }

    rate.sleep();
  }

  return 0;
}