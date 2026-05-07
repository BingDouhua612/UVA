#include "uav_mission_ctrl/mission_manager.h"
#include <cmath>
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <std_msgs/String.h>

// =============================================================================
// Constructor
// =============================================================================
MissionManager::MissionManager(const ros::NodeHandle& nh)
  : nh_(nh)
  , state_(MissionState::IDLE)
  , prev_state_(MissionState::IDLE)
  , state_entry_time_(ros::Time::now())
  , hover_start_time_(ros::Time::now())
  , last_setpoint_time_(ros::Time::now())
  , current_wp_index_(0)
  , odom_received_(false)
  , mission_start_signal_(false)
  , drop_zone_x_(0.0)
  , drop_zone_y_(0.0)
  , drop_zone_z_(0.0)
  , cruise_speed_(2.0)
  , look_ahead_distance_(1.5)
  , deceleration_radius_(4.0)
  , min_speed_(0.5)
{
  // ---- Load parameters from ROS param server (~ means private namespace) ----
  nh_.param<double>("takeoff_altitude",     takeoff_altitude_,     0.8);
  nh_.param<double>("hover_duration",       hover_duration_,       3.0);
  nh_.param<double>("waypoint_radius",      waypoint_radius_,      0.3);
  nh_.param<double>("landing_altitude",     landing_altitude_,     0.1);
  nh_.param<double>("max_setpoint_age",     max_setpoint_age_,     1.0);
  nh_.param<double>("control_rate",         control_rate_,        20.0);
  nh_.param<std::string>("odom_topic",      odom_topic_,          "/Odometry");
  nh_.param<std::string>("waypoint_file",   waypoint_file_,       "");

  ROS_INFO("[MissionManager] takeoff_altitude: %.2f m", takeoff_altitude_);
  ROS_INFO("[MissionManager] hover_duration:   %.1f s", hover_duration_);
  ROS_INFO("[MissionManager] odom_topic:       %s",     odom_topic_.c_str());

  // ---- Subscribers ----
  odom_sub_ = nh_.subscribe(odom_topic_, 10, &MissionManager::odomCallback, this);
  state_sub_ = nh_.subscribe("/mavros/state", 10, &MissionManager::mavrosStateCallback, this);
  mission_start_sub_ = nh_.subscribe("mission_start", 10, &MissionManager::missionStartCallback, this);

  // ---- Publishers ----
  setpoint_pub_     = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
  rc_override_pub_  = nh_.advertise<mavros_msgs::OverrideRCIn>("/mavros/rc/override", 10);
  mission_status_pub_ = nh_.advertise<std_msgs::String>("mission_status", 10);

  // ---- Service Clients ----
  arm_client_  = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
  mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

  // ---- Load waypoints (legacy position setpoint mode) ----
  if (!waypoint_file_.empty())
  {
    if (loadWaypoints(waypoint_file_))
    {
      ROS_INFO("[MissionManager] Loaded %zu waypoints from %s",
               waypoints_.size(), waypoint_file_.c_str());
    }
    else
    {
      ROS_WARN("[MissionManager] Failed to load waypoints from %s. Using empty list.",
               waypoint_file_.c_str());
    }
  }
  else
  {
    ROS_WARN("[MissionManager] No waypoint file specified. CRUISE will be a no-op.");
  }

  // ---- Load trajectory (PathFollower velocity mode) ----
  if (!waypoint_file_.empty())
  {
    if (loadTrajectory(waypoint_file_))
    {
      ROS_INFO("[MissionManager] PathFollower trajectory loaded (%zu points).",
               path_follower_.getTrajectorySize());
    }
    else
    {
      ROS_WARN("[MissionManager] Failed to load trajectory from %s. "
               "PathFollower will be unavailable.", waypoint_file_.c_str());
    }
  }

  // ---- Provide some default waypoints if none loaded ----
  if (waypoints_.empty())
  {
    // Default: fly 2m forward, then 2m right, then back
    Waypoint wp1 = {2.0,  0.0, takeoff_altitude_, 0.0};
    Waypoint wp2 = {2.0,  2.0, takeoff_altitude_, 0.0};
    Waypoint wp3 = {0.0,  2.0, takeoff_altitude_, 0.0};
    Waypoint wp4 = {0.0,  0.0, takeoff_altitude_, 0.0};
    waypoints_.push_back(wp1);
    waypoints_.push_back(wp2);
    waypoints_.push_back(wp3);
    waypoints_.push_back(wp4);
    ROS_INFO("[MissionManager] Using default waypoints (2m square)");
  }

  // ---- Log drop zone coordinates ----
  ROS_INFO("[MissionManager] Drop zone: (%.1f, %.1f, %.1f)",
           drop_zone_x_, drop_zone_y_, drop_zone_z_);

  ROS_INFO("[MissionManager] Initialized. State: %s", stateToString(state_).c_str());
}

// =============================================================================
// Main update loop — called periodically
// =============================================================================
void MissionManager::update()
{
  // Log state transitions
  if (state_ != prev_state_)
  {
    ROS_INFO("[MissionManager] State transition: %s -> %s",
             stateToString(prev_state_).c_str(),
             stateToString(state_).c_str());
    prev_state_ = state_;
  }

  // ---- State machine dispatch ----
  switch (state_)
  {
    case MissionState::IDLE:        runIdle();        break;
    case MissionState::TAKEOFF:     runTakeoff();     break;
    case MissionState::HOVER_READY: runHoverReady();  break;
    case MissionState::CRUISE:      runCruise();      break;
    case MissionState::DROP:        runDrop();        break;
    case MissionState::LAND:        runLand();        break;
  }

  // ---- Publish mission status (for debugging / external monitoring) ----
  std_msgs::String status_msg;
  status_msg.data = stateToString(state_);
  mission_status_pub_.publish(status_msg);
}

// =============================================================================
// FSM State Transitions
// =============================================================================
void MissionManager::transitionTo(MissionState new_state)
{
  if (new_state == state_)
    return;
  state_ = new_state;
  state_entry_time_ = ros::Time::now();
}

double MissionManager::getStateDuration() const
{
  return (ros::Time::now() - state_entry_time_).toSec();
}

// =============================================================================
// Callbacks
// =============================================================================
void MissionManager::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  current_odom_ = *msg;
  odom_received_ = true;
}

void MissionManager::mavrosStateCallback(const mavros_msgs::State::ConstPtr& msg)
{
  current_mavros_state_ = *msg;
}

void MissionManager::missionStartCallback(const std_msgs::Bool::ConstPtr& msg)
{
  if (msg->data)
  {
    mission_start_signal_ = true;
    ROS_INFO("[MissionManager] Mission start signal received.");
  }
}

// =============================================================================
// State-specific Behaviors
// =============================================================================

// ---- IDLE ----
void MissionManager::runIdle()
{
  if (!odom_received_)
  {
    ROS_INFO_THROTTLE(2.0, "[MissionManager] Waiting for odometry on %s ...",
                      odom_topic_.c_str());
    return;
  }

  // Wait for the mission start signal (or auto-start if already armed & in OFFBOARD)
  if (mission_start_signal_ ||
      (current_mavros_state_.armed && current_mavros_state_.mode == "OFFBOARD"))
  {
    // Set mode to OFFBOARD and arm
    if (!current_mavros_state_.armed)
    {
      setArm(true);
    }
    if (current_mavros_state_.mode != "OFFBOARD")
    {
      setMode("OFFBOARD");
    }
    // Transition after a brief delay to let mode/arming settle
    if (current_mavros_state_.armed && current_mavros_state_.mode == "OFFBOARD")
    {
      ROS_INFO("[MissionManager] Armed & OFFBOARD. Starting TAKEOFF.");
      transitionTo(MissionState::TAKEOFF);
    }
  }
  else
  {
    // Continuously send setpoints in OFFBOARD mode to avoid "lost" timeout
    // Use current position as the setpoint to hover in place
    if (odom_received_)
    {
      publishPositionSetpoint(
        current_odom_.pose.pose.position.x,
        current_odom_.pose.pose.position.y,
        current_odom_.pose.pose.position.z, 0.0);
    }
    ROS_INFO_THROTTLE(5.0, "[MissionManager] IDLE — waiting for mission_start signal or OFFBOARD mode.");
  }
}

// ---- TAKEOFF ----
void MissionManager::runTakeoff()
{
  if (!odom_received_)
  {
    ROS_WARN_THROTTLE(1.0, "[MissionManager] TAKEOFF: No odometry data.");
    return;
  }

  double target_z = takeoff_altitude_;
  double current_z = getCurrentZ();
  double error = target_z - current_z;

  ROS_DEBUG("[MissionManager] TAKEOFF: current_z=%.2f, target_z=%.2f, error=%.2f",
            current_z, target_z, error);

  // Publish position setpoint at target altitude (x,y stay at current)
  publishPositionSetpoint(
    current_odom_.pose.pose.position.x,
    current_odom_.pose.pose.position.y,
    target_z, 0.0);

  // Transition to HOVER_READY when close enough to target altitude
  if (std::abs(error) < 0.05)
  {
    ROS_INFO("[MissionManager] Reached takeoff altitude %.2f m. Transitioning to HOVER_READY.",
             target_z);
    hover_start_time_ = ros::Time::now();
    transitionTo(MissionState::HOVER_READY);
  }
}

// ---- HOVER_READY ----
void MissionManager::runHoverReady()
{
  // Hold position at the takeoff point
  publishPositionSetpoint(
    current_odom_.pose.pose.position.x,
    current_odom_.pose.pose.position.y,
    takeoff_altitude_, 0.0);

  double hover_elapsed = (ros::Time::now() - hover_start_time_).toSec();
  ROS_DEBUG("[MissionManager] HOVER_READY: %.1f / %.1f s", hover_elapsed, hover_duration_);

  if (hover_elapsed >= hover_duration_)
  {
    ROS_INFO("[MissionManager] Hover complete (%.1f s). Transitioning to CRUISE.",
             hover_duration_);
    current_wp_index_ = 0;
    transitionTo(MissionState::CRUISE);
  }
}

// ---- CRUISE ----
void MissionManager::runCruise()
{
  if (!odom_received_)
  {
    ROS_WARN_THROTTLE(1.0, "[MissionManager] CRUISE: No odometry data.");
    return;
  }

  // ---- Check if trajectory is complete ----
  if (isTrajectoryComplete())
  {
    ROS_INFO("[MissionManager] Trajectory complete. Transitioning to DROP.");
    // Reset path follower for next mission
    path_follower_.reset();
    transitionTo(MissionState::DROP);
    return;
  }

  // ---- Use PathFollower if trajectory is loaded ----
  if (path_follower_.hasTrajectory())
  {
    double vx, vy, vz;
    bool ok = path_follower_.computeVelocityCmd(
        current_odom_, vx, vy, vz,
        drop_zone_x_, drop_zone_y_);

    if (ok)
    {
      // Send velocity setpoint to PX4 via mavros (pure velocity mode)
      publishVelocitySetpoint(vx, vy, vz, 0.0);
      ROS_DEBUG("[MissionManager] CRUISE (velocity): v=(%.2f, %.2f, %.2f) m/s",
                vx, vy, vz);
    }
    else
    {
      // Fallback: position hold
      publishPositionSetpoint(
        current_odom_.pose.pose.position.x,
        current_odom_.pose.pose.position.y,
        takeoff_altitude_, 0.0);
    }
  }
  // ---- Legacy waypoint mode (position setpoints) ----
  else if (!waypoints_.empty() && current_wp_index_ < waypoints_.size())
  {
    const Waypoint& target = waypoints_[current_wp_index_];
    double dist = distanceToPoint(target.x, target.y, target.z);

    ROS_DEBUG("[MissionManager] CRUISE (position): waypoint %zu/%zu, dist=%.2f m",
              current_wp_index_ + 1, waypoints_.size(), dist);

    publishPositionSetpoint(target.x, target.y, target.z, target.yaw);

    if (dist < waypoint_radius_)
    {
      ROS_INFO("[MissionManager] Reached waypoint %zu (%.2f, %.2f, %.2f).",
               current_wp_index_ + 1, target.x, target.y, target.z);
      current_wp_index_++;
    }
  }
  else
  {
    // No trajectory and no waypoints — hold position
    ROS_WARN_THROTTLE(1.0, "[MissionManager] CRUISE: No trajectory or waypoints. Holding.");
    publishPositionSetpoint(
      current_odom_.pose.pose.position.x,
      current_odom_.pose.pose.position.y,
      takeoff_altitude_, 0.0);
  }
}

// ---- DROP ----
void MissionManager::runDrop()
{
  // Hold position during drop
  if (odom_received_)
  {
    publishPositionSetpoint(
      current_odom_.pose.pose.position.x,
      current_odom_.pose.pose.position.y,
      takeoff_altitude_, 0.0);
  }

  double elapsed = getStateDuration();

  // Send drop signal via RC override for 1 second
  if (elapsed < 1.0)
  {
    publishDropSignal(2000);  // CH9 = 2000 (activate release mechanism)
    ROS_INFO_THROTTLE(0.5, "[MissionManager] DROP: Sending release signal...");
  }
  else
  {
    // Stop drop signal
    publishDropSignal(1500);  // CH9 = 1500 (neutral / stop)
    ROS_INFO("[MissionManager] Drop complete. Transitioning to LAND.");
    transitionTo(MissionState::LAND);
  }
}

// ---- LAND ----
void MissionManager::runLand()
{
  if (!odom_received_)
  {
    ROS_WARN_THROTTLE(1.0, "[MissionManager] LAND: No odometry data.");
    return;
  }

  // Command altitude = 0 (landing)
  publishPositionSetpoint(
    current_odom_.pose.pose.position.x,
    current_odom_.pose.pose.position.y,
    0.0, 0.0);

  double current_z = getCurrentZ();
  ROS_DEBUG("[MissionManager] LAND: current_z=%.2f", current_z);

  // When close to ground, disarm
  if (current_z < landing_altitude_)
  {
    ROS_INFO("[MissionManager] Landed (z=%.2f < %.2f). Disarming.", current_z, landing_altitude_);
    setArm(false);
    setMode("MANUAL");
    // Remain in LAND state (no further transitions)
  }
}

// =============================================================================
// Control Helpers
// =============================================================================

void MissionManager::publishPositionSetpoint(double x, double y, double z, double yaw)
{
  mavros_msgs::PositionTarget sp;
  sp.header.stamp = ros::Time::now();
  sp.header.frame_id = "map"; // Using map frame from FAST-LIO2

  sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
  sp.type_mask =
    mavros_msgs::PositionTarget::IGNORE_VX |
    mavros_msgs::PositionTarget::IGNORE_VY |
    mavros_msgs::PositionTarget::IGNORE_VZ |
    mavros_msgs::PositionTarget::IGNORE_AFX |
    mavros_msgs::PositionTarget::IGNORE_AFY |
    mavros_msgs::PositionTarget::IGNORE_AFZ |
    mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

  sp.position.x = x;
  sp.position.y = y;
  sp.position.z = z;
  sp.yaw = yaw;

  setpoint_pub_.publish(sp);
  last_setpoint_time_ = ros::Time::now();
}

void MissionManager::publishVelocitySetpoint(double vx, double vy, double vz, double yaw_rate)
{
  mavros_msgs::PositionTarget sp;
  sp.header.stamp = ros::Time::now();
  sp.header.frame_id = "map";

  sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
  sp.type_mask =
    mavros_msgs::PositionTarget::IGNORE_PX |
    mavros_msgs::PositionTarget::IGNORE_PY |
    mavros_msgs::PositionTarget::IGNORE_PZ |
    mavros_msgs::PositionTarget::IGNORE_AFX |
    mavros_msgs::PositionTarget::IGNORE_AFY |
    mavros_msgs::PositionTarget::IGNORE_AFZ |
    mavros_msgs::PositionTarget::IGNORE_YAW;

  sp.velocity.x = vx;
  sp.velocity.y = vy;
  sp.velocity.z = vz;
  sp.yaw_rate = yaw_rate;

  setpoint_pub_.publish(sp);
  last_setpoint_time_ = ros::Time::now();
}

void MissionManager::publishDropSignal(uint16_t ch_value)
{
  mavros_msgs::OverrideRCIn rc_msg;
  // CH9 is commonly used for auxiliary payload release
  rc_msg.channels[0] = 1500;  // Roll
  rc_msg.channels[1] = 1500;  // Pitch
  rc_msg.channels[2] = 1500;  // Throttle
  rc_msg.channels[3] = 1500;  // Yaw
  rc_msg.channels[4] = 1500;  // Aux1
  rc_msg.channels[5] = 1500;  // Aux2
  rc_msg.channels[6] = 1500;  // Aux3
  rc_msg.channels[7] = 1500;  // Aux4
  rc_msg.channels[8] = ch_value;  // CH9 = Cargo release
  rc_override_pub_.publish(rc_msg);
}

void MissionManager::setArm(bool arm)
{
  mavros_msgs::CommandBool arm_srv;
  arm_srv.request.value = arm;
  if (arm_client_.call(arm_srv))
  {
    ROS_INFO("[MissionManager] %s command succeeded: %s",
             arm ? "ARM" : "DISARM",
             arm_srv.response.success ? "true" : "false");
  }
  else
  {
    ROS_WARN("[MissionManager] %s service call failed.", arm ? "ARM" : "DISARM");
  }
}

void MissionManager::setMode(const std::string& mode)
{
  mavros_msgs::SetMode mode_srv;
  mode_srv.request.custom_mode = mode;
  if (mode_client_.call(mode_srv))
  {
    ROS_INFO("[MissionManager] SetMode %s: %s", mode.c_str(),
             mode_srv.response.mode_sent ? "success" : "failed");
  }
  else
  {
    ROS_WARN("[MissionManager] SetMode %s service call failed.", mode.c_str());
  }
}

// =============================================================================
// Waypoint Loading
// =============================================================================
bool MissionManager::loadWaypoints(const std::string& filename)
{
  try
  {
    YAML::Node config = YAML::LoadFile(filename);
    const YAML::Node& wps = config["waypoints"];
    if (!wps)
    {
      ROS_ERROR("[MissionManager] No 'waypoints' key found in %s", filename.c_str());
      return false;
    }

    waypoints_.clear();
    for (size_t i = 0; i < wps.size(); ++i)
    {
      Waypoint wp;
      wp.x   = wps[i]["x"].as<double>(0.0);
      wp.y   = wps[i]["y"].as<double>(0.0);
      wp.z   = wps[i]["z"].as<double>(takeoff_altitude_);
      wp.yaw = wps[i]["yaw"].as<double>(0.0);
      waypoints_.push_back(wp);
    }
    return true;
  }
  catch (const std::exception& e)
  {
    ROS_ERROR("[MissionManager] Failed to load waypoints: %s", e.what());
    return false;
  }
}

// =============================================================================
// Trajectory Loading (PathFollower)
// =============================================================================
bool MissionManager::loadTrajectory(const std::string& filename)
{
  // Load trajectory into PathFollower
  if (!path_follower_.loadTrajectory(filename))
  {
    return false;
  }

  // Also parse drop zone and control parameters from YAML for mission manager use
  try
  {
    YAML::Node config = YAML::LoadFile(filename);

    // ---- Drop zone ----
    const YAML::Node& dz = config["drop_zone"];
    if (dz)
    {
      drop_zone_x_ = dz["x"].as<double>(0.0);
      drop_zone_y_ = dz["y"].as<double>(0.0);
      drop_zone_z_ = dz["z"].as<double>(takeoff_altitude_);
      ROS_INFO("[MissionManager] Drop zone: (%.2f, %.2f, %.2f)",
               drop_zone_x_, drop_zone_y_, drop_zone_z_);
    }
    else
    {
      ROS_WARN("[MissionManager] No 'drop_zone' key in %s. Using origin as drop zone.",
               filename.c_str());
      drop_zone_x_ = 0.0;
      drop_zone_y_ = 0.0;
      drop_zone_z_ = takeoff_altitude_;
    }

    // ---- Control parameters ----
    const YAML::Node& ctrl = config["control"];
    if (ctrl)
    {
      cruise_speed_        = ctrl["cruise_speed"].as<double>(cruise_speed_);
      look_ahead_distance_ = ctrl["look_ahead_distance"].as<double>(look_ahead_distance_);
      deceleration_radius_ = ctrl["deceleration_radius"].as<double>(deceleration_radius_);
      min_speed_           = ctrl["min_speed"].as<double>(min_speed_);
    }
  }
  catch (const std::exception& e)
  {
    ROS_ERROR("[MissionManager] Failed to parse trajectory config: %s", e.what());
    return false;
  }

  return true;
}

// =============================================================================
// Trajectory Completion Check
// =============================================================================
bool MissionManager::isTrajectoryComplete() const
{
  // Trajectory is complete when the UAV is within deceleration_radius_ of the
  // drop zone and is moving slowly (i.e., the PathFollower has guided us there).
  //
  // Heuristic: if we have no trajectory loaded, fall back to legacy waypoint check.
  if (!path_follower_.hasTrajectory())
  {
    // Legacy waypoint logic: complete when all waypoints visited
    return (!waypoints_.empty() && current_wp_index_ >= waypoints_.size());
  }

  // Check if UAV is close to drop zone (within 2x waypoint_radius_)
  double dx = current_odom_.pose.pose.position.x - drop_zone_x_;
  double dy = current_odom_.pose.pose.position.y - drop_zone_y_;
  double dz = current_odom_.pose.pose.position.z - drop_zone_z_;
  double dist_to_drop = std::sqrt(dx*dx + dy*dy + dz*dz);

  // Check if we're near the end of the trajectory (look-ahead failed -> last point)
  // If look-ahead point equals the last trajectory point, we're at the end.
  if (dist_to_drop < waypoint_radius_ * 2.0)
  {
    ROS_DEBUG("[MissionManager] Close to drop zone (%.2f m). Trajectory complete.",
              dist_to_drop);
    return true;
  }

  return false;
}

// =============================================================================
// Utility
// =============================================================================
double MissionManager::getCurrentZ() const
{
  return current_odom_.pose.pose.position.z;
}

double MissionManager::distanceToPoint(double x, double y, double z) const
{
  double dx = current_odom_.pose.pose.position.x - x;
  double dy = current_odom_.pose.pose.position.y - y;
  double dz = current_odom_.pose.pose.position.z - z;
  return std::sqrt(dx*dx + dy*dy + dz*dz);
}

// =============================================================================
// Main entry point
// =============================================================================
int main(int argc, char** argv)
{
  ros::init(argc, argv, "mission_manager");
  ros::NodeHandle nh("~");

  MissionManager manager(nh);

  // Determine control rate
  double rate_hz = 20.0;
  nh.param<double>("control_rate", rate_hz, 20.0);
  ros::Rate rate(rate_hz);

  ROS_INFO("[MissionManager] Node started. Control rate: %.1f Hz", rate_hz);

  while (ros::ok())
  {
    ros::spinOnce();
    manager.update();
    rate.sleep();
  }

  return 0;
}