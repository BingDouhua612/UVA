#include "uav_mission_ctrl/path_follower.h"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <algorithm>
#include <limits>
#include <ros/console.h>

// =============================================================================
// Constructor
// =============================================================================
PathFollower::PathFollower()
  : closest_segment_index_(0)
  , z_error_integral_(0.0)
  , z_prev_error_(0.0)
  , ref_z_(0.0)
  , look_ahead_distance_(1.5)
  , cruise_speed_(2.0)
  , deceleration_radius_(4.0)
  , min_speed_(0.5)
  , max_climb_rate_(1.0)
  , z_kp_(2.0)
  , z_ki_(0.1)
  , z_kd_(0.5)
{
  last_pid_time_ = ros::Time::now();
}

// =============================================================================
// Load trajectory from YAML
// =============================================================================
bool PathFollower::loadTrajectory(const std::string& filename)
{
  try
  {
    YAML::Node config = YAML::LoadFile(filename);

    // ---- Load trajectory points ----
    const YAML::Node& traj = config["trajectory"];
    if (!traj)
    {
      ROS_ERROR("[PathFollower] No 'trajectory' key found in %s", filename.c_str());
      return false;
    }

    const YAML::Node& points = traj["points"];
    if (!points || points.size() < 2)
    {
      ROS_ERROR("[PathFollower] 'trajectory.points' missing or has fewer than 2 points");
      return false;
    }

    trajectory_.clear();
    for (size_t i = 0; i < points.size(); ++i)
    {
      TrajectoryPoint pt;
      pt.x = points[i]["x"].as<double>(0.0);
      pt.y = points[i]["y"].as<double>(0.0);
      pt.z = points[i]["z"].as<double>(1.0);
      trajectory_.push_back(pt);
    }

    ROS_INFO("[PathFollower] Loaded %zu trajectory points from %s",
             trajectory_.size(), filename.c_str());

    // ---- Load control parameters ----
    const YAML::Node& ctrl = config["control"];
    if (ctrl)
    {
      cruise_speed_         = ctrl["cruise_speed"].as<double>(cruise_speed_);
      look_ahead_distance_  = ctrl["look_ahead_distance"].as<double>(look_ahead_distance_);
      deceleration_radius_  = ctrl["deceleration_radius"].as<double>(deceleration_radius_);
      min_speed_            = ctrl["min_speed"].as<double>(min_speed_);
    }

    // ---- Load PID parameters ----
    const YAML::Node& pid_cfg = config["pid"];
    if (pid_cfg)
    {
      const YAML::Node& z_pid = pid_cfg["z"];
      if (z_pid)
      {
        z_kp_ = z_pid["kp"].as<double>(z_kp_);
        z_ki_ = z_pid["ki"].as<double>(z_ki_);
        z_kd_ = z_pid["kd"].as<double>(z_kd_);
      }
    }

    ROS_INFO("[PathFollower] Parameters: cruise_speed=%.1f, look_ahead=%.2f, "
             "decel_radius=%.1f, min_speed=%.1f, z_kp=%.2f, z_ki=%.3f, z_kd=%.2f",
             cruise_speed_, look_ahead_distance_, deceleration_radius_,
             min_speed_, z_kp_, z_ki_, z_kd_);

    reset();
    return true;
  }
  catch (const std::exception& e)
  {
    ROS_ERROR("[PathFollower] Failed to load trajectory: %s", e.what());
    return false;
  }
}

// =============================================================================
// Compute velocity command (main algorithm entry point)
// =============================================================================
bool PathFollower::computeVelocityCmd(
    const nav_msgs::Odometry& odom,
    double& vx, double& vy, double& vz,
    double drop_zone_x, double drop_zone_y)
{
  if (trajectory_.empty())
  {
    ROS_WARN_THROTTLE(1.0, "[PathFollower] No trajectory loaded.");
    vx = vy = vz = 0.0;
    return false;
  }

  // Current position
  double px = odom.pose.pose.position.x;
  double py = odom.pose.pose.position.y;
  double pz = odom.pose.pose.position.z;

  // ---- Step 1: Find the closest segment on the trajectory ----
  closest_segment_index_ = findClosestSegment(px, py, pz);

  // ---- Step 2: Compute Pure Pursuit look-ahead target ----
  double tx, ty, tz;
  bool have_lookahead = computeLookAheadPoint(
      closest_segment_index_, px, py, pz, tx, ty, tz);

  if (!have_lookahead)
  {
    // Fallback: target the last trajectory point
    tx = trajectory_.back().x;
    ty = trajectory_.back().y;
    tz = trajectory_.back().z;
  }

  // Store reference height for logging
  ref_z_ = tz;

  // ---- Step 3: Speed planning based on distance to drop zone ----
  double dist_to_drop = dist3D(px, py, pz, drop_zone_x, drop_zone_y, pz); // horizontal only
  double desired_speed = cruise_speed_;

  if (dist_to_drop < deceleration_radius_)
  {
    // Linear deceleration
    double ratio = std::max(0.0, dist_to_drop / deceleration_radius_);
    desired_speed = cruise_speed_ * ratio + min_speed_ * (1.0 - ratio);
  }

  // ---- Step 4: Compute horizontal velocity (Pure Pursuit direction) ----
  double dx = tx - px;
  double dy = ty - py;
  double horiz_dist = std::sqrt(dx * dx + dy * dy);

  if (horiz_dist > 1e-6)
  {
    vx = (dx / horiz_dist) * desired_speed;
    vy = (dy / horiz_dist) * desired_speed;
  }
  else
  {
    // Already at target — hover in place
    vx = 0.0;
    vy = 0.0;
  }

  // ---- Step 5: Compute vertical velocity (PID) ----
  ros::Time now = ros::Time::now();
  double dt = (now - last_pid_time_).toSec();
  if (dt < 1e-6) dt = 0.02;  // Default 50 Hz if first call
  last_pid_time_ = now;

  double z_error = tz - pz;

  // Integral term with anti-windup
  z_error_integral_ += z_error * dt;
  // Clamp integral to prevent windup: ±2.0 m·s is a reasonable limit
  z_error_integral_ = std::max(-2.0, std::min(2.0, z_error_integral_));

  // Derivative term
  double z_derivative = (z_error - z_prev_error_) / dt;
  z_prev_error_ = z_error;

  // PID output
  double vz_raw = z_kp_ * z_error + z_ki_ * z_error_integral_ + z_kd_ * z_derivative;

  // Clamp vertical speed to prevent aggressive climbs
  vz = std::max(-max_climb_rate_, std::min(max_climb_rate_, vz_raw));

  ROS_DEBUG("[PathFollower] pos=(%.2f, %.2f, %.2f) target=(%.2f, %.2f, %.2f) "
            "speed=%.2f vz=%.2f z_err=%.3f dist_drop=%.1f",
            px, py, pz, tx, ty, tz, desired_speed, vz, z_error, dist_to_drop);

  return true;
}

// =============================================================================
// Reset internal state
// =============================================================================
void PathFollower::reset()
{
  closest_segment_index_ = 0;
  z_error_integral_ = 0.0;
  z_prev_error_ = 0.0;
  last_pid_time_ = ros::Time::now();
  ref_z_ = 0.0;
}

// =============================================================================
// Find closest trajectory segment
// =============================================================================
size_t PathFollower::findClosestSegment(double x, double y, double z)
{
  if (trajectory_.size() < 2)
    return 0;

  double min_dist = std::numeric_limits<double>::max();
  size_t best_idx = 0;

  // Search window: start from previous closest index ± search_window segments
  // This leverages temporal coherence (UAV moves continuously along the path)
  const size_t search_window = 20;
  size_t search_start = (closest_segment_index_ >= search_window)
                          ? closest_segment_index_ - search_window : 0;
  size_t search_end = std::min(trajectory_.size() - 1,
                               closest_segment_index_ + search_window);

  for (size_t i = search_start; i < search_end; ++i)
  {
    double t_param;  // Not used, we just want the distance
    double d = pointToSegmentDistance(
        x, y, z,
        trajectory_[i].x,     trajectory_[i].y,     trajectory_[i].z,
        trajectory_[i + 1].x, trajectory_[i + 1].y, trajectory_[i + 1].z,
        t_param);

    if (d < min_dist)
    {
      min_dist = d;
      best_idx = i;
    }
  }

  return best_idx;
}

// =============================================================================
// Compute look-ahead point along trajectory
// =============================================================================
bool PathFollower::computeLookAheadPoint(
    size_t start_idx,
    double px, double py, double pz,
    double& tx, double& ty, double& tz)
{
  if (trajectory_.size() < 2)
    return false;

  double accumulated = 0.0;

  // Start from the closest segment and walk forward along the trajectory
  for (size_t i = start_idx; i < trajectory_.size() - 1; ++i)
  {
    const auto& a = trajectory_[i];
    const auto& b = trajectory_[i + 1];
    double seg_len = dist3D(a.x, a.y, a.z, b.x, b.y, b.z);

    if (seg_len < 1e-6)
      continue;

    if (accumulated + seg_len >= look_ahead_distance_)
    {
      // Interpolate within this segment
      double remaining = look_ahead_distance_ - accumulated;
      double ratio = remaining / seg_len;
      ratio = std::max(0.0, std::min(1.0, ratio));

      tx = a.x + ratio * (b.x - a.x);
      ty = a.y + ratio * (b.y - a.y);
      tz = a.z + ratio * (b.z - a.z);
      return true;
    }

    accumulated += seg_len;
  }

  // Look-ahead distance exceeds trajectory length — use last point
  tx = trajectory_.back().x;
  ty = trajectory_.back().y;
  tz = trajectory_.back().z;
  return true;
}

// =============================================================================
// Point-to-segment distance with projection parameter t
// =============================================================================
double PathFollower::pointToSegmentDistance(
    double px, double py, double pz,
    double ax, double ay, double az,
    double bx, double by, double bz,
    double& t) const
{
  double abx = bx - ax;
  double aby = by - ay;
  double abz = bz - az;
  double apx = px - ax;
  double apy = py - ay;
  double apz = pz - az;

  double ab_sq = abx*abx + aby*aby + abz*abz;

  if (ab_sq < 1e-12)
  {
    // Degenerate segment (points coincide)
    t = 0.0;
    return dist3D(px, py, pz, ax, ay, az);
  }

  t = (apx*abx + apy*aby + apz*abz) / ab_sq;
  t = std::max(0.0, std::min(1.0, t));  // Clamp to segment

  // Closest point on segment
  double cx = ax + t * abx;
  double cy = ay + t * aby;
  double cz = az + t * abz;

  return dist3D(px, py, pz, cx, cy, cz);
}

// =============================================================================
// 3D distance
// =============================================================================
double PathFollower::dist3D(double x1, double y1, double z1,
                            double x2, double y2, double z2)
{
  double dx = x1 - x2;
  double dy = y1 - y2;
  double dz = z1 - z2;
  return std::sqrt(dx*dx + dy*dy + dz*dz);
}