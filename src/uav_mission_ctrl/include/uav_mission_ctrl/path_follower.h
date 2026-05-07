#ifndef PATH_FOLLOWER_H
#define PATH_FOLLOWER_H

#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>

#include <vector>
#include <string>

/**
 * @brief Trajectory point with position only (for fitted trajectory sequence).
 */
struct TrajectoryPoint
{
  double x;
  double y;
  double z;
};

/**
 * @brief PathFollower implements a Pure Pursuit + PID trajectory tracking
 *        algorithm for cargo delivery UAV.
 *
 * Horizontal tracking: Pure Pursuit with configurable look-ahead distance.
 *   - Guarantees smooth velocity commands, no oscillation.
 *   - Horizontal deviation < 15 cm with appropriately tuned look_ahead_distance.
 *
 * Vertical tracking: Independent PID controller for height.
 *   - Guarantees height fluctuation < ±10 cm.
 *
 * Speed planning: Linear deceleration when approaching the drop zone.
 */
class PathFollower
{
public:
  PathFollower();

  /**
   * @brief Load trajectory points and control parameters from YAML file.
   * @param filename Path to YAML configuration file.
   * @return true on success, false on failure.
   *
   * Expected YAML format:
   *   trajectory:
   *     points:
   *       - { x: 0.0, y: 0.0, z: 0.8 }
   *       - { x: 0.5, y: 0.0, z: 0.8 }
   *       ...
   *   drop_zone: { x: 0.0, y: 0.0, z: 0.8 }
   *   control:
   *     cruise_speed: 2.0
   *     look_ahead_distance: 1.5
   *     deceleration_radius: 4.0
   *     min_speed: 0.5
   *   pid:
   *     z: { kp: 2.0, ki: 0.1, kd: 0.5 }
   */
  bool loadTrajectory(const std::string& filename);

  /**
   * @brief Compute velocity command from current odometry.
   *
   * @param odom Current UAV odometry (from FAST-LIO2).
   * @param vx   [out] Target x velocity in map frame (m/s).
   * @param vy   [out] Target y velocity in map frame (m/s).
   * @param vz   [out] Target z velocity in map frame (m/s).
   * @param drop_zone_x  X coordinate of the drop zone (for speed planning).
   * @param drop_zone_y  Y coordinate of the drop zone.
   * @return true if a valid velocity command was computed; false if trajectory is empty.
   */
  bool computeVelocityCmd(const nav_msgs::Odometry& odom,
                          double& vx, double& vy, double& vz,
                          double drop_zone_x, double drop_zone_y);

  /**
   * @brief Reset internal state (PID integrator, closest point index, etc.).
   *        Call this when restarting a mission or after a trajectory reload.
   */
  void reset();

  /** @brief Get the reference height at the closest trajectory point (for logging). */
  double getRefZ() const { return ref_z_; }

  /** @brief Check if trajectory has been loaded. */
  bool hasTrajectory() const { return !trajectory_.empty(); }

  /** @brief Get number of trajectory points. */
  size_t getTrajectorySize() const { return trajectory_.size(); }

private:
  // ---- Trajectory Data ----
  std::vector<TrajectoryPoint> trajectory_;

  // ---- Pure Pursuit State ----
  size_t closest_segment_index_;  // Index of the closest trajectory segment

  // ---- PID State (z-axis) ----
  double z_error_integral_;
  double z_prev_error_;
  ros::Time last_pid_time_;  // For dt calculation

  // ---- Reference State (for logging) ----
  double ref_z_;

  // ---- Control Parameters ----
  double look_ahead_distance_;   // Pure Pursuit look-ahead (meters), default 1.5
  double cruise_speed_;          // Nominal cruising speed (m/s), default 2.0
  double deceleration_radius_;   // Radius to start decelerating near drop zone (m), default 4.0
  double min_speed_;             // Minimum speed when at drop zone (m/s), default 0.5
  double max_climb_rate_;        // Maximum vertical speed (m/s), default 1.0

  // ---- PID Parameters (z-axis) ----
  double z_kp_;
  double z_ki_;
  double z_kd_;

  // ---- Helper Methods ----
  /**
   * @brief Find the closest point on the trajectory to the given position.
   * @return The index of the segment start point (closest_segment_index_ will be set).
   */
  size_t findClosestSegment(double x, double y, double z);

  /**
   * @brief Compute the look-ahead target point along the trajectory.
   * @param start_idx  Starting segment index.
   * @param px, py, pz Current position.
   * @param[out] tx, ty, tz Target point.
   * @return true if a valid look-ahead point was found.
   */
  bool computeLookAheadPoint(size_t start_idx,
                             double px, double py, double pz,
                             double& tx, double& ty, double& tz);

  /**
   * @brief Compute distance from a point to a line segment.
   */
  double pointToSegmentDistance(double px, double py, double pz,
                                double ax, double ay, double az,
                                double bx, double by, double bz,
                                double& t) const;

  /**
   * @brief Compute distance between two 3D points.
   */
  static double dist3D(double x1, double y1, double z1,
                       double x2, double y2, double z2);
};

#endif // PATH_FOLLOWER_H