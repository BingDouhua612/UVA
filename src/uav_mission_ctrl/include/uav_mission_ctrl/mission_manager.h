#ifndef MISSION_MANAGER_H
#define MISSION_MANAGER_H

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/OverrideRCIn.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/Point.h>

#include <vector>
#include <string>

#include "uav_mission_ctrl/path_follower.h"

/**
 * @brief Finite State Machine states for the cargo delivery mission.
 *
 * IDLE        - Waiting for arming and mode switch to start the mission.
 * TAKEOFF     - Ascending to 0.8m height.
 * HOVER_READY - Hovering at target altitude for 3 seconds before cruising.
 * CRUISE      - Following predefined waypoints sequentially.
 * DROP        - Activating the cargo release mechanism.
 * LAND        - Descending to ground and disarming.
 */
enum class MissionState
{
  IDLE,
  TAKEOFF,
  HOVER_READY,
  CRUISE,
  DROP,
  LAND
};

/**
 * @brief Converts MissionState enum to a human-readable string.
 */
inline std::string stateToString(MissionState state)
{
  switch (state)
  {
    case MissionState::IDLE:        return "IDLE";
    case MissionState::TAKEOFF:     return "TAKEOFF";
    case MissionState::HOVER_READY: return "HOVER_READY";
    case MissionState::CRUISE:      return "CRUISE";
    case MissionState::DROP:        return "DROP";
    case MissionState::LAND:        return "LAND";
    default:                        return "UNKNOWN";
  }
}

/**
 * @brief 2D waypoint with position and yaw.
 */
struct Waypoint
{
  double x;
  double y;
  double z;
  double yaw;  // radians
};

/**
 * @brief MissionManager implements an FSM-based controller for a UAV cargo
 *        delivery mission using FAST-LIO2 for localization and MAVROS/PX4
 *        for low-level flight control.
 *
 * Flow: IDLE -> TAKEOFF -> HOVER_READY -> CRUISE -> DROP -> LAND
 */
class MissionManager
{
public:
  /**
   * @brief Constructor. Loads parameters and initializes ROS interfaces.
   * @param nh NodeHandle in the private namespace for parameter loading.
   */
  explicit MissionManager(const ros::NodeHandle& nh);

  /**
   * @brief Main control loop. Runs periodically (e.g. at 20-50 Hz).
   *        Evaluates FSM transitions and publishes setpoints.
   */
  void update();

  /**
   * @brief Get the current state (read-only, for logging/debug).
   */
  MissionState getState() const { return state_; }

private:
  // ---- ROS Interfaces ----
  ros::NodeHandle nh_;
  ros::Subscriber odom_sub_;
  ros::Subscriber state_sub_;
  ros::Subscriber mission_start_sub_;
  ros::Publisher  setpoint_pub_;
  ros::ServiceClient arm_client_;
  ros::ServiceClient mode_client_;
  ros::Publisher  rc_override_pub_;
  ros::Publisher  mission_status_pub_;

  // ---- State & Timing ----
  MissionState state_;
  MissionState prev_state_;
  ros::Time state_entry_time_;     // Timestamp when current state was entered
  ros::Time hover_start_time_;     // For HOVER_READY duration tracking
  ros::Time last_setpoint_time_;   // For timeout detection

  // ---- State Machine Parameters (loaded from ROS param server) ----
  double takeoff_altitude_;        // Target altitude in meters (default 0.8)
  double hover_duration_;          // Hover time in seconds before cruising (default 3.0)
  double waypoint_radius_;         // Acceptance radius to consider waypoint reached (meters)
  double landing_altitude_;        // Altitude threshold to consider landing complete (meters)
  double max_setpoint_age_;        // Max age of last setpoint before triggering failsafe (seconds)
  std::string odom_topic_;         // FAST-LIO2 odometry topic
  std::string waypoint_file_;      // Path to waypoints YAML file (also used by PathFollower)
  double control_rate_;            // Control loop rate (Hz)

  // ---- PathFollower ----
  PathFollower path_follower_;

  // ---- Drop Zone (from YAML) ----
  double drop_zone_x_;
  double drop_zone_y_;
  double drop_zone_z_;
  double cruise_speed_;            // Cruise speed (m/s), passed to PathFollower via YAML
  double look_ahead_distance_;     // Pure Pursuit look-ahead distance (m)
  double deceleration_radius_;     // Deceleration start distance from drop zone (m)
  double min_speed_;               // Minimum speed at drop zone (m/s)

  // ---- Waypoint Navigation ----
  std::vector<Waypoint> waypoints_;
  size_t current_wp_index_;        // Index into waypoints_ vector

  // ---- State ----
  nav_msgs::Odometry current_odom_;
  mavros_msgs::State current_mavros_state_;
  bool odom_received_;
  bool mission_start_signal_;       // Triggered by external topic or key

  // ---- Helper Methods ----
  void transitionTo(MissionState new_state);
  double getStateDuration() const;

  // ---- Callbacks ----
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void mavrosStateCallback(const mavros_msgs::State::ConstPtr& msg);
  void missionStartCallback(const std_msgs::Bool::ConstPtr& msg);

  // ---- State-specific Behaviors ----
  void runIdle();
  void runTakeoff();
  void runHoverReady();
  void runCruise();
  void runDrop();
  void runLand();

  // ---- Control Helpers ----
  void publishPositionSetpoint(double x, double y, double z, double yaw);
  void publishVelocitySetpoint(double vx, double vy, double vz, double yaw_rate);
  void publishDropSignal(uint16_t ch_value = 2000);
  void setArm(bool arm);
  void setMode(const std::string& mode);

  // ---- Waypoint / Trajectory Loading ----
  bool loadWaypoints(const std::string& filename);
  bool loadTrajectory(const std::string& filename);

  // ---- Trajectory Completed Check ----
  bool isTrajectoryComplete() const;

  // ---- Utility ----
  double getCurrentZ() const;
  double distanceToPoint(double x, double y, double z) const;
};

#endif // MISSION_MANAGER_H