#pragma once

#include <angles/angles.h>
#include <base_local_planner/costmap_model.h>
#include <base_local_planner/goal_functions.h>
#include <base_local_planner/odometry_helper_ros.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_core/base_local_planner.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <mutex>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/MarkerArray.h>

#include <tracked_obstacle_msgs/TrackedCircle.h>
#include <tracked_obstacle_msgs/TrackedCircleArray.h>

namespace improved_dwa_local_planner {

class ImprovedDWALocalPlanner : public nav_core::BaseLocalPlanner {
public:
  ImprovedDWALocalPlanner();
  ~ImprovedDWALocalPlanner();

  void initialize(std::string name, tf2_ros::Buffer *tf,
                  costmap_2d::Costmap2DROS *costmap_ros) override;
  bool setPlan(const std::vector<geometry_msgs::PoseStamped> &plan) override;
  bool isGoalReached() override;
  bool computeVelocityCommands(geometry_msgs::Twist &cmd_vel) override;

  struct Gap {
    double gap_center_x;
    double gap_center_y;
    double gap_width;
    double time_until_closed;
    bool is_viable;
  };

private:

  Gap findGapBetweenObjects(
    const tracked_obstacle_msgs::TrackedCircle &obs1,
    const tracked_obstacle_msgs::TrackedCircle &obs2,
    const geometry_msgs::PoseStamped &robot_pose);

  std::map<int, ros::Time> passed_obstacles_;

  struct TrackedObstacle {
    int id;
    tracked_obstacle_msgs::TrackedCircle circle;
    ros::Time last_seen;
  };
  std::map<int, TrackedObstacle> obstacle_memory_;
  int generateObstacleId();
  int next_obstacle_id_ = 10000;

  double obstacle_memory_duration_;
  double prediction_horizon_;

  enum RejectReason {
    REJECT_NONE = 0,
    REJECT_STATIC = 1,
    REJECT_DYNAMIC = 2
  };

  struct Trajectory {
    double vx = 0.0;
    double vth = 0.0;
    double cost = -1.0;
    std::vector<geometry_msgs::PoseStamped> poses;
    int collision_pose_idx = -1;
    geometry_msgs::Point obstacle_pos;
    geometry_msgs::Point obstacle_start_pos;

    double debug_alpha = 0.0;
    double debug_path = 0.0;
    double debug_heading = 0.0;
    double debug_velocity = 0.0;
    double debug_min_safety = 0.0;
    double debug_turning_bonus = 0.0;
    double debug_speed_bonus = 0.0;
    std::string debug_state = "IDLE";
    RejectReason reject_reason = REJECT_NONE;
  };

  void trackedObstaclesCallback(
      const tracked_obstacle_msgs::TrackedCircleArray::ConstPtr &msg);

  Trajectory generateTrajectory(double vx, double vth);

  double
  scoreTrajectory(Trajectory &traj,
                  const std::vector<geometry_msgs::PoseStamped> &local_plan);

  double calculate_dis_hv(const Trajectory &traj,
                          const geometry_msgs::PoseStamped &robot_pose,
                          const tracked_obstacle_msgs::TrackedCircle &obs);

  double calculate_dis_fp(Trajectory &traj,
                          const tracked_obstacle_msgs::TrackedCircle &obs,
                          double safety_multiplier = 1.0);

  double getSafetyMultiplier(const tracked_obstacle_msgs::TrackedCircle &obs);

  void publishMarkers(const std::vector<Trajectory> &trajectories);
  void publishTrackedObstaclesViz();

  bool initialized_;
  tf2_ros::Buffer *tf_;
  costmap_2d::Costmap2DROS *costmap_ros_;

  ros::Subscriber tracked_obstacles_sub_;
  ros::Publisher local_plan_pub_;
  ros::Publisher candidate_trajs_pub_;
  ros::Publisher tracked_objects_pub_;
  ros::Publisher collision_markers_pub_;

  base_local_planner::OdometryHelperRos odom_helper_;

  std::vector<geometry_msgs::PoseStamped> global_plan_;
  tracked_obstacle_msgs::TrackedCircleArray last_tracked_obstacles_;

  std::mutex obstacles_mutex_;

  double alpha_;
  double beta_;
  double gamma_;
  double kappa_;
  double epsilon_;

  double max_vel_x_;
  double min_vel_x_;
  double max_vel_th_;
  double acc_lim_x_;
  double acc_lim_th_;

  double predict_time_;
  double dt_;
  int vx_samples_;
  int vth_samples_;

  double xy_goal_tolerance_;
  double yaw_goal_tolerance_;

  double speed_threshold_;

  double robot_radius_;
  double safe_clearance_dist_;
  double hard_collision_buffer_;
  double radar_range_;
  double safety_mult_unstable_;
  double safety_mult_ghost_;
  double safety_mult_ghost_unstable_;

  double rotation_cost_;

  double approach_penalty_weight_;

  double corridor_predict_time_;

  double corridor_cruising_speed_;

  double safe_crossing_margin_;

  double corridor_clear_margin_;

  bool allow_dynamic_fallback_;

  double fallback_speed_scale_;

  double fallback_min_safety_;
};

} 