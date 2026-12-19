/*
    Authors           : Jun Kim
    Last Date of Edit : 2026-07-21

    Stanley Controller Node

    
*/


#ifndef STANLEY_CONTROLLER_HPP_
#define STANLEY_CONTROLLER_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/point.hpp"

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "ackermann_msgs/msg/ackermann_drive.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"

#include "visualization_msgs/msg/marker_array.hpp"

#include "stanley.hpp"


enum stanley_state_ {
    INACTIVE,
    GLOBAL_FOLLOW   // armed; follows the local planner's path instead while it is usable
};

class Stanley_Controller_Node : public rclcpp::Node {
public:
    Stanley_Controller_Node();

private:
    //publishers
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr controls_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_markers_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cte_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr heading_err_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr heading_term_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cte_term_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr delta_pub_;

    //subscriptions
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dead_man_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr speed_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr yaw_rate_sub_;   // only with yaw_rate_topic set
    OnSetParametersCallbackHandle::SharedPtr param_cb_;                     // live gain changes
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_path_sub_;   // only with use_local_planner
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr local_active_sub_;

    //tf: the local planner's path comes in base_link and is followed in the map frame
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    

    //timer
    rclcpp::TimerBase::SharedPtr control_loop_timer;

    //callback functions
    void control_timer_callback();

    //helpers
    void init_parameters();
    void update_controller_state();
    ackermann_msgs::msg::AckermannDriveStamped calculate_control(const nav_msgs::msg::Path& path, bool closed);
    ackermann_msgs::msg::AckermannDriveStamped dead_stop();

    size_t find_closest_point(double x, double y);
    size_t find_closest_in(const nav_msgs::msg::Path& path, double x, double y);  // full scan, for the short local path
    void update_local_path_in_map();   // the latest local path, transformed into global_frame_id
    bool local_path_usable();          // active, fresh and at least two points
    double extractYaw(const geometry_msgs::msg::Quaternion &quat);

    void publish_debug_path();
    void publish_debug_vis(const nav_msgs::msg::Path& path,
                           bool closed,
                           const geometry_msgs::msg::Pose& base_link_pose,
                           size_t closest_idx,
                           double cross_track_error,
                           double heading_error,
                           double heading_term,
                           double cte_term,
                           double steering_cmd,
                           double velocity);

    //parameters
    std::string global_path_topic;
    std::string dead_man_active_topic;
    std::string ackermann_control_topic;
    std::string odom_topic;
    std::string speed_topic;
    std::string local_path_topic;     // /local_planner/path: base_link, open, speed in z
    std::string local_active_topic;   // /local_planner/active: follow the local path only while true
    bool use_local_planner;           // set by the launch file from LOCAL_PLANNER
    double local_path_timeout_s;      // fall back to the global path when the local one is older than this

    std::string global_frame_id;
    std::string local_frame_id;

    bool speed_limit_enable;
    double speed_limit;
    double max_steering_angle;
    double k_e;        // cross track error gain
    double k_h;        // heading error gain
    double k_soft;     // softening constant, stops atan2 saturating at low speed
    double wheelbase;  // distance between front and rear axles
    double current_velocity;
    bool enable_debug_vis;
    double control_rate_hz;    // control loop rate
    double debug_vis_rate_hz;  // debug topics publish at most this often
    double pose_timeout_s;     // stop when the last pose is older than this
    double speed_lookahead_s;  // command the slowest path speed this many seconds of driving ahead
    double k_ff = 0.0;               // curvature feedforward weight (0 = plain Stanley)
    double understeer = 0.0;         // rad per m/s^2 of sideways accel, for the feedforward
    double ff_lookahead_s = 0.0;     // s: feedforward curvature this far ahead
    double k_yaw = 0.0;              // yaw-rate damping, rad of steering per rad/s
    double gain_speed = 0.0;         // m/s: k_h and k_e fall as 1/v above this (0 = off)
    double gain_min = 0.35;          // the smallest factor on k_h and k_e
    double max_lat_accel = 0.0;      // m/s^2: grip cap on the steering at speed (0 = off)
    std::string yaw_rate_topic;      // Odometry with the measured yaw rate in twist.angular.z ("" = no damping)
    double yaw_rate_ = std::numeric_limits<double>::quiet_NaN();
    rclcpp::Time last_yaw_rate_rx_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_pose_rx_{0, 0, RCL_ROS_TIME};  // when the last pose arrived
    bool pose_lost_ = false;   // pose went stale while armed; cleared by releasing the dead man switch
    size_t vis_every_n_ = 1;   // control ticks per debug publish
    size_t tick_ = 0;

    //internal state and variables
    stanley_state_ controller_state;
    std_msgs::msg::Bool dead_man_active;
    nav_msgs::msg::Path current_global_path;
    nav_msgs::msg::Path received_local_path;   // as published (base_link)
    nav_msgs::msg::Path current_local_path;    // in global_frame_id, duplicates dropped
    bool local_path_pending_ = false;          // received_local_path not transformed yet
    bool local_active_ = false;
    rclcpp::Time local_path_rx_{0, 0, RCL_ROS_TIME};
    bool following_local_ = false;             // which path the last tick followed (for the log and debug viz)
    nav_msgs::msg::Odometry current_pose;

    //closest-point search state
    size_t prev_closest_idx_ = 0;
    bool   closest_idx_initialized_ = false;
    size_t closest_point_window_ = 20;            // waypoints searched ahead each tick
    double closest_point_recovery_dist_ = 2.0;
    rclcpp::Time last_recovery_scan_{0, 0, RCL_ROS_TIME};  // rate-limits the recovery full scan
    
    //last computed Stanley terms (for debug viz)
    size_t last_closest_idx_       = 0;
    double last_cross_track_error_ = 0.0;
    double last_heading_error_     = 0.0;
    double last_heading_term_      = 0.0;
    double last_cte_term_          = 0.0;
    double last_steering_cmd_      = 0.0;
};

#endif