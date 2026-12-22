/*
    Stanley control law, without ROS plumbing, so unit tests can call it directly.
    The node (stanley_controller.cpp) finds the closest waypoint and calls compute().
*/

#ifndef STANLEY_HPP_
#define STANLEY_HPP_

#include <cstddef>
#include <limits>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace stanley {

struct Params {
    double k_h;                 // heading error gain
    double k_e;                 // cross track error gain
    double k_soft;              // softening constant, stops atan2 saturating at low speed
    double max_steering_angle;  // rad
    double wheelbase;           // distance between front and rear axles
    bool   speed_limit_active;
    double speed_limit;         // m/s
    double speed_lookahead_s;   // s: command the slowest path speed within this much driving ahead (0 = closest waypoint)
    bool   closed = true;       // closed loop (the global raceline) or open (a local planner path: no wrap at the end)
    // curvature feedforward: k_ff * curvature * (wheelbase + understeer * speed^2), the steering the car
    // needs to follow the path's bend (measured understeer: rad lost per m/s^2 of sideways accel). 0 = off
    double k_ff = 0.0;
    double understeer = 0.0;      // rad per m/s^2
    double ff_lookahead_s = 0.0;  // s: take the feedforward curvature this far ahead (the steering lags)
    double curvature_span_m = 0.6;  // m: path length the curvature is measured over
    // yaw-rate damping: k_yaw * (speed * curvature - measured yaw rate). Opposes a weave or a rear
    // letting go before the heading and cross-track errors grow. 0 = off
    double k_yaw = 0.0;           // rad of steering per rad/s
    // speed schedule for k_h and k_e: both times clamp(gain_speed / |v|, gain_min, 1). Keeps the heading
    // loop's gain from growing with speed through the steering lag (the high-speed weave). 0 = off
    double gain_speed = 0.0;      // m/s: full gains at or below this speed
    double gain_min = 0.35;       // the smallest factor
    // grip cap on the steering: |steer| <= max_lat_accel * (wheelbase / v^2 + understeer), the steering that
    // asks for max_lat_accel sideways in the understeer model. Stops a bad pose or a big error from
    // commanding full lock at speed and spinning the car. 0 = off (only max_steering_angle)
    double max_lat_accel = 0.0;   // m/s^2
};

//base_link pose in the path frame, and the measured speed
struct State {
    double x;
    double y;
    double yaw;
    double speed;
    double yaw_rate = std::numeric_limits<double>::quiet_NaN();  // rad/s, + = left; NaN = unknown (no damping)
};

struct Result {
    double steering;       // rad, clamped
    double speed;          // m/s, from the path, capped
    double cte;            // + = car is right of path, - = left
    double heading_error;  // rad, wrapped to [-pi, pi]
    double heading_term;
    double cte_term;
    double gain_factor = 1.0;  // the speed schedule's factor on k_h and k_e
    double steer_cap = 0.0;    // rad: the steering limit used this tick (grip cap or max_steering_angle)
    double ff_term = 0.0;
    double yaw_term = 0.0;
    double curvature = 0.0;  // 1/m at the closest point, + = bends left
};

//wrap an angle to [-pi, pi]
double wrap_angle(double a);

//front axle position: stanley measures error here, not at base_link
void front_axle(const State& s, double wheelbase, double& fx, double& fy);

//drop repeated points (closed paths repeat the first pose at the end):
//a zero-length segment gives atan2(0,0) = 0 as the path heading and
//slams the steering to full lock once per lap
void drop_duplicate_points(std::vector<geometry_msgs::msg::PoseStamped>& poses);

//signed curvature (1/m, + = left) of the path around point idx, from the heading change over span_m
double path_curvature(const nav_msgs::msg::Path& path, size_t idx, double span_m, bool closed);

//the control law for one tick. closest_idx is the waypoint closest to the
//front axle; path must be non-empty with duplicate points dropped (an open
//path, p.closed == false, needs at least two points)
Result compute(const State& s, const nav_msgs::msg::Path& path, size_t closest_idx, const Params& p);

}  // namespace stanley

#endif
