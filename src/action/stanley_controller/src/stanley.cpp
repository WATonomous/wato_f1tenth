#include "stanley.hpp"

#include <algorithm>
#include <cmath>

namespace stanley {

double wrap_angle(double a) {

    while (a >  M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;

}

void front_axle(const State& s, double wheelbase, double& fx, double& fy) {

    fx = s.x + wheelbase * std::cos(s.yaw);
    fy = s.y + wheelbase * std::sin(s.yaw);

}

void drop_duplicate_points(std::vector<geometry_msgs::msg::PoseStamped>& poses) {

    auto same_xy = [](const geometry_msgs::msg::PoseStamped& a,
                      const geometry_msgs::msg::PoseStamped& b) {
        return std::hypot(a.pose.position.x - b.pose.position.x,
                          a.pose.position.y - b.pose.position.y) < 1e-3;
    };

    poses.erase(std::unique(poses.begin(), poses.end(), same_xy), poses.end());
    while (poses.size() > 1 && same_xy(poses.front(), poses.back())) {
        poses.pop_back();
    }

}

double path_curvature(const nav_msgs::msg::Path& path, size_t idx, double span_m, bool closed) {

    const auto& poses = path.poses;
    const size_t n = poses.size();
    if (n < 3) return 0.0;
    auto next = [&](size_t i) { return closed ? (i + 1) % n : std::min(i + 1, n - 1); };
    auto prev = [&](size_t i) { return closed ? (i + n - 1) % n : (i > 0 ? i - 1 : 0); };
    auto dist = [&](size_t a, size_t b) {
        return std::hypot(poses[b].pose.position.x - poses[a].pose.position.x,
                          poses[b].pose.position.y - poses[a].pose.position.y);
    };
    auto heading = [&](size_t i) {   //of the segment starting at i (the last one on an open path's end)
        size_t a = i, b = next(i);
        if (a == b) { a = prev(i); b = i; }
        return std::atan2(poses[b].pose.position.y - poses[a].pose.position.y,
                          poses[b].pose.position.x - poses[a].pose.position.x);
    };
    //walk half the span back and half ahead; the end segments' headings give the bend
    size_t back = idx, ahead = idx;
    double len = 0.0;
    for (double d = 0.0; d < span_m / 2 && prev(back) != back && prev(back) != idx; ) {
        const size_t b = prev(back); d += dist(b, back); len += dist(b, back); back = b;
    }
    for (double d = 0.0; d < span_m / 2 && next(ahead) != ahead && next(ahead) != back; ) {
        const size_t a = next(ahead); d += dist(ahead, a); len += dist(ahead, a); ahead = a;
    }
    if (len < 1e-6) return 0.0;
    return wrap_angle(heading(ahead) - heading(back)) / len;

}

Result compute(const State& s, const nav_msgs::msg::Path& path, size_t closest_idx, const Params& p) {

    const auto& poses = path.poses;
    const size_t n    = poses.size();

    double front_x, front_y;
    front_axle(s, p.wheelbase, front_x, front_y);

    //the path segment the front axle is on: closest -> next, or prev -> closest
    //when the axle hasn't reached the closest waypoint yet. A closed path wraps
    //from its last point to its first; an open one uses its last segment there
    auto segment_from = [&](size_t i, double& ax, double& ay, double& tx, double& ty) {
        size_t ia = i, ib = (i + 1) % n;
        if (!p.closed && i + 1 >= n) {
            ia = n >= 2 ? n - 2 : 0;
            ib = n - 1;
        }
        const auto& a = poses[ia].pose.position;
        const auto& b = poses[ib].pose.position;
        ax = a.x; ay = a.y;
        tx = b.x - a.x; ty = b.y - a.y;
        double len = std::hypot(tx, ty);
        if (len > 1e-6) { tx /= len; ty /= len; }
    };
    double ax, ay, tx, ty;
    segment_from(closest_idx, ax, ay, tx, ty);

    //path heading at closest point (closest -> next). taken before the segment
    //below can step back: the previous segment's heading lags in tight turns
    //and the car runs wide
    double path_heading = std::atan2(ty, tx);

    if ((front_x - ax) * tx + (front_y - ay) * ty < 0.0) {
        //an open path has nothing before its first point: stay on the first segment
        const size_t prev = p.closed ? (closest_idx + n - 1) % n : (closest_idx > 0 ? closest_idx - 1 : 0);
        segment_from(prev, ax, ay, tx, ty);
    }

    Result r;

    //cross track error: signed distance from the front axle to the segment's
    //line, along its normal (+ = car is right of path, - = left). measuring to
    //the line instead of the waypoint keeps the along-track offset out of it,
    //which otherwise saw-tooths at the waypoint spacing whenever heading_error != 0
    r.cte = ty * (front_x - ax) - tx * (front_y - ay);

    r.heading_error = wrap_angle(path_heading - s.yaw);

    //stanley terms
    //k_soft keeps the atan2 from saturating at ~pi/2 when the car is nearly
    //stopped; abs() guards the denominator against rolling backward
    //above gain_speed both gains fall as 1/v (down to gain_min), so the heading loop's gain stays roughly
    //flat with speed instead of outrunning the 0.12 s steering lag
    if (p.gain_speed > 0.0) {
        r.gain_factor = std::clamp(p.gain_speed / std::max(std::abs(s.speed), 0.1), p.gain_min, 1.0);
    }
    r.heading_term = r.gain_factor * p.k_h * r.heading_error;
    r.cte_term     = std::atan2(r.gain_factor * p.k_e * r.cte, std::abs(s.speed) + p.k_soft);

    //curvature feedforward, from a little ahead to make up for the steering lag, and yaw-rate damping
    const double v = std::abs(s.speed);
    r.curvature = path_curvature(path, closest_idx, p.curvature_span_m, p.closed);
    if (p.k_ff != 0.0) {
        size_t i = closest_idx;
        for (double d = 0.0; d < v * p.ff_lookahead_s; ) {
            const size_t j = p.closed ? (i + 1) % n : std::min(i + 1, n - 1);
            if (j == i || j == closest_idx) break;
            d += std::hypot(poses[j].pose.position.x - poses[i].pose.position.x,
                            poses[j].pose.position.y - poses[i].pose.position.y);
            i = j;
        }
        const double k_ahead = i == closest_idx ? r.curvature : path_curvature(path, i, p.curvature_span_m, p.closed);
        r.ff_term = p.k_ff * k_ahead * (p.wheelbase + p.understeer * v * v);
    }
    if (p.k_yaw != 0.0 && std::isfinite(s.yaw_rate)) {
        r.yaw_term = p.k_yaw * (s.speed * r.curvature - s.yaw_rate);
    }

    //grip cap: no more steering than asks for max_lat_accel sideways at this speed
    r.steer_cap = p.max_steering_angle;
    if (p.max_lat_accel > 0.0 && v > 0.5) {
        r.steer_cap = std::min(r.steer_cap, p.max_lat_accel * (p.wheelbase / (v * v) + p.understeer));
    }
    r.steering = std::clamp(r.heading_term + r.cte_term + r.ff_term + r.yaw_term, -r.steer_cap, r.steer_cap);

    //target speed from path z value: the slowest waypoint within speed_lookahead_s
    //of driving ahead, so the car starts braking before a slow corner, not in it
    r.speed = poses[closest_idx].pose.position.z;
    const double ahead = std::abs(s.speed) * p.speed_lookahead_s;
    double dist = 0.0;
    for (size_t k = 0, i = closest_idx; k + 1 < n && dist < ahead; k++) {
        if (!p.closed && i + 1 >= n) break;   //an open path ends: no look-ahead past it
        const size_t j = (i + 1) % n;
        dist += std::hypot(poses[j].pose.position.x - poses[i].pose.position.x,
                           poses[j].pose.position.y - poses[i].pose.position.y);
        r.speed = std::min(r.speed, poses[j].pose.position.z);
        i = j;
    }
    if (p.speed_limit_active) {
        r.speed = std::clamp(r.speed, 0.0, p.speed_limit);
    }

    return r;

}

}  // namespace stanley
