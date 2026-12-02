// overtake_manager - passes a slower vehicle through the left lane.
//
// The single owner of local_planner's input path: the launch file remaps
// local_planner's /lane/path_odom onto /overtake/path_odom, and this node
// republishes lane_node's path there. Unless it is overtaking, the message goes
// through unchanged. Overtaking, it publishes the lane path shifted to the left
// by a smooth lateral offset (lateral_shift.hpp) and back again, so the planner,
// the MPC, ACC and AEB all follow the shifted path without knowing about it.
// lane_node, local_planner and the MPC are not touched.
//
// The road is two lanes in one direction (the yellow dashed line divides them),
// with no traffic behind or in the left lane except static objects, so the
// checks are: the vehicle ahead is clearly slower than the cruise speed, the
// left lane is free for the whole pass (front lidar), and the vehicle is far
// enough behind before the path shifts back. Beside the ego the vehicle is out
// of the lidar's field of view; truck_tracker.hpp predicts it there.
//
// The path is published only from lane_node's callback, never from a timer: a
// dead lane_node must still look dead to local_planner's stale-lane check.
// The speed cap goes to trajectory_coordinator as a required constraint, so a
// dead overtake_manager holds the car.
//
// While the ego is in the left lane, lane_node keeps describing the RIGHT lane
// (it anchors on the yellow line and offsets it half a lane to the right, and
// drops white lines left of the yellow one), so the shifted path is
// re-anchored on live perception every frame. A fresh path that jumps sideways
// against the remembered lane is not used; the remembered one is shifted
// instead.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <av_feature_msgs/msg/overtake_status.hpp>
#include <av_feature_msgs/msg/velocity_constraint.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "av_common/geometry.hpp"
#include "av_common/map_model.hpp"
#include "av_common/point_cloud.hpp"
#include "av_common/projection.hpp"
#include "av_overtake_cpp/lateral_shift.hpp"
#include "av_overtake_cpp/truck_tracker.hpp"

using av::geom::Polyline;
using av_feature_msgs::msg::OvertakeStatus;
using av_feature_msgs::msg::VelocityConstraint;

namespace
{
    // OvertakeStatus state number to its name, for the status message and the log.
    const char *state_name(uint8_t s)
    {
        switch (s)
        {
        case OvertakeStatus::IDLE:
            return "IDLE";
        case OvertakeStatus::FOLLOW:
            return "FOLLOW";
        case OvertakeStatus::PULL_OUT:
            return "PULL_OUT";
        case OvertakeStatus::PASS:
            return "PASS";
        case OvertakeStatus::PULL_IN:
            return "PULL_IN";
        case OvertakeStatus::ABORT:
            return "ABORT";
        case OvertakeStatus::INHIBIT:
            return "INHIBIT";
        }
        return "UNKNOWN";
    }

    constexpr double kNoCap = 1e3;
} // namespace

class OvertakeManager : public rclcpp::Node
{
public:
    // Declare the mount, filter, decision, tracker, lane-memory and test-mode parameters, load the
    // course map for the road checks, subscribe to the lane path, odometry, cloud and target speed,
    // and create the path, constraint, status and marker publishers.
    OvertakeManager() : rclcpp::Node("overtake_manager"), tracker_(tracker_params())
    {
        // geometry - lidar_x / lidar_z mirror sedan.urdf.xacro, the half length
        // its ch_l, the lane width the course generator's
        mount_x_ = declare_parameter("lidar_x", 2.30);
        mount_z_ = declare_parameter("lidar_z", 0.60);
        bumper_x_ = declare_parameter("bumper_x_m", 2.25);
        lane_width_ = declare_parameter("lane_width_m", 3.5);
        filt_.min_range_m = declare_parameter("lidar_min_range_m", 0.3);
        filt_.max_range_m = declare_parameter("max_range_m", 40.0);
        filt_.max_lateral_m = declare_parameter("max_lateral_m", 8.0);
        filt_.min_height_m = declare_parameter("min_height_m", 0.3);
        filt_.max_height_m = declare_parameter("max_height_m", 3.0);
        voxel_m_ = declare_parameter("cluster_voxel_m", 0.5);
        min_points_ = declare_parameter("minimum_object_points", 3);
        right_half_ = declare_parameter("right_lane_half_width_m", 1.3); // vehicle points around the right-lane centre
        left_min_ = declare_parameter("left_lane_min_offset_m", 2.1);    // left-lane band, from the right-lane centre
        left_max_ = declare_parameter("left_lane_max_offset_m", 4.9);
        extend_m_ = declare_parameter("path_extension_m", 50.0); // straight extension past the perceived lane
        // a vehicle point further than lane_width_m + this from the map's road
        // centreline is off the road (the straight extension runs into
        // buildings before a bend); the margin covers the odometry drift
        road_gate_margin_ = declare_parameter("road_gate_margin_m", 2.0);

        // decision
        // the speed the car can reach: cruise is the lower of the target speed
        // and this (mpc_tracker_v2's max_speed_mps), so a target above the cap
        // does not make every vehicle at the ego's own speed look slow
        ego_max_speed_ = declare_parameter("ego_max_speed_mps", 3.0);
        min_delta_v_ = declare_parameter("min_speed_advantage_mps", 0.8); // cruise must beat the vehicle by this much
        abort_delta_v_ = declare_parameter("abort_speed_advantage_mps", 0.4);
        follow_confirm_ = declare_parameter("follow_confirm_sec", 3.0);
        follow_range_ = declare_parameter("follow_range_m", 25.0);
        min_start_gap_ = declare_parameter("min_start_gap_m", 6.0);
        max_start_gap_ = declare_parameter("max_start_gap_m", 15.0);
        merge_gap_ = declare_parameter("merge_gap_m", 5.0);                // ego rear ahead of the vehicle's front before shifting back
        abort_merge_gap_ = declare_parameter("abort_merge_gap_m", 3.0);    // ego front behind the vehicle's rear before shifting back
        // pulling in after a pass also needs the lidar to see the right lane
        // free from the ego's rear bumper to this far ahead of its front, so a
        // wrong track cannot steer the ego into a vehicle it can see
        right_free_min_ = declare_parameter("merge_right_free_m", 5.0);
        // a left-lane object seen within this of the ego's front is remembered
        // once it drops out of view beside the ego, until the ego's rear bumper
        // is this margin past its far end
        left_memory_ = declare_parameter("left_memory_m", 10.0);
        left_clear_margin_ = declare_parameter("left_clear_margin_m", 1.0);
        left_check_range_ = declare_parameter("left_check_range_m", 30.0); // the lidar cannot vouch for more of the left lane
        road_margin_ = declare_parameter("road_end_margin_m", 25.0);
        max_pass_sec_ = declare_parameter("max_pass_sec", 40.0);
        inhibit_sec_ = declare_parameter("inhibit_after_abort_sec", 20.0);
        shift_time_ = declare_parameter("shift_time_sec", 4.7);        // lateral shift duration at speed ...
        shift_min_m_ = declare_parameter("shift_min_length_m", 12.0);  // ... but never shorter than this
        overlap_offset_ = declare_parameter("overlap_offset_m", 2.65); // ego offset that clears the vehicle's side by 0.7 m
        pullout_min_gap_ = declare_parameter("pullout_min_gap_m", 2.0);
        pullout_gain_ = declare_parameter("pullout_gap_gain_per_sec", 0.5);
        abort_floor_ = declare_parameter("abort_min_speed_mps", 0.3); // keep rolling: the car cannot steer back while stopped
        stop_decel_ = declare_parameter("left_block_decel_mps2", 1.0);

        // track
        rear_margin_ = declare_parameter("rear_visible_margin_m", 0.5);
        front_view_offset_ = declare_parameter("front_view_offset_m", 2.5);
        lost_sec_ = declare_parameter("track_lost_sec", 1.0);

        // lane memory and freshness
        join_max_ = declare_parameter("lane_join_max_m", 1.0);
        jump_gate_ = declare_parameter("lane_jump_gate_m", 1.2);
        memory_behind_ = declare_parameter("lane_memory_behind_m", 15.0);
        input_stale_ = declare_parameter("input_stale_sec", 0.5);
        validity_ = declare_parameter("constraint_validity_sec", 0.3);
        cruise_stale_ = declare_parameter("cruise_stale_sec", 1.0);

        // test mode: shift out at this ego progress [m] (no vehicle needed),
        // hold for forced_shift_hold_m, shift back; < 0 = off
        forced_at_ = declare_parameter("forced_shift_at_m", -1.0);
        forced_hold_ = declare_parameter("forced_shift_hold_m", 20.0);

        // the course map, for "is there road left for a whole pass"
        const auto map_path = declare_parameter("map_path", std::string(""));
        const double mo_x = declare_parameter("map_origin_x", 0.0);
        const double mo_y = declare_parameter("map_origin_y", 0.0);
        const double mo_yaw = declare_parameter("map_origin_yaw", 0.0);
        if (!map_path.empty())
        {
            try
            {
                const auto m = av::MapModel::load(map_path, mo_x, mo_y, mo_yaw);
                if (m.course_centerline.size() >= 2)
                {
                    course_ = m.course_centerline;
                    course_len_ = av::geom::arc_length(course_).back();
                }
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(get_logger(), "map load failed: %s -- no road-end check", e.what());
            }
        }

        sub_lane_ = create_subscription<nav_msgs::msg::Path>(
            "/lane/path_odom", 10, [this](nav_msgs::msg::Path::ConstSharedPtr m)
            { on_lane(m); });
        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom_ekf", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m)
            { on_odom(*m); });
        sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/lidar/front/points", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m)
            { on_cloud(*m); });
        sub_cruise_ = create_subscription<std_msgs::msg::Float64>(
            "/maneuver/target_speed", rclcpp::SensorDataQoS(),
            [this](std_msgs::msg::Float64::ConstSharedPtr m)
            { cruise_ = m->data; cruise_t_ = now(); });

        pub_path_ = create_publisher<nav_msgs::msg::Path>("/overtake/path_odom", 10);
        pub_constraint_ = create_publisher<VelocityConstraint>("/feature/overtake/constraint", 10);
        pub_status_ = create_publisher<OvertakeStatus>("/overtake/status", 10);
        pub_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("/overtake/debug_markers", 10);
    }

private:
    // Declare the truck tracker's parameters (gains, gate, length prior, unseen speed-up bounds,
    // confirmation hits).
    av::overtake::TruckTracker::Params tracker_params()
    {
        av::overtake::TruckTracker::Params p;
        p.alpha = declare_parameter("tracker_alpha", 0.4);
        p.beta = declare_parameter("tracker_beta", 0.1);
        p.gate_m = declare_parameter("tracker_gate_m", 2.5);
        p.length_prior_m = declare_parameter("vehicle_length_prior_m", 6.0);
        p.accel_bound = declare_parameter("vehicle_accel_bound_mps2", 0.3);
        p.speed_gain_bound = declare_parameter("vehicle_speed_gain_bound_mps", 0.5);
        p.confirm_hits = declare_parameter("track_confirm_hits", 5);
        return p;
    }

    // ------------------------------------------------------------ inputs

    // Store the pose and speed, and advance the world-stable progress by the motion projected on
    // the remembered lane direction (a lane change adds no progress).
    // @param m /odom_ekf
    void on_odom(const nav_msgs::msg::Odometry &m)
    {
        const auto &q = m.pose.pose.orientation;
        av::proj::Pose2d p{m.pose.pose.position.x, m.pose.pose.position.y,
                           std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
        if (pose_)
        {
            // progress along the lane, not distance driven: a lane change adds
            // path length that the vehicle beside us does not see
            const Eigen::Vector2d d(p.x - pose_->x, p.y - pose_->y);
            progress_ += mem_.size() >= 2 ? d.dot(lane_dir_at({p.x, p.y})) : d.norm();
        }
        pose_ = p;
        v_ego_ = std::hypot(m.twist.twist.linear.x, m.twist.twist.linear.y);
        odom_t_ = now();
    }

    // Remember the new lane frame (a rejected one marks the anchor unsteady); republish it
    // unchanged when there is no shift, else publish the remembered lane ahead of the ego moved
    // left by the profile. The only place the path is published.
    // @param msg /lane/path_odom from lane_node
    void on_lane(const nav_msgs::msg::Path::ConstSharedPtr &msg)
    {
        Polyline fresh;
        for (const auto &ps : msg->poses)
            fresh.emplace_back(ps.pose.position.x, ps.pose.position.y);
        lane_t_ = now();
        const bool accepted = remember(fresh);
        if (!accepted)
            last_reject_t_ = now();

        if (prof_.zero())
        {
            pub_path_->publish(*msg); // not overtaking: lane_node's path, untouched
            return;
        }
        if (!pose_ || mem_.size() < 2)
            return; // nothing to shift: local_planner's lane goes stale and the MPC stops

        // the remembered lane from just behind the ego on, shifted
        const auto s_mem = av::geom::arc_length(mem_);
        const double s_ego = av::overtake::signed_s(mem_, {pose_->x, pose_->y});
        Polyline ahead;
        for (size_t i = 0; i < mem_.size(); ++i)
            if (s_mem[i] >= s_ego - 1.0)
                ahead.push_back(mem_[i]);
        if (ahead.size() < 2 || s_mem.back() - s_ego < 3.0)
            return; // the remembered lane has run out: let the planner go stale
        const double s_ego_ahead = av::overtake::signed_s(ahead, {pose_->x, pose_->y});
        const auto shifted = av::overtake::offset_path(ahead, prof_, progress_, s_ego_ahead);

        nav_msgs::msg::Path out;
        out.header = msg->header;
        for (const auto &p : shifted)
        {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = out.header;
            ps.pose.position.x = p.x();
            ps.pose.position.y = p.y();
            out.poses.push_back(ps);
        }
        pub_path_->publish(out);
    }

    // Keep the perceived lane (odom) from memory_behind_m behind the ego to the
    // newest detection's end. A detection that starts more than lane_jump_gate_m
    // sideways of the remembered lane, where the two overlap, is not used.
    // @param fresh the new lane detection (odom)
    // @return false when the detection was rejected (too short, or past the jump gate)
    bool remember(const Polyline &fresh)
    {
        if (fresh.size() < 2)
            return false;
        Polyline kept;
        if (mem_.size() >= 2)
        {
            const auto pr = av::geom::project_point(mem_, fresh.front());
            const auto s_mem = av::geom::arc_length(mem_);
            const bool overlaps = pr.s < s_mem.back() - 0.5;
            if (overlaps && pr.dist > jump_gate_)
                return false;
            if (pr.dist < join_max_)
            {
                const double s_min = pose_ ? av::overtake::signed_s(mem_, {pose_->x, pose_->y}) - memory_behind_
                                           : -std::numeric_limits<double>::max();
                for (size_t i = 0; i < mem_.size(); ++i)
                    if (s_mem[i] >= s_min && s_mem[i] < pr.s - 0.25)
                        kept.push_back(mem_[i]);
            }
        }
        kept.insert(kept.end(), fresh.begin(), fresh.end());
        mem_ = std::move(kept);
        return true;
    }

    // Unit direction of the remembered lane at the projection of a point.
    // @param q point in odom
    Eigen::Vector2d lane_dir_at(const Eigen::Vector2d &q) const
    {
        const Polyline &l = ref_lane();
        const double h = av::geom::heading_at(l, std::max(0.0, av::overtake::signed_s(l, q)));
        return {std::cos(h), std::sin(h)};
    }

    // The lane progress and the vehicle measurements are taken along: the snapshot from the
    // manoeuvre's start while manoeuvring, the live remembered lane otherwise.
    //
    // The lane that progress and the vehicle measurements are taken along.
    // While shifted, lane_node sees the lane from a car yawed up to about 27
    // deg and has published paths 30-40 deg off the road and 0.5-0.8 m to one
    // side; projected onto such a lane the vehicle's rear jumps by a metre and
    // its speed estimate with it (a false "vehicle sped up" abort). So from the
    // pull-out to the end of the manoeuvre both use the lane as remembered when
    // it started, with the car still straight in its lane; the published path
    // keeps following the live lane.
    const Polyline &ref_lane() const { return ref_frozen_ ? ref_lane_ : mem_; }
    // Once per cloud: on entering a manoeuvre (PULL_OUT, PASS, PULL_IN, ABORT) snapshot the
    // remembered lane and extend it 200 m straight; back to IDLE, FOLLOW or INHIBIT let it go, so
    // ref_lane() is the live lane again.
    void update_ref_lane()
    {
        const bool manoeuvre = state_ == OvertakeStatus::PULL_OUT || state_ == OvertakeStatus::PASS ||
                               state_ == OvertakeStatus::PULL_IN || state_ == OvertakeStatus::ABORT;
        if (manoeuvre && !ref_frozen_)
        {
            // straight on far enough for a whole pass (an abort included) plus
            // the lidar range ahead of it
            ref_lane_ = mem_;
            const Eigen::Vector2d d = (ref_lane_.back() - ref_lane_[ref_lane_.size() - 2]).normalized();
            ref_lane_.push_back(ref_lane_.back() + d * 200.0);
        }
        ref_frozen_ = manoeuvre;
    }

    // ------------------------------------------------------------ per cloud

    struct Candidate
    {
        double s_min, s_max; // world-stable arc length of its nearest and farthest right-lane point
        int n;
    };

    // One cloud: check the inputs are fresh (else publish nothing and the coordinator holds), sort
    // object points into right-lane vehicle candidates and left-lane obstacles (each point
    // projected once on the lane), then track, step the state machine and publish.
    // @param cloud the lidar cloud in the sensor frame
    void on_cloud(const sensor_msgs::msg::PointCloud2 &cloud)
    {
        const rclcpp::Time now_t = now();
        const double t = now_t.seconds();
        const bool cruise_fresh = (now_t - cruise_t_).seconds() <= cruise_stale_;
        if (!pose_ || mem_.size() < 2 || (now_t - odom_t_).seconds() > input_stale_ ||
            (now_t - lane_t_).seconds() > input_stale_)
        {
            // publish nothing: the coordinator lists this constraint as required and holds
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for fresh /odom_ekf and /lane/path_odom");
            return;
        }

        // the right lane: remembered lane (frozen while manoeuvring) + a straight extension
        update_ref_lane();
        Polyline lane = ref_lane();
        {
            const Eigen::Vector2d d = (lane.back() - lane[lane.size() - 2]).normalized();
            lane.push_back(lane.back() + d * extend_m_);
        }
        const Eigen::Vector2d ego_xy(pose_->x, pose_->y);
        const double s_ego_lane = av::overtake::signed_s(lane, ego_xy);
        const double s_ego = progress_;
        const double s_sensor = s_ego + mount_x_;
        const double d_ego = prof_.at(s_ego);
        // where the car actually is on that lane: lateral (+ left) and heading
        // against it, for the field-of-view test in track()
        const auto ego_on_lane = av::geom::project_point(lane, ego_xy);
        const double psi_ego =
            av::geom::wrap_angle(pose_->yaw - av::geom::heading_at(lane, std::max(0.0, ego_on_lane.s)));

        // objects: vehicle candidates in the right lane, and the free length of the left lane
        std::vector<Candidate> cands;
        double left_free = left_check_range_ + 10.0;
        // the right lane from the ego's front to its nearest object seen this
        // cloud; negative when an object is beside the ego (rear bumper on)
        double right_free = left_check_range_ + 10.0;
        const auto pts = av::cloud::cloud_points_base(cloud, mount_x_, mount_z_, filt_);
        for (const auto &obj : av::cloud::connected_objects(pts, voxel_m_))
        {
            if (static_cast<int>(obj.size()) < min_points_)
                continue;
            Candidate c{std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(), 0};
            int n_left = 0;
            double s_left = std::numeric_limits<double>::max();
            double s_left_far = -std::numeric_limits<double>::max();
            for (size_t i : obj)
            {
                const Eigen::Vector2d q = pose_->odom_of({pts[i].x(), pts[i].y()});
                const auto pr = av::geom::project_point(lane, q);
                const double s_w = s_ego + av::overtake::signed_s(lane, q, pr) - s_ego_lane;
                if (std::abs(pr.lateral) <= right_half_ && on_road(q))
                {
                    c.s_min = std::min(c.s_min, s_w);
                    c.s_max = std::max(c.s_max, s_w);
                    ++c.n;
                }
                else if (pr.lateral >= left_min_ && pr.lateral <= left_max_ && s_w > s_ego - bumper_x_)
                {
                    s_left = std::min(s_left, s_w);
                    s_left_far = std::max(s_left_far, s_w);
                    ++n_left;
                }
            }
            if (c.n >= min_points_ && c.s_max > s_ego - bumper_x_)
            {
                cands.push_back(c);
                right_free = std::min(right_free, c.s_min - (s_ego + bumper_x_));
            }
            if (n_left >= min_points_)
            {
                left_free = std::min(left_free, s_left - (s_ego + bumper_x_));
                // near the ego it is about to leave the +-60 deg view beside us
                if (s_left - (s_ego + bumper_x_) <= left_memory_)
                    left_beside_until_ = std::max(left_beside_until_, s_left_far);
            }
        }
        // An object seen in the left lane near the ego and since lost from view
        // is beside it (a faster one would still be in view ahead): the left
        // lane stays blocked until the ego's rear is past its far end.
        if (s_ego - bumper_x_ <= left_beside_until_ + left_clear_margin_)
            left_free = 0.0;
        left_free = std::max(0.0, left_free);
        right_free_ = right_free;

        const bool visible = track(t, cands, s_sensor, d_ego, ego_on_lane.lateral, psi_ego);
        step(t, visible, left_free, cruise_fresh);
        publish(now_t, visible, left_free);
    }

    // Whether an odom point lies on the road by the course map. Only vehicle
    // candidates are gated: hiding a point from the left-lane check could hide
    // a real obstacle, while a vehicle missed here only means no overtake.
    // Without a map every point counts.
    // @param q point in odom
    bool on_road(const Eigen::Vector2d &q) const
    {
        if (course_.size() < 2)
            return true;
        return std::abs(av::geom::project_point(course_, q).lateral) <= lane_width_ + road_gate_margin_;
    }

    // Update the vehicle track from this cloud's candidates. Returns whether
    // the vehicle was measured. A new track is tentative until it has been
    // measured on track_confirm_hits clouds in a row; one miss drops it.
    // @param t cloud time (s)
    // @param cands right-lane vehicle candidates in world-stable arc length
    // @param s_sensor world-stable arc length of the lidar
    // @param d_ego the planned lateral shift at the ego (m, + left)
    // @param lat_ego measured lateral offset of the ego from the lane (m, + left)
    // @param psi_ego ego heading against the lane (rad, + left)
    bool track(double t, const std::vector<Candidate> &cands, double s_sensor, double d_ego, double lat_ego,
               double psi_ego)
    {
        const bool passing = state_ == OvertakeStatus::PULL_OUT || state_ == OvertakeStatus::PASS ||
                             state_ == OvertakeStatus::PULL_IN || state_ == OvertakeStatus::ABORT;
        // A corner is measured only while it is inside the lidar's +-60 deg: the
        // vehicle's left side is side_lat to the side of the sensor, so the field
        // of view meets it min_ahead ahead. Nearer than that the cluster's nearest
        // point is the edge of the view, not the rear, and it moves with the ego:
        // taken as the rear it drags the speed estimate up to the ego's speed.
        // The view turns with the car: yawed psi to the left (away from the
        // vehicle) its right edge is at 60 deg - psi and the sensor sits
        // lidar_x sin(psi) further left, so the edge meets the side further
        // ahead (1.85 m instead of 1.4 m at 7 deg, a false "vehicle sped up"
        // abort in PASS, 2026-11-22). Worst case of the commanded and measured
        // lateral, and no credit for a heading towards the vehicle: a stricter
        // test only costs a measurement.
        const double psi = std::clamp(psi_ego, 0.0, 0.5);
        const double lat_sensor = std::max(d_ego, lat_ego) + mount_x_ * std::sin(psi);
        const double side_lat = std::max(0.1, lat_sensor - 0.5 * 2.1);
        const double min_ahead =
            side_lat / std::tan(60.0 * M_PI / 180.0 - psi) + mount_x_ * (std::cos(psi) - 1.0) + 0.3;
        auto meas = [&](const Candidate &c)
        {
            std::optional<double> zr, zf;
            if (c.s_min > s_sensor + std::max(rear_margin_, min_ahead))
                zr = c.s_min;
            if (d_ego >= front_view_offset_ && c.s_max - s_sensor >= min_ahead &&
                c.s_max - s_sensor <= filt_.max_range_m - 2.0 && c.s_max - c.s_min >= 2.0)
                zf = c.s_max;
            return std::make_pair(zr, zf);
        };

        if (!tracker_.tracked())
        {
            if (passing)
                return false; // never pick up a different vehicle mid-manoeuvre
            // the nearest vehicle ahead whose rear face is in view
            const Candidate *best = nullptr;
            for (const auto &c : cands)
                if (c.s_min > s_sensor + rear_margin_ && (!best || c.s_min < best->s_min))
                    best = &c;
            if (!best)
                return false;
            // assume it moves at our speed until the filter learns better, so a
            // new track is never "slow" on its first cloud
            tracker_.start(t, best->s_min, v_ego_);
            return true;
        }

        // the candidate closest to the prediction
        const Candidate *best = nullptr;
        double best_r = std::numeric_limits<double>::max();
        for (const auto &c : cands)
        {
            const auto [zr, zf] = meas(c);
            const auto r = tracker_.residual(t, zr, zf);
            if (r && std::abs(*r) < best_r)
            {
                best_r = std::abs(*r);
                best = &c;
            }
        }
        if (best)
        {
            const auto [zr, zf] = meas(*best);
            if (tracker_.update(t, zr, zf))
                return true;
        }
        // not seen: a tentative track is dropped at once; in a manoeuvre the
        // prediction carries on; otherwise the track is dropped after lost_sec_
        if (!tracker_.confirmed() || (!passing && tracker_.blind_sec(t) > lost_sec_))
            tracker_.reset();
        return false;
    }

    // ------------------------------------------------------------ decisions

    // The cruise speed the decisions use: the lower of /maneuver/target_speed and ego_max_speed_mps
    // (the MPC's speed cap), so a target above the cap does not make a vehicle at the ego's own
    // speed look slow.
    double cruise() const { return std::min(cruise_, ego_max_speed_); }
    // Length of a lateral shift at speed v: shift_time_sec x v, never below shift_min_length_m.
    double shift_length(double v) const { return std::max(shift_min_m_, v * shift_time_); }
    // Ego front bumper to the tracked vehicle's predicted rear, along the lane (negative once
    // alongside).
    double gap(double t) const { return tracker_.rear_at(t) - (progress_ + bumper_x_); }
    // Ego rear bumper ahead of the vehicle's conservative front (front_bound, which assumes it sped
    // up while unseen); the merge-back test.
    double clear(double t) const { return (progress_ - bumper_x_) - tracker_.front_bound(t); }

    // The distance the ego still needs in the left lane to finish the pass at cruise: closing to
    // merge_gap_m ahead of the vehicle at the speed difference, plus one shift length to pull back
    // in.
    double pass_distance(double t) const
    {
        const double v = cruise();
        const double dv = std::max(0.1, v - tracker_.speed());
        const double rel = std::max(0.0, merge_gap_ - clear(t));
        return v * rel / dv + shift_length(v);
    }

    // Course length left ahead of the ego on the map's centre line (unbounded without a map), for
    // the "enough road for a whole pass" check.
    double road_left() const
    {
        if (course_.size() < 2 || !pose_)
            return std::numeric_limits<double>::max();
        return course_len_ - av::geom::project_point(course_, {pose_->x, pose_->y}).s;
    }

    // True when no lane frame was rejected by the jump gate in the last 2 s, i.e. the remembered
    // lane is steady enough to start or keep a shift.
    bool anchor_ok(double t) const { return t - last_reject_t_.seconds() > 2.0; }

    // Switch state, log the transition with its reason once, and remember when the state began.
    // @param s the new OvertakeStatus state
    // @param why reason, kept for the status message
    void enter(uint8_t s, double t, const std::string &why)
    {
        if (s != state_)
            RCLCPP_INFO(get_logger(), "%s -> %s: %s", state_name(state_), state_name(s), why.c_str());
        state_ = s;
        state_t_ = t;
        reason_ = why;
    }

    // The state machine: the forced test shift, then IDLE -> FOLLOW (slower vehicle in range) ->
    // PULL_OUT (start gates: confirm time, gap window, steady lane, free left lane, road left) ->
    // PASS -> PULL_IN (clear by merge_gap_m) -> IDLE, with ABORT and INHIBIT.
    // @param visible the vehicle was measured on this cloud
    // @param left_free free length of the left lane ahead (m)
    // @param cruise_fresh a recent /maneuver/target_speed exists
    void step(double t, bool visible, double left_free, bool cruise_fresh)
    {
        const double s_ego = progress_;
        const bool tracked = tracker_.confirmed();
        const double vt = tracker_.speed();
        const bool slow = tracked && cruise_fresh && cruise() - vt >= min_delta_v_;
        char why[160];

        // test mode: a shift out and back with no vehicle
        if (forced_at_ >= 0.0 && !forced_done_ && state_ == OvertakeStatus::IDLE && s_ego >= forced_at_)
        {
            forced_ = true;
            forced_done_ = true;
            prof_ = av::overtake::retarget(prof_, s_ego, lane_width_, shift_length(v_ego_));
            enter(OvertakeStatus::PULL_OUT, t, "forced shift (test mode)");
            return;
        }
        if (forced_)
        {
            if (state_ == OvertakeStatus::PULL_OUT && prof_.done(s_ego))
            {
                forced_pass_until_ = s_ego + forced_hold_;
                enter(OvertakeStatus::PASS, t, "forced shift: holding");
            }
            else if (state_ == OvertakeStatus::PASS && s_ego >= forced_pass_until_)
            {
                prof_ = av::overtake::retarget(prof_, s_ego, 0.0, shift_length(v_ego_));
                enter(OvertakeStatus::PULL_IN, t, "forced shift: back");
            }
            else if (state_ == OvertakeStatus::PULL_IN && prof_.done(s_ego))
            {
                prof_ = {};
                forced_ = false;
                enter(OvertakeStatus::IDLE, t, "forced shift done");
            }
            return;
        }

        switch (state_)
        {
        case OvertakeStatus::IDLE:
            if (slow && gap(t) < follow_range_)
            {
                std::snprintf(why, sizeof(why), "vehicle %.1f m ahead at %.1f m/s", gap(t), vt);
                enter(OvertakeStatus::FOLLOW, t, why);
            }
            break;

        case OvertakeStatus::FOLLOW:
        {
            if (!slow)
            {
                if (t - state_t_ > 2.0 || !tracked)
                    enter(OvertakeStatus::IDLE, t, tracked ? "vehicle no longer slower" : "vehicle lost");
                break;
            }
            const double need = pass_distance(t);
            const char *no = nullptr;
            if (t - state_t_ < follow_confirm_)
                no = "confirming";
            else if (!visible)
                no = "vehicle not in view";
            else if (gap(t) < min_start_gap_ || gap(t) > max_start_gap_)
                no = "gap outside the start window";
            else if (!anchor_ok(t))
                no = "lane perception unsteady";
            else if (left_blocked(left_free, need))
                no = "left lane not free";
            else if (road_left() < need + road_margin_)
                no = "not enough road left";
            if (no)
            {
                std::snprintf(why, sizeof(why), "following %.1f m/s vehicle: %s", vt, no);
                reason_ = why;
                break;
            }
            prof_ = av::overtake::retarget(prof_, s_ego, lane_width_, shift_length(std::max(v_ego_, vt)));
            std::snprintf(why, sizeof(why), "start: vehicle %.1f m/s, gap %.1f m, left lane free %.0f m, need %.0f m",
                          vt, gap(t), left_free, need);
            enter(OvertakeStatus::PULL_OUT, t, why);
            break;
        }

        case OvertakeStatus::PULL_OUT:
            if (const char *a = abort_reason(t, left_free))
                start_abort(t, a);
            else if (prof_.done(s_ego))
                enter(OvertakeStatus::PASS, t, "in the left lane");
            break;

        case OvertakeStatus::PASS:
            if (clear(t) >= merge_gap_ && right_free_ < right_free_min_)
            {
                // the track says clear, the lidar sees something in the right
                // lane beside or just ahead: stay out until it is gone
                std::snprintf(why, sizeof(why), "waiting to merge: right lane occupied %.1f m ahead", right_free_);
                reason_ = why;
            }
            else if (clear(t) >= merge_gap_)
            {
                prof_ = av::overtake::retarget(prof_, s_ego, 0.0, shift_length(v_ego_));
                std::snprintf(why, sizeof(why), "back in: %.1f m clear of the vehicle (blind %.1f s)",
                              clear(t), tracker_.blind_sec(t));
                enter(OvertakeStatus::PULL_IN, t, why);
            }
            else if (gap(t) > -1.0) // not yet alongside: falling back is still possible
            {
                if (const char *a = abort_reason(t, left_free))
                    start_abort(t, a);
                else if (t - state_t_ > max_pass_sec_)
                    start_abort(t, "pass taking too long");
            }
            break;

        case OvertakeStatus::PULL_IN:
            if (prof_.done(s_ego))
            {
                prof_ = {};
                tracker_.reset();
                enter(OvertakeStatus::IDLE, t, "overtake complete");
            }
            break;

        case OvertakeStatus::ABORT:
            // shift back only on a cloud that measured the rear far enough ahead:
            // a prediction that is wrong would steer the ego into the vehicle beside it
            // and only with nothing in the right lane nearer than that gap (the
            // nearest right-lane object is then the measured rear itself)
            if (prof_.d1 != 0.0 && visible && progress_ + bumper_x_ <= tracker_.rear_at(t) - abort_merge_gap_ &&
                right_free_ >= abort_merge_gap_)
                prof_ = av::overtake::retarget(prof_, s_ego, 0.0, shift_length(v_ego_));
            else if (prof_.d1 == 0.0 && prof_.done(s_ego))
            {
                prof_ = {};
                tracker_.reset();
                inhibit_until_ = t + inhibit_sec_;
                enter(OvertakeStatus::INHIBIT, t, "aborted; back behind the vehicle");
            }
            break;

        case OvertakeStatus::INHIBIT:
            if (t >= inhibit_until_)
                enter(OvertakeStatus::IDLE, t, "inhibit over");
            break;
        }
    }

    // Whether the left lane is too short for a pass needing `need` metres. The
    // lidar cannot vouch for more than left_check_range_m, so an empty view only
    // has to be free that far; but an object it does see, nearer than `need`,
    // blocks however far out it is (left_free is check range + 10 when nothing
    // was seen, see on_cloud).
    // @param left_free free length of the left lane ahead (m)
    // @param need distance the pass needs (m)
    bool left_blocked(double left_free, double need) const
    {
        const bool seen = left_free < left_check_range_ + 10.0;
        return left_free < std::min(need, left_check_range_) || (seen && left_free < need);
    }

    // Why a pass in progress must be given up: the vehicle sped up, the left lane is blocked within
    // the needed distance, or the lane anchor is unsteady.
    // @return the reason, or nullptr to carry on
    const char *abort_reason(double t, double left_free) const
    {
        if (tracker_.speed() > cruise() - abort_delta_v_)
            return "vehicle sped up";
        if (left_blocked(left_free, pass_distance(t)))
            return "left lane blocked";
        if (!anchor_ok(t))
            return "lane perception unsteady";
        return nullptr;
    }

    // Enter ABORT with the given reason.
    void start_abort(double t, const char *why) { enter(OvertakeStatus::ABORT, t, std::string("abort: ") + why); }

    // The speed cap per state: in PULL_OUT keep the nose behind the vehicle until the ego clears
    // its side, in PASS stop short of a blocked left lane, in ABORT fall back below the vehicle's
    // speed; no cap otherwise.
    // @return the cap in m/s, or kNoCap
    double cap(double t, double left_free) const
    {
        const double vt = tracker_.speed();
        switch (state_)
        {
        case OvertakeStatus::PULL_OUT:
            // until the ego is far enough left to clear the vehicle's side, keep
            // its nose behind the vehicle's rear (ACC lets go of the vehicle
            // once the shifted path no longer runs through it)
            if (!forced_ && prof_.at(progress_) < overlap_offset_)
                return std::max(0.0, vt + pullout_gain_ * (gap(t) - pullout_min_gap_));
            return kNoCap;
        case OvertakeStatus::PASS:
            // alongside with the left lane blocked ahead: stop short of it
            if (!forced_ && gap(t) <= -1.0 && left_free < pass_distance(t))
                return std::sqrt(2.0 * stop_decel_ * std::max(0.0, left_free - 3.0));
            return kNoCap;
        case OvertakeStatus::ABORT:
            return std::max(abort_floor_, vt - 0.5);
        default:
            return kNoCap;
        }
    }

    // ------------------------------------------------------------ outputs

    // Publish the VelocityConstraint (valid constraint_validity_sec, 0.3 s by default, so a silent
    // node holds the car), the OvertakeStatus and the markers, all stamped with the node clock.
    void publish(const rclcpp::Time &now_t, bool visible, double left_free)
    {
        const double t = now_t.seconds();
        const double c = cap(t, left_free);

        VelocityConstraint vc;
        vc.header.stamp = now_t;
        vc.source = "overtake";
        vc.priority = 3;
        vc.maximum_speed_mps = c;
        vc.valid_until = now_t + rclcpp::Duration::from_seconds(validity_);
        vc.confidence = 1.0;
        vc.reason = std::string(state_name(state_)) + ": " + reason_;
        pub_constraint_->publish(vc);

        OvertakeStatus st;
        st.header.stamp = now_t;
        st.header.frame_id = "odom";
        st.state = state_;
        st.state_name = state_name(state_);
        st.offset_m = prof_.at(progress_);
        st.target_offset_m = prof_.d1;
        // a tentative track is not reported: it is not a vehicle yet
        const bool confirmed = tracker_.confirmed();
        st.truck_tracked = confirmed;
        st.truck_visible = confirmed && visible;
        if (confirmed)
        {
            st.truck_rear_rel_m = tracker_.rear_at(t) - progress_;
            st.truck_gap_m = gap(t);
            st.truck_clear_m = clear(t);
            st.truck_speed_mps = tracker_.speed();
            st.truck_length_m = tracker_.length();
            st.truck_blind_sec = tracker_.blind_sec(t);
        }
        st.left_lane_free_m = left_free;
        st.cap_mps = c;
        st.reason = reason_;
        pub_status_->publish(st);

        publish_markers(now_t);
    }

    // RViz markers: the vehicle's predicted footprint on the right lane (green measured, orange
    // predicted) and a state label above the ego.
    void publish_markers(const rclcpp::Time &now_t)
    {
        visualization_msgs::msg::MarkerArray arr;
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "odom";
        m.header.stamp = now_t;
        m.ns = "overtake";
        m.lifetime = rclcpp::Duration::from_seconds(0.3);
        m.pose.orientation.w = 1.0;
        if (tracker_.confirmed() && mem_.size() >= 2)
        {
            // the vehicle's predicted footprint on the right lane (green seen, orange predicted)
            Polyline lane = mem_;
            const Eigen::Vector2d d = (lane.back() - lane[lane.size() - 2]).normalized();
            lane.push_back(lane.back() + d * extend_m_);
            const double s_lane = av::overtake::signed_s(lane, {pose_->x, pose_->y});
            const double t = now_t.seconds();
            const double s_mid = s_lane + tracker_.rear_at(t) - progress_ + 0.5 * tracker_.length();
            const Eigen::Vector2d c = av::geom::point_at(lane, std::max(0.0, s_mid));
            const double h = av::geom::heading_at(lane, std::max(0.0, s_mid));
            m.id = 0;
            m.type = visualization_msgs::msg::Marker::CUBE;
            m.pose.position.x = c.x();
            m.pose.position.y = c.y();
            m.pose.position.z = 1.5;
            m.pose.orientation.z = std::sin(0.5 * h);
            m.pose.orientation.w = std::cos(0.5 * h);
            m.scale.x = tracker_.length();
            m.scale.y = 2.1;
            m.scale.z = 3.0;
            const bool seen = tracker_.blind_sec(t) < 0.3;
            m.color.r = seen ? 0.2f : 1.0f;
            m.color.g = seen ? 0.8f : 0.6f;
            m.color.b = 0.2f;
            m.color.a = 0.35f;
            arr.markers.push_back(m);
            m.pose.orientation.z = 0.0;
            m.pose.orientation.w = 1.0;
        }
        m.id = 1;
        m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.pose.position.x = pose_->x;
        m.pose.position.y = pose_->y;
        m.pose.position.z = 4.2; // above ACC's label
        m.scale.x = m.scale.y = 0.0;
        m.scale.z = 0.5;
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0f;
        m.text = std::string("OVERTAKE ") + state_name(state_) + ": " + reason_;
        arr.markers.push_back(m);
        pub_markers_->publish(arr);
    }

private:
    // ------------------------------------------------------------ members

    double mount_x_, mount_z_, bumper_x_, lane_width_, voxel_m_;
    int min_points_;
    av::cloud::CloudFilter filt_;
    double right_half_, left_min_, left_max_, extend_m_, road_gate_margin_;
    double ego_max_speed_, min_delta_v_, abort_delta_v_, follow_confirm_, follow_range_, min_start_gap_, max_start_gap_;
    double merge_gap_, abort_merge_gap_, left_check_range_, road_margin_, max_pass_sec_, inhibit_sec_;
    double shift_time_, shift_min_m_, overlap_offset_, pullout_min_gap_, pullout_gain_, abort_floor_, stop_decel_;
    double rear_margin_, front_view_offset_, lost_sec_;
    double right_free_min_, left_memory_, left_clear_margin_;
    // world-stable far end of the left-lane objects seen near the ego [m], see on_cloud
    double left_beside_until_ = -std::numeric_limits<double>::max();
    double right_free_ = 0.0; // this cloud's free right lane ahead of the ego's front [m], see on_cloud
    Polyline ref_lane_;       // the lane at the manoeuvre's start, see ref_lane()
    bool ref_frozen_ = false;
    double join_max_, jump_gate_, memory_behind_, input_stale_, validity_, cruise_stale_;
    double forced_at_, forced_hold_;

    Polyline course_;
    double course_len_ = 0.0;

    av::overtake::TruckTracker tracker_;
    av::overtake::ShiftProfile prof_;
    uint8_t state_ = OvertakeStatus::IDLE;
    double state_t_ = 0.0, inhibit_until_ = 0.0, forced_pass_until_ = 0.0;
    bool forced_ = false, forced_done_ = false;
    std::string reason_ = "no slower vehicle ahead";

    std::optional<av::proj::Pose2d> pose_;
    double v_ego_ = 0.0, progress_ = 0.0, cruise_ = 0.0;
    Polyline mem_;
    rclcpp::Time odom_t_{0, 0, RCL_ROS_TIME}, lane_t_{0, 0, RCL_ROS_TIME}, cruise_t_{0, 0, RCL_ROS_TIME},
        last_reject_t_{0, 0, RCL_ROS_TIME};

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_lane_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_cruise_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
    rclcpp::Publisher<VelocityConstraint>::SharedPtr pub_constraint_;
    rclcpp::Publisher<OvertakeStatus>::SharedPtr pub_status_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
};

// Spin the node.
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OvertakeManager>());
    rclcpp::shutdown();
    return 0;
}