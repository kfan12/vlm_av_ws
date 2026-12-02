// overtake_monitor - the overtake's own camera view, /overtake/debug_image.
//
// A view only, in its own process so drawing never costs overtake_manager its
// per-cloud budget: on each new front RGB frame it draws, projected on the road,
//   - lane_node's lane centre (/lane/path_odom, grey),
//   - the path overtake_manager hands local_planner (/overtake/path_odom), as an
//     ego-wide ribbon in the state's colour,
//   - the tracked vehicle's footprint as overtake_manager publishes it
//     (/overtake/debug_markers, the CUBE: green measured, orange predicted),
// and a banner from /overtake/status. AEB's image (/safety/aeb/debug_image)
// stays AEB's: it shows the corridors AEB checks, not the manoeuvre.
// It never publishes anything the driving or safety chain reads.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <av_feature_msgs/msg/overtake_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "av_common/geometry.hpp"
#include "av_common/projection.hpp"

using av::geom::Polyline;
using av_feature_msgs::msg::OvertakeStatus;

namespace
{
    // The banner and ribbon colour of an overtake state (RGB, the frame is rgb8).
    cv::Scalar state_color(uint8_t s)
    {
        switch (s)
        {
        case OvertakeStatus::FOLLOW:
            return {255, 220, 0};
        case OvertakeStatus::PULL_OUT:
        case OvertakeStatus::PULL_IN:
            return {0, 200, 255};
        case OvertakeStatus::PASS:
            return {60, 140, 255};
        case OvertakeStatus::ABORT:
            return {255, 40, 40};
        case OvertakeStatus::INHIBIT:
            return {255, 140, 0};
        default:
            return {170, 170, 170};
        }
    }
} // namespace

class OvertakeMonitor : public rclcpp::Node
{
public:
    // Declare the camera extrinsic and intrinsic parameters (mirroring the xacro, intrinsics
    // derived) and the drawing ones, subscribe to the RGB frame, odometry, lane and overtake paths,
    // status and markers, and create the best-effort /overtake/debug_image publisher.
    OvertakeMonitor() : rclcpp::Node("overtake_monitor")
    {
        // camera extrinsic/intrinsic - mirrors sedan.urdf.xacro like every image
        // node here (scripts/check_param_sync.sh); intrinsics derived, never read
        // from camera_info
        const double cam_x = declare_parameter("cam_x", 2.2);
        const double cam_z = declare_parameter("cam_z", 1.4);
        const double cam_pitch = declare_parameter("cam_pitch", 0.06);
        const int img_w = declare_parameter("image_width", 424);
        const int img_h = declare_parameter("image_height", 300);
        const double hfov = declare_parameter("horizontal_fov", 1.9);
        T_base_cam_ = av::proj::make_T_base_cam(cam_x, 0.0, cam_z, cam_pitch);
        const double fx = (img_w / 2.0) / std::tan(hfov / 2.0);
        pin_ = {fx, fx, img_w / 2.0, img_h / 2.0};

        ribbon_half_w_ = declare_parameter("ribbon_half_width_m", 1.0); // the sedan's half width
        draw_range_m_ = declare_parameter("draw_range_m", 40.0);
        stale_sec_ = declare_parameter("stale_sec", 0.5);

        sub_rgb_ = create_subscription<sensor_msgs::msg::Image>(
            "/camera/front/image_raw", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Image::ConstSharedPtr m)
            { on_rgb(*m); });
        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odom_ekf", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m)
            { odom_ = m; });
        sub_lane_ = create_subscription<nav_msgs::msg::Path>(
            "/lane/path_odom", 10, [this](nav_msgs::msg::Path::ConstSharedPtr m)
            { lane_ = m; lane_t_ = now(); });
        sub_path_ = create_subscription<nav_msgs::msg::Path>(
            "/overtake/path_odom", 10, [this](nav_msgs::msg::Path::ConstSharedPtr m)
            { path_ = m; path_t_ = now(); });
        sub_status_ = create_subscription<OvertakeStatus>(
            "/overtake/status", 10, [this](OvertakeStatus::ConstSharedPtr m)
            { status_ = m; status_t_ = now(); });
        sub_markers_ = create_subscription<visualization_msgs::msg::MarkerArray>(
            "/overtake/debug_markers", 10, [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr m)
            { on_markers(*m); });

        // BEST_EFFORT, depth 1, like the other debug images: a slow viewer drops
        // frames instead of backing up the publisher
        pub_image_ = create_publisher<sensor_msgs::msg::Image>("/overtake/debug_image",
                                                               rclcpp::QoS(1).best_effort());
    }

private:
    // Whether an input arrived within stale_sec; stale inputs are not drawn.
    bool fresh(const rclcpp::Time &t) const { return (now() - t).seconds() < stale_sec_; }

    // Keep overtake_manager's vehicle cube from the latest marker array.
    //
    // overtake_manager draws the vehicle as its CUBE (id 0); no cube in a fresh
    // array means no confirmed track
    void on_markers(const visualization_msgs::msg::MarkerArray &arr)
    {
        truck_.reset();
        for (const auto &m : arr.markers)
            if (m.type == visualization_msgs::msg::Marker::CUBE)
                truck_ = m;
        truck_t_ = now();
    }

    // Project a base_link point into the image.
    // @return the pixel, or nullopt when it is behind the camera
    std::optional<cv::Point> to_pixel(const Eigen::Vector3d &p_base) const
    {
        auto uv = av::proj::base_to_pixel(pin_, T_base_cam_, p_base);
        if (!uv || std::abs(uv->x()) > 1e4 || std::abs(uv->y()) > 1e4)
            return std::nullopt;
        return cv::Point(static_cast<int>(std::lround(uv->x())), static_cast<int>(std::lround(uv->y())));
    }

    // An odom path in base_link with the given pose, cut to the part ahead of the camera and within
    // draw_range_m.
    Polyline to_base(const nav_msgs::msg::Path &p, const av::proj::Pose2d &ego) const
    {
        Polyline out;
        for (const auto &ps : p.poses)
        {
            Eigen::Vector2d b = ego.base_of({ps.pose.position.x, ps.pose.position.y});
            if (b.x() > 0.5 && b.x() < draw_range_m_)
                out.push_back(b);
        }
        return out;
    }

    // Draw a ground polyline (z = 0) through the points in front of the camera.
    // @param pl polyline in base_link
    // @param thick line width in pixels
    void draw_line(cv::Mat &img, const Polyline &pl, const cv::Scalar &col, int thick) const
    {
        std::vector<cv::Point> px;
        for (const auto &b : pl)
            if (auto q = to_pixel({b.x(), b.y(), 0.0}))
                px.push_back(*q);
        if (px.size() >= 2)
            cv::polylines(img, std::vector<std::vector<cv::Point>>{px}, false, col, thick, cv::LINE_AA);
    }

    // The path as a translucent ribbon of the ego's width, its width taken across a 3 m chord as
    // offset_path does, plus its centre line.
    void draw_ribbon(cv::Mat &img, const Polyline &pl, const cv::Scalar &col) const
    {
        if (pl.size() < 2)
            return;
        std::vector<cv::Point> left, right;
        const auto s = av::geom::arc_length(pl);
        for (size_t i = 0; i < pl.size(); ++i)
        {
            // the width across a 3 m chord, as offset_path does, so a seam in the path keeps its width
            const Eigen::Vector2d c = av::geom::point_at(pl, s[i] + 1.5) - av::geom::point_at(pl, s[i] - 1.5);
            if (c.norm() < 1e-6)
                continue;
            const Eigen::Vector2d d = c.normalized();
            const Eigen::Vector2d n(-d.y(), d.x());
            auto a = to_pixel({pl[i].x() + n.x() * ribbon_half_w_, pl[i].y() + n.y() * ribbon_half_w_, 0.0});
            auto b = to_pixel({pl[i].x() - n.x() * ribbon_half_w_, pl[i].y() - n.y() * ribbon_half_w_, 0.0});
            if (a && b)
            {
                left.push_back(*a);
                right.push_back(*b);
            }
        }
        if (left.size() < 2)
            return;
        std::vector<cv::Point> poly(left);
        poly.insert(poly.end(), right.rbegin(), right.rend());
        cv::Mat fill = img.clone();
        cv::fillPoly(fill, std::vector<std::vector<cv::Point>>{poly}, col, cv::LINE_AA);
        cv::addWeighted(fill, 0.30, img, 0.70, 0.0, img);
        cv::polylines(img, std::vector<std::vector<cv::Point>>{left}, false, col, 1, cv::LINE_AA);
        cv::polylines(img, std::vector<std::vector<cv::Point>>{right}, false, col, 1, cv::LINE_AA);
        draw_line(img, pl, col, 2);
    }

    // The vehicle's box from the marker cube: bottom and top rectangles and the vertical edges in
    // view, in the marker's colour.
    void draw_truck(cv::Mat &img, const av::proj::Pose2d &ego) const
    {
        if (!truck_ || !fresh(truck_t_))
            return;
        const auto &m = *truck_;
        const double h = 2.0 * std::atan2(m.pose.orientation.z, m.pose.orientation.w);
        const Eigen::Vector2d c(m.pose.position.x, m.pose.position.y);
        const Eigen::Vector2d ax(std::cos(h), std::sin(h)), ay(-std::sin(h), std::cos(h));
        const double hl = m.scale.x / 2.0, hw = m.scale.y / 2.0;
        const double z0 = m.pose.position.z - m.scale.z / 2.0, z1 = m.pose.position.z + m.scale.z / 2.0;
        const std::array<Eigen::Vector2d, 4> corners{c - ax * hl - ay * hw, c + ax * hl - ay * hw,
                                                     c + ax * hl + ay * hw, c - ax * hl + ay * hw};
        const cv::Scalar col(static_cast<int>(255 * m.color.r), static_cast<int>(255 * m.color.g),
                             static_cast<int>(255 * m.color.b));
        std::array<std::optional<cv::Point>, 4> lo, hi;
        for (int i = 0; i < 4; ++i)
        {
            const Eigen::Vector2d b = ego.base_of(corners[i]);
            lo[i] = to_pixel({b.x(), b.y(), std::max(0.0, z0)});
            hi[i] = to_pixel({b.x(), b.y(), z1});
        }
        for (int i = 0; i < 4; ++i)
        {
            const int j = (i + 1) % 4;
            if (lo[i] && lo[j])
                cv::line(img, *lo[i], *lo[j], col, 2, cv::LINE_AA);
            if (hi[i] && hi[j])
                cv::line(img, *hi[i], *hi[j], col, 1, cv::LINE_AA);
            if (lo[i] && hi[i])
                cv::line(img, *lo[i], *hi[i], col, 1, cv::LINE_AA);
        }
    }

    // Per RGB frame: lane centre, path ribbon, vehicle box and the status banner, published on
    // /overtake/debug_image; a drawing error is logged and skipped.
    void on_rgb(const sensor_msgs::msg::Image &rgb)
    {
        if (rgb.encoding != "rgb8" || !odom_)
            return;
        try
        {
            cv::Mat img = cv::Mat(rgb.height, rgb.width, CV_8UC3, const_cast<uint8_t *>(rgb.data.data()), rgb.step)
                              .clone();
            const auto &q = odom_->pose.pose.orientation;
            const av::proj::Pose2d ego{odom_->pose.pose.position.x, odom_->pose.pose.position.y,
                                       std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
            const bool st_ok = status_ && fresh(status_t_);
            const cv::Scalar col_state = st_ok ? state_color(status_->state) : cv::Scalar(255, 40, 40);

            if (lane_ && fresh(lane_t_))
                draw_line(img, to_base(*lane_, ego), cv::Scalar(200, 200, 200), 1);
            if (path_ && fresh(path_t_))
                draw_ribbon(img, to_base(*path_, ego), col_state);
            draw_truck(img, ego);

            // banner: state and the numbers the next transition depends on
            cv::rectangle(img, {0, 0}, {img.cols, 58}, cv::Scalar(0, 0, 0), cv::FILLED);
            char buf[160];
            if (!st_ok)
            {
                cv::putText(img, "OVERTAKE  no /overtake/status", {6, 17}, cv::FONT_HERSHEY_SIMPLEX, 0.55, col_state,
                            2, cv::LINE_AA);
            }
            else
            {
                const auto &s = *status_;
                cv::putText(img, "OVERTAKE " + s.state_name, {6, 17}, cv::FONT_HERSHEY_SIMPLEX, 0.55, col_state, 2,
                            cv::LINE_AA);
                std::snprintf(buf, sizeof(buf), "off %.1f/%.1f m", s.offset_m, s.target_offset_m);
                cv::putText(img, buf, {img.cols - 118, 17}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 255, 255),
                            1, cv::LINE_AA);
                char cap[16], seen[24];
                if (s.cap_mps < 100.0)
                    std::snprintf(cap, sizeof(cap), "%.1f", s.cap_mps);
                else
                    std::snprintf(cap, sizeof(cap), "none");
                if (s.truck_visible)
                    std::snprintf(seen, sizeof(seen), "seen");
                else
                    std::snprintf(seen, sizeof(seen), "pred %.1fs", s.truck_blind_sec);
                if (s.truck_tracked)
                    std::snprintf(buf, sizeof(buf), "veh gap %.1f  %.1f m/s %s  left %.0f m  cap %s",
                                  s.truck_gap_m, s.truck_speed_mps, seen, s.left_lane_free_m, cap);
                else
                    std::snprintf(buf, sizeof(buf), "no vehicle  left %.0f m  cap %s", s.left_lane_free_m, cap);
                cv::putText(img, buf, {6, 35}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 255, 255), 1,
                            cv::LINE_AA);
                cv::putText(img, s.reason, {6, 52}, cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(200, 200, 200), 1,
                            cv::LINE_AA);
            }

            sensor_msgs::msg::Image out;
            out.header = rgb.header;
            out.height = img.rows;
            out.width = img.cols;
            out.encoding = "rgb8";
            out.is_bigendian = 0;
            out.step = img.cols * 3;
            out.data.assign(img.data, img.data + out.step * img.rows);
            pub_image_->publish(out);
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "debug image skipped: %s", e.what());
        }
    }

    Eigen::Isometry3d T_base_cam_;
    av::proj::Pinhole pin_;
    double ribbon_half_w_ = 1.0, draw_range_m_ = 40.0, stale_sec_ = 0.5;

    nav_msgs::msg::Odometry::ConstSharedPtr odom_;
    nav_msgs::msg::Path::ConstSharedPtr lane_, path_;
    OvertakeStatus::ConstSharedPtr status_;
    std::optional<visualization_msgs::msg::Marker> truck_;
    rclcpp::Time lane_t_{0, 0, RCL_ROS_TIME}, path_t_{0, 0, RCL_ROS_TIME}, status_t_{0, 0, RCL_ROS_TIME},
        truck_t_{0, 0, RCL_ROS_TIME};

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_lane_, sub_path_;
    rclcpp::Subscription<OvertakeStatus>::SharedPtr sub_status_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr sub_markers_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_image_;
};

// Spin the node.
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OvertakeMonitor>());
    rclcpp::shutdown();
    return 0;
}
