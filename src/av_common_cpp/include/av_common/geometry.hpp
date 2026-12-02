#pragma once
// Polyline math shared by lane_node / local_planner / behavior /MPC -v2.
// All polylines are 2-D odom-frame point lists.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>
#include <Eigen/Dense>

namespace av::geom
{
    using Polyline = std::vector<Eigen::Vector2d>;

    // Cumulative arc length at every polyline point (0 at the first point).
    // @return one value per point, in metres
    inline std::vector<double> arc_length(const Polyline &p)
    {
        std::vector<double> s(p.size(), 0.0);
        for (size_t i = 1; i < p.size(); ++i)
        {
            // printf("arc_length %zu, at points %f, %f and %f, %f is %f\n", i, p[i - 1].x(), p[i - 1].y(), p[i].x(), p[i].y(), (p[i] - p[i - 1]).norm());
            s[i] = s[i - 1] + (p[i] - p[i - 1]).norm();
            // printf("arc_length s[%zu] = %f\n", i, s[i]);
        }
        return s;
    }

    // Resample a polyline at a fixed spacing along its arc length, by linear interpolation. The
    // first and last points are always kept, so the last gap can be shorter than the spacing.
    // @param p input polyline
    // @param spacing distance between output points in metres; <= 0 or fewer than two points
    //        returns p unchanged
    inline Polyline resample_uniform(const Polyline &p, double spacing)
    {
        Polyline resampled;
        if (p.size() < 2 || spacing <= 0.0)
        {
            return p;
        }
        // calculate the arc length of the polyline
        std::vector<double> s = arc_length(p);
        double total_length = s.back();

        // first point is always included
        resampled.push_back(p.front());
        double target_length = spacing;
        size_t segment_index = 1;

        while (target_length < total_length)
        {
            while (segment_index < p.size() && s[segment_index] < target_length)
            {
                ++segment_index;
            }
            if (segment_index >= p.size())
            {
                break;
            }
            // interpolate between p[segment_index - 1] and p[segment_index]
            double segment_length = s[segment_index] - s[segment_index - 1];
            double t = (target_length - s[segment_index - 1]) / segment_length;
            auto new_point = (1 - t) * p[segment_index - 1] + t * p[segment_index];
            resampled.push_back(new_point);
            target_length += spacing;
        }
        // last point is always included
        resampled.push_back(p.back());
        return resampled;
    }

    // Centred moving average over a fixed window (points, not metres). The
    // window shrinks toward the ends so the first and last points move only
    // slightly. window < 2 or a polyline no longer than the window is
    // returned unchanged.
    // @param window number of points averaged, centred on each point
    inline Polyline smooth_moving_avg(const Polyline &p, int window)
    {
        const int n = static_cast<int>(p.size());
        if (window < 2 || n <= window)
            return p;
        const int h = window / 2;
        Polyline out;
        out.reserve(n);
        for (int i = 0; i < n; ++i)
        {
            Eigen::Vector2d acc = Eigen::Vector2d::Zero();
            int cnt = 0;
            for (int k = std::max(0, i - h); k <= std::min(n - 1, i + h); ++k)
            {
                acc += p[k];
                ++cnt;
            }
            out.push_back(acc / cnt);
        }
        return out;
    }

    // Menger curvature through three consecutive points (1/m).
    // @param a first point
    // @param b middle point
    // @param c last point
    // @return signed curvature 2*cross/(|ab||bc||ca|), + for a left turn a->b->c; 0 for coincident
    //        points
    inline double curvature_menger(const Eigen::Vector2d &a,
                                   const Eigen::Vector2d &b,
                                   const Eigen::Vector2d &c)
    {
        double cross = (b.x() - a.x()) * (c.y() - a.y()) -
                       (b.y() - a.y()) * (c.x() - a.x());
        double d1 = (b - a).norm(), d2 = (c - b).norm(), d3 = (c - a).norm();
        double denom = d1 * d2 * d3;
        if (denom < 1e-9)
            return 0.0;
        return 2.0 * cross / denom; // signed; callers usually take |.|
    }

    struct PathProjection
    {
        double s = 0;       // arc length of the foot point
        double lateral = 0; // signed: + = left of path direction
        size_t seg = 0;     // segment index (foot between p[seg] and p[seg+1])
        double dist = 1e18; // |q - foot|
    };

    // Foot point of a query point on a polyline: the nearest point over all segments.
    // @param path polyline, at least two points
    // @param q query point in the same frame
    // @return arc length of the foot, signed lateral offset (+ = left of the path direction),
    //        segment index and distance; a default projection (dist 1e18) when the path has fewer
    //        than two points
    inline PathProjection project_point(const Polyline &path,
                                        const Eigen::Vector2d &q)
    {
        PathProjection best;
        if (path.size() < 2)
            return best;
        double s_acc = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i)
        {
            Eigen::Vector2d a = path[i], d = path[i + 1] - path[i];
            double len = d.norm();
            if (len < 1e-9)
                continue;
            double t = std::clamp((q - a).dot(d) / (len * len), 0.0, 1.0);
            Eigen::Vector2d foot = a + t * d;
            double dist = (q - foot).norm();
            if (dist < best.dist)
            {
                double cross = d.x() * (q.y() - foot.y()) - d.y() * (q.x() - foot.x());
                best = {s_acc + t * len, (cross >= 0 ? dist : -dist), i, dist};
            }
            s_acc += len;
        }
        return best;
    }

    // Interpolated point at an arc length along a polyline, clamped to the first and last points.
    // @param s_query arc length from the first point, metres
    inline Eigen::Vector2d point_at(const Polyline &path, double s_query)
    {
        if (path.empty())
            return {0, 0};
        if (path.size() == 1 || s_query <= 0)
            return path.front();
        double s_acc = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i)
        {
            double len = (path[i + 1] - path[i]).norm();
            if (s_acc + len >= s_query)
            {
                double t = (s_query - s_acc) / std::max(1e-9, len);
                return path[i] + t * (path[i + 1] - path[i]);
            }
            s_acc += len;
        }
        return path.back();
    }

    // Heading of the segment that contains an arc length; past the end the last segment's heading.
    // @param s_query arc length from the first point, metres
    // @return heading in radians (atan2), 0 for a path with fewer than two points
    inline double heading_at(const Polyline &path, double s_query)
    {
        if (path.size() < 2)
            return 0.0;

        double s_acc = 0;

        for (size_t i = 0; i + 1 < path.size(); ++i)
        {
            double len = (path[i + 1] - path[i]).norm();
            if (s_acc + len >= s_query || i + 1 == path.size() - 1)
            {
                Eigen::Vector2d d = path[i + 1] - path[i];
                return std::atan2(d.y(), d.x());
            }
            s_acc += len;
        }
        return 0.0; // default heading if s_query is beyond the path
    }

    // Wrap an angle into [-pi, pi].
    // @param angle radians, any value
    inline double wrap_angle(double angle)
    {
        while (angle > M_PI)
            angle -= 2 * M_PI;
        while (angle < -M_PI)
            angle += 2 * M_PI;
        return angle;
    }
} // namespace av::geom
