#pragma once

// Lateral offset of a lane path, as a function of a world-stable arc length.
//
// "World-stable" means the same piece of road keeps the same s from one lane
// path to the next: s = ego progress along the lane (odometry) + the point's
// arc length past the ego's projection. Indexing the offset from each path's
// first point instead would move the whole shift about 4 m forward with every
// camera frame, because lane_node's path always starts just ahead of the car.

#include <algorithm>
#include <cmath>

#include "av_common/geometry.hpp"

namespace av::overtake
{
    // 0->1 with zero slope and zero curvature at both ends(quintic), so the
    // shifted path has no curvature step where the shift starts or ends.
    // @param x blend parameter, clamped to [0, 1]
    inline double smoothstep5(double x)
    {
        x = std::clamp(x, 0.0, 1.0);
        return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
    }

    // d0 before s0, a quintic blend to d1 over `length`, d1 after.
    struct ShiftProfile
    {
        double d0 = 0.0, d1 = 0.0, s0 = 0.0, length = 1.0;

        // The lateral offset at world-stable arc length s: d0 before s0, a quintic blend over
        // length, d1 after.
        double at(double s) const { return d0 + (d1 - d0) * smoothstep5((s - s0) / length); }
        // Whether s is past the end of the blend.
        bool done(double s) const { return s >= s0 + length; }
        // Whether the profile is no shift at all (both ends 0), i.e. the lane path passes through
        // unchanged.
        bool zero() const { return d0 == 0.0 && d1 == 0.0; }
    };

    // A new shift toward d_target starting at s_now, from wherever `cur` is at
    // s_now, so the offset at the ego is continuous.
    // @param cur the profile in use
    // @param s_now world-stable arc length of the ego
    // @param d_target the new lateral offset (m, + left)
    // @param length blend length (m), at least 1 mm
    inline ShiftProfile retarget(const ShiftProfile &cur, double s_now, double d_target, double length)
    {
        return {cur.at(s_now), d_target, s_now, std::max(length, 1e-3)};
    }

    // Arc length of q along path, negative for a point before the first point
    // (project_point clamps those to s = 0).
    // This form takes q's projection on path when the caller already has it.
    // @param pr q projected on path
    inline double signed_s(const geom::Polyline &path, const Eigen::Vector2d &q, const geom::PathProjection &pr)
    {
        if (path.size() >= 2 && pr.seg == 0 && pr.s < 1e-6)
        {
            const Eigen::Vector2d d = (path[1] - path[0]).normalized();
            return (q - path[0]).dot(d); // negative if q is before the first point, positive if after
        }
        return pr.s;
    }

    // Arc length of q along path, negative before its first point; projects q itself.
    inline double signed_s(const geom::Polyline &path, const Eigen::Vector2d &q)
    {
        return signed_s(path, q, geom::project_point(path, q));
    }

    // Every point moved to its left by prof.at(s_world), where
    // s_world = s_ego_world + (s_i - s_ego_on_path).
    // "Left" is taken from the chord over +-normal_half_base_m of arc length,
    // not from the neighbouring points: the remembered lane joins successive
    // lane_node frames, which during a pull-out sit 0.3-0.6 m apart sideways,
    // and a 0.3 m seam over a 0.25 m segment turned the neighbour normal by
    // 30-50 deg, throwing shifted points metres forward, back or to the side
    // (a zigzag path with backward steps of up to 2.4 m, 2026-11-22).
    // @param path the lane in odom
    // @param prof the shift profile in world-stable arc length
    // @param s_ego_world world-stable arc length of the ego
    // @param s_ego_on_path arc length of the ego on path
    // @param normal_half_base_m half length of the chord the normal is taken from
    inline geom::Polyline offset_path(const geom::Polyline &path, const ShiftProfile &prof,
                                      double s_ego_world, double s_ego_on_path,
                                      double normal_half_base_m = 1.5)
    {
        geom::Polyline out;
        out.reserve(path.size());
        const auto s = geom::arc_length(path);
        for (size_t i = 0; i < path.size(); ++i)
        {
            Eigen::Vector2d t = geom::point_at(path, s[i] + normal_half_base_m) -
                                geom::point_at(path, s[i] - normal_half_base_m);
            const double n = t.norm();
            t = n < 1e-9 ? Eigen::Vector2d(1.0, 0.0) : Eigen::Vector2d(t / n);
            const Eigen::Vector2d left(-t.y(), t.x());
            out.push_back(path[i] + prof.at(s_ego_world + s[i] - s_ego_on_path) * left);
        }
        return out;
    }

} // namespace av::overtake