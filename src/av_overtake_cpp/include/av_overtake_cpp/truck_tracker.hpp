#pragma once

// One vehicle in the right lane, tracked along the lane in world-stable arc
// length (see lateral_shift.hpp): its rear position, its speed and its length.
//
// The front lidar sees the vehicle's rear face while the ego is behind it, and
// its left side (front corner included) once the ego is in the left lane. Beside
// it, the vehicle leaves the 120 deg field of view entirely, so the track
// carries on by prediction; front_bound() adds the distance the vehicle could
// have gained since it was last seen by accelerating at accel_bound up to
// speed_gain_bound above its last known speed, which is what the merge
// decision uses. The speed gain must be bounded: with acceleration alone the
// margin grows with the square of the blind time and outruns any speed
// advantage, so the ego would never merge back.

/*
- s_rear_: the rear bumper's arc-length position at the last update time t_.
- v_: the truck's estimated speed along the lane.
- length_ and length_seen_: the truck's length, and whether it has been measured or is still the 6 m prior.
- tracked_: whether a track exists at all.
*/

#include <algorithm>
#include <cmath>
#include <optional>

namespace av::overtake
{
    class TruckTracker
    {
    public:
        struct Params
        {
            double alpha = 0.4;            // position gain
            double beta = 0.1;             // speed gain
            double gate_m = 2.5;           // a measurement further from the prediction is another object
            double length_prior_m = 6.0;   // assumed length until the whole side has been seen
            double accel_bound = 0.3;      // [m/s^2] the most the vehicle is assumed to accelerate unseen ...
            double speed_gain_bound = 0.5; // [m/s] ... and the most it is assumed to speed up in total
            double min_update_dt_s = 0.05; // [s] a measurement closer than this to the last one is ignored
                                           // (half the 10 Hz lidar period): the speed step is beta * r / dt
            int confirm_hits = 5;          // measurements (the start included) before the track counts
        };

        // explicitly construct with parameters
        explicit TruckTracker(const Params &p) : p_(p) {}
        // tracked: a track exists, confirmed or still tentative. confirmed: it
        // has been measured confirm_hits times, so it is a vehicle and not a
        // one- or two-cloud cluster; only a confirmed track may drive decisions.
        bool tracked() const { return tracked_; }
        bool confirmed() const { return tracked_ && hits_ >= p_.confirm_hits; }
        void reset() { tracked_ = false; }

        void start(double t, double s_rear, double v_init)
        {
            tracked_ = true;
            s_rear_ = s_rear;
            v_ = v_init;
            t_ = t;
            length_ = p_.length_prior_m;
            length_seen_ = false;
            hits_ = 1;
        }
        double rear_at(double t) const { return s_rear_ + v_ * (t - t_); }
        double front_at(double t) const { return rear_at(t) + length_; }
        double front_bound(double t) const
        {
            const double dt = std::max(0.0, t - t_);
            const double a = std::max(1e-6, p_.accel_bound);
            const double t_ramp = p_.speed_gain_bound / a; // time to gain the whole speed bound
            const double extra = dt <= t_ramp
                                     ? 0.5 * a * dt * dt
                                     : 0.5 * a * t_ramp * t_ramp + p_.speed_gain_bound * (dt - t_ramp);
            return front_at(t) + extra;
        }
        double speed() const { return v_; }
        double length() const { return length_; }
        double blind_sec(double t) const { return t - t_; }

        // The residual a measurement would have, without applying it (for
        // choosing among candidates).
        std::optional<double> residual(double t, std::optional<double> z_rear,
                                       std::optional<double> z_front) const
        {
            const auto z = to_rear(z_rear, z_front); // std::optional<double>
            if (!z)                                  // empty?  -> no measurement
                return std::nullopt;
            return *z - rear_at(t); // *z = the double inside
        }

        // Rear and/or front measured on this cloud. Returns false (and changes
        // nothing) when neither is given, the measurement is outside the gate, or
        // it is not at least min_update_dt_s newer than the last one: a repeated
        // or out-of-order stamp would otherwise divide the residual by a near-zero
        // dt and throw the speed estimate off.
        bool update(double t, std::optional<double> z_rear, std::optional<double> z_front)
        {
            const auto z = to_rear(z_rear, z_front);
            if (!z)
                return false;
            const double dt = t - t_;
            if (dt < p_.min_update_dt_s)
                return false;
            const double pred = s_rear_ + v_ * dt;
            const double r = *z - pred;
            if (std::abs(r) > p_.gate_m)
                return false;
            s_rear_ = pred + p_.alpha * r;
            v_ += p_.beta * r / dt;
            t_ = t;
            ++hits_;
            if (z_rear && z_front)
            {
                // the whole side is in view: the visible extent is the length,
                // or a lower bound while the far corner is still hidden
                const double seen = *z_front - *z_rear;
                length_ = length_seen_ ? std::max(length_, seen) : std::max(seen, 1.0);
                length_seen_ = true;
            }
            return true;
        }

    private:
        std::optional<double> to_rear(std::optional<double> z_rear, std::optional<double> z_front) const
        {
            if (z_rear)
                return z_rear; // optional<double> -> returned as is
            if (z_front)
                return *z_front - length_; // double -> wrapped into optional<double>
            return std::nullopt;           // empty optional
        }

        Params p_;
        bool tracked_ = false, length_seen_ = false;
        int hits_ = 0;
        double s_rear_ = 0.0, v_ = 0.0, length_ = 6.0, t_ = 0.0;
    };
} // namespace av::overtake