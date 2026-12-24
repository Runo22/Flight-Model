#include "fm/route_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fm
{

    namespace
    {
        constexpr double kDefaultDescentAngle = 0.0524; // rad, 3 deg

        double descent_gradient(const Route& route)
        {
            const double angle = route.descent_angle > 0.0 ? route.descent_angle : kDefaultDescentAngle;
            return std::tan(std::clamp(angle, 0.005, 0.5));
        }
    } // namespace

    void RouteTracker::start(Route route, const Vec3& from, double from_altitude)
    {
        route_ = std::move(route);
        index_ = 0;
        active_ = !route_.waypoints.empty();
        restart_leg(from, from_altitude);
    }

    void RouteTracker::restart_leg(const Vec3& from, double from_altitude)
    {
        leg_start_ = from;
        leg_start_wp_ = Waypoint {};
        leg_start_wp_.position = { from.x, from.y, from_altitude };
        leg_start_wp_.altitude_ref = AltitudeRef::Absolute;
        profile_length_ = active_ ? (leg_end() - from.xy()).length() : 0.0;
    }

    void RouteTracker::redirect(const Vec2& from)
    {
        leg_start_ = { from.x, from.y, leg_start_.z };
    }

    const Waypoint* RouteTracker::next() const
    {
        if (!active_)
        {
            return nullptr;
        }
        if (index_ + 1 < route_.waypoints.size())
        {
            return &route_.waypoints[index_ + 1];
        }
        if (route_.loop && route_.waypoints.size() > 1)
        {
            return &route_.waypoints.front();
        }
        return nullptr;
    }

    LegProgress RouteTracker::progress(const Vec2& position) const
    {
        return leg_progress(leg_start(), leg_end(), position);
    }

    double RouteTracker::resolve_altitude(const Waypoint& wp, const TerrainMonitor& terrain, double lookahead, double fallback)
    {
        switch (wp.altitude_ref)
        {
        case AltitudeRef::Absolute:
            return wp.position.z;
        case AltitudeRef::AboveTerrain:
            return (terrain.valid() ? terrain.extrapolate(lookahead) : 0.0) + wp.position.z;
        case AltitudeRef::Keep:
            return fallback;
        }
        return fallback;
    }

    double RouteTracker::altitude_target(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const
    {
        if (route_.vertical == VerticalProfile::ClimbCruiseDescend)
        {
            return descent_profile(lp, terrain, lookahead, fallback).altitude;
        }
        const double end = resolve_altitude(target(), terrain, lookahead, fallback);
        if (route_.vertical == VerticalProfile::Immediate || lp.length < 1.0)
        {
            return end;
        }
        const double begin = resolve_altitude(leg_start_wp_, terrain, lookahead, end);
        // Share of the profile flown: by the distance still to go, so that it goes on while
        // the leg is redirected (on the leg itself the same as along / length).
        const double share = profile_length_ > 1.0 ? 1.0 - lp.remaining() / profile_length_ : lp.along / lp.length;
        return lerp(begin, end, std::clamp(share, 0.0, 1.0));
    }

    RouteTracker::Descent RouteTracker::descent_profile(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const
    {
        const double begin = resolve_altitude(leg_start_wp_, terrain, lookahead, fallback);
        const double end = resolve_altitude(target(), terrain, lookahead, begin);
        const double level = std::max(begin, end);
        // The path back from each waypoint ahead at the descent angle: fly below all of them.
        const double gradient = descent_gradient(route_);
        double distance = std::max(lp.remaining(), 0.0);
        double path = end + distance * gradient;
        double altitude = end;
        for (std::size_t i = index_ + 1; i < route_.waypoints.size() && altitude + distance * gradient - level < 2.0e4; ++i)
        {
            const Waypoint& wp = route_.waypoints[i];
            distance += (wp.position.xy() - route_.waypoints[i - 1].position.xy()).length();
            altitude = resolve_altitude(wp, terrain, lookahead, altitude);
            path = std::min(path, altitude + distance * gradient);
        }
        return { std::min(level, path), path < level };
    }

    double RouteTracker::profile_gradient(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const
    {
        if (active_ && route_.vertical == VerticalProfile::ClimbCruiseDescend)
        {
            const bool descending = descent_profile(lp, terrain, lookahead, fallback).descending;
            return descending ? -descent_gradient(route_) : 0.0;
        }
        if (!active_ || route_.vertical == VerticalProfile::Immediate || profile_length_ <= 1.0)
        {
            return 0.0;
        }
        const double end = resolve_altitude(target(), terrain, lookahead, fallback);
        const double begin = resolve_altitude(leg_start_wp_, terrain, lookahead, end);
        return (end - begin) / profile_length_;
    }

    bool RouteTracker::advance(const Vec3& position, double current_altitude_target)
    {
        if (!active_)
        {
            return false;
        }
        const Waypoint reached = target();
        if (index_ + 1 < route_.waypoints.size())
        {
            ++index_;
        }
        else if (route_.loop && route_.waypoints.size() > 1)
        {
            index_ = 0;
        }
        else
        {
            active_ = false;
            return false;
        }
        // The new leg starts at the reached waypoint (keeps trajectories geometric); a Keep
        // altitude there is frozen to the altitude being held now.
        leg_start_ = { reached.position.x, reached.position.y, position.z };
        leg_start_wp_ = reached;
        profile_length_ = (leg_end() - leg_start_.xy()).length();
        if (reached.altitude_ref == AltitudeRef::Keep)
        {
            leg_start_wp_.altitude_ref = AltitudeRef::Absolute;
            leg_start_wp_.position.z = current_altitude_target;
        }
        return true;
    }

} // namespace fm
