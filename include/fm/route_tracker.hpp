// Route sequencing shared by all vehicle types: the active leg, its progress and the
// altitude/speed targets along it.
#pragma once

#include <cstddef>

#include "fm/guidance.hpp"
#include "fm/route.hpp"
#include "fm/terrain.hpp"

namespace fm
{

    class RouteTracker
    {
    public:
        // `from` is where the first leg starts; `from_altitude` the altitude target held then.
        void start(Route route, const Vec3& from, double from_altitude);
        // The current leg starts again at `from` (the vehicle was moved): same target, the
        // altitude profile begins at `from_altitude`.
        void restart_leg(const Vec3& from, double from_altitude);
        // The current leg is flown from `from` (straight to the waypoint, off the leg); the
        // altitude profile goes on: linear in the distance still to go to the waypoint.
        void redirect(const Vec2& from);
        void clear()
        {
            active_ = false;
        }

        bool active() const
        {
            return active_;
        }
        const Route& route() const
        {
            return route_;
        }
        std::size_t index() const
        {
            return index_;
        }
        const Waypoint& target() const
        {
            return route_.waypoints[index_];
        }
        // Waypoint after the target, nullptr at the end of a non-looping route.
        const Waypoint* next() const;
        bool is_last() const
        {
            return next() == nullptr;
        }

        Vec2 leg_start() const
        {
            return leg_start_.xy();
        }
        Vec2 leg_end() const
        {
            return target().position.xy();
        }
        LegProgress progress(const Vec2& position) const;

        // Resolves a waypoint altitude to an absolute value. `fallback` is used for Keep.
        static double resolve_altitude(const Waypoint& wp, const TerrainMonitor& terrain, double lookahead, double fallback);
        double altitude_target(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const;
        // Climb (+) or descent gradient of the altitude profile here (0 with
        // VerticalProfile::Immediate, and with ClimbCruiseDescend before the top of descent):
        // the vertical speed feedforward per m flown.
        double profile_gradient(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const;

        // Moves to the next leg. Returns false when the route is complete.
        bool advance(const Vec3& position, double current_altitude_target);

    private:
        struct Descent
        {
            double altitude = 0.0;   // m, target now
            bool descending = false; // past the top of descent
        };
        // VerticalProfile::ClimbCruiseDescend: the cruise level of the leg, and below it the
        // descent path that meets every waypoint altitude ahead.
        Descent descent_profile(const LegProgress& lp, const TerrainMonitor& terrain, double lookahead, double fallback) const;

        Route route_;
        std::size_t index_ = 0;
        Waypoint leg_start_wp_ {};
        Vec3 leg_start_ {};
        double profile_length_ = 0.0; // m from where the altitude profile starts to the target
        bool active_ = false;
    };

} // namespace fm
