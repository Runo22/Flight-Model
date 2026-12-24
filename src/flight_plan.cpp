#include "fm/flight_plan.hpp"

#include <algorithm>
#include <cmath>

#include "fm/atmosphere.hpp"

namespace fm
{

    namespace
    {
        // Cruise altitude above the ground per meter flown: a climb at 5% and a descent at 3 deg
        // then take about half of the way.
        constexpr double kCruiseHeightShare = 0.02;
        constexpr double kDefaultCruiseHeight = 3000.0;   // m, aircraft without a cruise altitude
        constexpr double kHelicopterCruiseHeight = 450.0; // m above the ground
        constexpr double kWorthClimbing = 150.0;          // m, smaller climbs are not made

        constexpr double kDefaultRunwayLength = 2500.0; // m, when unknown
        constexpr double kRunwayLeftShare = 0.7;        // start here with this much of it ahead
        constexpr double kOnRunwayOffset = 30.0;        // m from the centerline, as in takeoff()
        constexpr double kBacktrackOffset = 4.0;        // turn radii beside the centerline

        // Arrival: slowing down from cruise to the speed of the approach, clean.
        constexpr double kArrivalDeceleration = 0.35; // m/s^2
        constexpr double kArrivalMin = 4000.0;        // m
        constexpr double kArrivalDescent = 0.026;     // rad, 1.5 deg while slowing down
        constexpr double kHoverAboveRunway = 1.5;     // takeoff heights

        double elevation_here(const FlightAgent& agent)
        {
            const FlightState& s = agent.state();
            return s.position.z - agent.visit([](const auto& m) { return double(m.ground_offset()); });
        }

        // The point where a flight straight to the start of the approach to `runway` turns into
        // the approach: land() takes over there.
        std::optional<Vec3> arrival_gate(const FlightAgent& agent, const FixedWingAgent& m, const Runway& runway)
        {
            const FixedWingParams& p = m.params();
            const double fix_altitude = runway.start.z + p.final_approach_distance * std::tan(p.glide_slope);
            const double density = isa(fix_altitude).density;
            // As in the approach: it begins on the extended centerline with room to turn onto
            // it and to slow down before the final approach fix.
            const double v_app = m.approach_speed(density);
            const double v_clean = std::max(1.3 * v_app, 1.8 * m.stall_speed(density, false));
            const double before_fix = std::max(0.3 * p.final_approach_distance, (v_clean * v_clean - v_app * v_app) / 2.0);
            const double out = p.final_approach_distance - p.touchdown_distance + before_fix + 2.0 * m.turn_radius(v_clean);
            const Vec2 entry = runway.start.xy() - heading_vector(runway.heading) * out;

            // Cruise schedule speed down there.
            const double v_cruise = p.cruise_altitude > 0.0
                ? p.cruise_speed * std::sqrt(isa(p.cruise_altitude).density / density)
                : p.cruise_speed;
            const double slowing = std::max(kArrivalMin, (v_cruise * v_cruise - v_clean * v_clean) / (2.0 * kArrivalDeceleration));
            const Vec2 to_entry = entry - agent.state().position.xy();
            const double distance = to_entry.length();
            if (distance < 1.5 * slowing)
            {
                return std::nullopt;
            }
            const Vec2 gate = entry - to_entry * (slowing / distance);
            return Vec3 { gate.x, gate.y, fix_altitude + slowing * std::tan(kArrivalDescent) };
        }
    } // namespace

    double cruise_altitude(const FlightAgent& agent, double distance, double destination_elevation)
    {
        const FlightState& s = agent.state();
        const double ground = s.on_ground ? std::max(elevation_here(agent), destination_elevation) : destination_elevation;
        double altitude = ground;
        if (const FixedWingAgent* m = agent.fixed_wing())
        {
            const FixedWingParams& p = m->params();
            const double top = p.cruise_altitude > 0.0 ? p.cruise_altitude : ground + kDefaultCruiseHeight;
            altitude = std::max(std::min(ground + kCruiseHeightShare * distance, top), ground + p.takeoff_climb_height);
        }
        else if (const RotorcraftAgent* r = agent.rotorcraft())
        {
            const double low = 2.0 * r->params().takeoff_height;
            altitude = ground + std::clamp(kCruiseHeightShare * distance, low, std::max(low, kHelicopterCruiseHeight));
        }
        return s.on_ground ? altitude : std::max(altitude, s.position.z);
    }

    TakeoffPlan departure_plan(const FlightAgent& agent, const Runway& runway, double length)
    {
        TakeoffPlan plan;
        plan.runway = runway;
        const FixedWingAgent* m = agent.fixed_wing();
        if (!m)
        {
            return plan;
        }
        length = length > 0.0 ? length : kDefaultRunwayLength;
        const Vec2 dir = heading_vector(runway.heading);
        const Vec2 right = right_of(dir);
        const Vec2 from_start = agent.state().position.xy() - runway.start.xy();
        const double along = dot(from_start, dir);
        const double offset = dot(from_start, right);
        const bool on_runway = std::abs(offset) <= kOnRunwayOffset;
        if (along <= 0.0 || (on_runway && length - along >= kRunwayLeftShare * length))
        {
            return plan; // starts here, or taxies straight to the start
        }
        // Back beside the runway, then onto its start with square corners.
        const double beside = std::copysign(std::max(kBacktrackOffset * m->params().taxi_turn_radius, kOnRunwayOffset + 10.0), offset);
        const auto point = [&](double x) {
            const Vec2 p = runway.start.xy() + dir * x + right * beside;
            return Vec3 { p.x, p.y, runway.start.z };
        };
        if (on_runway)
        {
            plan.taxi.push_back(point(along));
        }
        plan.taxi.push_back(point(0.0));
        return plan;
    }

    std::optional<Route> arrival_route(const FlightAgent& agent, const Runway& runway)
    {
        const FlightState& s = agent.state();
        Waypoint last;
        last.fly_over = true;
        if (const FixedWingAgent* m = agent.fixed_wing())
        {
            const std::optional<Vec3> gate = arrival_gate(agent, *m, runway);
            if (!gate)
            {
                return std::nullopt;
            }
            last.position = *gate;
        }
        else if (const RotorcraftAgent* r = agent.rotorcraft())
        {
            last.position = runway.start;
            last.position.z += kHoverAboveRunway * r->params().takeoff_height;
        }
        else
        {
            return std::nullopt;
        }

        Route route;
        route.vertical = VerticalProfile::ClimbCruiseDescend;
        route.on_end = EndBehavior::Land;
        route.runway = runway;
        // Climbing on the way: to a waypoint half way at the cruise altitude. An aircraft
        // already high enough keeps its altitude until the descent.
        const Vec2 way = last.position.xy() - s.position.xy();
        const double cruise = cruise_altitude(agent, way.length(), runway.start.z);
        if (cruise > s.position.z + kWorthClimbing && cruise > last.position.z)
        {
            Waypoint middle;
            const Vec2 at = s.position.xy() + way * 0.5;
            middle.position = { at.x, at.y, cruise };
            route.waypoints.push_back(middle);
        }
        route.waypoints.push_back(last);
        return route;
    }

} // namespace fm
