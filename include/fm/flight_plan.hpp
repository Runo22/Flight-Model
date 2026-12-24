// Flight planning from where a vehicle is: the takeoff plan out of an airfield, the cruise
// altitude of a flight and the arrival at a distant runway. Plain functions over the agents'
// commands; the Flecs orders (fm/ecs/orders.hpp) are built on them.
#pragma once

#include <optional>

#include "fm/flight_agent.hpp"

namespace fm
{

    // Altitude (m) to fly `distance` meters at: higher the further it is, so that the climb and
    // the descent fit in with room to cruise, up to the aircraft's own cruise altitude. Above
    // both ends (`destination_elevation`, and the ground here for a vehicle on the ground), and
    // never below the current altitude of a flying vehicle.
    double cruise_altitude(const FlightAgent& agent, double distance, double destination_elevation);

    // Takeoff from `runway`, `length` meters long (0 = unknown). A fixed-wing aircraft standing
    // on it with most of it ahead starts where it is; further along (after a landing) it taxies
    // back beside the runway, from elsewhere on the airfield it taxies to the start. Not for a
    // way around obstacles: give TakeoffPlan::taxi points for that.
    TakeoffPlan departure_plan(const FlightAgent& agent, const Runway& runway, double length = 0.0);

    // The way to `runway` for a vehicle flying (or about to take off) far from it: climb to
    // the cruise altitude, cruise, and descend as late as possible. Fixed-wing aircraft slow
    // down for the approach on the way in and land (EndBehavior::Land); helicopters come down to
    // a low hover over the runway start and land there. Fly it with follow_route() or as
    // TakeoffPlan::then. Empty when the approach begins right here (use land()), and for ships.
    std::optional<Route> arrival_route(const FlightAgent& agent, const Runway& runway);

} // namespace fm
