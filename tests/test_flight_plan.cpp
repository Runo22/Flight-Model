// Flight planning: arrivals from afar and takeoffs from anywhere on an airfield.
#include <algorithm>
#include <cmath>
#include <string>

#include "fm/flight_plan.hpp"
#include "fm/names.hpp"
#include "fm/presets.hpp"
#include "harness.hpp"
#include "sim.hpp"

using namespace fm;

namespace
{
    // A runway 100 m higher than the start.
    Runway far_runway(double bearing, double distance)
    {
        const Vec2 at = heading_vector(deg2rad(bearing)) * distance;
        return { { at.x, at.y, 900.0 }, deg2rad(30.0) };
    }
} // namespace

TEST_CASE("names: letters and digits decide")
{
    CHECK(normalized_name("Ak\xC4\xB1nc\xC4\xB1") == "akinci");
    CHECK(normalized_name(" AKINCI-03 ") == "akinci03");
    CHECK(normalized_name("\xC3\x87orlu") == "corlu");
    CHECK(normalized_name("- ") == "");
}

TEST_CASE("flight plan: every fixed-wing preset arrives high, descends late and lands")
{
    int k = 0;
    for (const std::string_view name : presets::names())
    {
        const VehicleParams params = *presets::find(name);
        if (!std::holds_alternative<FixedWingParams>(params))
        {
            continue;
        }
        const double distance = 100.0e3;
        const Runway runway = far_runway(k++ * 70.0, distance); // from different sides
        FlightAgent a(params, { { 0.0, 0.0, 800.0 }, deg2rad(40.0), 0.0, true });
        TakeoffPlan plan;
        plan.then = arrival_route(a, runway);
        CHECK(plan.then.has_value());
        CHECK(a.takeoff(plan));
        double top = 0.0;
        double left_top = 0.0; // m from the runway
        bool went_around = false;
        fmtest::simulate(a, 1.0, {}, {});
        for (int i = 0; i < 40000 && a.state().phase != FlightPhase::Landed; ++i)
        {
            Environment env;
            env.terrain_elevation = (a.state().position.xy() - runway.start.xy()).length() < 5000.0 ? 900.0 : 800.0;
            a.step(0.1, env);
            const FlightState& s = a.state();
            top = std::max(top, s.position.z);
            if (s.position.z > top - 100.0)
            {
                left_top = (s.position.xy() - runway.start.xy()).length();
            }
            went_around = went_around || s.phase == FlightPhase::GoAround;
        }
        const FlightState& s = a.state();
        const Vec2 dir = heading_vector(runway.heading);
        const Vec2 at = s.position.xy() - runway.start.xy();
        const bool landed = s.phase == FlightPhase::Landed && dot(at, dir) > 0.0 && dot(at, dir) < 3000.0 && std::abs(dot(at, right_of(dir))) < 20.0;
        if (!landed || went_around || top < 2200.0 || top > 3500.0 || left_top > 0.6 * distance)
        {
            std::printf("    %s: %s, top %.0f m, left it %.0f km out\n", std::string(name).c_str(), to_string(s.phase), top, left_top / 1000.0);
        }
        CHECK(landed);
        CHECK(!went_around);
        CHECK(top > 2200.0 && top < 3500.0); // 1.4 to 2.5 km above the ground on 100 km
        CHECK(left_top < 0.6 * distance);    // not down at once
    }
}

TEST_CASE("flight plan: close to the runway the approach begins right away")
{
    const Runway runway { { 0.0, 0.0, 900.0 }, 0.0 };
    const FlightAgent jet(presets::airliner_jet(), { { 0.0, -25.0e3, 2000.0 }, 0.0, 130.0, false });
    CHECK(!arrival_route(jet, runway));
    const FlightAgent ship(presets::carrier_ship(), { { 0.0, 0.0, 0.0 }, 0.0, 5.0, false });
    CHECK(!arrival_route(ship, runway));
}

TEST_CASE("flight plan: an aircraft already high keeps its altitude")
{
    const FlightAgent a(presets::airliner_jet(), { { 0.0, 0.0, 8000.0 }, 0.0, 200.0, false });
    CHECK_NEAR(cruise_altitude(a, 100.0e3, 900.0), 8000.0, 1e-9);
    const std::optional<Route> r = arrival_route(a, far_runway(0.0, 100.0e3));
    CHECK(r && r->waypoints.size() == 1); // no climb on the way
    // Up to its own cruise altitude on long flights.
    CHECK_NEAR(cruise_altitude(a, 2000.0e3, 900.0), presets::airliner_jet().cruise_altitude, 1e-9);
}

TEST_CASE("flight plan: helicopters come down to the runway start")
{
    const Runway runway = far_runway(200.0, 20.0e3);
    FlightAgent a(presets::attack_helicopter(), { { 0.0, 0.0, 800.0 }, 0.0, 0.0, true });
    TakeoffPlan plan;
    plan.then = arrival_route(a, runway);
    CHECK(a.takeoff(plan));
    double top = 0.0;
    double over_runway = 0.0; // m, height where it begins to come down vertically
    fmtest::simulate(a, 700.0, [&](double x, double y) { return (Vec2 { x, y } - runway.start.xy()).length() < 3000.0 ? 900.0 : 800.0; }, {}, [&](const FlightState& s, double) {
        top = std::max(top, s.position.z);
        over_runway = over_runway == 0.0 && a.mode() == FlightMode::Land ? s.position.z - 900.0 : over_runway; });
    CHECK(a.state().phase == FlightPhase::Landed);
    CHECK((a.state().position - runway.start).xy().length() < 5.0);
    CHECK(top > 1150.0 && top < 1450.0);
    CHECK(over_runway > 5.0 && over_runway < 60.0);
}

TEST_CASE("flight plan: takeoff from anywhere on the airfield uses the runway ahead")
{
    const Runway runway { { 1000.0, 2000.0, 900.0 }, deg2rad(34.0) };
    const double length = 3000.0;
    const Vec2 dir = heading_vector(runway.heading);
    struct Spot
    {
        double along, right, turned; // m, m, deg from the runway heading
        double run_from;             // m along the runway where the run may start at most
    };
    const Spot spots[] = {
        { 400.0, 0.0, 0.0, 401.0 },  // enough runway left: from here
        { 1500.0, 2.0, 0.0, 100.0 }, // stopped after a landing: back to the start
        { 2600.0, 0.0, 180.0, 100.0 },
        { 700.0, 350.0, -90.0, 100.0 }, // from the apron
        { -200.0, -100.0, 60.0, 100.0 },
    };
    for (const FixedWingParams& params : { presets::single_engine_fighter(), presets::light_uav(), presets::tactical_airlifter() })
    {
        for (const Spot& spot : spots)
        {
            const Vec2 p = runway.start.xy() + dir * spot.along + right_of(dir) * spot.right;
            FlightAgent a(params, { { p.x, p.y, 900.0 }, runway.heading + deg2rad(spot.turned), 0.0, true });
            CHECK(a.takeoff(departure_plan(a, runway, length)));
            double run_from = -1.0;
            double run_offset = 0.0;
            double lift_off = -1.0;
            fmtest::simulate(a, 700.0, [](double, double) { return 900.0; }, {}, [&](const FlightState& s, double) {
                const Vec2 at = s.position.xy() - runway.start.xy();
                if (run_from < 0.0 && s.phase == FlightPhase::TakeoffRoll)
                {
                    run_from = dot(at, dir);
                    run_offset = dot(at, right_of(dir));
                }
                if (lift_off < 0.0 && !s.on_ground)
                {
                    lift_off = dot(at, dir);
                } });
            CHECK(run_from >= 0.0 && run_from <= spot.run_from);
            CHECK(std::abs(run_offset) < 4.0);
            CHECK(lift_off > 0.0 && lift_off < length);
            CHECK(a.mode() == FlightMode::Cruise);
        }
    }
}

TEST_CASE("flight plan: without terrain input, a landing far below the airfield of the takeoff")
{
    // From a plateau to the coast 60 km away; the host never tells the height of the ground.
    const Runway runway { { 30.0e3, 52.0e3, 10.0 }, deg2rad(60.0) };
    const auto fly = [&](FlightAgent a) {
        TakeoffPlan plan;
        plan.then = arrival_route(a, runway);
        CHECK(a.takeoff(plan));
        bool contact = false;
        fmtest::simulate(a, 2400.0, {}, {}, [&](const FlightState& s, double) { contact = contact || s.phase == FlightPhase::TerrainContact; });
        CHECK(!contact);
        CHECK(a.state().phase == FlightPhase::Landed);
        CHECK_NEAR(a.state().position.z, 10.0, 5.0);
        CHECK((a.state().position - runway.start).xy().length() < 2500.0);
    };
    const InitialConditions parked { { 0.0, 0.0, 950.0 }, 0.0, 0.0, true };
    fly(FlightAgent(presets::jet_trainer(), parked));
    fly(FlightAgent(presets::attack_helicopter(), parked));

    // Near the takeoff the ground is still known, far away it is not.
    FlightAgent a(presets::jet_trainer(), parked);
    CHECK(a.takeoff());
    fmtest::simulate(a, 60.0);
    CHECK(a.state().height_above_terrain > 100.0);
    fmtest::simulate(a, 300.0);
    CHECK(std::isnan(a.state().height_above_terrain));

    // A flat world without terrain input: lands at the height it took off from.
    FlightAgent drone(presets::attack_helicopter(), { { 0.0, 0.0, 0.0 }, 0.0, 0.0, true });
    CHECK(drone.takeoff());
    fmtest::simulate(drone, 60.0);
    drone.go_to({ 0.0, 20.0e3, 300.0 });
    fmtest::simulate(drone, 500.0);
    CHECK(drone.land());
    fmtest::simulate(drone, 200.0);
    CHECK(drone.state().phase == FlightPhase::Landed);
    CHECK_NEAR(drone.state().position.z, 0.0, 5.0);
}
