// Orders: named runways and the order queue of the Flecs adapter (fm/ecs/orders.hpp).
#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "fm/ecs/orders.hpp"
#include "fm/presets.hpp"
#include "harness.hpp"

using namespace fm;
using ecs::GoTo;
using ecs::Land;
using ecs::Takeoff;

namespace
{
    constexpr float kFrame = 1.0f / 20.0f;

    struct Transform
    {
        double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg;
        int unused;
    };

    // Two airfields 37 km apart and one 230 km south of them. The ground is as high as the
    // closest one.
    struct Field
    {
        const char* name;
        GeoPoint threshold;
        double heading;
        double length;
    };
    const Field kWest { "Akinci", { 40.0672, 32.5559, 857.0 }, 34.0, 3000.0 };
    const Field kEast { "Esenboga", { 40.1141, 32.9828, 953.0 }, 34.0, 3750.0 };
    const Field kKonya { "Konya", { 37.97, 32.55, 1016.0 }, 10.0, 3350.0 };

    double metres(const GeoPoint& a, const GeoPoint& b)
    {
        const double dn = (a.latitude - b.latitude) * 111132.0;
        const double de = (a.longitude - b.longitude) * 111320.0 * std::cos(deg2rad(a.latitude));
        return std::hypot(dn, de);
    }

    struct Game
    {
        flecs::world world;
        Game()
        {
            CHECK(ecs::connect<Transform>(world, 40.0, 32.8));
            for (const Field* f : { &kWest, &kEast, &kKonya })
            {
                CHECK(ecs::add_runway(world, f->name, f->threshold, f->heading, f->length));
            }
            // In the module's scope: it uses a component of the module, so it goes with it.
            const flecs::entity scope = world.set_scope(ecs::module_entity(world));
            world.system<const Transform, ecs::TerrainHeight>("Ground").kind(flecs::PreUpdate).each([](const Transform& t, ecs::TerrainHeight& ground) {
                const GeoPoint at { t.latitude_deg, t.longitude_deg, 0.0 };
                double closest = 1e12;
                for (const Field* f : { &kWest, &kEast, &kKonya })
                {
                    if (const double d = metres(at, f->threshold); d < closest)
                    {
                        closest = d;
                        ground.value = f->threshold.altitude;
                    }
                }
            });
            world.set_scope(scope);
        }

        // An entity with the game's components only.
        flecs::entity entity(const char* name, const GeoPoint& at, double yaw)
        {
            return world.entity(name).set<Transform>({ at.latitude, at.longitude, at.altitude, 0.0, 0.0, yaw, 0 }).add<ecs::TerrainHeight>();
        }
        flecs::entity parked(const char* name, const VehicleParams& params, const Field& f)
        {
            flecs::entity e = entity(name, f.threshold, f.heading);
            ecs::attach_geo(e, params, f.threshold, f.heading, 0.0, true);
            return e;
        }
        flecs::entity flying(const char* name, const VehicleParams& params, const GeoPoint& at, double yaw, double speed)
        {
            flecs::entity e = entity(name, at, yaw);
            ecs::attach_geo(e, params, at, yaw, speed, false);
            return e;
        }

        // Frames for `seconds` or until `done`; whether it got done.
        bool run(double seconds, const std::function<bool()>& done = {})
        {
            for (int i = 0; i < static_cast<int>(seconds / kFrame); ++i)
            {
                world.progress(kFrame);
                if (done && done())
                {
                    return true;
                }
            }
            return !done;
        }
        bool until_out_of_orders(flecs::entity e, double seconds)
        {
            return run(seconds, [&] { return ecs::orders(e).empty(); });
        }
    };

    const ecs::FlightPose& pose(flecs::entity e)
    {
        return *e.try_get<ecs::FlightPose>();
    }
    GeoPoint at(flecs::entity e)
    {
        const Transform& t = *e.try_get<Transform>();
        return { t.latitude_deg, t.longitude_deg, t.alt_m };
    }
    bool stands_on(flecs::entity e, const Field& f)
    {
        const double d = metres(at(e), f.threshold);
        return pose(e).phase == FlightPhase::Landed && d < f.length;
    }
    // 25 km north of the western field, 45 km from the eastern one.
    const GeoPoint kNorth { 40.30, 32.55, 4000.0 };
} // namespace

TEST_CASE("orders: take off, go to a point, land elsewhere")
{
    Game g;
    flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    CHECK(ecs::order(jet, Takeoff {}, GoTo { kNorth }, Land { "KONYA" }));
    CHECK(ecs::orders(jet).size() == 3);

    CHECK(g.run(200.0, [&] { return ecs::orders(jet).size() == 2; }));
    CHECK(!pose(jet).on_ground);
    CHECK(pose(jet).mode == FlightMode::GoTo);

    CHECK(g.run(600.0, [&] { return ecs::orders(jet).size() == 1; }));
    CHECK(metres(at(jet), kNorth) < 500.0);
    CHECK_NEAR(at(jet).altitude, kNorth.altitude, 60.0);

    // 260 km to fly: at a cruise altitude, down late.
    bool went_around = false;
    double top = 0.0;
    double left_top = 0.0; // m from the runway
    CHECK(g.run(3000.0, [&] {
        went_around = went_around || pose(jet).phase == FlightPhase::GoAround;
        top = std::max(top, at(jet).altitude);
        if (at(jet).altitude > top - 100.0)
        {
            left_top = metres(at(jet), kKonya.threshold);
        }
        return ecs::orders(jet).empty();
    }));
    CHECK(!went_around);
    CHECK(top > 5000.0 && top < 7000.0);
    CHECK(left_top < 130.0e3);
    CHECK(stands_on(jet, kKonya));
}

TEST_CASE("orders: a flight ordered on the ground takes off first, a landing too")
{
    Game g;
    flecs::entity a = g.parked("a", presets::jet_uav(), kWest);
    flecs::entity b = g.parked("b", presets::propeller_uav(), kWest);
    ecs::order(a, GoTo { kNorth });
    ecs::order(b, Land { "Esenboga" });
    g.run(5.0);
    CHECK(pose(a).mode == FlightMode::Takeoff);
    CHECK(pose(b).mode == FlightMode::Takeoff);
    // The flight that follows is known during the takeoff already.
    CHECK(ecs::agent(a)->fixed_wing()->takeoff_route() != nullptr);
    CHECK(ecs::agent(b)->fixed_wing()->takeoff_route() != nullptr);

    double top = 0.0;
    CHECK(g.run(2000.0, [&] {
        top = std::max(top, at(b).altitude);
        return ecs::orders(a).empty() && ecs::orders(b).empty();
    }));
    CHECK(stands_on(b, kEast));
    CHECK(top > 1350.0 && top < 2500.0); // a cruise altitude that suits 37 km
    // Out of orders in the air: orbits where it was sent.
    CHECK(pose(a).mode == FlightMode::Loiter);
    g.run(300.0);
    CHECK(metres(at(a), kNorth) < 8000.0);
    CHECK_NEAR(at(a).altitude, kNorth.altitude, 60.0);
}

TEST_CASE("orders: nothing is done twice")
{
    Game g;
    // Takeoff in the air changes nothing.
    flecs::entity jet = g.flying("jet", presets::jet_trainer(), { 40.0, 32.3, 4000.0 }, 90.0, 180.0);
    g.run(1.0);
    ecs::order(jet, Takeoff { "Akinci" });
    g.run(5.0);
    CHECK(ecs::orders(jet).empty());
    CHECK(pose(jet).mode == FlightMode::Cruise);
    CHECK_NEAR(at(jet).altitude, 4000.0, 20.0);

    // Landing where it stands changes nothing.
    flecs::entity uav = g.parked("uav", presets::light_uav(), kWest);
    for (const char* runway : { "Akinci", "" })
    {
        ecs::order(uav, Land { runway });
        g.run(5.0);
        CHECK(ecs::orders(uav).empty());
        CHECK(pose(uav).phase == FlightPhase::Parked);
        CHECK(metres(at(uav), kWest.threshold) < 1.0);
    }

    // The same order again and again (a game that gives it every frame) does not start over.
    int landings = 0;
    bool was_on_ground = true;
    for (int i = 0; i < static_cast<int>(1100.0 / kFrame); ++i)
    {
        if (i < static_cast<int>(300.0 / kFrame))
        {
            ecs::order(jet, Land { "Akinci" });
        }
        g.world.progress(kFrame);
        landings += pose(jet).on_ground && !was_on_ground ? 1 : 0;
        was_on_ground = pose(jet).on_ground;
    }
    CHECK(landings == 1);
    CHECK(stands_on(jet, kWest));
}

TEST_CASE("orders: order replaces, then appends, cancel drops")
{
    Game g;
    flecs::entity jet = g.flying("jet", presets::jet_trainer(), { 40.0, 32.5, 3000.0 }, 0.0, 180.0);
    const GeoPoint south { 39.7, 32.5, 3000.0 };
    ecs::order(jet, GoTo { kNorth });
    ecs::then(jet, Land { "Akinci" });
    CHECK(ecs::orders(jet).size() == 2);
    g.run(20.0);
    ecs::order(jet, GoTo { south, 170.0 });
    CHECK(ecs::orders(jet).size() == 1);
    CHECK(std::get<GoTo>(ecs::orders(jet).front()).speed == 170.0);
    ecs::then(jet, GoTo { kNorth });
    g.run(120.0);
    CHECK(at(jet).latitude < 39.95); // on its way south
    CHECK_NEAR(pose(jet).airspeed, 170.0, 3.0);
    CHECK(g.run(400.0, [&] { return ecs::orders(jet).size() == 1; }));
    CHECK(metres(at(jet), south) < 500.0);
    g.run(60.0);
    CHECK(pose(jet).airspeed > 180.0); // no speed ordered: its cruise speed again
    ecs::cancel_orders(jet);
    CHECK(ecs::orders(jet).empty());
    g.run(5.0);
    CHECK(pose(jet).mode == FlightMode::GoTo); // goes on with what it was doing
}

TEST_CASE("orders: given inside a system, before the flight AI exists")
{
    Game g;
    flecs::entity jet = g.entity("jet", kWest.threshold, kWest.heading);
    int frame = 0;
    std::size_t seen = 0;
    g.world.system("Commander").kind(flecs::PreUpdate).run([&](flecs::iter& it) {
        flecs::entity e = it.world().lookup("jet");
        if (frame == 0)
        {
            ecs::order(e, Takeoff {});
            ecs::then(e, GoTo { kNorth });
            ecs::then(e, Land { "Akinci" });
            seen = ecs::orders(e).size(); // at once, not at the end of the frame
        }
        if (frame == 40)
        {
            ecs::attach_geo(e, presets::jet_trainer(), kWest.threshold, kWest.heading, 0.0, true);
        }
        ++frame;
    });
    g.run(30 * kFrame);
    CHECK(seen == 3);
    CHECK(!jet.has<ecs::FlightController>());
    CHECK(ecs::orders(jet).size() == 3); // waiting
    g.run(30 * kFrame);
    CHECK(pose(jet).mode == FlightMode::Takeoff);
    CHECK(g.until_out_of_orders(jet, 1500.0));
    CHECK(stands_on(jet, kWest));

    // Another agent on the same entity: the order in progress is given to it again.
    ecs::order(jet, GoTo { kNorth });
    CHECK(g.run(600.0, [&] { return pose(jet).mode == FlightMode::GoTo; }));
    ecs::attach_geo(jet, presets::turboprop_trainer(), { 40.0, 32.5, 3000.0 }, 0.0, 120.0, false);
    g.run(5.0);
    CHECK(ecs::orders(jet).size() == 1);
    CHECK(pose(jet).mode == FlightMode::GoTo);
}

TEST_CASE("orders: another takeoff after a landing uses the runway from its start")
{
    Game g;
    flecs::entity jet = g.parked("jet", presets::tactical_airlifter(), kWest);
    ecs::order(jet, Takeoff {}, Land { "Akinci" }, GoTo { kNorth });
    CHECK(g.run(1500.0, [&] { return ecs::orders(jet).size() == 1; })); // a circuit
    CHECK(pose(jet).on_ground);
    CHECK(metres(at(jet), kWest.threshold) > 900.0); // where it stopped
    CHECK(g.run(900.0, [&] { return pose(jet).phase == FlightPhase::TakeoffRoll; }));
    CHECK(metres(at(jet), kWest.threshold) < 100.0);
    CHECK(g.until_out_of_orders(jet, 900.0));
    CHECK(metres(at(jet), kNorth) < 500.0);
}

TEST_CASE("orders: paused aircraft wait")
{
    Game g;
    flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    ecs::order(jet, Takeoff {});
    ecs::pause(jet);
    g.run(5.0);
    CHECK(ecs::agent(jet)->mode() != FlightMode::Takeoff);
    ecs::resume(jet);
    ecs::set_paused(g.world, true);
    g.run(5.0);
    CHECK(ecs::agent(jet)->mode() != FlightMode::Takeoff);
    ecs::set_paused(g.world, false);
    CHECK(g.until_out_of_orders(jet, 200.0));
    g.run(200.0);
    CHECK(pose(jet).mode == FlightMode::Loiter); // a takeoff and nothing else: waits over the airfield
    CHECK(metres(at(jet), kWest.threshold) < 15000.0);
}

TEST_CASE("orders: helicopters and ships")
{
    Game g;
    flecs::entity atak = g.parked("atak", presets::attack_helicopter(), kWest);
    const GeoPoint near { 40.18, 32.60, 1200.0 }; // 10 km from the airfield
    ecs::order(atak, GoTo { near }, Land {}, Land { "Akinci" });
    CHECK(g.run(300.0, [&] { return ecs::orders(atak).size() == 2; }));
    CHECK(metres(at(atak), near) < 60.0);
    CHECK(g.run(300.0, [&] { return ecs::orders(atak).size() == 1; }));
    CHECK(at(atak).altitude < 857.0 + 10.0); // down, right there (lifting off again by now)
    CHECK(metres(at(atak), near) < 100.0);
    CHECK(g.until_out_of_orders(atak, 400.0)); // up again and back to the airfield
    CHECK(pose(atak).on_ground);
    CHECK(metres(at(atak), kWest.threshold) < 10.0);

    flecs::entity ship = g.world.entity("ship").set<Transform>({ 40.0, 32.8, 0.0, 0.0, 0.0, 0.0, 0 });
    ecs::attach_geo(ship, presets::carrier_ship(), { 40.0, 32.8, 0.0 }, 0.0, 5.0, false);
    const GeoPoint berth { 40.02, 32.81, 0.0 };
    ecs::order(ship, GoTo { berth });
    CHECK(g.until_out_of_orders(ship, 1500.0));
    CHECK(metres(at(ship), berth) < 150.0);
    CHECK(pose(ship).mode == FlightMode::Hover);
    ecs::order(ship, Takeoff {}, GoTo { berth });
    g.run(1.0);
    CHECK(ecs::orders(ship).empty()); // refused
}

TEST_CASE("orders: what cannot be done is refused and holds up nobody")
{
    Game g;
    flecs::entity jet = g.flying("jet", presets::jet_trainer(), { 40.0, 32.3, 4000.0 }, 90.0, 180.0);
    flecs::entity other = g.parked("other", presets::jet_trainer(), kWest);
    flecs::entity parked = g.parked("parked", presets::light_uav(), kEast);
    const double nan = std::nan("");
    CHECK(!ecs::order(jet, GoTo { { 95.0, 32.0, 1000.0 } }));
    CHECK(!ecs::order(jet, GoTo { { nan, 32.0, 1000.0 } }));
    CHECK(!ecs::order(jet, GoTo { kNorth }, GoTo { kNorth, -5.0 }));
    CHECK(!ecs::order(flecs::entity(), Takeoff {}));
    CHECK(ecs::orders(jet).empty());
    CHECK(!ecs::add_runway(g.world, "--", kWest.threshold, 0.0));
    CHECK(!ecs::add_runway(g.world, "x", { 95.0, 0.0, 0.0 }, 0.0));

    ecs::order(jet, Land { "Atlantis" }, GoTo { kNorth });
    ecs::order(parked, Takeoff { "Akinci" }, GoTo { kNorth }); // 37 km away
    ecs::order(other, Takeoff { "Akinci" });
    g.run(5.0);
    CHECK(ecs::orders(jet).empty());
    CHECK(pose(jet).mode == FlightMode::Loiter); // waits where it is
    CHECK(ecs::orders(parked).empty());
    CHECK(pose(parked).on_ground);
    CHECK(pose(other).mode == FlightMode::Takeoff);

    // No altitude given: keeps its own.
    ecs::order(jet, GoTo { { 40.0, 32.6, nan } });
    CHECK(g.until_out_of_orders(jet, 400.0));
    CHECK_NEAR(at(jet).altitude, 4000.0, 60.0);

    // Deleted with orders left.
    ecs::order(jet, GoTo { kNorth });
    jet.destruct();
    g.run(1.0);
    CHECK(ecs::orders(jet).empty());
}

TEST_CASE("orders: runways by name, and gone with the module")
{
    Game g;
    CHECK(ecs::find_runway(g.world, "ak\xC4\xB1nc\xC4\xB1").has_value());
    CHECK(!ecs::find_runway(g.world, "Akinci 21"));
    CHECK(ecs::add_runway(g.world, "AKINCI", kWest.threshold, 35.0, 2000.0)); // corrected
    CHECK_NEAR(ecs::find_runway(g.world, "Akinci")->heading, 35.0, 1e-12);

    flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    ecs::order(jet, Takeoff {});
    ecs::unload(g.world);
    CHECK(!ecs::order(jet, Takeoff {}));
    CHECK(ecs::orders(jet).empty());
    CHECK(!ecs::find_runway(g.world, "Akinci"));
    CHECK(ecs::connect<Transform>(g.world, 40.0, 32.8));
    CHECK(!ecs::find_runway(g.world, "Akinci"));
    CHECK(ecs::orders(jet).empty());
    g.run(1.0);
}

TEST_CASE("orders: a wingman leaves its formation, a waiting flight its takeoff")
{
    Game g;
    flecs::entity lead = g.flying("lead", presets::jet_trainer(), { 40.0, 32.3, 4000.0 }, 90.0, 180.0);
    flecs::entity wing = g.flying("wing", presets::jet_trainer(), { 39.999, 32.299, 4000.0 }, 90.0, 180.0);
    g.run(1.0);
    CHECK(ecs::follow(wing, lead, formation::echelon_right(0, 60.0)));
    g.run(10.0);
    CHECK(pose(wing).mode == FlightMode::Formation);
    ecs::order(wing, GoTo { kNorth });
    g.run(2.0);
    CHECK(pose(wing).mode == FlightMode::GoTo);
    CHECK(!wing.has<ecs::FollowLeader>());

    flecs::entity first = g.parked("first", presets::jet_trainer(), kWest);
    flecs::entity second = g.parked("second", presets::jet_trainer(), kWest);
    TakeoffPlan plan;
    plan.runway = Runway { ecs::to_local(g.world, kWest.threshold), ecs::local_heading(g.world, kWest.heading, kWest.threshold) };
    CHECK(ecs::takeoff_flight(first, { second }, plan));
    g.run(1.0);
    ecs::order(first, GoTo { kNorth });
    CHECK(g.until_out_of_orders(first, 600.0));
    CHECK(!ecs::flight_sequence_active(first));
    CHECK(metres(at(first), kNorth) < 500.0);
}
