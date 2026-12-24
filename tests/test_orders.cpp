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
using ecs::Follow;
using ecs::Formation;
using ecs::FormationShape;
using ecs::GoTo;
using ecs::Hold;
using ecs::Land;
using ecs::Loiter;
using ecs::Takeoff;
using ecs::Wait;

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

TEST_CASE("orders: without an altitude, a flight from the ground gets a cruise altitude")
{
    Game g;
    flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    ecs::order(jet, Takeoff {}, GoTo { { 40.8, 32.55, std::nan("") } }); // 80 km
    CHECK(g.run(300.0, [&] { return pose(jet).mode == FlightMode::GoTo; }));
    g.run(200.0);
    const double altitude = at(jet).altitude;
    CHECK(altitude > 2000.0 && altitude < 3000.0);
    CHECK(g.until_out_of_orders(jet, 600.0));
    CHECK_NEAR(at(jet).altitude, altitude, 60.0); // kept to the end

    // Also when the flight is ordered later: during the climb-out, or from the orbit after it.
    for (const double later : { 40.0, 400.0 })
    {
        flecs::entity e = g.parked(later < 100.0 ? "soon" : "later", presets::jet_trainer(), kWest);
        ecs::order(e, Takeoff {});
        g.run(later);
        ecs::then(e, GoTo { { 40.8, 32.55, std::nan("") } });
        g.run(250.0);
        CHECK(pose(e).mode == FlightMode::GoTo);
        CHECK_NEAR(at(e).altitude, altitude, 200.0);
    }
}

TEST_CASE("orders: loiter for a time, or until there is another order")
{
    Game g;
    flecs::entity uav = g.parked("uav", presets::propeller_uav(), kWest);
    const GeoPoint area { 40.20, 32.55, 2500.0 };
    ecs::order(uav, Loiter { area, 2000.0, 300.0 }, Land { "Akinci" });
    CHECK(g.run(1500.0, [&] { return pose(uav).mode == FlightMode::Loiter; }));
    double nearest = 1e9;
    double furthest = 0.0;
    g.run(120.0);
    int frames = 0;
    g.run(1000.0, [&] {
        ++frames;
        nearest = std::min(nearest, metres(at(uav), area));
        furthest = std::max(furthest, metres(at(uav), area));
        return ecs::orders(uav).size() == 1;
    });
    CHECK_NEAR(120.0 + frames * kFrame, 300.0, 1.0);
    CHECK(nearest > 1700.0 && furthest < 2300.0);
    CHECK_NEAR(at(uav).altitude, area.altitude, 60.0);

    // No duration: for ever, until something follows.
    ecs::order(uav, Loiter {}); // here
    g.run(5.0);
    const GeoPoint here = at(uav);
    g.run(600.0);
    CHECK(ecs::orders(uav).size() == 1);
    CHECK(metres(at(uav), here) < 5000.0);
    ecs::then(uav, Land { "Akinci" });
    g.run(1.0);
    CHECK(ecs::orders(uav).size() == 1);
    CHECK(g.until_out_of_orders(uav, 2000.0));
    CHECK(stands_on(uav, kWest));
}

TEST_CASE("orders: hold flies straight on, wait goes on with what was before")
{
    Game g;
    flecs::entity jet = g.flying("jet", presets::jet_trainer(), { 40.0, 32.3, 3000.0 }, 0.0, 180.0);
    ecs::order(jet, Hold { 90.0, 3500.0, 170.0, 200.0 });
    g.run(150.0);
    CHECK_NEAR(pose(jet).mode == FlightMode::Cruise ? jet.try_get<Transform>()->yaw_deg : -1.0, 90.0, 1.0);
    CHECK_NEAR(at(jet).altitude, 3500.0, 30.0);
    CHECK_NEAR(pose(jet).airspeed, 170.0, 3.0);
    CHECK(ecs::orders(jet).size() == 1);
    g.run(60.0);
    CHECK(ecs::orders(jet).empty());
    CHECK(pose(jet).mode == FlightMode::Loiter);

    // Parked for a while, then up, and a while over the airfield.
    flecs::entity uav = g.parked("uav", presets::light_uav(), kWest);
    ecs::order(uav, Wait { 60.0 }, Takeoff {}, Wait { 100.0 }, Land { "Akinci" });
    g.run(59.0);
    CHECK(pose(uav).phase == FlightPhase::Parked);
    g.run(3.0);
    CHECK(pose(uav).mode == FlightMode::Takeoff);
    CHECK(g.run(300.0, [&] { return ecs::orders(uav).size() == 2; }));
    g.run(95.0);
    CHECK(ecs::orders(uav).size() == 2);
    CHECK(pose(uav).mode == FlightMode::Loiter);
    CHECK(g.until_out_of_orders(uav, 1500.0));
    CHECK(stands_on(uav, kWest));
}

namespace
{
    // m from the leader: behind (+) and to its right (+).
    Vec2 place(flecs::entity e, flecs::entity leader)
    {
        const Vec2 ahead = heading_vector(deg2rad(pose(leader).heading));
        const Vec2 rel = pose(e).position.xy() - pose(leader).position.xy();
        return { -dot(rel, ahead), dot(rel, right_of(ahead)) };
    }
} // namespace

TEST_CASE("orders: follow another aircraft, then do something else")
{
    Game g;
    flecs::entity lead = g.flying("lead", presets::jet_trainer(), { 40.0, 32.0, 4000.0 }, 90.0, 180.0);
    flecs::entity jet = g.flying("jet", presets::jet_trainer(), { 40.05, 31.95, 3500.0 }, 90.0, 180.0);
    ecs::order(lead, Hold { 90.0 });
    // Given in every frame: as good as once.
    CHECK(g.run(200.0, [&] {
        ecs::order(jet, Follow { lead, 150.0 });
        const Vec2 p = place(jet, lead);
        return pose(jet).mode == FlightMode::Formation && std::abs(p.x - 150.0) < 10.0 && std::abs(p.y) < 5.0;
    }));
    CHECK_NEAR(at(jet).altitude, at(lead).altitude, 20.0);
    ecs::then(jet, Wait { 60.0 }, GoTo { kNorth });
    g.run(55.0);
    CHECK(pose(jet).mode == FlightMode::Formation);
    g.run(10.0);
    CHECK(pose(jet).mode == FlightMode::GoTo);

    // The leader is deleted: waits there, or goes on with the next order.
    flecs::entity other = g.flying("other", presets::jet_trainer(), { 39.95, 32.3, 3500.0 }, 90.0, 180.0);
    ecs::order(jet, Follow { lead });
    ecs::order(other, Follow { lead, 0.0, kUnknown, 1000.0 }, GoTo { kNorth });
    g.run(30.0);
    lead.destruct();
    g.run(1.0);
    CHECK(ecs::orders(jet).empty());
    CHECK(pose(jet).mode == FlightMode::Loiter);
    CHECK(pose(other).mode == FlightMode::GoTo);
}

TEST_CASE("orders: follow something of the game that has no flight AI")
{
    for (const bool by_entity : { false, true })
    {
        Game g;
        if (by_entity)
        {
            CHECK(ecs::bind_geo_transform(g.world, g.world.component<Transform>()));
        }
        // A truck on a road and the player's aircraft: only the game moves them.
        flecs::entity truck = g.world.entity("truck").set<Transform>({ 40.10, 32.50, 857.0, 0.0, 0.0, 90.0, 0 });
        flecs::entity player = g.world.entity("player").set<Transform>({ 40.00, 32.40, 4000.0, 0.0, 0.0, 0.0, 0 });
        g.world.system<Transform>("Game").kind(flecs::PreUpdate).without<ecs::FlightController>().each([truck, player](flecs::entity e, Transform& t) {
            t.longitude_deg += e.id() == truck.id() ? 15.0 * kFrame / 85000.0 : 0.0;
            t.latitude_deg += e.id() == player.id() ? 170.0 * kFrame / 111000.0 : 0.0;
        });
        flecs::entity uav = g.parked("uav", presets::propeller_uav(), kWest);
        flecs::entity atak = g.parked("atak", presets::attack_helicopter(), kWest);
        flecs::entity wing = g.flying("wing", presets::jet_trainer(), { 39.97, 32.41, 3800.0 }, 0.0, 180.0);
        ecs::order(uav, Follow { truck });
        ecs::order(atak, Follow { truck });
        ecs::order(wing, Follow { player, 200.0 });
        g.run(250.0);
        CHECK(pose(wing).mode == FlightMode::Formation);
        CHECK_NEAR(metres(at(wing), at(player)), 200.0, 30.0);
        CHECK_NEAR(at(wing).altitude, 4000.0, 20.0);
        g.run(350.0);
        // Too slow for an aircraft: orbits over it, moving along.
        CHECK(pose(uav).mode == FlightMode::Loiter);
        double furthest = 0.0;
        double lowest = 1e9;
        g.run(300.0, [&] {
            furthest = std::max(furthest, metres(at(uav), at(truck)));
            lowest = std::min(lowest, at(uav).altitude);
            return false;
        });
        CHECK(furthest < 2000.0);
        CHECK(lowest > 857.0 + 900.0);
        // The helicopter stays right behind and above.
        CHECK(metres(at(atak), at(truck)) < 200.0);
        CHECK(at(atak).altitude > 857.0 + 15.0 && at(atak).altitude < 857.0 + 80.0);
    }
}

TEST_CASE("orders: a flight takes off, flies in formation and lands")
{
    Game g;
    flecs::entity lead = g.parked("lead", presets::jet_trainer(), kWest);
    flecs::entity wing[2] = { g.parked("wing1", presets::jet_trainer(), kWest), g.parked("wing2", presets::jet_trainer(), kWest) };
    CHECK(ecs::form_up(lead, { wing[0], wing[1] }, FormationShape::Vic, 100.0));
    g.run(30.0);
    CHECK(pose(wing[0]).phase == FlightPhase::Parked); // the leader has not left
    ecs::order(lead, Takeoff {}, Loiter { { 40.20, 32.55, 3000.0 }, 5000.0 });
    bool together = false; // on the runway
    CHECK(g.run(900.0, [&] {
        const auto rolls = [](flecs::entity e) { return pose(e).on_ground && pose(e).mode == FlightMode::Takeoff; };
        together = together || rolls(lead) + rolls(wing[0]) + rolls(wing[1]) > 1;
        return pose(wing[0]).mode == FlightMode::Formation && pose(wing[1]).mode == FlightMode::Formation && ecs::orders(lead).size() == 1 && pose(lead).mode == FlightMode::Loiter;
    }));
    CHECK(!together);
    g.run(200.0);
    ecs::order(lead, Hold { 90.0 });
    g.run(120.0);
    const Vec2 right = place(wing[0], lead);
    const Vec2 left = place(wing[1], lead);
    CHECK_NEAR(right.x, 70.7, 10.0);
    CHECK_NEAR(right.y, 70.7, 10.0);
    CHECK_NEAR(left.x, 70.7, 10.0);
    CHECK_NEAR(left.y, -70.7, 10.0);

    // The leader lands: the others wait above, up again they join it again.
    ecs::order(lead, Land { "Akinci" });
    double lowest = 1e9;
    CHECK(g.run(1500.0, [&] {
        lowest = std::min({ lowest, at(wing[0]).altitude, at(wing[1]).altitude });
        return ecs::orders(lead).empty();
    }));
    CHECK(stands_on(lead, kWest));
    CHECK(lowest > 857.0 + 300.0);
    CHECK(pose(wing[0]).mode == FlightMode::Loiter);
    CHECK(metres(at(wing[0]), kWest.threshold) < 10000.0);
    ecs::order(lead, GoTo { kNorth });
    CHECK(g.run(900.0, [&] { return pose(wing[0]).mode == FlightMode::Formation && pose(wing[1]).mode == FlightMode::Formation; }));
    // One after the other home.
    ecs::then(wing[0], Land { "Akinci" });
    ecs::then(wing[1], Land { "Akinci" });
    CHECK(g.run(2000.0, [&] { return ecs::orders(wing[0]).empty() && ecs::orders(wing[1]).empty(); }));
    CHECK(stands_on(wing[0], kWest));
    CHECK(stands_on(wing[1], kWest));
}

TEST_CASE("orders: formation places are given out, circles and nonsense refused")
{
    Game g;
    flecs::entity lead = g.flying("lead", presets::jet_trainer(), { 40.0, 32.0, 4000.0 }, 90.0, 180.0);
    std::vector<flecs::entity> wing;
    for (int i = 0; i < 3; ++i)
    {
        const std::string name = "wing" + std::to_string(i);
        wing.push_back(g.flying(name.c_str(), presets::jet_trainer(), { 39.99 - 0.01 * i, 31.99, 4000.0 }, 90.0, 180.0));
        ecs::order(wing.back(), Formation { lead, FormationShape::EchelonRight });
    }
    g.run(1.0);
    for (int i = 0; i < 3; ++i)
    {
        CHECK(std::get<Formation>(ecs::orders(wing[static_cast<std::size_t>(i)]).front()).number == i + 1);
    }
    ecs::order(wing[1], GoTo { kNorth });
    flecs::entity late = g.flying("late", presets::jet_trainer(), { 39.9, 32.0, 4000.0 }, 90.0, 180.0);
    ecs::order(late, Formation { lead, FormationShape::EchelonRight });
    g.run(1.0);
    CHECK(std::get<Formation>(ecs::orders(late).front()).number == 2);

    // In a circle: one of them has to give up, the others keep flying.
    ecs::order(lead, Follow { late });
    g.run(5.0);
    CHECK(ecs::orders(lead).empty() != ecs::orders(late).empty());
    CHECK(!pose(lead).on_ground && !pose(late).on_ground);

    flecs::entity gone = g.world.entity();
    gone.destruct();
    CHECK(!ecs::order(late, Follow { late }));
    CHECK(!ecs::order(late, Follow { gone }));
    CHECK(!ecs::order(late, Follow {}));
    CHECK(!ecs::order(late, Follow { lead, -5.0 }));
    CHECK(!ecs::order(late, Formation { lead, FormationShape::Vic, -1 }));
    CHECK(!ecs::order(late, Wait { -1.0 }));
    CHECK(!ecs::order(late, Wait { std::nan("") }));
    CHECK(!ecs::order(late, Loiter { kNorth, -1.0 }));
    CHECK(!ecs::order(late, Loiter { { 40.0, std::nan(""), 1000.0 } }));
    CHECK(!ecs::order(late, Hold { 90.0, 3000.0, 0.0 }));
}

TEST_CASE("orders: a helicopter follows a ship, a ship another one")
{
    Game g;
    const auto ship = [&](const char* name, double latitude) {
        flecs::entity e = g.world.entity(name).set<Transform>({ latitude, 32.8, 0.0, 0.0, 0.0, 0.0, 0 });
        ecs::attach_geo(e, presets::carrier_ship(), { latitude, 32.8, 0.0 }, 0.0, 8.0, false);
        return e;
    };
    flecs::entity carrier = ship("carrier", 40.0);
    flecs::entity escort = ship("escort", 39.98);
    flecs::entity heli = g.world.entity("heli").set<Transform>({ 39.99, 32.8, 100.0, 0.0, 0.0, 0.0, 0 });
    ecs::attach_geo(heli, presets::attack_helicopter(), { 39.99, 32.8, 100.0 }, 0.0, 20.0, false);
    ecs::order(carrier, Hold { 0.0, kUnknown, 8.0 });
    ecs::order(escort, Follow { carrier });
    ecs::order(heli, Follow { carrier });
    g.run(900.0);
    CHECK(metres(at(heli), at(carrier)) < 400.0);
    CHECK(at(heli).altitude > 15.0 && at(heli).altitude < 120.0);
    CHECK(pose(escort).mode == FlightMode::Formation);
    CHECK_NEAR(metres(at(escort), at(carrier)), 4.0 * presets::carrier_ship().formation_min_separation, 100.0);
}
