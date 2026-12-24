// Autopilot: aircraft of the game that the flight model takes over and gives back
// (fm/ecs/autopilot.hpp).
#include <algorithm>
#include <cmath>
#include <vector>

#include "fm/ecs/autopilot.hpp"
#include "fm/ecs/orders.hpp"
#include "fm/presets.hpp"
#include "game.hpp"
#include "harness.hpp"

using namespace fm;
using namespace game;
using ecs::AutopilotState;
using ecs::GoTo;
using ecs::Land;
using ecs::Takeoff;

namespace
{
    // What the game does with an aircraft: straight on along its yaw, `speed` m/s, writing the
    // transform every `every` seconds.
    struct Motion
    {
        double speed = 0.0;
        double every = 0.0;
        double waited = 0.0;
    };

    struct AutopilotGame : Game
    {
        AutopilotGame()
        {
            world.system<Transform, Motion>("GameMotion").kind(flecs::OnUpdate).each([](flecs::iter& it, std::size_t, Transform& t, Motion& m) {
                m.waited += it.delta_time();
                if (m.speed == 0.0 || m.waited < m.every)
                {
                    return;
                }
                const double d = m.speed * m.waited;
                m.waited = 0.0;
                t.latitude_deg += d * std::cos(deg2rad(t.yaw_deg)) / 111132.0;
                t.longitude_deg += d * std::sin(deg2rad(t.yaw_deg)) / (111320.0 * std::cos(deg2rad(t.latitude_deg)));
            });
        }
        // Until the autopilot has it / gives it back; returns the seconds it took, or -1.
        double until(flecs::entity e, AutopilotState state, double limit = 10.0)
        {
            for (int i = 1; i <= static_cast<int>(limit / kFrame); ++i)
            {
                world.progress(kFrame);
                if (ecs::autopilot_state(e) == state)
                {
                    return i * static_cast<double>(kFrame);
                }
            }
            return -1.0;
        }
    };

    Transform transform(flecs::entity e)
    {
        return *e.try_get<Transform>();
    }
    bool same(const Transform& a, const Transform& b)
    {
        return a.latitude_deg == b.latitude_deg && a.longitude_deg == b.longitude_deg && a.alt_m == b.alt_m && a.roll_deg == b.roll_deg && a.pitch_deg == b.pitch_deg && a.yaw_deg == b.yaw_deg;
    }
} // namespace

TEST_CASE("autopilot: an aircraft the game stops moving flies on from there, until it moves again")
{
    AutopilotGame g;
    flecs::entity jet = g.entity("jet", kNorth, 70.0).set<Motion>({ 180.0 });
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Off);
    CHECK(ecs::enable_autopilot(jet, presets::jet_trainer()));
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Standby);
    g.run(10.0);
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Standby);
    CHECK(!jet.has<ecs::FlightController>());

    jet.set<Motion>({ 0.0 });
    const Transform stop = transform(jet);
    const double waited = g.until(jet, AutopilotState::Engaged);
    CHECK_NEAR(waited, 2.0, 0.11);
    CHECK(metres(at(jet), { stop.latitude_deg, stop.longitude_deg, 0.0 }) < 15.0);
    CHECK_NEAR(transform(jet).alt_m, kNorth.altitude, 1.0);
    CHECK_NEAR(transform(jet).yaw_deg, 70.0, 0.5);
    CHECK_NEAR(pose(jet).airspeed, 180.0, 2.0);
    // No orders: waits there.
    g.run(120.0);
    CHECK(pose(jet).mode == FlightMode::Loiter);
    CHECK(metres(at(jet), { stop.latitude_deg, stop.longitude_deg, 0.0 }) < 8000.0);
    CHECK_NEAR(transform(jet).alt_m, kNorth.altitude, 60.0);

    // The game moves it again: every value the game wrote stays, at once and for good.
    jet.set<Motion>({ 150.0 });
    Transform expected = transform(jet);
    CHECK(g.until(jet, AutopilotState::Standby) <= 0.11);
    CHECK(!jet.has<ecs::FlightController>() && !jet.has<ecs::FlightPose>() && !jet.has<ecs::GeoPose>());
    jet.set<Motion>({ 0.0 });
    expected.latitude_deg = 40.0;
    expected.roll_deg = 12.0;
    jet.set<Transform>(expected);
    g.run(1.5);
    CHECK(same(transform(jet), expected));
    // And the autopilot takes it again once it stands still.
    CHECK(g.until(jet, AutopilotState::Engaged) > 0.0);
}

TEST_CASE("autopilot: orders wait for it and go on after the game let go again")
{
    AutopilotGame g;
    flecs::entity uav = g.entity("uav", kNorth, 90.0).set<Motion>({ 60.0 });
    CHECK(ecs::enable_autopilot(uav, presets::propeller_uav()));
    CHECK(ecs::order(uav, GoTo { { 40.35, 32.80, 4500.0 } }, Land { "Esenboga" }));
    g.run(20.0);
    CHECK(ecs::orders(uav).size() == 2); // the game is flying it
    uav.set<Motion>({ 0.0 });
    CHECK(g.until(uav, AutopilotState::Engaged) > 0.0);
    g.run(30.0);
    CHECK(pose(uav).mode == FlightMode::GoTo);

    // The game drags it away for a while: the order is still there and begins again.
    uav.set<Motion>({ 60.0 });
    g.run(5.0);
    CHECK(ecs::autopilot_state(uav) == AutopilotState::Standby);
    CHECK(ecs::orders(uav).size() == 2);
    uav.set<Motion>({ 0.0 });
    CHECK(g.run(1500.0, [&] { return ecs::orders(uav).size() == 1; }));
    CHECK(metres(at(uav), { 40.35, 32.80, 0.0 }) < 500.0);
    CHECK(g.until_out_of_orders(uav, 3000.0));
    CHECK(stands_on(uav, kEast));
    // Landed and out of orders: it stays where it is.
    const Transform parked = transform(uav);
    g.run(30.0);
    CHECK(metres(at(uav), { parked.latitude_deg, parked.longitude_deg, 0.0 }) < 0.1);
}

TEST_CASE("autopilot: parked aircraft are left alone until they get an order")
{
    AutopilotGame g;
    // With the height of the ground, with only the runway known (transform at the wheels and
    // at gear height), and out in the open where nothing is known.
    flecs::entity a = g.entity("a", kWest.threshold, 34.0);
    flecs::entity b = g.entity("b", { kEast.threshold.latitude, kEast.threshold.longitude, 953.0 }, 34.0);
    flecs::entity c = g.entity("c", { kEast.threshold.latitude + 0.004, kEast.threshold.longitude, 960.0 }, 34.0);
    flecs::entity d = g.entity("d", { 39.5, 32.0, 1100.0 }, 0.0);
    flecs::entity heli = g.entity("heli", kWest.threshold, 0.0);
    flecs::entity taxied = g.entity("taxi", { kEast.threshold.latitude, kEast.threshold.longitude, 955.0 }, 34.0).set<Motion>({ 8.0 });
    for (flecs::entity e : { b, c, d, taxied })
    {
        e.remove<ecs::TerrainHeight>();
    }
    std::vector<flecs::entity> all { a, b, c, d, heli, taxied };
    std::vector<Transform> before;
    for (flecs::entity e : all)
    {
        CHECK(ecs::enable_autopilot(e, e == heli ? VehicleParams(presets::attack_helicopter()) : VehicleParams(presets::jet_trainer())));
    }
    g.run(5.0);
    taxied.set<Motion>({ 0.0 });
    g.run(1.0);
    for (flecs::entity e : all)
    {
        before.push_back(transform(e));
    }
    g.run(20.0);
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        CHECK(ecs::autopilot_state(all[i]) == AutopilotState::Standby);
        CHECK(same(transform(all[i]), before[i]));
    }

    // An order starts it from the ground, at the speed and height it stands at.
    for (flecs::entity e : { a, b, d, heli })
    {
        CHECK(ecs::order(e, Takeoff {}));
        g.world.progress(kFrame);
        g.world.progress(kFrame);
        CHECK(ecs::autopilot_state(e) == AutopilotState::Engaged);
        CHECK(pose(e).on_ground);
        CHECK(pose(e).ground_speed < 1.0);
        CHECK(std::abs(transform(e).alt_m - before[e == a ? 0 : e == b ? 1
                                                       : e == d        ? 3
                                                                       : 4]
                                                .alt_m)
              < 4.0);
        CHECK(g.until_out_of_orders(e, 200.0));
        CHECK(!pose(e).on_ground);
    }
    CHECK(ecs::autopilot_state(c) == AutopilotState::Standby);
}

TEST_CASE("autopilot: a ground height the host never wrote does not make a parked aircraft fly")
{
    AutopilotGame g;
    g.world.lookup("fm::ecs::FlightModule::Ground").disable(); // TerrainHeight stays 0
    flecs::entity parked = g.entity("parked", kWest.threshold, 34.0);
    flecs::entity high = g.entity("high", { kWest.threshold.latitude, kWest.threshold.longitude, 1500.0 }, 34.0);
    for (flecs::entity e : { parked, high })
    {
        CHECK(ecs::enable_autopilot(e, presets::jet_trainer()));
    }
    g.run(10.0);
    CHECK(ecs::autopilot_state(parked) == AutopilotState::Standby);
    CHECK(ecs::autopilot_state(high) == AutopilotState::Engaged);
}

TEST_CASE("autopilot: taken over in the air with what is known of its speed")
{
    AutopilotGame g;
    // Never moved, high up: at its cruise speed.
    flecs::entity spawned = g.entity("spawned", kNorth, 10.0);
    // The game writes the transform five times a second only.
    flecs::entity seldom = g.entity("seldom", { 40.5, 32.0, 6000.0 }, 180.0).set<Motion>({ 200.0, 0.2 });
    // Slowed down to a stop: too slow to fly on with.
    flecs::entity slow = g.entity("slow", { 39.5, 33.5, 5000.0 }, 270.0).set<Motion>({ 15.0 });
    // Flew somewhere without a known ground.
    flecs::entity unknown = g.entity("unknown", { 39.0, 33.5, 5000.0 }, 270.0).set<Motion>({ 150.0 });
    unknown.remove<ecs::TerrainHeight>();
    // Into a head wind: its speed through the air is higher.
    flecs::entity wind = g.entity("wind", { 39.0, 32.0, 5000.0 }, 0.0).set<Motion>({ 150.0 }).set<ecs::Wind>({ { 0.0, -20.0, 0.0 } });
    flecs::entity heli = g.entity("heli", { 40.2, 33.2, 1500.0 }, 45.0).set<Motion>({ 40.0 });
    for (flecs::entity e : { spawned, seldom, slow, unknown, wind })
    {
        CHECK(ecs::enable_autopilot(e, presets::jet_trainer()));
    }
    CHECK(ecs::enable_autopilot(heli, presets::attack_helicopter()));
    CHECK_NEAR(g.until(spawned, AutopilotState::Engaged), 2.0, 0.11);
    CHECK(pose(spawned).airspeed > 100.0);
    CHECK(!pose(spawned).on_ground);
    g.run(5.0);
    for (flecs::entity e : { seldom, slow, unknown, wind, heli })
    {
        CHECK(ecs::autopilot_state(e) == AutopilotState::Standby);
        e.set<Motion>({ 0.0 });
    }
    CHECK(g.until(seldom, AutopilotState::Engaged) > 0.0);
    CHECK_NEAR(pose(seldom).airspeed, 200.0, 4.0);
    g.world.progress(kFrame);
    CHECK(pose(slow).airspeed > 100.0);
    CHECK_NEAR(pose(unknown).airspeed, 150.0, 3.0);
    CHECK_NEAR(pose(wind).ground_speed, 150.0, 3.0);
    CHECK_NEAR(pose(wind).airspeed, 170.0, 3.0);
    CHECK_NEAR(pose(heli).ground_speed, 40.0, 3.0);
    g.run(60.0);
    CHECK(pose(heli).mode == FlightMode::Hover);
    CHECK(pose(heli).ground_speed < 1.0);
}

TEST_CASE("autopilot: a ship that lies still stays, a moving one is taken over")
{
    AutopilotGame g;
    flecs::entity moored = g.entity("moored", { 41.5, 32.0, 0.0 }, 0.0);
    flecs::entity sailing = g.entity("sailing", { 41.6, 32.0, 0.0 }, 90.0).set<Motion>({ 8.0 });
    for (flecs::entity e : { moored, sailing })
    {
        e.remove<ecs::TerrainHeight>(); // the game's ground is no sea bed
        CHECK(ecs::enable_autopilot(e, presets::carrier_ship()));
    }
    g.run(5.0);
    sailing.set<Motion>({ 0.0 });
    CHECK(g.until(sailing, AutopilotState::Engaged) > 0.0);
    CHECK_NEAR(pose(sailing).ground_speed, 8.0, 0.5);
    g.run(5.0);
    CHECK(ecs::autopilot_state(moored) == AutopilotState::Standby);
    ecs::order(moored, GoTo { { 41.52, 32.0, 0.0 } });
    g.run(60.0);
    CHECK(ecs::autopilot_state(moored) == AutopilotState::Engaged);
    CHECK(pose(moored).ground_speed > 1.0);
}

TEST_CASE("autopilot: paused, no time counts and moves are edits")
{
    AutopilotGame g;
    flecs::entity jet = g.entity("jet", kNorth, 0.0);
    CHECK(ecs::enable_autopilot(jet, presets::jet_trainer(), 5.0));
    g.run(3.0);
    ecs::set_paused(g.world, true);
    g.run(10.0);
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Standby);
    ecs::set_paused(g.world, false);
    CHECK_NEAR(g.until(jet, AutopilotState::Engaged), 2.0, 0.11);

    g.run(1.0);
    ecs::pause(jet);
    Transform moved = transform(jet);
    moved.latitude_deg = 40.0;
    jet.set<Transform>(moved);
    g.run(1.0);
    ecs::resume(jet);
    g.run(1.0);
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Engaged);
    CHECK(metres(at(jet), { 40.0, moved.longitude_deg, 0.0 }) < 1000.0);
}

TEST_CASE("autopilot: switched off, and on aircraft that have a flight AI already")
{
    AutopilotGame g;
    // Off while engaged: the game has it back, standing still.
    flecs::entity jet = g.entity("jet", kNorth, 0.0);
    CHECK(ecs::enable_autopilot(jet, presets::jet_trainer(), 0.5));
    CHECK(g.until(jet, AutopilotState::Engaged) > 0.0);
    CHECK(ecs::enable_autopilot(jet, presets::jet_uav(), 1.0)); // new values, still engaged
    g.run(1.0);
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Engaged);
    ecs::disable_autopilot(jet);
    CHECK(ecs::autopilot_state(jet) == AutopilotState::Off);
    CHECK(!jet.has<ecs::FlightController>());
    const Transform left = transform(jet);
    g.run(5.0);
    CHECK(same(transform(jet), left));

    // One attached by the host keeps its flight AI until the game moves it.
    flecs::entity own = g.flying("own", presets::jet_trainer(), { 40.5, 33.0, 5000.0 }, 0.0, 150.0);
    CHECK(ecs::enable_autopilot(own, presets::jet_trainer()));
    g.run(5.0);
    CHECK(ecs::autopilot_state(own) == AutopilotState::Engaged);
    ecs::disable_autopilot(own);
    CHECK(own.has<ecs::FlightController>());
    CHECK(ecs::enable_autopilot(own, presets::jet_trainer()));
    g.run(1.0);
    // Placed by the host together with a new flight AI (a restart): that is no move of the game.
    own.set<Transform>({ 40.6, 33.1, 4000.0, 0.0, 0.0, 90.0, 0 });
    ecs::attach_geo(own, presets::jet_trainer(), { 40.6, 33.1, 4000.0 }, 90.0, 150.0, false);
    g.run(1.0);
    CHECK(ecs::autopilot_state(own) == AutopilotState::Engaged);
    Transform t = transform(own);
    t.latitude_deg += 0.1;
    own.set<Transform>(t);
    g.world.progress(kFrame);
    g.world.progress(kFrame);
    CHECK(ecs::autopilot_state(own) == AutopilotState::Standby);
    CHECK(same(transform(own), t));

    // Refusals.
    CHECK(!ecs::enable_autopilot(flecs::entity(), presets::jet_trainer()));
    CHECK(!ecs::enable_autopilot(jet, presets::jet_trainer(), 0.0));
    CHECK(ecs::autopilot_state(flecs::entity()) == AutopilotState::Off);
    ecs::disable_autopilot(jet); // off already
    flecs::world other;
    flecs::entity stranger = other.entity("stranger");
    CHECK(!ecs::enable_autopilot(stranger, presets::jet_trainer()));
    CHECK(ecs::autopilot_state(stranger) == AutopilotState::Off);

    // Gone with the module, and there again with it.
    ecs::unload(g.world);
    CHECK(ecs::autopilot_state(own) == AutopilotState::Off);
    g.world.lookup("GameMotion").destruct();
    CHECK(ecs::connect<Transform>(g.world, 40.0, 32.8));
    CHECK(ecs::autopilot_state(own) == AutopilotState::Off);
    CHECK(ecs::enable_autopilot(own, presets::jet_trainer(), 1.0));
    CHECK(ecs::order(own, GoTo { kNorth }));
    CHECK(g.until(own, AutopilotState::Engaged) > 0.0);
    g.run(5.0);
    CHECK(pose(own).mode == FlightMode::GoTo);
}

TEST_CASE("autopilot: wingmen stay with a leader the game takes back")
{
    AutopilotGame g;
    flecs::entity lead = g.entity("lead", kNorth, 0.0).set<Motion>({ 150.0 });
    CHECK(ecs::enable_autopilot(lead, presets::jet_trainer()));
    flecs::entity wing = g.flying("wing", presets::jet_trainer(), { 40.29, 32.55, 4000.0 }, 0.0, 150.0);
    CHECK(ecs::order(wing, ecs::Follow { lead }));
    const auto apart = [&] { return metres(at(lead), at(wing)); };
    g.run(60.0);
    CHECK(apart() < 600.0);
    lead.set<Motion>({ 0.0 });
    CHECK(g.until(lead, AutopilotState::Engaged) > 0.0);
    CHECK(ecs::order(lead, ecs::Hold { 0.0, 4000.0, 150.0 }));
    g.run(120.0);
    CHECK(apart() < 600.0);
    lead.set<Motion>({ 150.0 });
    g.run(60.0);
    CHECK(ecs::autopilot_state(lead) == AutopilotState::Standby);
    CHECK(pose(wing).mode == FlightMode::Formation);
    CHECK(apart() < 600.0);
}
