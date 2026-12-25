// Derived outputs (air data, accelerations, g, rates) and speeds given as CAS or Mach.
#include <algorithm>
#include <cmath>
#include <string_view>
#include <variant>

#include "fm/air_data.hpp"
#include "fm/flight_agent.hpp"
#include "fm/presets.hpp"
#include "harness.hpp"
#include "performance.hpp"
#include "sim.hpp"

using namespace fm;
using fmtest::simulate;

namespace
{
    InitialConditions airborne(const Vec3& p, double heading_deg, double speed)
    {
        InitialConditions ic;
        ic.position = p;
        ic.heading = deg2rad(heading_deg);
        ic.speed = speed;
        return ic;
    }
    double kts(double ms)
    {
        return ms / 0.514444;
    }
} // namespace

TEST_CASE("air data: calibrated, equivalent and true airspeed, Mach")
{
    const AtmosphereSample sl = isa(0.0);
    CHECK_NEAR(calibrated_airspeed(150.0, sl), 150.0, 1e-6); // sea level: CAS = TAS
    CHECK_NEAR(equivalent_airspeed(150.0, sl), 150.0, 1e-4);
    // FL350, Mach 0.78: 264 KCAS.
    const AtmosphereSample fl350 = isa(10668.0);
    CHECK_NEAR(kts(calibrated_airspeed(0.78 * fl350.speed_of_sound, fl350)), 264.4, 0.5);
    CHECK_NEAR(true_airspeed(0.78, SpeedRef::Mach, fl350), 0.78 * fl350.speed_of_sound, 1e-9);
    // Round trips, subsonic and supersonic calibrated airspeeds (above 661 kt).
    for (const double h : { 0.0, 3000.0, 9144.0, 15000.0 })
    {
        const AtmosphereSample atm = isa(h);
        for (const double cas : { knots(120.0), knots(300.0), knots(661.5), knots(800.0) })
        {
            const double tas = true_airspeed(cas, SpeedRef::Calibrated, atm);
            CHECK_NEAR(calibrated_airspeed(tas, atm), cas, 1e-6);
        }
    }
    // Continuous through Mach 1 of the calibrated airspeed.
    CHECK_NEAR(true_airspeed_from_calibrated(kSeaLevelSpeedOfSound - 1e-6, sl), true_airspeed_from_calibrated(kSeaLevelSpeedOfSound + 1e-6, sl), 1e-4);
}

TEST_CASE("outputs: g force, turn rate and acceleration in a level turn")
{
    const FixedWingParams p = presets::light_propeller();
    FlightAgent a(p, airborne({ 0, 0, 1500 }, 0.0, p.cruise_speed));
    a.set_speed(p.cruise_speed); // keep the starting speed (not the cruise schedule)
    simulate(a, 10.0);
    // Straight and level: 1 g into the seat, tilted by the pitch attitude; no acceleration.
    const double pitch = a.state().attitude.pitch;
    CHECK((a.state().g_force - Vec3 { std::sin(pitch), 0.0, std::cos(pitch) }).length() < 0.005);
    CHECK(a.state().acceleration.length() < 0.05);
    CHECK_NEAR(a.state().dynamic_pressure, 0.5 * isa(a.state().position.z).density * a.state().airspeed * a.state().airspeed, 1e-6);
    CHECK_NEAR(a.state().position.z, 1500.0, 0.01);
    CHECK(a.state().calibrated_airspeed < a.state().airspeed);

    a.hold(deg2rad(180.0), 1500.0, p.cruise_speed);
    double checked = 0;
    simulate(a, 30.0, {}, {}, [&](const FlightState& s, double) {
        if (std::abs(std::abs(s.attitude.roll) - p.bank_max) > deg2rad(0.5))
        {
            return;
        }
        if (std::abs(s.roll_rate) > 0.01)
        {
            return;
        }
        const double bank = std::abs(s.attitude.roll);
        CHECK_NEAR(s.g_force.z, 1.0 / std::cos(bank), 0.03); // 1 / cos(bank)
        CHECK(std::abs(s.g_force.y) < 0.03);                 // coordinated
        CHECK_NEAR(s.turn_rate, kGravity * std::tan(bank) / s.airspeed, 0.005);
        CHECK_NEAR(s.acceleration.length(), s.ground_speed * s.turn_rate, 0.15);
        ++checked;
    });
    CHECK(checked > 60);
}

TEST_CASE("outputs: the takeoff run pushes back into the seat")
{
    const FixedWingParams p = presets::airliner_jet();
    InitialConditions ic;
    ic.on_ground = true;
    FlightAgent a(p, ic);
    CHECK(a.takeoff({}));
    double max_forward = 0.0;
    simulate(a, 20.0, [](double, double) { return 0.0; }, {}, [&](const FlightState& s, double) { max_forward = std::max(max_forward, s.g_force.x); });
    CHECK(max_forward > 0.15);
    CHECK(max_forward < 0.4);
}

TEST_CASE("outputs: hovering and sailing feel 1 g; a teleport does not show as a rate")
{
    FlightAgent heli(presets::attack_helicopter(), airborne({ 0, 0, 100 }, 0.0, 0.0));
    FlightAgent ship(presets::carrier_ship(), airborne({ 0, 0, 0 }, 0.0, 8.0));
    simulate(heli, 20.0);
    simulate(ship, 20.0);
    CHECK((heli.state().g_force - Vec3 { 0.0, 0.0, 1.0 }).length() < 0.01);
    CHECK((ship.state().g_force - Vec3 { 0.0, 0.0, 1.0 }).length() < 0.01);

    const FixedWingParams p = presets::light_propeller();
    FlightAgent a(p, airborne({ 0, 0, 1500 }, 0.0, p.cruise_speed));
    simulate(a, 5.0);
    CHECK(a.relocate({ 3000.0, 0.0, 1500.0 }, deg2rad(90.0)));
    a.step(1.0 / 60.0, {});
    CHECK(std::abs(a.state().turn_rate) < 0.1);
    CHECK(a.state().acceleration.length() < 1.0);
}

TEST_CASE("outputs: the gear travels up after lift-off and is down before touchdown")
{
    const FixedWingParams p = presets::single_engine_fighter();
    InitialConditions ic;
    ic.on_ground = true;
    FlightAgent a(p, ic);
    CHECK(a.state().gear_down);
    CHECK(a.state().gear_position == 1.0);
    Route r;
    Waypoint w;
    w.position = { 0.0, 20000.0, 1000.0 };
    r.waypoints.push_back(w);
    r.on_end = EndBehavior::Land;
    r.runway = Runway { { 0.0, 0.0, 0.0 }, 0.0 };
    a.follow_route(r);

    double up_selected = -1.0, up = -1.0, down_selected = -1.0, down = -1.0;
    double height_at_selection = 0.0, touchdown_gear = -1.0, last = 1.0;
    bool airborne_once = false, monotonic = true;
    simulate(a, 1500.0, [](double, double) { return 0.0; }, {}, [&](const FlightState& s, double t) {
                 airborne_once = airborne_once || !s.on_ground;
                 if (up_selected < 0.0 && !s.gear_down) {
                     up_selected = t;
                     height_at_selection = s.position.z - p.gear_height;
                 }
                 if (up < 0.0 && s.gear_position == 0.0){ up = t;
}
                 if (up > 0.0 && down_selected < 0.0 && s.gear_down){ down_selected = t;
}
                 if (down_selected > 0.0 && down < 0.0 && s.gear_position == 1.0){ down = t;
}
                 // Only one way at a time, never past the stops.
                 if (s.gear_position < 0.0 || s.gear_position > 1.0){ monotonic = false;
}
                 if (up < 0.0 && s.gear_position > last){ monotonic = false;
}
                 if (down_selected > 0.0 && s.gear_position < last){ monotonic = false;
}
                 last = s.gear_position;
                 if (airborne_once && touchdown_gear < 0.0 && s.on_ground){ touchdown_gear = s.gear_position;
} });
    CHECK(height_at_selection > p.gear_up_height);
    CHECK_NEAR(up - up_selected, p.gear_transit_time, 0.1);
    CHECK_NEAR(down - down_selected, p.gear_transit_time, 0.1);
    CHECK(monotonic);
    CHECK(touchdown_gear == 1.0);
    CHECK(a.state().phase == FlightPhase::Landed);

    // Fixed gear is always down; ships have none.
    InitialConditions cruise = airborne({ 0, 0, 1000 }, 0.0, 50.0);
    CHECK(FlightAgent(presets::light_propeller(), cruise).state().gear_position == 1.0);
    CHECK(FlightAgent(presets::attack_helicopter(), cruise).state().gear_position == 1.0);
    InitialConditions sea;
    CHECK(FlightAgent(presets::carrier_ship(), sea).state().gear_position == 0.0);
}

TEST_CASE("outputs: sideslip and angle of attack in a crosswind")
{
    const Vec3 crosswind { 10.0, 0.0, 0.0 }; // from the west
    // A fixed-wing aircraft crabs into the wind: no sideslip, its own angle of attack.
    const FixedWingParams p = presets::light_propeller();
    FlightAgent plane(p, airborne({ 0, 0, 1500 }, 0.0, p.cruise_speed));
    simulate(plane, 60.0, {}, crosswind);
    CHECK(std::abs(plane.state().sideslip_angle) < deg2rad(0.1));
    CHECK(plane.state().angle_of_attack > 0.0);
    // A helicopter pointing along its track slips: the relative wind comes from the left.
    FlightAgent heli(presets::attack_helicopter(), airborne({ 0, 0, 500 }, 0.0, 40.0));
    heli.hold(0.0, 500.0, 40.0);
    simulate(heli, 60.0, {}, crosswind);
    CHECK_NEAR(heli.state().sideslip_angle, -std::atan2(10.0, 40.0), deg2rad(2.0));
    // Nose down in fast flight: the fuselage meets the air at a negative angle of attack.
    heli.hold(0.0, 500.0, 70.0);
    simulate(heli, 60.0);
    CHECK(heli.state().angle_of_attack < -deg2rad(2.0));
    CHECK_NEAR(heli.state().angle_of_attack, heli.state().attitude.pitch, deg2rad(1.0));
}

TEST_CASE("speeds: CAS and Mach targets are held through altitude changes")
{
    const FixedWingParams p = presets::airliner_jet();
    FlightAgent a(p, airborne({ 0, 0, 3000 }, 0.0, 150.0));
    // Climb at 280 KCAS: the true airspeed grows with the altitude.
    a.hold(0.0, 9000.0, knots(280.0), AltitudeRef::Absolute, SpeedRef::Calibrated);
    double low_tas = 0.0;
    double max_cas_error = 0.0;
    simulate(a, 900.0, {}, {}, [&](const FlightState& s, double t) {
        if (t > 120.0 && s.position.z < 8900.0)
        {
            max_cas_error = std::max(max_cas_error, std::abs(s.calibrated_airspeed - knots(280.0)));
        }
        if (low_tas == 0.0 && t > 120.0)
        {
            low_tas = s.airspeed;
        }
    });
    CHECK_NEAR(a.state().position.z, 9000.0, 5.0);
    CHECK(max_cas_error < knots(3.0));
    CHECK(a.state().airspeed > low_tas + 20.0);

    // Mach 0.78 cruise, then a climb at the same Mach.
    a.set_speed(0.78, SpeedRef::Mach);
    simulate(a, 120.0);
    CHECK_NEAR(a.state().mach, 0.78, 0.005);
    a.hold(0.0, 11000.0, 0.78, AltitudeRef::Absolute, SpeedRef::Mach);
    simulate(a, 600.0);
    CHECK_NEAR(a.state().position.z, 11000.0, 5.0);
    CHECK_NEAR(a.state().mach, 0.78, 0.005);
    // Other commands keep the speed reference.
    a.cruise();
    simulate(a, 30.0);
    CHECK_NEAR(a.state().mach, 0.78, 0.005);

    // A route waypoint speed in KCAS.
    Route r;
    Waypoint w;
    w.position = { 0.0, 80000.0, 4000.0 };
    w.speed = knots(250.0);
    w.speed_ref = SpeedRef::Calibrated;
    r.waypoints.push_back(w);
    a.follow_route(r);
    simulate(a, 400.0);
    CHECK_NEAR(a.state().calibrated_airspeed, knots(250.0), knots(3.0));

    // Rotorcraft: converted once at the current altitude.
    FlightAgent heli(presets::attack_helicopter(), airborne({ 0, 0, 3000 }, 0.0, 30.0));
    heli.hold(0.0, 3000.0, knots(100.0), AltitudeRef::Absolute, SpeedRef::Calibrated);
    simulate(heli, 120.0);
    CHECK_NEAR(heli.state().calibrated_airspeed, knots(100.0), knots(3.0));
}

TEST_CASE("speeds: targets in knots, true or calibrated")
{
    const FixedWingParams p = presets::single_engine_fighter();
    FlightAgent a(p, airborne({ 0, 0, 3000 }, 0.0, 180.0));
    a.set_speed(300.0, SpeedRef::CalibratedKnots);
    simulate(a, 90.0);
    CHECK_NEAR(to_knots(a.state().calibrated_airspeed), 300.0, 2.0);
    GoToOptions opt;
    opt.speed = 420.0;
    opt.speed_ref = SpeedRef::TrueKnots;
    a.go_to({ 0, 80000, 3000 }, opt);
    simulate(a, 90.0);
    CHECK_NEAR(to_knots(a.state().airspeed), 420.0, 2.0);
    CHECK_NEAR(true_airspeed(250.0, SpeedRef::CalibratedKnots, isa(0.0)), knots(250.0), 1e-6);
    // Other vehicles convert once at the current altitude.
    InitialConditions heli;
    heli.position = { 0, 0, 500 };
    FlightAgent h(presets::attack_helicopter(), heli);
    h.hold(0.0, 500.0, 100.0, AltitudeRef::Absolute, SpeedRef::CalibratedKnots);
    simulate(h, 60.0);
    CHECK_NEAR(to_knots(h.state().calibrated_airspeed), 100.0, 3.0);
}

TEST_CASE("speeds: without a command the cruise speed is held as CAS down low")
{
    const FixedWingParams p = presets::single_engine_fighter();
    const double cruise_cas = calibrated_airspeed(p.cruise_speed, isa(p.cruise_altitude));
    // Spawned fast down low: settles at the cruise CAS (not the cruise true airspeed).
    FlightAgent low(p, airborne({ 0, 0, 1000 }, 0.0, p.cruise_speed));
    simulate(low, 120.0);
    CHECK_NEAR(low.state().calibrated_airspeed, cruise_cas, 2.0);
    CHECK(low.state().airspeed < 0.8 * p.cruise_speed);
    // At the cruise altitude: the cruise true airspeed (Mach 0.8).
    FlightAgent high(p, airborne({ 0, 0, p.cruise_altitude }, 0.0, 200.0));
    simulate(high, 120.0);
    CHECK_NEAR(high.state().airspeed, p.cruise_speed, 2.0);
    // Presets without a cruise altitude keep the true airspeed.
    const FixedWingParams uav = presets::propeller_uav();
    FlightAgent u(uav, airborne({ 0, 0, 1000 }, 0.0, 40.0));
    simulate(u, 120.0);
    CHECK_NEAR(u.state().airspeed, uav.cruise_speed, 1.0);
}

TEST_CASE("speeds: orbits without a command at the endurance speed, gently banked")
{
    for (const FixedWingParams& p : { presets::single_engine_fighter(), presets::airliner_jet(), presets::turboprop_trainer(), presets::propeller_uav() })
    {
        FlightAgent a(p, airborne({ 0, 0, 2000 }, 0.0, p.cruise_speed));
        a.hover(); // orbit here
        double max_bank = 0.0;
        simulate(a, 600.0, {}, {}, [&](const FlightState& s, double t) {
            if (t > 300.0)
            {
                max_bank = std::max(max_bank, std::abs(s.attitude.roll));
            }
        });
        // Best endurance speed of the model: around the minimum drag speed (jets) or a bit
        // slower (propellers), at least 1.4 stall speeds.
        const double cas = a.state().calibrated_airspeed;
        const double vs = a.fixed_wing()->stall_speed(isa(0.0).density, false);
        CHECK(cas > 1.35 * vs);
        // Well below the cruise true airspeed (MALE UAVs cruise close to 1.4 stall speeds).
        CHECK(cas < std::max(0.85 * calibrated_airspeed(p.cruise_speed, isa(2000.0)), 1.45 * vs));
        CHECK(max_bank < std::min(p.bank_max, deg2rad(30.0)) + deg2rad(2.0));
    }
    // A commanded speed is kept in the orbit.
    const FixedWingParams p = presets::single_engine_fighter();
    FlightAgent a(p, airborne({ 0, 0, 2000 }, 0.0, 200.0));
    a.set_speed(400.0, SpeedRef::CalibratedKnots);
    a.hover();
    simulate(a, 120.0);
    CHECK_NEAR(to_knots(a.state().calibrated_airspeed), 400.0, 3.0);
}

TEST_CASE("fuel: burns with the thrust, lightens the aircraft, stops the engine when empty")
{
    const FixedWingParams p = presets::single_engine_fighter();
    FlightAgent a(p, airborne({ 0, 0, 9144 }, 0.0, 240.0));
    CHECK_NEAR(a.state().fuel, p.fuel_capacity, 1e-9);
    CHECK_NEAR(a.state().mass, p.mass, 1e-9);
    simulate(a, 60.0);
    const FlightState cruise = a.state();
    CHECK(cruise.fuel < p.fuel_capacity);
    CHECK_NEAR(cruise.mass, p.mass - (p.fuel_capacity - cruise.fuel), 1e-6);
    CHECK(cruise.throttle < p.engine.dry_thrust_fraction); // cruise on dry thrust
    // Accelerating on afterburner burns several times more.
    a.hold(0.0, 9144.0, 600.0);
    double max_flow = 0.0;
    double max_throttle = 0.0;
    simulate(a, 20.0, {}, {}, [&](const FlightState& s, double) {
        max_flow = std::max(max_flow, s.fuel_flow);
        max_throttle = std::max(max_throttle, s.throttle);
    });
    CHECK(max_throttle > p.engine.dry_thrust_fraction + 0.1);
    CHECK(max_flow > 3.0 * cruise.fuel_flow);

    // Empty tanks: no thrust, the aircraft glides down; refuelled it climbs back.
    a.hold(0.0, 9144.0, 240.0);
    a.set_fuel(1.0);
    simulate(a, 120.0);
    CHECK(a.state().fuel == 0.0);
    CHECK(a.state().fuel_flow == 0.0);
    CHECK(a.state().position.z < 9000.0);
    a.set_fuel(2000.0);
    CHECK_NEAR(a.state().mass, p.mass - (p.fuel_capacity - 2000.0), 1e-6);
    simulate(a, 240.0);
    CHECK_NEAR(a.state().position.z, 9144.0, 20.0);
    // Snapshots carry the fuel.
    CHECK_NEAR(a.snapshot().fuel, a.state().fuel, 1e-9);
}

TEST_CASE("fuel: parked aircraft do not burn; presets without fuel data are unchanged")
{
    InitialConditions ic;
    ic.on_ground = true;
    ic.fuel = 50.0;
    FlightAgent parked(presets::light_propeller(), ic);
    simulate(parked, 600.0, [](double, double) { return 0.0; });
    CHECK_NEAR(parked.state().fuel, 50.0, 1e-9);
    FixedWingParams p = presets::light_propeller();
    p.fuel_capacity = 0.0;
    FlightAgent no_fuel(p, airborne({ 0, 0, 1000 }, 0.0, p.cruise_speed));
    simulate(no_fuel, 60.0);
    CHECK(std::isnan(no_fuel.state().fuel));
    CHECK(no_fuel.state().fuel_flow == 0.0);
    CHECK_NEAR(no_fuel.state().mass, p.mass, 1e-9);
}

TEST_CASE("fuel: preset endurance against published figures")
{
    using fmperf::endurance;
    CHECK(std::abs(endurance(presets::propeller_uav(), feet(20000.0)).hours - 30.0) < 3.0);
    FixedWingParams light = presets::twin_propeller_uav();
    light.mass = 2700.0; // 150 kg payload
    const double aksungur = endurance(light, feet(20000.0)).hours;
    CHECK(aksungur > 40.0 && aksungur < 49.0);
    CHECK(std::abs(endurance(presets::turboprop_trainer(), feet(15000.0), knots(188.0)).hours - 4.25) < 0.3);
    CHECK(std::abs(endurance(presets::jet_uav(), feet(30000.0), 182.0).hours - 5.0) < 0.5);
}

// --- Engine and rotor speed --------------------------------------------------------------------

namespace
{
    FlightAgent parked(const VehicleParams& p)
    {
        InitialConditions ic;
        ic.on_ground = true;
        return { p, ic };
    }
    const fmtest::TerrainFn kFlat = [](double, double) { return 0.0; };

    // Flies for `seconds`; the largest change of engine_rpm in one step.
    double largest_step(FlightAgent& a, double seconds)
    {
        double last = a.state().engine_rpm;
        double largest = 0.0;
        simulate(a, seconds, kFlat, {}, [&](const FlightState& s, double) {
            largest = std::max(largest, std::abs(s.engine_rpm - last));
            last = s.engine_rpm;
            CHECK(s.engine_rpm >= 0.0 && s.engine_rpm <= 100.0 + 1e-9);
        });
        return largest;
    }
} // namespace

TEST_CASE("rpm: a jet from the start of the engine to its stop")
{
    const FixedWingParams p = presets::single_engine_fighter();
    FlightAgent a = parked(p);
    CHECK(a.state().engine_rpm == 0.0);
    simulate(a, 5.0, kFlat);
    CHECK(a.state().engine_rpm == 0.0);
    CHECK(a.takeoff());
    CHECK(largest_step(a, 8.0) < 2.0); // no jumps
    CHECK(a.state().throttle > p.engine.dry_thrust_fraction);
    CHECK_NEAR(a.state().engine_rpm, 100.0, 1e-9); // the afterburner does not turn it faster
    CHECK(largest_step(a, 30.0) < 2.0);
    CHECK(a.state().rotor_rpm == 0.0);

    // In flight the thrust decides: more for a faster flight, idle in a descent.
    FlightAgent b(p, airborne({ 0, 0, 5000 }, 0.0, 200.0));
    CHECK(b.state().engine_rpm > 40.0);
    simulate(b, 30.0);
    const double slow = b.state().engine_rpm;
    b.hold(0.0, 5000.0, 280.0);
    simulate(b, 90.0);
    const double fast = b.state().engine_rpm;
    CHECK(fast > slow + 5.0 && fast < 100.0);
    b.hold(0.0, 1000.0, 200.0);
    simulate(b, 20.0);
    CHECK(b.state().engine_rpm > 20.0 && b.state().engine_rpm < 40.0);

    // Out of fuel it coasts down, refuelled it starts again.
    b.set_fuel(0.0);
    CHECK(largest_step(b, 20.0) < 1.0);
    CHECK(b.state().engine_rpm == 0.0);
    b.set_fuel(1000.0);
    simulate(b, 10.0);
    CHECK(b.state().engine_rpm > 20.0);
}

TEST_CASE("rpm: propellers with a governor and with a fixed pitch")
{
    const FixedWingParams p = presets::medium_airlifter();
    FlightAgent a(p, airborne({ 0, 0, 1000 }, 0.0, p.cruise_speed));
    CHECK_NEAR(a.state().rotor_rpm, p.engine.propeller_rpm, 1e-9);
    a.hold(0.0, 2000.0, 100.0);
    simulate(a, 30.0, {}, {}, [&](const FlightState& s, double) { CHECK_NEAR(s.rotor_rpm, p.engine.propeller_rpm, 1e-9); });

    // On the ground at idle it turns slower.
    FlightAgent lands(p, airborne({ 0, -8000, 500 }, 0.0, 80.0));
    CHECK(lands.land(Runway { { 0.0, 0.0, 0.0 }, 0.0 }));
    double rollout = 100.0;
    simulate(lands, 400.0, kFlat, {}, [&](const FlightState& s, double) { rollout = s.phase == FlightPhase::Rollout ? std::min(rollout, s.engine_rpm) : rollout; });
    CHECK(rollout > 50.0 && rollout < 70.0);
    CHECK(lands.state().phase == FlightPhase::Landed);
    CHECK(lands.state().rotor_rpm == 0.0);

    // Fixed pitch: with the power and the airspeed.
    const FixedWingParams light = presets::light_propeller();
    FlightAgent b(light, airborne({ 0, 0, 1000 }, 0.0, light.cruise_speed));
    simulate(b, 30.0);
    const double cruise = b.state().rotor_rpm;
    CHECK(cruise > 1800.0 && cruise < 2700.0);
    b.hold(0.0, 200.0, light.cruise_speed);
    simulate(b, 15.0);
    CHECK(b.state().rotor_rpm < cruise - 200.0);
}

TEST_CASE("rpm: helicopters turn at one speed, multirotors with the thrust")
{
    const RotorcraftParams p = presets::attack_helicopter();
    FlightAgent a = parked(p);
    CHECK(a.state().rotor_rpm == 0.0);
    CHECK(a.takeoff());
    // It stands until the rotor is at its speed.
    double lift_off = 0.0;
    simulate(a, 10.0, kFlat, {}, [&](const FlightState& s, double t) {
        CHECK(s.rotor_rpm >= p.rotor_rpm - 1e-9 || (s.on_ground && s.phase == FlightPhase::Parked && s.ground_speed == 0.0));
        lift_off = s.on_ground ? t : lift_off;
    });
    CHECK_NEAR(lift_off, p.rotor_start_time, 0.5);
    CHECK(!a.state().on_ground);
    CHECK_NEAR(a.state().rotor_rpm, p.rotor_rpm, 1e-9);
    CHECK_NEAR(a.state().engine_rpm, 100.0, 1e-9);
    a.go_to({ 0, 2000, 100 });
    simulate(a, 20.0, kFlat, {}, [&](const FlightState& s, double) { CHECK_NEAR(s.rotor_rpm, p.rotor_rpm, 1e-9); });

    const RotorcraftParams small = presets::multirotor();
    FlightAgent b(small, airborne({ 0, 0, 50 }, 0.0, 0.0));
    simulate(b, 5.0, kFlat);
    CHECK_NEAR(b.state().rotor_rpm, small.rotor_rpm / std::sqrt(small.thrust_to_weight), 1.0); // thrust ~ rpm^2
    double most = 0.0;
    b.hold(0.0, 80.0, 1.0);
    simulate(b, 2.0, kFlat, {}, [&](const FlightState& s, double) { most = std::max(most, s.rotor_rpm); });
    CHECK(most > 1.05 * small.rotor_rpm / std::sqrt(small.thrust_to_weight));

    // Landed, they come to a stop.
    for (FlightAgent* v : { &a, &b })
    {
        v->land();
        simulate(*v, 200.0, kFlat);
        CHECK(v->state().on_ground);
        CHECK(v->state().rotor_rpm == 0.0);
        CHECK(v->state().engine_rpm == 0.0);
    }
}

TEST_CASE("rpm: a helicopter that waits for its rotor can be told otherwise")
{
    // At once, when the time is 0.
    RotorcraftParams p = presets::attack_helicopter();
    p.rotor_start_time = 0.0;
    FlightAgent a = parked(p);
    CHECK(a.takeoff());
    CHECK(a.state().on_ground);
    simulate(a, 1.0, kFlat);
    CHECK(!a.state().on_ground);

    // Sent somewhere while the rotor starts: it goes there, without starting again.
    FlightAgent b = parked(presets::attack_helicopter());
    CHECK(b.takeoff());
    simulate(b, 4.0, kFlat);
    b.go_to({ 0, 1500, 100 });
    CHECK(b.mode() == FlightMode::Takeoff);
    simulate(b, 2.0, kFlat);
    CHECK(!b.state().on_ground);
    simulate(b, 60.0, kFlat);
    CHECK(b.state().position.y > 1000.0);

    // Just landed, the rotor still turns: less to wait.
    b.land();
    for (int i = 0; i < 300 && !b.state().on_ground; ++i)
    {
        simulate(b, 1.0, kFlat);
    }
    CHECK(b.state().on_ground);
    simulate(b, 3.0, kFlat);
    CHECK(b.state().engine_rpm > 80.0 && b.state().engine_rpm < 95.0);
    CHECK(b.takeoff());
    simulate(b, 2.0, kFlat);
    CHECK(!b.state().on_ground);

    // Placed in the air meanwhile: it flies.
    FlightAgent c = parked(presets::transport_helicopter());
    CHECK(c.takeoff());
    simulate(c, 1.0, kFlat);
    CHECK(c.relocate({ 0, 0, 500 }, 0.0));
    simulate(c, 5.0, kFlat);
    CHECK(!c.state().on_ground);
    CHECK(c.state().position.z > 480.0);
}

TEST_CASE("rpm: every preset, and vehicles that the host moves")
{
    for (const std::string_view name : presets::names())
    {
        const VehicleParams p = *presets::find(name);
        const bool ship = std::holds_alternative<ShipParams>(p);
        const auto* wing = std::get_if<FixedWingParams>(&p);
        const bool turns = !ship && (!wing || wing->engine.type == EngineType::Propeller);
        FlightAgent a(p, airborne({ 0, 0, 1500 }, 0.0, 60.0));
        simulate(a, 5.0);
        CHECK((a.state().rotor_rpm > 50.0) == turns);
        CHECK((a.state().engine_rpm > 10.0) == !ship);
        if (!ship)
        {
            // From its parking position into the air: at once.
            FlightAgent b = parked(p);
            simulate(b, 1.0, kFlat);
            CHECK(b.state().engine_rpm == 0.0);
            CHECK(b.relocate({ 0, 0, 1500 }, 0.0));
            simulate(b, 0.1, kFlat);
            CHECK(!b.state().on_ground);
            CHECK(b.state().engine_rpm > 10.0);
        }
    }
}
