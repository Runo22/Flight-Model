// The real runways of add_turkish_runways() and finding runways by the name of their airport.
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "fm/ecs/orders.hpp"
#include "fm/presets.hpp"
#include "game.hpp"
#include "harness.hpp"

using namespace fm;
using namespace game;
using ecs::Land;
using ecs::NamedRunway;
using ecs::Takeoff;

namespace
{
    // The real runways only, on ground as high as `ground` of each entity says.
    struct RealGame
    {
        flecs::world world;
        RealGame()
        {
            CHECK(ecs::connect<Transform>(world, 40.0, 32.8)); // Ankara: Izmir is 500 km away
            CHECK(ecs::add_turkish_runways(world) == 44);
        }
        NamedRunway runway(const char* name) const
        {
            const std::optional<NamedRunway> r = ecs::find_runway(world, name);
            CHECK(r.has_value());
            return r.value_or(NamedRunway {});
        }
        bool run(double seconds, const std::function<bool()>& done)
        {
            for (int i = 0; i < static_cast<int>(seconds / kFrame); ++i)
            {
                world.progress(kFrame);
                if (done())
                {
                    return true;
                }
            }
            return false;
        }
    };

    // Where `p` is seen from the start of the runway: x = right of the centerline, y = along it.
    Vec2 on_runway(const NamedRunway& r, const GeoPoint& p)
    {
        const Vec2 d = GeoProjection(r.threshold.latitude, r.threshold.longitude).to_local(p).xy();
        const Vec2 dir = heading_vector(deg2rad(r.heading));
        return { dot(d, right_of(dir)), dot(d, dir) };
    }

    const char* const kNames[] = {
        "Ankara Esenboga 03C", "Ankara Esenboga 21C", "Ankara Esenboga 03L", "Ankara Esenboga 21R", "Ankara Esenboga 03R", "Ankara Esenboga 21L", "Ankara Akinci 03", "Ankara Akinci 21", "Ankara Etimesgut 11L", "Ankara Etimesgut 29R", "Ankara Guvercinlik 06", "Ankara Guvercinlik 24", "Istanbul 35R", "Istanbul 17L", "Istanbul 35L", "Istanbul 17R", "Istanbul 34R", "Istanbul 16L", "Istanbul 34L", "Istanbul 16R", "Istanbul 36", "Istanbul 18", "Istanbul 09", "Istanbul 27", "Istanbul Sabiha Gokcen 06R", "Istanbul Sabiha Gokcen 24L", "Istanbul Sabiha Gokcen 06L", "Istanbul Sabiha Gokcen 24R", "Istanbul Ataturk 05", "Istanbul Ataturk 23", "Izmir Adnan Menderes 34R", "Izmir Adnan Menderes 16L", "Izmir Adnan Menderes 34L", "Izmir Adnan Menderes 16R", "Izmir Cigli 35", "Izmir Cigli 17", "Adana Cukurova 03R", "Adana Cukurova 21L", "Adana Cukurova 03L", "Adana Cukurova 21R", "Adana Sakirpasa 05", "Adana Sakirpasa 23", "Adana Incirlik 05", "Adana Incirlik 23"
    };
} // namespace

TEST_CASE("runways: the data fits the runway numbers and published lengths")
{
    RealGame g;
    CHECK(std::size(kNames) == 44);
    for (const char* name : kNames)
    {
        const NamedRunway r = g.runway(name);
        CHECK(r.name == name);
        // The number is the magnetic heading in tens of degrees: 5 - 6 deg less than the true one
        // here, and one more or less for parallel runways (Istanbul: 34, 35 and 36).
        const double number = 10.0 * std::stoi(r.name.substr(r.name.find_first_of("0123456789")));
        CHECK(std::abs(std::remainder(r.heading - 5.5 - number, 360.0)) < 16.0);
    }
    CHECK_NEAR(g.runway("Ankara Esenboga 03C").length, 3750.0, 40.0);
    CHECK_NEAR(g.runway("Ankara Akinci 21").length, 3350.0, 40.0);
    CHECK_NEAR(g.runway("Istanbul 17L").length, 4100.0, 40.0);
    CHECK_NEAR(g.runway("Istanbul Sabiha Gokcen 24L").length, 3540.0, 40.0);
    CHECK_NEAR(g.runway("Izmir Adnan Menderes 16R").length, 3240.0, 40.0);
    CHECK_NEAR(g.runway("Adana Cukurova 03R").length, 3500.0, 40.0);
    CHECK_NEAR(g.runway("Adana Incirlik 23").length, 3048.0, 40.0);
}

TEST_CASE("runways: found by the name of the airport or the city")
{
    RealGame g;
    CHECK(g.runway("Esenbo\xC4\x9F"
                   "a")
              .name
          == "Ankara Esenboga 03C");
    CHECK(g.runway("esenboga 21l").name == "Ankara Esenboga 21L");
    CHECK(g.runway("\xC4\xB0zmir").name == "Izmir Adnan Menderes 34R");
    CHECK(g.runway("Adnan Menderes").name == "Izmir Adnan Menderes 34R");
    CHECK(g.runway("ISTANBUL").name == "Istanbul 35R");
    CHECK(g.runway("Sabiha G\xC3\xB6k\xC3\xA7"
                   "en")
              .name
          == "Istanbul Sabiha Gokcen 06R");
    CHECK(g.runway("Adana").name == "Adana Cukurova 03R");
    CHECK(g.runway("\xC4\xB0ncirlik").name == "Adana Incirlik 05");
    // Neither parts of words nor a number alone.
    for (const char* unknown : { "", "Menderes 34", "Esen", "05", "35R", "Konya", "Istanbul 35", "-" })
    {
        CHECK(!ecs::find_runway(g.world, unknown));
    }
    // One of exactly that name comes first; registered again, nothing doubles.
    CHECK(ecs::add_runway(g.world, "Esenboga", kEast.threshold, 34.0));
    CHECK(g.runway("Esenboga").name == "Esenboga");
    CHECK(ecs::add_turkish_runways(g.world) == 44);
    CHECK(g.runway("Izmir").name == "Izmir Adnan Menderes 34R");

    flecs::world empty;
    CHECK(ecs::add_turkish_runways(empty) == 0);
}

TEST_CASE("runways: aircraft land on every one of them")
{
    RealGame g;
    ecs::set_collision_avoidance(g.world, false); // all at once, on crossing and parallel approaches
    std::vector<flecs::entity> all;
    for (const char* name : kNames)
    {
        const NamedRunway r = g.runway(name);
        // 15 km out, 6 km beside the centerline.
        const Vec2 dir = heading_vector(deg2rad(r.heading));
        const Vec2 at = dir * -15000.0 + right_of(dir) * 6000.0;
        GeoPoint start = GeoProjection(r.threshold.latitude, r.threshold.longitude).to_geo({ at.x, at.y, 0.0 });
        start.altitude = r.threshold.altitude + 900.0;
        flecs::entity e = g.world.entity(name).set<Transform>({ start.latitude, start.longitude, start.altitude, 0.0, 0.0, r.heading, 0 });
        e.set<ecs::TerrainHeight>({ r.threshold.altitude });
        ecs::attach_geo(e, presets::turboprop_trainer(), start, r.heading, 90.0, false);
        CHECK(ecs::order(e, Land { name }));
        all.push_back(e);
    }
    CHECK(g.run(1500.0, [&] { return std::all_of(all.begin(), all.end(), [](flecs::entity e) { return ecs::orders(e).empty(); }); }));
    for (std::size_t i = 0; i < all.size(); ++i)
    {
        const NamedRunway r = g.runway(kNames[i]);
        const Vec2 stop = on_runway(r, at(all[i]));
        CHECK(pose(all[i]).phase == FlightPhase::Landed);
        CHECK(std::abs(stop.x) < 8.0);
        CHECK(stop.y > 0.0 && stop.y < r.length);
    }
}

TEST_CASE("runways: from Ankara to Izmir, and off again from the runway the aircraft is at")
{
    RealGame g;
    const NamedRunway from = g.runway("Esenboga 21L");
    flecs::entity jet = g.world.entity("jet").set<Transform>({ from.threshold.latitude, from.threshold.longitude, from.threshold.altitude, 0.0, 0.0, from.heading, 0 });
    ecs::attach_geo(jet, presets::airliner_jet(), from.threshold, from.heading, 0.0, true);
    CHECK(ecs::order(jet, Takeoff { "Esenboga" }, Land { "Izmir" }));
    // Uses 21L where it stands, not the first runway of the airport.
    CHECK(g.run(200.0, [&] { return !pose(jet).on_ground; }));
    const Vec2 lift_off = on_runway(from, at(jet));
    CHECK(std::abs(lift_off.x) < 10.0);
    CHECK(lift_off.y > 0.0 && lift_off.y < from.length);

    const NamedRunway to = g.runway("Izmir Adnan Menderes 34R");
    CHECK(g.run(6000.0, [&] {
        // The game's ground: the plateau, down at the coast near Izmir.
        jet.set<ecs::TerrainHeight>({ metres(at(jet), to.threshold) < 40000.0 ? to.threshold.altitude : from.threshold.altitude });
        return ecs::orders(jet).empty();
    }));
    const Vec2 stop = on_runway(to, at(jet));
    CHECK(pose(jet).phase == FlightPhase::Landed);
    CHECK(std::abs(stop.x) < 10.0);
    CHECK(stop.y > 0.0 && stop.y < to.length);
}
