// Text commands, names of entities and call signs.
#include <chrono>
#include <cmath>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include "fm/ecs/commands.hpp"
#include "fm/ecs/control.hpp"
#include "fm/presets.hpp"
#include "game.hpp"

using namespace fm;
using namespace game;

namespace
{
    bool contains(const std::string& text, const std::string& part)
    {
        return text.find(part) != std::string::npos;
    }

    std::string number(flecs::entity e)
    {
        return "#" + std::to_string(static_cast<std::uint32_t>(e.id()));
    }

    // Whether the answer is exactly this; prints it otherwise.
    bool same(const std::string& answer, const std::string& expected)
    {
        if (answer != expected)
        {
            std::printf("      got:      %s\n      expected: %s\n", answer.c_str(), expected.c_str());
        }
        return answer == expected;
    }
    bool has(const std::string& answer, const std::string& part)
    {
        if (!contains(answer, part))
        {
            std::printf("      got: %s\n      without: %s\n", answer.c_str(), part.c_str());
        }
        return contains(answer, part);
    }

    std::vector<std::string> texts(flecs::entity e)
    {
        std::vector<std::string> all;
        for (const ecs::Order& o : ecs::orders(e))
        {
            all.push_back(ecs::to_string(o));
        }
        return all;
    }
} // namespace

TEST_CASE("commands: long names are found by parts, numbers and call signs")
{
    Game g;
    const flecs::entity h12 = g.flying("Hurjet_Block2_0012_Ankara_Filosu", presets::jet_trainer(), kNorth, 0.0, 150.0);
    const flecs::entity h120 = g.flying("Hurjet_Block2_0120_Ankara_Filosu", presets::jet_trainer(), kNorth, 0.0, 150.0);
    const flecs::entity v1 = g.flying("Viper-1", presets::single_engine_fighter(), kNorth, 0.0, 200.0);
    const flecs::entity v12 = g.flying("Viper-12", presets::single_engine_fighter(), kNorth, 0.0, 200.0);
    const flecs::entity wing = g.flying("Viper-1 Wing", presets::single_engine_fighter(), kNorth, 0.0, 200.0);
    const flecs::entity truck = g.entity("Yakit Tankeri 12", kWest.threshold, 0.0);
    const flecs::entity dagger = g.flying("Kara Şahin", presets::attack_helicopter(), kNorth, 0.0, 40.0);
    const flecs::entity base = g.world.entity("filo-7");
    const flecs::entity red = g.flying("red", presets::jet_trainer(), kNorth, 0.0, 150.0).child_of(base);
    g.world.prefab("Hurjet Prefab").set<Transform>({});

    const struct
    {
        const char* text;
        flecs::entity expected;
    } names[] = {
        { "Hurjet_Block2_0012_Ankara_Filosu", h12 },
        { "hurjet block2 0012 ankara filosu", h12 },
        { "hurjet 12", h12 },
        { "0012", h12 },
        { "hur 120", h120 },
        { "ankara 120", {} }, // the other way round
        { "hurjet", {} },     // both
        { "hurjet 1", {} },   // a number is a whole one
        { "viper 1", v1 },    // the whole name goes first
        { "viper", {} },
        { "viper 12", v12 },
        { "viper wing", wing },
        { "wing", wing },
        { "12", {} }, // three
        { "tanker", truck },
        { "yakit tankeri", truck },
        { "kara sahin", dagger },
        { "sahin", dagger },
        { "filo 7 red", red }, // by its parent
        { "filo-7::red", red },
        { "hurjet prefab", {} },
        { "Component", {} }, // Flecs has one
        { "fm::ecs::FlightModule", {} },
        { "a>b", {} }, // Flecs aborts on paths like this
        { "a\\", {} },
        { "", {} },
        { "--", {} },
    };
    for (const auto& n : names)
    {
        std::string error;
        const flecs::entity found = ecs::find_entity(g.world, n.text, &error);
        if (found != n.expected || error.empty() != static_cast<bool>(n.expected))
        {
            std::printf("      '%s': %s\n", n.text, found ? found.name().c_str() : error.c_str());
        }
        CHECK(found == n.expected);
        CHECK(error.empty() == static_cast<bool>(n.expected));
    }
    std::string error;
    ecs::find_entity(g.world, "hurjet", &error);
    CHECK(same(error, "'hurjet' fits several: " + number(h12) + " Hurjet_Block2_0012_Ankara_Filosu, " + number(h120) + " Hurjet_Block2_0120_Ankara_Filosu"));

    using Entities = std::vector<flecs::entity>;
    CHECK(ecs::find_entities(g.world, { "viper*" }) == (Entities { v1, v12, wing }));
    CHECK(ecs::find_entities(g.world, { "*12" }) == (Entities { v12, truck }));
    CHECK(ecs::find_entities(g.world, { "*block2*filosu" }) == (Entities { h12, h120 }));
    CHECK(ecs::find_entities(g.world, { "viper 12", "viper*", "hurjet 12" }) == (Entities { v12, v1, wing, h12 }));
    CHECK(ecs::find_entities(g.world, { "all" }).size() == 7); // no truck
    CHECK(ecs::find_entities(g.world, { "viper*", "nobody" }, &error).empty() && error == "no entity called 'nobody'");
    CHECK(ecs::find_entities(g.world, { "x*" }, &error).empty() && error == "nothing is called 'x*'");

    // Call signs.
    CHECK(ecs::set_callsign(g.world, "H-1", { h12 }).empty());
    CHECK(ecs::find_entity(g.world, "h1") == h12 && ecs::callsign(h12) == "H-1" && ecs::callsign(v1).empty());
    CHECK(ecs::set_callsign(g.world, "blue", { v1, v12 }).empty());
    CHECK(ecs::find_entities(g.world, { "blue", "h1" }) == (Entities { v1, v12, h12 }));
    CHECK(!ecs::find_entity(g.world, "blue", &error) && error == "'blue' stands for 2 entities");
    CHECK(contains(ecs::set_callsign(g.world, "viper 1", { v12 }), "another aircraft is called 'Viper-1'"));
    CHECK(!ecs::set_callsign(g.world, "all", { v12 }).empty() && !ecs::set_callsign(g.world, "v*", { v12 }).empty() && !ecs::set_callsign(g.world, " ", { v12 }).empty());
    v12.destruct();
    CHECK(ecs::find_entity(g.world, "blue") == v1);
    CHECK(ecs::set_callsign(g.world, "h1", {}).empty() && ecs::callsign(h12).empty());
}

TEST_CASE("commands: orders as text")
{
    Game g;
    const flecs::entity jet = g.flying("Hurjet_Block2_0012", presets::jet_trainer(), kNorth, 0.0, 150.0);
    const flecs::entity lead = g.flying("Kaan Lead", presets::stealth_fighter(), { 40.2, 32.7, 5000.0 }, 0.0, 200.0);
    const flecs::entity w1 = g.flying("Wing 1", presets::jet_trainer(), { 40.2, 32.8, 5000.0 }, 0.0, 200.0);
    const flecs::entity w2 = g.flying("Wing 2", presets::jet_trainer(), { 40.2, 32.9, 5000.0 }, 0.0, 200.0);
    const auto say = [&](const char* text) { return ecs::command(g.world, text); };

    // The answer has the orders as understood.
    CHECK(same(say("hurjet 12 takeoff; goto 40.3 32.7 5000; loiter"), "OK Hurjet_Block2_0012: Takeoff; GoTo 40.3 32.7 5000; Loiter"));
    CHECK(texts(jet) == (std::vector<std::string> { "Takeoff", "GoTo 40.3 32.7 5000", "Loiter" }));
    const struct
    {
        const char* text;
        const char* orders;
    } good[] = {
        { "HURJET 12 GoTo 40.3, 32.7, 5000, 180", "GoTo 40.3 32.7 5000 speed=180" },
        { "hurjet 12 goto 40.3 32.7 speed=350 speed_ref=kcas alt=3000", "GoTo 40.3 32.7 3000 speed=350 speed_ref=kcas" },
        { "  hurjet 12   goto lat=40.3 lon=32.7 ;; ", "GoTo 40.3 32.7" },
        { "hurjet 12 goto esenboga 4000", "GoTo 40.1141 32.9828 4000" },
        { "hurjet 12 loiter kaan lead 3000 radius=2500 clockwise=no", "Loiter 40.2 32.7 3000 radius=2500 clockwise=false" },
        { "hurjet 12 land", "Land" },
        { "hurjet 12 land akinci // the western one", "Land akinci" },
        { "hurjet 12 land \"Akinci\"", "Land Akinci" },
        { "hurjet 12 hold 270 4000 seconds=60; wait 5", "Hold heading=270 altitude=4000 seconds=60; Wait 5" },
        { "hurjet 12 follow kaan lead distance=80", "Follow \"Kaan Lead\" distance=80" },
        { "hurjet 12 formation kaan lead echelon_left 3", "Formation \"Kaan Lead\" shape=echelon_left number=3" },
    };
    for (const auto& s : good)
    {
        const std::string answer = say(s.text);
        CHECK(same(answer, std::string("OK Hurjet_Block2_0012: ") + s.orders));
        // What it says is a command again.
        const std::string again = say((std::string("hurjet 12 ") + s.orders).c_str());
        CHECK(same(again, answer));
    }

    CHECK(same(say("hurjet 12 land akinci"), "OK Hurjet_Block2_0012: Land akinci"));
    CHECK(same(say("hurjet 12 then wait 10; land"), "OK Hurjet_Block2_0012: then Wait 10; Land"));
    CHECK(texts(jet) == (std::vector<std::string> { "Land akinci", "Wait 10", "Land" }));

    // Nothing changes when a part is wrong.
    const struct
    {
        const char* text;
        const char* error;
    } wrong[] = {
        { "", "no command given" },
        { "// nothing", "no command given" },
        { "hurjet 12 goto 40,3 32,7", "GoTo: latitude: '40,3' is not a number" },
        { "hurjet 12 goto 40.3", "GoTo needs a value for longitude" },
        { "hurjet 12 goto atlantis 4000", "GoTo: no runway or entity called 'atlantis 4000'" },
        { "hurjet 12 goto wing 4000", "'wing' fits several" },
        { "hurjet 12 goto 95 32", "latitude: 95 is more than 90" },
        { "hurjet 12 goto 40 32 5000 180 tas msl 7", "'7' is one value too many" },
        { "hurjet 12 goto 40 32 lat=41", "latitude is given twice" },
        { "hurjet 12 goto 40 32 color=red", "no value called 'color', see help GoTo" },
        { "hurjet 12 land atlantis", "Land: no runway called 'atlantis'" },
        { "hurjet 12 follow nobody", "Follow: no entity called 'nobody'" },
        { "hurjet 12 follow", "Follow needs a value for leader" },
        { "hurjet 12 follow hurjet 12", "Hurjet_Block2_0012: following itself" },
        { "wing 1, wing 2 follow wing 1; follow wing 2", "Wing 1, Wing 2: following itself" },
        { "hurjet 12 wait 5; fly 3", "no command called 'fly'" },
        { "hurjet 12 wait 5; wing 1 land", "no command called 'wing'" },
        { "hurjet 12 then", "then what?" },
        { "hurjet 12 land; status", "'status' does not go here" },
        { "hurjet 99 land", "no entity called 'hurjet 99'" },
        { "wing land", "'wing' fits several" },
        { "land", "for whom?" },
        { "abrakadabra", "no command or aircraft called 'abrakadabra', see help" },
        { "hurjet 12 land \"Akinci", "a \" is not closed" },
        { "hurjet 12 autopilot zeppelin", "no aircraft type called 'zeppelin'" },
        { "hurjet 12 autopilot delay=x", "'delay=x' is not understood" },
    };
    for (const auto& w : wrong)
    {
        const std::string answer = say(w.text);
        CHECK(answer.starts_with("[ERR] "));
        CHECK(has(answer, w.error));
    }
    CHECK(texts(jet) == (std::vector<std::string> { "Land akinci", "Wait 10", "Land" }));

    // Several at once, call signs, the selected ones.
    CHECK(same(say("wing 1, wing 2 land esenboga"), "OK Wing 1, Wing 2: Land esenboga"));
    CHECK(texts(w1) == texts(w2) && texts(w1).size() == 1);
    CHECK(same(say("h1 = hurjet 12"), "OK h1 = Hurjet_Block2_0012"));
    CHECK(same(say("h1 wait 7"), "OK Hurjet_Block2_0012: Wait 7"));
    CHECK(same(say("wings=wing*"), "OK wings = Wing 1, Wing 2"));
    CHECK(same(say("wings, h1 follow kaan"), "OK Wing 1, Wing 2, Hurjet_Block2_0012: Follow \"Kaan Lead\""));
    CHECK(same(say("all follow kaan"), "OK Hurjet_Block2_0012, Wing 1, Wing 2: Follow \"Kaan Lead\"")); // not itself
    CHECK(same(say("wings cancel"), "OK Wing 1, Wing 2: orders cancelled"));
    CHECK(texts(w1).empty());
    CHECK(has(say("land = wing 1"), "'land' is a command"));
    CHECK(same(say("select h1"), "OK Hurjet_Block2_0012 selected") && same(say("select"), "OK Hurjet_Block2_0012 selected"));
    CHECK(same(say("goto 40.5 32.5 4000"), "OK Hurjet_Block2_0012: GoTo 40.5 32.5 4000"));
    CHECK(same(say("select none"), "OK nobody is selected") && has(say("land"), "for whom?"));
    CHECK(same(say("h1 = none"), "OK h1 is free again") && has(say("h1 land"), "no entity called 'h1'"));

    // Formations.
    CHECK(same(say("kaan formup wing 1, hurjet 12, wing 2 echelon right spacing=60"), "OK Wing 1, Hurjet_Block2_0012, Wing 2: Formation \"Kaan Lead\" shape=echelon_right spacing=60"));
    CHECK(texts(jet) == (std::vector<std::string> { "Formation \"Kaan Lead\" shape=echelon_right number=2 spacing=60" }));
    CHECK(same(say("kaan formup all"), "OK Hurjet_Block2_0012, Wing 1, Wing 2: Formation \"Kaan Lead\""));
    CHECK(has(say("kaan formup"), "no name given") && has(say("kaan formup nobody trail"), "no entity called 'nobody'") && has(say("wing* formup kaan"), "one leader"));

    // Paused.
    CHECK(same(say("kaan pause"), "OK Kaan Lead: paused") && ecs::is_paused(lead));
    CHECK(same(say("kaan resume; wait 3"), "OK Kaan Lead: goes on; Wait 3") && !ecs::is_paused(lead));
}

TEST_CASE("commands: help, list, types, runways and status")
{
    Game g;
    const auto say = [&](const char* text) { return ecs::command(g.world, text); };
    const std::string help = say("help");
    for (const ecs::OrderInfo& info : ecs::order_catalogue())
    {
        CHECK(has(help, "\n  " + info.name));
        const std::string more = say(("help " + info.name).c_str());
        CHECK(more.starts_with("OK " + info.name) && has(more, info.help));
        for (const ecs::ParameterInfo& p : info.parameters)
        {
            CHECK(has(more, p.help));
        }
    }
    for (const char* verb : { "help", "list", "types", "runways", "select", "spawn", "status", "then", "cancel", "autopilot", "formup", "pause", "resume" })
    {
        CHECK(has(help, verb));
        CHECK(say((std::string("help ") + verb).c_str()).starts_with("OK "));
    }
    CHECK(has(say("help fly"), "[ERR] no command called 'fly'"));

    CHECK(same(say("list"), "OK 0 aircraft"));
    const flecs::entity jet = g.parked("Hurjet_Block2_0012", presets::jet_trainer(), kWest);
    const flecs::entity waiting = g.entity("Atak Bravo", { 40.1, 32.6, 2000.0 }, 90.0);
    CHECK(same(say("atak autopilot"), "OK Atak Bravo: autopilot on as attack_helicopter"));
    say("h1 = hurjet 12");
    say("h1 takeoff; goto esenboga 3000; land esenboga");
    g.run(0.2);
    const std::string all = say("list");
    CHECK(all.starts_with("OK 2 aircraft\n") && has(all, number(jet) + " Hurjet_Block2_0012 (h1), jet_trainer, ") && has(all, ": Takeoff (2 more)"));
    CHECK(has(all, number(waiting) + " Atak Bravo, attack_helicopter, flown by the game, autopilot standby"));
    CHECK(say("list 01").starts_with("OK 1 aircraft\n") && say("list h1").starts_with("OK 1 aircraft\n") && say("list helicopter").starts_with("OK 1 aircraft\n") && same(say("list viper"), "OK 0 aircraft"));
    const std::string one = say("h1");
    CHECK(has(one, ": Takeoff; GoTo 40.1141 32.9828 3000; Land esenboga") && has(one, "heading 34") && one == say("h1 status"));

    CHECK(say("runways").starts_with("OK 3 runways\nAkinci: 40.06720 32.55590, 857 m, heading 34, length 3000 m") && say("runways kon").starts_with("OK 1 runways\nKonya"));
    CHECK(has(say("types"), "\nsingle_engine_fighter: ") && say("types f16").starts_with("OK 1 types\nsingle_engine_fighter"));

    // Without the module.
    flecs::world empty;
    CHECK(ecs::command(empty, "list").starts_with("[ERR] the flight module is not loaded"));
    CHECK(!ecs::set_callsign(empty, "a", {}).empty() && ecs::called(empty, "a").empty());
}

TEST_CASE("commands: a script spawns aircraft and flies them")
{
    Game g;
    const std::string answer = ecs::command(g.world, R"(
        // Two trainers take off one after the other and form up.
        spawn hurjet "Hurjet Lead" akinci
        spawn hurjet Hurjet Two akinci along=60 right=-40   // a name without quotes is one word
    )");
    CHECK(has(answer, "[ERR] line 4: spawn: ") && g.world.lookup("Hurjet Lead"));

    const std::string script = R"(
        spawn hurjet "Hurjet Lead" akinci along=100
        spawn hurjet Two akinci right=-40
        spawn tb2 Eye 40.1 32.6 3000 heading=90 speed=40
        spawn "Atak" Atak 40.1141 32.9828

        lead = hurjet lead
        lead takeoff akinci;
             goto 40.3 32.55 4000;
             loiter
        lead formup two trail
        eye loiter radius=1500
    )";
    const std::string done = ecs::command(g.world, script);
    CHECK(done.starts_with("OK #") && has(done, " Hurjet Lead, hurjet, parked at Akinci\nOK #") && has(done, " Eye, tb2, in the air\n") && has(done, "\nOK Hurjet Lead: Takeoff akinci; GoTo 40.3 32.55 4000; Loiter\nOK Two: Formation \"Hurjet Lead\" shape=trail\nOK Eye: Loiter radius=1500"));
    const flecs::entity lead = g.world.lookup("Hurjet Lead");
    const flecs::entity two = g.world.lookup("Two");
    const flecs::entity eye = g.world.lookup("Eye");
    const flecs::entity atak = g.world.lookup("Atak");
    CHECK(lead && two && eye && atak);
    CHECK(ecs::agent(eye) && ecs::agent(atak)->rotorcraft());
    CHECK_NEAR(metres(at(lead), kWest.threshold), 100.0, 1.0);
    CHECK_NEAR(metres(at(two), kWest.threshold), 40.0, 1.0);
    CHECK_NEAR(at(atak).altitude, 953.0, 0.1); // the ground of the airfield
    CHECK_NEAR(at(eye).altitude, 3000.0, 0.1);
    g.run(400.0);
    CHECK(pose(lead).mode == FlightMode::Loiter && metres(at(lead), kNorth) < 10e3 && !pose(two).on_ground);
    CHECK(metres(at(two), at(lead)) < 300.0 && pose(eye).mode == FlightMode::Loiter && pose(atak).on_ground);

    // Run again: the same entities, from the start.
    CHECK(ecs::command(g.world, script).starts_with("OK") && g.world.lookup("Two") == two);
    g.run(0.2);
    CHECK(pose(lead).on_ground && ecs::orders(lead).size() == 3 && metres(at(lead), kWest.threshold) < 110.0);

    for (const auto& [text, error] : { std::pair { "spawn", "needs a type, a name and a place" },
                                       { "spawn f16 X", "needs a type, a name and a place" },
                                       { "spawn zeppelin X akinci", "no aircraft type called 'zeppelin'" },
                                       { "spawn f16 X atlantis", "no runway or entity called 'atlantis'" },
                                       { "spawn f16 X 38.0 30.0", "the height of the ground is not known there" },
                                       { "spawn f16 X 40.1 32.6 3000 along=5", "along and right are for a runway" },
                                       { "spawn f16 X 40.1 32.6 high", "altitude: 'high' is not a number" },
                                       { "spawn f16 X 140.1 32.6", "out of range" } })
    {
        const std::string said = ecs::command(g.world, text);
        CHECK(said.starts_with("[ERR] spawn") && has(said, error));
    }
    CHECK(!g.world.lookup("X"));
    // Names of the game's own things stay theirs.
    const flecs::entity prefab = g.world.prefab("Kaan").set<Transform>({});
    g.world.entity("Settings");
    CHECK(same(ecs::command(g.world, "spawn kaan Kaan akinci"), "[ERR] spawn: 'Kaan' is something else already") && !prefab.has<ecs::FlightController>());
    CHECK(same(ecs::command(g.world, "spawn kaan Settings akinci"), "[ERR] spawn: 'Settings' is something else already"));
    CHECK(same(ecs::command(g.world, "spawn kaan #12 akinci"), "[ERR] spawn: '#12' cannot be a name"));
    CHECK(same(ecs::command(g.world, "spawn kaan a>b akinci"), "[ERR] spawn: 'a>b' cannot be a name"));

    // Up to the first error.
    const std::string half = ecs::command(g.world, "eye land akinci\n\neye land;\n  fly\neye wait 5");
    CHECK(has(half, "[ERR] line 3: no command called 'fly'") && texts(eye) == (std::vector<std::string> { "Land akinci" }));
}

TEST_CASE("commands: an aircraft of the game gets the autopilot, by its name")
{
    Game g;
    const struct
    {
        const char* name;
        const char* type;
    } names[] = {
        { "Hurjet_Block2_0012_Ankara", "jet_trainer" },
        { "TC-AKN_Bayraktar TB2 007", "light_uav" },
        { "192 Filo F-16D Viper 3", "single_engine_fighter" },
        { "HÜRKUŞ Çağrı", "turboprop_trainer" },
    };
    for (const auto& n : names)
    {
        const flecs::entity e = g.entity(n.name, kWest.threshold, 0.0);
        CHECK(has(ecs::command(g.world, "\"" + std::string(n.name) + "\" autopilot"), std::string(": autopilot on as ") + n.type));
        CHECK(ecs::autopilot_state(e) == ecs::AutopilotState::Standby);
    }
    const flecs::entity jet = g.world.lookup("Hurjet_Block2_0012_Ankara");
    const flecs::entity crate = g.entity("Ambar 7", kWest.threshold, 0.0);
    CHECK(has(ecs::command(g.world, "ambar autopilot"), "its name tells no aircraft type"));
    // All or none.
    const flecs::entity eagle = g.entity("F-15 Kartal", kWest.threshold, 0.0);
    CHECK(same(ecs::command(g.world, "kartal, ambar autopilot; takeoff"), "[ERR] Ambar 7: its name tells no aircraft type, use autopilot <type>"));
    CHECK(ecs::autopilot_state(eagle) == ecs::AutopilotState::Off && ecs::orders(eagle).empty());
    CHECK(same(ecs::command(g.world, "ambar takeoff"), "OK Ambar 7: Takeoff (waits for a flight AI, see help autopilot)"));
    CHECK(same(ecs::command(g.world, "ambar autopilot kaan delay=1; takeoff; goto esenboga 4000"), "OK Ambar 7: autopilot on as stealth_fighter; Takeoff; GoTo 40.1141 32.9828 4000"));
    CHECK(same(ecs::command(g.world, "ambar autopilot"), "OK Ambar 7: autopilot on as stealth_fighter") && crate.try_get<ecs::Autopilot>()->delay == 1.0);
    CHECK(g.run(60.0, [&] { return ecs::agent(crate) && !pose(crate).on_ground; }));
    CHECK(same(ecs::command(g.world, "hurjet autopilot off"), "OK Hurjet_Block2_0012_Ankara: autopilot off"));
    CHECK(ecs::autopilot_state(jet) == ecs::AutopilotState::Off);
}

TEST_CASE("commands: commands of the host, its own way to spawn, and a user interface")
{
    Game g;
    ecs::add_command(g.world, { "run", "run <scenario>", "Starts a scenario.", [](flecs::world& w, const std::string& name) {
                                   return name == "patrol" ? ecs::command(w, "spawn f16 Viper akinci\nviper takeoff") : "[ERR] no scenario called '" + name + "'";
                               } });
    std::vector<std::string> asked;
    ecs::set_spawner(g.world, [&](flecs::world& w, const ecs::SpawnRequest& r, std::string& error) {
        asked.push_back(r.type + "/" + r.name);
        if (r.type != "f16")
        {
            error = "only f16 here";
            return flecs::entity();
        }
        const flecs::entity e = w.entity(r.name.c_str()).set<Transform>({ r.at.latitude, r.at.longitude, r.at.altitude, 0.0, 0.0, r.heading, 42 }).add<ecs::TerrainHeight>();
        ecs::attach_geo(e, presets::single_engine_fighter(), r.at, r.heading, r.speed, r.on_ground);
        return e;
    });
    CHECK(has(ecs::command(g.world, "help"), "run <scenario>") && has(ecs::command(g.world, "help run"), "Starts a scenario."));
    CHECK(same(ecs::command(g.world, "run \"night raid\""), "[ERR] no scenario called 'night raid'"));
    CHECK(has(ecs::command(g.world, "run patrol"), " Viper, f16, parked at Akinci\nOK Viper: Takeoff"));
    CHECK(g.world.lookup("Viper").try_get<Transform>()->unused == 42);
    CHECK(same(ecs::command(g.world, "spawn kaan K akinci"), "[ERR] spawn: only f16 here") && asked.size() == 2);

    // From another thread; the lines of a script build on each other within one frame.
    const ecs::Control ui = ecs::control(g.world);
    std::future<ecs::CommandResult> good;
    std::future<ecs::CommandResult> bad;
    std::thread([&] {
        good = ui.command("spawn f16 Cobra esenboga\nc1 = cobra\nc1 takeoff; land akinci");
        bad = ui.command("cobra fly");
    }).join();
    g.world.progress(kFrame);
    const ecs::CommandResult result = good.get();
    CHECK(result.ok && has(result.text, "\nOK c1 = Cobra\nOK Cobra: Takeoff; Land akinci"));
    CHECK(ui.status()->find(g.world.lookup("Cobra").id())->callsign == "c1");
    CHECK(!bad.get().ok);

    // Inside a system orders work, new entities do not.
    std::string inside[2];
    g.world.system("Script").run([&](flecs::iter& it) {
        inside[0] = ecs::command(it.world(), "viper land akinci");
        inside[1] = ecs::command(it.world(), "spawn f16 Late akinci");
    });
    g.world.progress(kFrame);
    CHECK(same(inside[0], "OK Viper: Land akinci") && has(inside[1], "[ERR] spawn does not work inside a system"));
}
