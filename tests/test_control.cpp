// The catalogue of orders and the control layer for user interfaces.
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include "fm/ecs/control.hpp"
#include "fm/presets.hpp"
#include "game.hpp"

using namespace fm;
using namespace game;
using ecs::CommandResult;
using ecs::OrderEventType;
using ecs::OrderForm;

namespace
{
    bool ready(const std::future<CommandResult>& answer)
    {
        return answer.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    }

    // The answer after one frame of the game.
    CommandResult next_frame(Game& g, std::future<CommandResult> answer)
    {
        CHECK(!ready(answer));
        g.world.progress(kFrame);
        CHECK(ready(answer));
        return ready(answer) ? answer.get() : CommandResult {};
    }

    std::string made(Game& g, const OrderForm& form)
    {
        std::string error;
        const std::optional<ecs::Order> order = ecs::make_order(g.world, form, &error);
        return order ? ecs::to_string(*order) : "[ERR] " + error;
    }

    bool contains(const std::string& text, const std::string& part)
    {
        return text.find(part) != std::string::npos;
    }
} // namespace

TEST_CASE("control: the catalogue has every order with its parameters")
{
    const std::vector<ecs::OrderInfo>& all = ecs::order_catalogue();
    CHECK(all.size() == std::variant_size_v<ecs::Order>);
    for (const ecs::OrderInfo& o : all)
    {
        CHECK(!o.help.empty());
        CHECK(ecs::order_info(o.name) == &o);
        for (const ecs::ParameterInfo& p : o.parameters)
        {
            CHECK(!p.help.empty());
            CHECK((p.kind == ecs::ParameterKind::Choice) == !p.choices.empty());
            CHECK(!p.required || p.default_value.empty());
            CHECK(p.kind != ecs::ParameterKind::Number || !p.unit.empty());
        }
    }
    const ecs::OrderInfo* go = ecs::order_info("goto");
    CHECK(go && go->name == "GoTo" && go->parameters.size() == 6);
    CHECK(go->parameters[0].name == "latitude" && go->parameters[0].required && go->parameters[0].unit == "deg" && go->parameters[0].max == 90.0);
    CHECK(go->parameters[2].name == "altitude" && !go->parameters[2].required && go->parameters[2].default_value.empty());
    CHECK(go->parameters[4].name == "speed_ref" && go->parameters[4].default_value == "tas");
    CHECK(!ecs::order_info("fly"));

    const std::vector<ecs::VehicleType>& types = ecs::vehicle_types();
    CHECK(types.size() == presets::names().size());
    for (const ecs::VehicleType& t : types)
    {
        CHECK(FlightAgent(*presets::find(t.name), {}).kind() == t.kind);
        for (const std::string& aircraft : t.aircraft)
        {
            CHECK(presets::find(aircraft).has_value());
        }
    }
}

TEST_CASE("control: orders from forms, and what is wrong with a form")
{
    Game g;
    ecs::add_turkish_runways(g.world);
    g.parked("lead one", presets::jet_trainer(), kWest);
    const flecs::entity truck = g.world.entity("truck").set<Transform>({ 40.0, 32.5, 857.0, 0.0, 0.0, 0.0, 0 });

    // Every parameter gets into the order and out of it again.
    CHECK(made(g, { "takeoff", {} }) == "Takeoff");
    CHECK(made(g, { "TAKEOFF", { { "runway", "Akinci" } } }) == "Takeoff Akinci");
    CHECK(made(g, { "land", { { "Runway", "Ankara Esenboga 03C" } } }) == "Land \"Ankara Esenboga 03C\"");
    CHECK(made(g, { "GoTo", { { "latitude", " 40.30 " }, { "longitude", "32.7" }, { "altitude", "+5000" }, { "speed", "0.8" }, { "speed_ref", "Mach" }, { "altitude_ref", "" } } }) == "GoTo 40.3 32.7 5000 speed=0.8 speed_ref=mach");
    CHECK(made(g, { "Loiter", { { "radius", "2000" }, { "seconds", "600" }, { "clockwise", "no" }, { "altitude", "500" }, { "altitude_ref", "agl" }, { "speed", "120" }, { "speed_ref", "kcas" } } }) == "Loiter altitude=500 radius=2000 seconds=600 clockwise=false speed=120 speed_ref=kcas altitude_ref=agl");
    CHECK(made(g, { "Loiter", { { "latitude", "-40.123456" }, { "longitude", "0" } } }) == "Loiter -40.123456 0");
    CHECK(made(g, { "Hold", { { "heading", "270" }, { "altitude", "3000" }, { "seconds", "30" }, { "speed", "100" } } }) == "Hold heading=270 altitude=3000 seconds=30 speed=100");
    CHECK(made(g, { "Wait", { { "seconds", "0" } } }) == "Wait 0");
    CHECK(made(g, { "Follow", { { "leader", "truck" }, { "distance", "300" }, { "height", "-20" }, { "seconds", "5" } } }) == "Follow truck distance=300 height=-20 seconds=5");
    CHECK(made(g, { "Formation", { { "leader", "Lead One" }, { "shape", "Line Abreast" }, { "number", "2" }, { "spacing", "50" } } }) == "Formation \"lead one\" shape=line_abreast number=2 spacing=50");
    CHECK(made(g, { "Follow", { { "leader", ecs::display_name(truck) } } }) == "Follow truck");
    const std::optional<ecs::Order> formation = ecs::make_order(g.world, { "Formation", { { "leader", "truck" }, { "shape", "trail" } } });
    CHECK(formation && std::get<ecs::Formation>(*formation).leader == truck && std::get<ecs::Formation>(*formation).shape == ecs::FormationShape::Trail);

    // Entities without a name go by their number.
    const flecs::entity unnamed = g.world.entity().set<Transform>({ 40.0, 32.5, 857.0, 0.0, 0.0, 0.0, 0 });
    CHECK(ecs::display_name(unnamed).front() == '#');
    CHECK(ecs::find_entity(g.world, ecs::display_name(unnamed)) == unnamed);

    const struct
    {
        OrderForm form;
        const char* error;
    } wrong[] = {
        { { "fly", {} }, "no order called 'fly', there are Takeoff, GoTo" },
        { { "GoTo", { { "latitude", "40" } } }, "GoTo needs a value for longitude" },
        { { "GoTo", { { "latitude", "40" }, { "longitude", "32" }, { "height", "5" } } }, "GoTo has no parameter 'height'" },
        { { "GoTo", { { "latitude", "95" }, { "longitude", "32" } } }, "latitude: 95 is more than 90" },
        { { "GoTo", { { "latitude", "40,3" }, { "longitude", "32" } } }, "latitude: '40,3' is not a number" },
        { { "GoTo", { { "latitude", "nan" }, { "longitude", "32" } } }, "'nan' is not a number" },
        { { "GoTo", { { "latitude", "40" }, { "longitude", "32" }, { "altitude_ref", "qnh" } } }, "'qnh' is none of msl, agl, keep" },
        { { "Land", { { "runway", "Atlantis" } } }, "Land: runway: no runway called 'Atlantis'" },
        { { "Wait", {} }, "Wait needs a value for seconds" },
        { { "Wait", { { "seconds", "-1" } } }, "seconds: -1 is less than 0" },
        { { "Loiter", { { "clockwise", "maybe" } } }, "'maybe' is neither true nor false" },
        { { "Follow", { { "leader", "nobody" } } }, "leader: no entity called 'nobody'" },
        { { "Follow", { { "leader", "#999999" } } }, "no entity #999999" },
        { { "Formation", { { "leader", "truck" }, { "number", "1.5" } } }, "'1.5' is not a whole number" },
    };
    for (const auto& w : wrong)
    {
        const std::string text = made(g, w.form);
        CHECK(contains(text, "[ERR]") && contains(text, w.error));
    }

    // Two aircraft of one name: by number only.
    const flecs::entity a = g.world.entity("red").child_of(g.world.entity("squadron"));
    const flecs::entity b = g.world.entity("red").child_of(g.world.entity("wing"));
    for (flecs::entity e : { a, b })
    {
        ecs::attach_geo(e, presets::jet_trainer(), kNorth, 0.0, 150.0, false);
    }
    CHECK(contains(made(g, { "Follow", { { "leader", "red" } } }), "several aircraft are called 'red': #"));
    CHECK(ecs::find_entity(g.world, "#" + std::to_string(static_cast<std::uint32_t>(b.id()))) == b);
}

TEST_CASE("control: the status list tells what every aircraft does")
{
    Game g;
    const ecs::Control ui = ecs::control(g.world);
    CHECK(ui.connected());
    CHECK(ui.status()->aircraft.empty());
    CHECK(ui.runways().size() == 3 && ui.runways()[0].name == "Akinci");

    const flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    const flecs::entity heli = g.entity("heli", { 40.1, 32.6, 2000.0 }, 90.0);
    const flecs::entity waiting = g.entity("waiting", kEast.threshold, 0.0);
    CHECK(ecs::enable_autopilot(heli, presets::attack_helicopter()));
    CHECK(ecs::order(jet, ecs::Takeoff {}, ecs::GoTo { kNorth }, ecs::Land { "Esenboga" }));
    CHECK(ecs::order(waiting, ecs::Takeoff {}));
    g.run(0.5);

    const auto first = ui.status();
    CHECK(first->aircraft.size() == 3 && !first->paused && first->time > 0.4);
    const ecs::AircraftStatus* s = first->find(jet.id());
    CHECK(s && s->name == "jet" && s->type == "jet_trainer" && s->kind == VehicleKind::FixedWing && s->flight_ai && s->autopilot == ecs::AutopilotState::Off);
    CHECK(s->mode == FlightMode::Takeoff && s->on_ground && !s->paused);
    CHECK(s->orders.size() == 3 && s->orders[0] == "Takeoff" && s->orders[1] == "GoTo 40.3 32.55 4000" && s->orders[2] == "Land Esenboga");
    CHECK(metres(s->position, kWest.threshold) < 50.0);
    CHECK_NEAR(s->heading, kWest.heading, 0.1);
    s = first->find(heli.id());
    CHECK(s && s->type == "attack_helicopter" && s->kind == VehicleKind::Rotorcraft && !s->flight_ai && s->autopilot == ecs::AutopilotState::Standby && s->orders.empty());
    CHECK_NEAR(s->position.altitude, 2000.0, 0.01);
    CHECK_NEAR(s->height, 2000.0 - 857.0, 0.01);
    s = first->find(waiting.id());
    CHECK(s && s->type.empty() && !s->flight_ai && s->orders.size() == 1);
    CHECK(!first->find(12'345'678));

    g.run(120.0);
    const auto later = ui.status();
    s = later->find(jet.id());
    CHECK(s->orders.size() == 2 && s->orders[0] == "GoTo 40.3 32.55 4000" && !s->on_ground);
    CHECK_NEAR(s->position.altitude, at(jet).altitude, 0.01);
    CHECK_NEAR(s->position.latitude, at(jet).latitude, 1e-9);
    CHECK_NEAR(s->heading, jet.try_get<ecs::GeoPose>()->yaw, 1e-6);
    CHECK_NEAR(s->airspeed, pose(jet).airspeed, 1e-9);
    CHECK_NEAR(s->height, s->position.altitude - 857.0, 100.0);
    CHECK(later->find(heli.id())->autopilot == ecs::AutopilotState::Engaged);
    CHECK(first->find(jet.id())->on_ground); // the old copy did not change

    heli.destruct();
    ecs::pause(jet);
    ecs::set_paused(g.world, true);
    g.run(0.1);
    CHECK(ui.status()->paused && ui.status()->aircraft.size() == 2 && ui.status()->find(jet.id())->paused);
}

TEST_CASE("control: commands are answered in the next frame")
{
    Game g;
    const ecs::Control ui = ecs::control(g.world);
    const flecs::entity jet = g.entity("jet", kNorth, 90.0);
    const flecs::entity wing = g.flying("wing", presets::jet_trainer(), { 40.31, 32.50, 4000.0 }, 90.0, 180.0);
    const flecs::entity_t id = jet.id();

    // In one frame, one building on the other.
    auto on = ui.enable_autopilot(id, "Hurjet", 1.0);
    auto ordered = ui.order(id, { { "GoTo", { { "latitude", "40.4" }, { "longitude", "32.9" } } } });
    auto more = ui.then(id, { { "Land", { { "runway", "Esenboga" } } } });
    CHECK(!ready(on) && ecs::orders(jet).empty());
    g.world.progress(kFrame);
    CHECK(ready(on) && ready(ordered) && ready(more));
    CHECK(on.get().ok);
    const CommandResult result = ordered.get();
    CHECK(result.ok && result.text == "OK");
    CHECK(more.get().ok);
    CHECK(ecs::orders(jet).size() == 2);
    CHECK(ui.status()->find(id)->orders.size() == 2);
    g.run(2.0);
    CHECK(ui.status()->find(id)->autopilot == ecs::AutopilotState::Engaged);

    // Refused: nothing changes.
    CommandResult refused = next_frame(g, ui.order(id, { { "Takeoff", {} }, { "Land", { { "runway", "Atlantis" } } } }));
    CHECK(!refused.ok && refused.text == "Land: runway: no runway called 'Atlantis'");
    CHECK(ecs::orders(jet).size() == 2);
    refused = next_frame(g, ui.order(id, { { "Follow", { { "leader", "jet" } } } }));
    CHECK(!refused.ok && refused.text == "following itself");
    CHECK(!next_frame(g, ui.order(id, {})).ok);
    CHECK(!next_frame(g, ui.order(999'999, { { "Takeoff", {} } })).ok);
    CHECK(!next_frame(g, ui.order(0, { { "Takeoff", {} } })).ok);
    CHECK(contains(next_frame(g, ui.enable_autopilot(id, "Concorde")).text, "no aircraft type called 'Concorde'"));
    CHECK(!next_frame(g, ui.enable_autopilot(id, "Hurjet", -1.0)).ok);
    CHECK(!next_frame(g, ui.cancel_orders(999'999)).ok);

    CHECK(next_frame(g, ui.form_up(id, { wing.id() }, ecs::FormationShape::Trail)).ok);
    CHECK(ui.status()->find(wing.id())->orders.front() == "Formation jet shape=trail number=1");
    refused = next_frame(g, ui.form_up(id, { id, wing.id() }));
    CHECK(!refused.ok && refused.text == "jet: following itself");
    CHECK(next_frame(g, ui.cancel_orders(id)).ok && ecs::orders(jet).empty());
    CHECK(next_frame(g, ui.pause(id, true)).ok && ecs::is_paused(jet));
    CHECK(next_frame(g, ui.pause(id, false)).ok && !ecs::is_paused(jet));
    CHECK(next_frame(g, ui.pause_all(true)).ok && ecs::is_paused(g.world));
    CHECK(next_frame(g, ui.pause_all(false)).ok && !ecs::is_paused(g.world));
    CHECK(next_frame(g, ui.disable_autopilot(id)).ok && !ecs::agent(jet));

    // Anything else; what it changes is there at once.
    const CommandResult made = next_frame(g, ui.run([](flecs::world& world) {
        const flecs::entity e = world.entity("new").set<Transform>({ 40.0, 32.6, 3000.0, 0.0, 0.0, 0.0, 0 });
        ecs::attach_geo(e, presets::light_uav(), { 40.0, 32.6, 3000.0 }, 0.0, 40.0, false);
        ecs::agent(e)->loiter(ecs::agent(e)->state().position);
        return CommandResult { true, ecs::display_name(e) };
    }));
    CHECK(made.text == "new" && ecs::agent(ecs::find_entity(g.world, "new"))->mode() == FlightMode::Loiter);

    // An entity nobody flies: the orders wait, and the answer says so.
    const flecs::entity idle = g.entity("idle", kWest.threshold, 0.0);
    const CommandResult waits = next_frame(g, ui.order(idle.id(), { { "Takeoff", {} } }));
    CHECK(waits.ok && contains(waits.text, "wait"));
}

TEST_CASE("control: the event log tells how every order ended")
{
    Game g;
    const ecs::Control ui = ecs::control(g.world);
    const flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
    ecs::order(jet, ecs::Takeoff {}, ecs::Wait { 5.0 }, ecs::Land { "Akinci" });
    CHECK(g.until_out_of_orders(jet, 1500.0));

    const std::vector<ecs::OrderEvent> events = ui.events();
    const std::vector<std::pair<OrderEventType, std::string>> expected = {
        { OrderEventType::Started, "Takeoff" },
        { OrderEventType::Finished, "Takeoff" },
        { OrderEventType::Started, "Wait 5" },
        { OrderEventType::Finished, "Wait 5" },
        { OrderEventType::Started, "Land Akinci" },
        { OrderEventType::Finished, "Land Akinci" },
    };
    CHECK(events.size() == expected.size());
    for (std::size_t i = 0; i < std::min(events.size(), expected.size()); ++i)
    {
        CHECK(events[i].type == expected[i].first && events[i].order == expected[i].second);
        CHECK(events[i].number == i + 1 && events[i].name == "jet" && events[i].entity == jet.id());
        CHECK(i == 0 || events[i].time >= events[i - 1].time);
    }
    CHECK_NEAR(events[3].time - events[2].time, 5.0, 0.2);
    CHECK(ui.events(events.back().number).empty());

    // Failed, replaced, cancelled and deleted ones.
    auto after = [&, last = events.back().number]() mutable {
        std::string text;
        for (const ecs::OrderEvent& e : ui.events(last))
        {
            text += std::string(to_string(e.type)) + " " + e.order + (e.text.empty() ? "" : " (" + e.text + ")") + "; ";
            last = e.number;
        }
        return text;
    };
    ecs::order(jet, ecs::Takeoff { "Konya" }, ecs::GoTo { kNorth });
    g.run(0.1);
    CHECK(after() == "Started Takeoff Konya; Failed Takeoff Konya (not at Konya); ");
    ecs::order(jet, ecs::Takeoff {}, ecs::GoTo { kNorth });
    CHECK(after().empty()); // not before its first frame
    g.run(0.1);
    ecs::order(jet, ecs::Wait { 100.0 });
    g.run(0.1);
    CHECK(after() == "Started Takeoff; Cancelled Takeoff (replaced); Started Wait 100; ");
    for (int i = 0; i < 5; ++i)
    {
        ecs::order(jet, ecs::Wait { 100.0 }); // the same again
        g.run(0.05);
    }
    CHECK(after().empty());
    ecs::cancel_orders(jet);
    CHECK(after() == "Cancelled Wait 100 (cancelled); ");
    const flecs::entity other = g.flying("other", presets::jet_trainer(), kNorth, 0.0, 180.0);
    ecs::order(other, ecs::Follow { jet });
    g.run(0.1);
    jet.destruct(); // the leader
    g.run(0.1);
    CHECK(after() == "Started Follow jet; Finished Follow jet; ");
    ecs::order(other, ecs::Hold {});
    g.run(0.1);
    other.destruct();
    g.run(0.1);
    CHECK(after() == "Started Hold; Cancelled Hold (the entity was deleted); ");
}

TEST_CASE("control: unloading the module answers what is open and disconnects")
{
    ecs::Control ui;
    CHECK(!ui.connected() && ui.status()->aircraft.empty() && ui.events().empty() && ui.runways().empty());
    CHECK(!ui.order(1, { { "Takeoff", {} } }).get().ok);
    {
        Game g;
        const flecs::entity jet = g.parked("jet", presets::jet_trainer(), kWest);
        ui = ecs::control(g.world);
        g.run(0.1);
        CHECK(ui.connected() && ui.status()->aircraft.size() == 1);
        auto open = ui.order(jet.id(), { { "Takeoff", {} } });
        ecs::unload(g.world);
        CHECK(ready(open) && !open.get().ok);
        CHECK(!ui.connected() && ui.status()->aircraft.empty());
        auto late = ui.order(jet.id(), { { "Takeoff", {} } });
        CHECK(ready(late) && contains(late.get().text, "not connected"));
        CHECK(!ecs::control(g.world).connected());

        // Loaded again: a new one, which goes with the world.
        CHECK(ecs::connect<Transform>(g.world, 40.0, 32.8));
        CHECK(!ui.connected());
        ui = ecs::control(g.world);
        CHECK(ui.connected());
        g.world.progress(kFrame);
        CHECK(ui.runways().empty());
    }
    CHECK(!ui.connected());
}

TEST_CASE("control: a user interface on another thread")
{
    Game g;
    std::vector<flecs::entity_t> ids;
    for (int i = 0; i < 8; ++i)
    {
        ids.push_back(g.flying(("uav" + std::to_string(i)).c_str(), presets::light_uav(), { 40.1 + 0.05 * i, 32.6, 3000.0 }, 90.0, 40.0).id());
    }
    std::atomic<bool> stop { false };
    std::atomic<int> answered { 0 };
    std::atomic<int> refused { 0 };
    std::atomic<std::size_t> seen { 0 };
    std::atomic<bool> in_order { true };
    const auto interface = [&](const ecs::Control& ui, std::size_t first) {
        std::uint64_t last = 0;
        for (std::size_t n = first; !stop; ++n)
        {
            const auto status = ui.status();
            const ecs::AircraftStatus* a = status->find(ids[n % ids.size()]);
            if (!a)
            {
                continue;
            }
            // From names only, as an interface has them.
            auto answer = n % 3 == 0 ? ui.order(a->id, { { "Follow", { { "leader", status->aircraft[(n + 1) % ids.size()].name } } } })
                : n % 3 == 1         ? ui.then(a->id, { { "Loiter", { { "latitude", "40.2" }, { "longitude", "32.7" } } } })
                                     : ui.order(a->id, { { "Land", { { "runway", "Atlantis" } } } });
            const CommandResult result = answer.get(); // this is not the world's thread
            result.ok ? ++answered : ++refused;
            for (const ecs::OrderEvent& e : ui.events(last))
            {
                in_order = in_order && e.number > last;
                last = e.number;
            }
            seen = std::max<std::size_t>(seen, ui.runways().size());
        }
    };
    const ecs::Control ui = ecs::control(g.world);
    std::thread one(interface, ui, 0);
    std::thread two(interface, ui, 1);
    // Frames until both had answers of both kinds, at most half a minute.
    const auto begin = std::chrono::steady_clock::now();
    while ((answered < 40 || refused < 20) && std::chrono::steady_clock::now() - begin < std::chrono::seconds(30))
    {
        g.world.progress(kFrame);
    }
    CHECK(answered >= 40 && refused >= 20 && seen == 3 && in_order);
    stop = true;
    ecs::unload(g.world); // answers what is still open
    one.join();
    two.join();
}
