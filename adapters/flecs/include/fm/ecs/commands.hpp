// Text commands: orders and everything around them as text, for a console, a chat line, a script
// or a scenario file. The orders and their parameters are those of fm/ecs/catalogue.hpp, the
// names those of fm/ecs/entities.hpp.
//
//   std::string answer = fm::ecs::command(world, "hurjet 12 takeoff; goto 40.3 32.7 5000; land izmir");
//   // "OK Hurjet_Block2_0012_Ankara: Takeoff; GoTo 40.3 32.7 5000; Land izmir", or "[ERR] ..."
//
// A command is one line, first whom it is for, then what to do. Several orders have a ";" between
// them. command(world, "help") lists everything, "help goto" explains an order.
//
//   list viper                                  aircraft with their numbers, "viper" in the name
//   #612 land                                   by number
//   h1 = hurjet 12                              h1 is its call sign from now on
//   h1 loiter izmir 3000 radius=2000            values in the order of the catalogue, or by name
//   h1 then wait 600; land                      after the orders it has
//   viper 1, viper 2 goto 40.3 32.7             several
//   viper* land akinci                          every name that begins with viper; all = everybody
//   select h1                                   whom commands without a name are for:
//   takeoff; goto esenboga 4000                 a runway, airport or entity is a point as well
//   lead formup viper* echelon_right spacing=60 its wingmen
//   h1 autopilot hurjet; takeoff                an aircraft of the game, see fm/ecs/autopilot.hpp
//   spawn f16 "Viper 5" akinci                  a new aircraft, parked at a runway
//   spawn tb2 Eye 40.1 32.6 3000 heading=90     ... or in the air
//
// Rules:
//  - Nothing is ordered when a part of the command is wrong.
//  - Names with spaces need no quotes, unless one of their words is a command ("Hold Alpha").
//  - Numbers have a decimal point; "40,3" is refused.
//  - Several lines are a script: carried out one after the other up to the first error ("[ERR] line
//    3: ..."). A line that ends with ";" goes on in the next one. "//" begins a comment.
//  - Orders in detail, and why one failed later: fm/ecs/orders.hpp, order_events().
//  - On the world's thread or in a system that is not multi-threaded, where `spawn` is refused. From
//    another thread: Control::command() in fm/ecs/control.hpp.
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "fm/ecs/flight_module.hpp"

namespace fm::ecs
{

    // Carries out `text`; the answer begins with "OK" or "[ERR]".
    std::string command(const flecs::world& world, std::string_view text);

    // What `spawn` asks for.
    struct SpawnRequest
    {
        std::string type; // as typed: "f16"
        std::string name;
        GeoPoint at {};       // altitude: of the aircraft, on the ground that of the ground; NaN = not known
        double heading = 0.0; // deg, true
        double speed = 0.0;   // m/s, 0 = its cruise speed
        bool on_ground = false;
    };
    // Creates the entity, or returns an empty one and says why in `error`.
    using SpawnFunction = std::function<flecs::entity(flecs::world& world, const SpawnRequest& request, std::string& error)>;
    // How `spawn` creates aircraft, for games whose entities need more than a name, the transform
    // and a flight AI. Empty = that. An entity of the same name is used again.
    void set_spawner(const flecs::world& world, SpawnFunction spawn);

    // A command of the host, for example "run flypast" for its scenarios. The commands above go
    // first. Needs no name of an aircraft before it.
    struct HostCommand
    {
        std::string name;  // one word: "run"
        std::string usage; // "run <scenario>", for help
        std::string help;
        // `arguments`: the text after the name, without quotes. An answer that begins with "[ERR]"
        // means it failed. It may call command().
        std::function<std::string(flecs::world& world, const std::string& arguments)> run;
    };
    // Adds the command, in place of an earlier one of that name. It goes with the module.
    void add_command(const flecs::world& world, HostCommand command);

    // --- Module internals --------------------------------------------------------------------

    // World singleton: what the host added.
    struct CommandBook
    {
        struct Data
        {
            SpawnFunction spawn;
            std::vector<HostCommand> commands;
        };
        std::shared_ptr<Data> data; // so that systems can add to it too
    };

    namespace detail
    {
        // Called by the module: the singleton.
        void register_commands(flecs::world& world);
    } // namespace detail

} // namespace fm::ecs
