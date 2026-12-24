#include "fm/ecs/commands.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "fm/ecs/control.hpp"
#include "fm/names.hpp"
#include "fm/presets.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr std::size_t kListed = 50; // aircraft `list` shows at most

        // --- Words ---------------------------------------------------------------------------

        struct Word
        {
            std::string text;
            bool quoted = false; // begins with a quote: never a command

            bool is(char c) const // a "," or ";" of its own
            {
                return !quoted && text.size() == 1 && text.front() == c;
            }
            // key=value: where the "=" is
            std::size_t assignment() const
            {
                const std::size_t at = quoted ? std::string::npos : text.find('=');
                return at == 0 ? std::string::npos : at;
            }
        };
        using Words = std::vector<Word>;

        bool digit(char c)
        {
            return c >= '0' && c <= '9';
        }

        // Appends the words of a line. False: a quote is not closed.
        bool split(std::string_view line, Words& words)
        {
            const auto space = [](char c) { return c == ' ' || c == '\t' || c == '\r'; };
            std::size_t i = 0;
            while (i < line.size())
            {
                if (space(line[i]))
                {
                    ++i;
                    continue;
                }
                if (line.substr(i, 2) == "//")
                {
                    break;
                }
                if (line[i] == ';' || line[i] == ',')
                {
                    words.push_back({ std::string(1, line[i++]), false });
                    continue;
                }
                Word word { {}, line[i] == '"' };
                for (; i < line.size() && !space(line[i]) && line[i] != ';'; ++i)
                {
                    if (line[i] == '"')
                    {
                        const std::size_t end = line.find('"', i + 1);
                        if (end == std::string_view::npos)
                        {
                            return false;
                        }
                        word.text += line.substr(i + 1, end - i - 1);
                        i = end;
                        continue;
                    }
                    // "40,3" stays together, to be refused as a number.
                    if (line[i] == ',' && !(i > 0 && digit(line[i - 1]) && i + 1 < line.size() && digit(line[i + 1])))
                    {
                        break;
                    }
                    word.text += line[i];
                }
                words.push_back(std::move(word));
            }
            return true;
        }

        std::string joined(const Words& words, std::size_t begin, std::size_t end)
        {
            std::string text;
            for (std::size_t i = begin; i < end; ++i)
            {
                text += (i > begin ? " " : "") + words[i].text;
            }
            return text;
        }

        std::vector<Words> parts(const Words& words, char separator)
        {
            std::vector<Words> all(1);
            for (const Word& w : words)
            {
                if (w.is(separator))
                {
                    all.emplace_back();
                }
                else
                {
                    all.back().push_back(w);
                }
            }
            std::erase_if(all, [](const Words& part) { return part.empty(); });
            return all;
        }

        std::vector<std::string> names(const Words& words)
        {
            std::vector<std::string> all;
            for (const Words& part : parts(words, ','))
            {
                all.push_back(joined(part, 0, part.size()));
            }
            return all;
        }

        // --- Answers -------------------------------------------------------------------------

        CommandResult ok(std::string text)
        {
            return { true, std::move(text) };
        }
        CommandResult failed(std::string text)
        {
            return { false, std::move(text) };
        }

        std::string fixed(double value, int digits)
        {
            char buffer[352]; // every double fits
            const auto [end, problem] = std::to_chars(buffer, buffer + sizeof buffer, value, std::chars_format::fixed, digits);
            return problem == std::errc {} ? std::string(buffer, end) : "?";
        }

        std::string number_of(flecs::entity_t id)
        {
            return "#" + std::to_string(static_cast<std::uint32_t>(id));
        }

        std::string names_of(const std::vector<flecs::entity>& entities)
        {
            if (entities.size() > 4)
            {
                return std::to_string(entities.size()) + " aircraft";
            }
            std::string text;
            for (const flecs::entity& e : entities)
            {
                text += (text.empty() ? "" : ", ") + display_name(e);
            }
            return text;
        }

        // --- Commands of the host ------------------------------------------------------------

        std::shared_ptr<CommandBook::Data> book_of(const flecs::world& world)
        {
            const CommandBook* book = module_entity(world) ? world.try_get<CommandBook>() : nullptr;
            return book ? book->data : nullptr;
        }

        // Copied: the command may add others.
        std::optional<HostCommand> find_host_command(const flecs::world& world, const Word& word)
        {
            const auto book = book_of(world);
            if (book && !word.quoted)
            {
                for (const HostCommand& c : book->commands)
                {
                    if (c.run && normalized_name(c.name) == normalized_name(word.text))
                    {
                        return c;
                    }
                }
            }
            return std::nullopt;
        }

        // --- What there is -------------------------------------------------------------------

        struct Verb
        {
            const char* name;
            const char* usage;
            const char* help;
        };
        // Without a name before them.
        constexpr Verb kGeneral[] = {
            { "help", "help [command]", "This list, or a command in detail." },
            { "list", "list [part of a name]", "The aircraft: number, name, what they do." },
            { "types", "types [part of a name]", "The aircraft types and their other names." },
            { "runways", "runways [part of a name]", "The runways." },
            { "select", "select <aircraft> | none", "Whom commands without a name are for." },
            { "spawn", "spawn <type> <name> <runway> [along=] [right=] | <latitude> <longitude> [altitude] [heading=] [speed=]", "A new aircraft: parked at a runway (m along it and right of it) or at a point (without an altitude: on the ground there)." },
        };
        // With one, or for the selected aircraft.
        constexpr Verb kForAircraft[] = {
            { "status", "<aircraft> [status]", "What it does, with all its orders." },
            { "then", "<aircraft> then <orders>", "Orders after the ones it has." },
            { "cancel", "<aircraft> cancel", "Drops its orders; it goes on with what it is doing." },
            { "autopilot", "<aircraft> autopilot [type] [delay=2] | off", "Takes over an aircraft of the game when it stands still for `delay` seconds. Without a type: the one it had, or by its name." },
            { "formup", "<leader> formup <wingmen> [shape] [spacing=]", "Wingmen into formation with the leader, in this order." },
            { "pause", "<aircraft> pause", "Freezes it." },
            { "resume", "<aircraft> resume", "Goes on." },
        };

        template <std::size_t N>
        const Verb* find_verb(const Verb (&verbs)[N], const Word& word)
        {
            const std::string wanted = word.quoted ? std::string() : normalized_name(word.text);
            const auto found = std::find_if(std::begin(verbs), std::end(verbs), [&](const Verb& v) { return wanted == v.name; });
            return found == std::end(verbs) ? nullptr : found;
        }
        // Does something to an aircraft.
        bool acts(const Word& word)
        {
            return !word.quoted && (find_verb(kForAircraft, word) || order_info(word.text));
        }

        std::string usage_of(const OrderInfo& info)
        {
            std::string text = info.name;
            for (const ParameterInfo& p : info.parameters)
            {
                text += p.required ? " <" + p.name + ">" : " [" + p.name + "]";
            }
            return text;
        }

        CommandResult help(const flecs::world& world, const Words& about)
        {
            if (about.size() > 1)
            {
                const OrderInfo* info = order_info(about[1].text);
                const Verb* general = find_verb(kGeneral, about[1]);
                const Verb* verb = general ? general : find_verb(kForAircraft, about[1]);
                if (verb)
                {
                    return ok(std::string(verb->usage) + "\n  " + verb->help);
                }
                if (!info)
                {
                    if (const std::optional<HostCommand> host = find_host_command(world, about[1]))
                    {
                        return ok(host->usage + "\n  " + host->help);
                    }
                    return failed("no command called '" + about[1].text + "', see help");
                }
                std::string text = usage_of(*info) + "\n  " + info->help;
                for (const ParameterInfo& p : info->parameters)
                {
                    text += "\n  " + p.name + (p.unit.empty() ? "" : " (" + p.unit + ")") + ": " + p.help;
                    for (std::size_t i = 0; i < p.choices.size(); ++i)
                    {
                        text += (i ? ", " : " One of ") + p.choices[i];
                    }
                    text += p.choices.empty() ? "" : ".";
                    text += p.default_value.empty() ? "" : " Default: " + p.default_value + ".";
                }
                return ok(text);
            }
            std::string text = "<aircraft> <order>; <order> ...   what the aircraft does, one after the other";
            for (const OrderInfo& info : order_catalogue())
            {
                text += "\n  " + usage_of(info) + "\n      " + info.help;
            }
            text += "\nOther commands:";
            for (const Verb& v : kForAircraft)
            {
                text += std::string("\n  ") + v.usage + "\n      " + v.help;
            }
            for (const Verb& v : kGeneral)
            {
                text += std::string("\n  ") + v.usage + "\n      " + v.help;
            }
            if (const auto book = book_of(world))
            {
                for (const HostCommand& c : book->commands)
                {
                    text += "\n  " + c.usage + "\n      " + c.help;
                }
            }
            text +=
                "\n  <call sign> = <aircraft> | none\n      A short name for one or several aircraft."
                "\nAircraft: the name or parts of it that fit only one, #number (see list), a call sign, viper* (all that begin so), all; several with commas."
                "\nValues in the order given, or as name=value. A runway, airport or entity can stand for latitude and longitude.";
            return ok(text);
        }

        std::string describe(const AircraftStatus& a, bool everything)
        {
            std::string text = number_of(a.id) + (a.name.starts_with('#') ? "" : " " + a.name);
            text += a.callsign.empty() ? "" : " (" + a.callsign + ")";
            text += a.type.empty() ? "" : ", " + a.type;
            if (a.flight_ai)
            {
                text += std::string(", ") + (a.on_ground ? to_string(a.phase) : to_string(a.mode)) + (a.autopilot == AutopilotState::Engaged ? ", autopilot" : "");
            }
            else
            {
                text += a.autopilot == AutopilotState::Standby ? ", flown by the game, autopilot standby" : ", no flight AI";
            }
            text += a.paused ? ", paused" : "";
            text += std::isfinite(a.position.altitude) ? ", " + fixed(a.position.altitude, 0) + " m" : "";
            text += std::isfinite(a.ground_speed) ? ", " + fixed(a.ground_speed, 0) + " m/s" : "";
            if (everything && std::isfinite(a.position.latitude))
            {
                text += ", at " + fixed(a.position.latitude, 5) + " " + fixed(a.position.longitude, 5) + ", heading " + fixed(a.heading, 0);
            }
            for (std::size_t i = 0; i < a.orders.size(); ++i)
            {
                if (i > 0 && !everything)
                {
                    text += " (" + std::to_string(a.orders.size() - 1) + " more)";
                    break;
                }
                text += (i ? "; " : ": ") + a.orders[i];
            }
            return text;
        }

        // The words after the command, to look for in names.
        std::string filter_of(const Words& words)
        {
            return joined(words, 1, words.size());
        }

        CommandResult list(const flecs::world& world, const std::string& filter)
        {
            const std::shared_ptr<const ControlStatus> status = detail::take_status(world);
            std::string lines;
            std::size_t count = 0;
            for (const AircraftStatus& a : status->aircraft)
            {
                if (detail::contains_parts(a.name, filter) || detail::contains_parts(a.callsign, filter) || detail::contains_parts(a.type, filter))
                {
                    lines += ++count <= kListed ? "\n" + describe(a, false) : "";
                }
            }
            if (count > kListed)
            {
                lines += "\n... and " + std::to_string(count - kListed) + " more: list <part of the name>";
            }
            return ok(std::to_string(count) + " aircraft" + lines);
        }

        CommandResult list_types(const std::string& filter)
        {
            std::string lines;
            std::size_t count = 0;
            for (const VehicleType& t : vehicle_types())
            {
                std::string others;
                for (const std::string& a : t.aircraft)
                {
                    others += (others.empty() ? "" : ", ") + a;
                }
                if (detail::contains_parts(t.name, filter) || detail::contains_parts(others, filter))
                {
                    lines += "\n" + t.name + (others.empty() ? "" : ": " + others);
                    ++count;
                }
            }
            return ok(std::to_string(count) + " types" + lines);
        }

        CommandResult list_runways(const flecs::world& world, const std::string& filter)
        {
            std::string lines;
            std::size_t count = 0;
            for (const NamedRunway& r : runways(world))
            {
                if (detail::contains_parts(r.name, filter))
                {
                    lines += "\n" + r.name + ": " + fixed(r.threshold.latitude, 5) + " " + fixed(r.threshold.longitude, 5) + ", " + fixed(r.threshold.altitude, 0) + " m, heading " + fixed(r.heading, 0) + (r.length > 0.0 ? ", length " + fixed(r.length, 0) + " m" : "");
                    ++count;
                }
            }
            return ok(std::to_string(count) + " runways" + lines);
        }

        // --- Values --------------------------------------------------------------------------

        struct Values
        {
            std::map<std::string, std::string> texts; // by parameter name
            std::optional<NamedRunway> runway;        // that stood for the point
            std::string error;
        };

        // The parameter called `key`, or the one whose name begins with it.
        const ParameterInfo* find_parameter(const std::vector<ParameterInfo>& parameters, const std::string& key)
        {
            const std::string wanted = normalized_name(key);
            const ParameterInfo* found = nullptr;
            for (const ParameterInfo& p : parameters)
            {
                const std::string name = normalized_name(p.name);
                if (name == wanted)
                {
                    return &p;
                }
                if (!wanted.empty() && name.starts_with(wanted))
                {
                    // "alt" is altitude, not altitude_ref; "s" could be several.
                    if (found && !name.starts_with(normalized_name(found->name)))
                    {
                        return nullptr;
                    }
                    found = found ? found : &p;
                }
            }
            return found;
        }

        // The values after `what`: in the order of its parameters, or name=value.
        Values read_values(const flecs::world& world, const std::string& what, const std::vector<ParameterInfo>& parameters, const Words& words)
        {
            Values values;
            const auto fail = [&](std::string why) {
                values.error = what + (what.empty() ? "" : ": ") + why;
                return values;
            };
            std::size_t i = 1;
            while (i < words.size())
            {
                const Word& w = words[i];
                if (w.is(','))
                {
                    ++i;
                    continue;
                }
                if (const std::size_t at = w.assignment(); at != std::string::npos)
                {
                    const std::string key = w.text.substr(0, at);
                    const ParameterInfo* p = find_parameter(parameters, key);
                    if (!p)
                    {
                        return fail("no value called '" + key + "', see help " + what);
                    }
                    if (!values.texts.emplace(p->name, w.text.substr(at + 1)).second)
                    {
                        return fail(p->name + " is given twice");
                    }
                    ++i;
                    continue;
                }
                const auto next = std::find_if(parameters.begin(), parameters.end(), [&](const ParameterInfo& p) { return !values.texts.contains(p.name); });
                if (next == parameters.end())
                {
                    return fail("'" + w.text + "' is one value too many");
                }
                const bool number = !w.quoted && w.text.find_first_not_of("+-.,0123456789") == std::string::npos;
                const bool place = next->name == "latitude" && !number;
                if (!place && next->kind != ParameterKind::Runway && next->kind != ParameterKind::Entity)
                {
                    values.texts[next->name] = w.text;
                    ++i;
                    continue;
                }
                // A name, maybe of several words: the longest one that is known.
                std::size_t end = i;
                while (end < words.size() && !words[end].is(',') && words[end].assignment() == std::string::npos)
                {
                    ++end;
                }
                const std::string longest = joined(words, i, end);
                std::string error;
                bool found = false;
                for (; end > i && !found; end -= found ? 0 : 1)
                {
                    const std::string name = joined(words, i, end);
                    if (next->kind != ParameterKind::Entity)
                    {
                        if (const std::optional<NamedRunway> r = find_runway(world, name))
                        {
                            found = true;
                            if (place)
                            {
                                values.runway = r;
                                values.texts["latitude"] = fixed(r->threshold.latitude, 9);
                                values.texts["longitude"] = fixed(r->threshold.longitude, 9);
                            }
                            else
                            {
                                values.texts[next->name] = name;
                            }
                            continue;
                        }
                    }
                    if (next->kind != ParameterKind::Runway)
                    {
                        std::string why;
                        const flecs::entity e = find_entity(world, name, &why);
                        const std::optional<GeoPoint> at = e && place ? detail::position_of(e) : std::nullopt;
                        if (e && place && !at)
                        {
                            why = "'" + name + "' has no position";
                        }
                        if (e && (at || !place))
                        {
                            found = true;
                            if (place)
                            {
                                values.texts["latitude"] = fixed(at->latitude, 9);
                                values.texts["longitude"] = fixed(at->longitude, 9);
                            }
                            else
                            {
                                values.texts[next->name] = number_of(e.id());
                            }
                            continue;
                        }
                        // The last one that fits too much says more than "no entity called".
                        error = error.empty() || why.find("fits several") != std::string::npos ? why : error;
                    }
                }
                if (!found)
                {
                    const bool fits_several = error.find("fits several") != std::string::npos;
                    return fail(place && !fits_several ? "no runway or entity called '" + longest + "'" : next->kind == ParameterKind::Entity || fits_several ? error
                                                                                                                                                              : "no runway called '" + longest + "'");
                }
                i = end;
            }
            return values;
        }

        // --- Aircraft of the game ------------------------------------------------------------

        // The type an entity's name tells: "Hurjet_Block2_0012" -> "hurjet"; empty = none.
        std::string type_in(const std::string& name)
        {
            const std::vector<std::string> pieces = detail::pieces_of(name);
            for (std::size_t length = std::min<std::size_t>(pieces.size(), 4); length > 0; --length)
            {
                for (std::size_t i = 0; i + length <= pieces.size(); ++i)
                {
                    std::string text;
                    for (std::size_t k = i; k < i + length; ++k)
                    {
                        text += pieces[k];
                    }
                    if (presets::find(text))
                    {
                        return text;
                    }
                }
            }
            return {};
        }

        // --- Commands for aircraft -----------------------------------------------------------

        // What one command does to each of its aircraft.
        struct Task
        {
            enum class Autopilot
            {
                Keep,
                On,
                Off,
            } autopilot = Autopilot::Keep;
            std::string type;            // empty = by its name
            std::optional<double> delay; // empty = as before, else 2 s
            std::optional<bool> pause;
            bool cancel = false;
            bool append = false;
            std::vector<Order> orders;
            std::string error;
        };

        void read_autopilot(Task& task, const Words& words)
        {
            task.autopilot = Task::Autopilot::On;
            Words type;
            for (std::size_t i = 1; i < words.size(); ++i)
            {
                const std::size_t at = words[i].assignment();
                if (at == std::string::npos)
                {
                    type.push_back(words[i]);
                    continue;
                }
                const std::string value = words[i].text.substr(at + 1);
                double delay = 0.0;
                const auto [stop, problem] = std::from_chars(value.data(), value.data() + value.size(), delay);
                if (normalized_name(words[i].text.substr(0, at)) != "delay" || problem != std::errc {} || stop != value.data() + value.size() || !(delay > 0.0) || !std::isfinite(delay))
                {
                    task.error = "autopilot: '" + words[i].text + "' is not understood, see help autopilot";
                    return;
                }
                task.delay = delay;
            }
            task.type = joined(type, 0, type.size());
            if (type.size() == 1 && normalized_name(task.type) == "off")
            {
                task.autopilot = Task::Autopilot::Off;
            }
            else if (!task.type.empty() && !presets::find(task.type))
            {
                task.error = "no aircraft type called '" + task.type + "', see types";
            }
        }

        Task read_task(const flecs::world& world, const Words& words)
        {
            Task task;
            for (Words part : parts(words, ';'))
            {
                if (normalized_name(part.front().text) == "then" && !part.front().quoted)
                {
                    task.append = task.append || task.orders.empty();
                    part.erase(part.begin());
                    if (part.empty())
                    {
                        task.error = "then what? See help then";
                        return task;
                    }
                }
                const Word& first = part.front();
                const std::string verb = first.quoted ? std::string() : normalized_name(first.text);
                if (const OrderInfo* info = first.quoted ? nullptr : order_info(first.text))
                {
                    Values values = read_values(world, info->name, info->parameters, part);
                    if (!values.error.empty())
                    {
                        task.error = std::move(values.error);
                        return task;
                    }
                    std::optional<Order> order = make_order(world, { info->name, std::move(values.texts) }, &task.error);
                    if (!order)
                    {
                        return task;
                    }
                    task.orders.push_back(std::move(*order));
                    continue;
                }
                if (verb == "autopilot")
                {
                    read_autopilot(task, part);
                }
                else if ((verb == "pause" || verb == "resume" || verb == "cancel") && part.size() == 1)
                {
                    task.cancel = task.cancel || verb == "cancel";
                    task.pause = verb == "cancel" ? task.pause : verb == "pause";
                }
                else if (find_verb(kForAircraft, first))
                {
                    task.error = "'" + joined(part, 0, part.size()) + "' does not go here, see help " + verb;
                }
                else
                {
                    task.error = "no command called '" + first.text + "', see help (commands for another aircraft go into a line of their own)";
                }
                if (!task.error.empty())
                {
                    return task;
                }
            }
            if (task.append && task.orders.empty())
            {
                task.error = "then what? See help then";
            }
            return task;
        }

        flecs::entity_t leader_of(const Order& order)
        {
            const Follow* follow = std::get_if<Follow>(&order);
            const Formation* formation = std::get_if<Formation>(&order);
            return follow ? follow->leader.id() : formation ? formation->leader.id()
                                                            : 0;
        }

        // What the autopilot of `e` is to be switched on with.
        struct Takeover
        {
            VehicleParams params;
            double delay = 0.0;
            std::string error;
        };

        Takeover takeover_of(const Task& task, flecs::entity e)
        {
            const Autopilot* had = e.try_get<Autopilot>();
            const std::string wanted = !task.type.empty() ? task.type : had ? std::string()
                                                                            : type_in(display_name(e));
            if (wanted.empty() && !had)
            {
                return { {}, 0.0, "its name tells no aircraft type, use autopilot <type>" };
            }
            Takeover takeover { wanted.empty() ? had->params : *presets::find(wanted), task.delay.value_or(had ? had->delay : Autopilot {}.delay), {} };
            const char* why = detail::autopilot_problem(e, takeover.delay);
            takeover.error = why ? why : "";
            return takeover;
        }

        // Returns what is wrong; `type`: the aircraft type the autopilot flies.
        std::string carry_out(const Task& task, flecs::entity e, std::string& type)
        {
            if (task.autopilot == Task::Autopilot::On)
            {
                const Takeover takeover = takeover_of(task, e);
                if (!takeover.error.empty())
                {
                    return takeover.error;
                }
                enable_autopilot(e, takeover.params, takeover.delay);
                type = std::visit([](const auto& p) { return p.name; }, takeover.params);
            }
            if (!task.orders.empty())
            {
                if (std::string why = give_orders(e, task.orders, task.append); !why.empty())
                {
                    return why;
                }
            }
            else if (task.cancel)
            {
                cancel_orders(e);
            }
            if (task.autopilot == Task::Autopilot::Off)
            {
                disable_autopilot(e);
            }
            if (task.pause)
            {
                *task.pause ? pause(e) : resume(e);
            }
            return {};
        }

        CommandResult carry_out(const flecs::world& world, std::vector<flecs::entity> targets, const Words& words)
        {
            const Task task = read_task(world, words);
            if (!task.error.empty())
            {
                return failed(task.error);
            }
            if (!task.orders.empty() && !geo(world))
            {
                return failed("no orders without a geodetic origin, call connect() first");
            }
            // "viper* follow viper 1": all the others.
            const std::string asked = names_of(targets);
            for (const Order& o : task.orders)
            {
                std::erase_if(targets, [&](const flecs::entity& e) { return e.id() == leader_of(o); });
            }
            if (targets.empty())
            {
                return failed(asked + ": following itself");
            }
            std::string errors;
            const auto complain = [&](const flecs::entity& e, const std::string& why) {
                if (!why.empty())
                {
                    errors += (errors.empty() ? "" : "; ") + display_name(e) + ": " + why;
                }
            };
            if (task.autopilot == Task::Autopilot::On)
            {
                // All or none: looked at before the first one is touched.
                for (const flecs::entity& e : targets)
                {
                    complain(e, takeover_of(task, e).error);
                }
                if (!errors.empty())
                {
                    return failed(std::move(errors));
                }
            }
            std::string type;
            bool waits = false;
            for (const flecs::entity& e : targets)
            {
                complain(e, carry_out(task, e, type));
                waits = waits || (!task.orders.empty() && task.autopilot != Task::Autopilot::On && !e.has<FlightController>() && !e.has<Autopilot>());
            }
            if (!errors.empty())
            {
                return failed(std::move(errors));
            }
            std::string done;
            const auto say = [&](const std::string& what) { done += (done.empty() ? "" : "; ") + what; };
            if (task.autopilot != Task::Autopilot::Keep)
            {
                say(task.autopilot == Task::Autopilot::Off ? "autopilot off" : "autopilot on" + (targets.size() == 1 || !task.type.empty() ? " as " + type : ""));
            }
            if (task.cancel && task.orders.empty())
            {
                say("orders cancelled");
            }
            if (task.pause)
            {
                say(*task.pause ? "paused" : "goes on");
            }
            for (std::size_t i = 0; i < task.orders.size(); ++i)
            {
                say((i == 0 && task.append ? "then " : "") + to_string(task.orders[i]));
            }
            return ok(names_of(targets) + ": " + done + (waits ? " (waits for a flight AI, see help autopilot)" : ""));
        }

        CommandResult show(const flecs::world& world, const std::vector<flecs::entity>& targets)
        {
            const std::shared_ptr<const ControlStatus> status = detail::take_status(world);
            std::string text;
            for (const flecs::entity& e : targets)
            {
                text += text.empty() ? "" : "\n";
                if (const AircraftStatus* a = status->find(e.id()))
                {
                    text += describe(*a, true);
                    continue;
                }
                const std::optional<GeoPoint> at = detail::position_of(e);
                text += number_of(e.id()) + " " + display_name(e) + ", no flight AI" + (at ? ", " + fixed(at->altitude, 0) + " m, at " + fixed(at->latitude, 5) + " " + fixed(at->longitude, 5) : "");
            }
            return ok(std::move(text));
        }

        CommandResult form_up(const flecs::world& world, const std::vector<flecs::entity>& leaders, Words words)
        {
            if (leaders.size() != 1)
            {
                return failed("formup needs one leader");
            }
            words.erase(words.begin());
            const OrderInfo& info = *order_info("Formation");
            std::vector<ParameterInfo> parameters;
            std::copy_if(info.parameters.begin(), info.parameters.end(), std::back_inserter(parameters), [](const ParameterInfo& p) { return p.name == "shape" || p.name == "spacing"; });
            Words assignments { { "formup", false } };
            Words wingmen;
            for (Word& w : words)
            {
                (w.assignment() == std::string::npos ? wingmen : assignments).push_back(std::move(w));
            }
            Values values = read_values(world, "formup", parameters, assignments);
            if (!values.error.empty())
            {
                return failed(std::move(values.error));
            }
            // The shape after the last name, maybe in two words.
            for (std::size_t n = std::min<std::size_t>(wingmen.size(), 2); n > 0 && !values.texts.contains("shape"); --n)
            {
                const std::string last = normalized_name(joined(wingmen, wingmen.size() - n, wingmen.size()));
                for (const std::string& shape : parameters.front().choices)
                {
                    if (normalized_name(shape) == last && !wingmen.back().quoted)
                    {
                        values.texts["shape"] = shape;
                        wingmen.resize(wingmen.size() - n);
                        break;
                    }
                }
            }
            values.texts["leader"] = number_of(leaders.front().id());
            std::string error;
            const std::optional<Order> order = make_order(world, { "Formation", values.texts }, &error);
            if (!order)
            {
                return failed(std::move(error));
            }
            std::vector<flecs::entity> all = find_entities(world, names(wingmen), &error);
            if (all.empty())
            {
                return failed(std::move(error));
            }
            std::erase(all, leaders.front());
            const Formation& formation = std::get<Formation>(*order);
            CommandResult result = order_formation(leaders.front(), all, formation.shape, formation.spacing);
            return result.ok ? ok(names_of(all) + ": " + to_string(*order)) : result;
        }

        // --- Other commands ------------------------------------------------------------------

        CommandResult select(const flecs::world& world, const Words& words)
        {
            Words rest(words.begin() + 1, words.end());
            if (rest.empty())
            {
                const std::vector<flecs::entity> now = called(world, kSelected);
                return ok(now.empty() ? "nobody is selected" : names_of(now) + " selected");
            }
            if (rest.size() == 1 && normalized_name(rest.front().text) == "none")
            {
                set_callsign(world, kSelected, {});
                return ok("nobody is selected");
            }
            std::string error;
            const std::vector<flecs::entity> all = find_entities(world, names(rest), &error);
            if (all.empty())
            {
                return failed(std::move(error));
            }
            set_callsign(world, kSelected, all);
            return ok(names_of(all) + " selected");
        }

        CommandResult name_callsign(const flecs::world& world, const Words& left, const Words& right)
        {
            const std::string text = joined(left, 0, left.size());
            for (const Word& w : left)
            {
                if (acts(w) || find_verb(kGeneral, w) || find_host_command(world, w))
                {
                    return failed("'" + w.text + "' is a command, it cannot be a call sign (values are given as name=value, without spaces)");
                }
            }
            std::vector<flecs::entity> all;
            if (!right.empty() && !(right.size() == 1 && normalized_name(right.front().text) == "none"))
            {
                std::string error;
                all = find_entities(world, names(right), &error);
                if (all.empty())
                {
                    return failed(std::move(error));
                }
            }
            if (std::string why = set_callsign(world, text, all); !why.empty())
            {
                return failed(std::move(why));
            }
            return ok(all.empty() ? text + " is free again" : text + " = " + names_of(all));
        }

        flecs::entity spawn_plain(flecs::world& world, const SpawnRequest& request, std::string& error)
        {
            const std::optional<VehicleParams> params = presets::find(request.type);
            const TransformBinding* binding = world.try_get<TransformBinding>();
            if (!params)
            {
                error = "no aircraft type called '" + request.type + "', see types";
                return {};
            }
            if (!binding || !binding->write)
            {
                error = "no game transform is bound, call connect() first";
                return {};
            }
            if (!std::isfinite(request.at.altitude))
            {
                error = "the height of the ground is not known there, give an altitude or a runway";
                return {};
            }
            const std::function<void(flecs::entity, const GeoPose&)> write = binding->write;
            const flecs::entity e = world.entity(request.name.c_str());
            e.remove<FollowLeader>();
            e.remove<FlightSequence>();
            cancel_orders(e);
            write(e, { request.at.latitude, request.at.longitude, request.at.altitude, 0.0, 0.0, request.heading });
            attach_geo(e, *params, request.at, request.heading, request.speed, request.on_ground);
            return e;
        }

        CommandResult spawn(const flecs::world& world, const Words& words)
        {
            static const std::vector<ParameterInfo> parameters = [] {
                std::vector<ParameterInfo> all;
                for (const char* name : { "type", "name", "latitude", "longitude", "altitude", "heading", "speed", "along", "right" })
                {
                    ParameterInfo p;
                    p.name = name;
                    all.push_back(std::move(p));
                }
                return all;
            }();
            const GeoProjection* projection = geo(world);
            if (!projection)
            {
                return failed("spawn needs a geodetic origin, call connect() first");
            }
            if (world.is_deferred())
            {
                return failed("spawn does not work inside a system, use Control::command()");
            }
            const Values values = read_values(world, "spawn", parameters, words);
            if (!values.error.empty())
            {
                return failed(values.error);
            }
            std::map<std::string, double> numbers;
            for (const auto& [name, text] : values.texts)
            {
                if (name == "type" || name == "name")
                {
                    continue;
                }
                const char* begin = text.data() + (text.starts_with('+') ? 1 : 0);
                double value = 0.0;
                const auto [stop, problem] = std::from_chars(begin, text.data() + text.size(), value);
                if (problem != std::errc {} || stop != text.data() + text.size() || !std::isfinite(value))
                {
                    return failed("spawn: " + name + ": '" + text + "' is not a number");
                }
                numbers[name] = value;
            }
            if (!values.texts.contains("name") || normalized_name(values.texts.at("name")).empty() || !numbers.contains("latitude") || !numbers.contains("longitude"))
            {
                return failed("spawn needs a type, a name and a place, see help spawn");
            }
            const auto number = [&](const char* name, double otherwise) {
                const auto found = numbers.find(name);
                return found == numbers.end() ? otherwise : found->second;
            };
            if (std::abs(number("latitude", 0.0)) > 90.0 || std::abs(number("longitude", 0.0)) > 180.0 || number("speed", 0.0) < 0.0)
            {
                return failed("spawn: the position or speed is out of range");
            }
            if (!values.runway && (numbers.contains("along") || numbers.contains("right")))
            {
                return failed("spawn: along and right are for a runway");
            }

            SpawnRequest request;
            request.type = values.texts.at("type");
            request.name = values.texts.at("name");
            // Not over something else of the game: a prefab, a system, a component.
            const bool usable = request.name.find_first_of("#*<>\\") == std::string::npos;
            const flecs::entity there = usable ? world.lookup(request.name.c_str()) : flecs::entity();
            if (!usable || (there && (there.has(flecs::Prefab) || !detail::is_vehicle(there))))
            {
                return failed("spawn: '" + request.name + (usable ? "' is something else already" : "' cannot be a name"));
            }
            request.on_ground = !numbers.contains("altitude");
            request.at = { number("latitude", 0.0), number("longitude", 0.0), number("altitude", kUnknown) };
            request.heading = number("heading", values.runway ? values.runway->heading : 0.0);
            request.speed = number("speed", 0.0);
            if (values.runway)
            {
                Vec3 at = projection->to_local(values.runway->threshold);
                const Vec2 dir = heading_vector(projection->grid_heading(deg2rad(values.runway->heading), at));
                const Vec2 moved = at.xy() + dir * number("along", 0.0) + right_of(dir) * number("right", 0.0);
                const GeoPoint point = projection->to_geo({ moved.x, moved.y, at.z });
                request.at = { point.latitude, point.longitude, number("altitude", values.runway->threshold.altitude) };
            }
            else if (request.on_ground)
            {
                request.at.altitude = detail::airfield_elevation(world, projection->to_local({ request.at.latitude, request.at.longitude, 0.0 })).value_or(kUnknown);
            }

            flecs::world mutable_world = world;
            const auto book = book_of(world);
            const SpawnFunction create = book && book->spawn ? book->spawn : SpawnFunction(spawn_plain);
            std::string error;
            const flecs::entity e = create(mutable_world, request, error);
            if (!e)
            {
                return failed("spawn: " + (error.empty() ? "'" + request.name + "' could not be created" : error));
            }
            return ok(number_of(e.id()) + " " + display_name(e) + ", " + request.type + (request.on_ground ? ", parked" : ", in the air") + (values.runway ? " at " + values.runway->name : ""));
        }

        CommandResult carry_out_line(const flecs::world& world, Words words)
        {
            // "h1 = hurjet 12", with or without the spaces.
            if (const std::size_t at = words.front().assignment(); at != std::string::npos)
            {
                const std::string left = words.front().text.substr(0, at);
                const std::string right = words.front().text.substr(at + 1);
                words.front().text = left;
                words.insert(words.begin() + 1, { "=" + right, false });
            }
            const auto equals = std::find_if(words.begin(), words.end(), [](const Word& w) { return !w.quoted && w.text.starts_with('='); });
            if (equals != words.end() && equals != words.begin())
            {
                Words right(equals, words.end());
                right.front().text.erase(0, 1);
                if (right.front().text.empty())
                {
                    right.erase(right.begin());
                }
                return name_callsign(world, Words(words.begin(), equals), right);
            }

            if (const Verb* verb = find_verb(kGeneral, words.front()))
            {
                const std::string_view name = verb->name;
                return name == "help" ? help(world, words) : name == "list" ? list(world, filter_of(words))
                    : name == "types"                                       ? list_types(filter_of(words))
                    : name == "runways"                                     ? list_runways(world, filter_of(words))
                    : name == "select"                                      ? select(world, words)
                                                                            : spawn(world, words);
            }

            if (const std::optional<HostCommand> host = find_host_command(world, words.front()))
            {
                flecs::world stage = world;
                const std::string answer = host->run(stage, filter_of(words));
                const bool worked = !answer.starts_with("[ERR]");
                const std::size_t text = answer.find_first_not_of(' ', !worked ? 5 : answer.starts_with("OK ") ? 3
                                                                                                               : 0);
                return { worked, text == std::string::npos ? std::string() : answer.substr(text) };
            }

            // Whom: up to the first word that is a command.
            const auto action = std::find_if(words.begin(), words.end(), acts);
            const Words whom(words.begin(), action);
            const Words what(action, words.end());
            std::string error;
            std::vector<flecs::entity> targets;
            if (whom.empty())
            {
                targets = called(world, kSelected);
                error = "for whom? Give a name before '" + what.front().text + "', or select one";
            }
            else
            {
                if (const auto end = std::find_if(whom.begin(), whom.end(), [](const Word& w) { return w.is(';'); }); end != whom.end())
                {
                    return failed("no command called '" + joined(whom, 0, static_cast<std::size_t>(end - whom.begin())) + "', see help");
                }
                targets = find_entities(world, names(whom), &error);
                if (what.empty() && targets.empty() && whom.size() == 1 && error.starts_with("no entity"))
                {
                    error = "no command or aircraft called '" + whom.front().text + "', see help";
                }
                else if (targets.empty() && whom.size() > 1 && error.starts_with("no entity") && what.empty())
                {
                    error += ", and no command in this line, see help";
                }
            }
            if (targets.empty())
            {
                return failed(std::move(error));
            }
            if (what.empty() || (what.size() == 1 && normalized_name(what.front().text) == "status"))
            {
                return show(world, targets);
            }
            return normalized_name(what.front().text) == "formup" ? form_up(world, targets, what) : carry_out(world, std::move(targets), what);
        }
    } // namespace

    std::string command(const flecs::world& world, std::string_view text)
    {
        if (!module_entity(world))
        {
            return "[ERR] the flight module is not loaded, call connect() first";
        }
        const bool script = text.find('\n') != std::string_view::npos;
        std::string answers;
        Words words;
        std::size_t number = 0; // of the line
        std::size_t begin = 0;  // of the command that `words` has: its line
        while (!text.empty())
        {
            const std::size_t end = std::min(text.find('\n'), text.size());
            const std::string_view line = text.substr(0, end);
            text.remove_prefix(std::min(end + 1, text.size()));
            ++number;
            begin = words.empty() ? number : begin;
            const bool closed = split(line, words);
            if (closed && (words.empty() || (words.back().is(';') && !text.empty())))
            {
                continue; // goes on in the next line
            }
            const CommandResult result = closed ? carry_out_line(world, std::exchange(words, {})) : failed("a \" is not closed");
            if (!result.ok)
            {
                return "[ERR] " + (script ? "line " + std::to_string(begin) + ": " : "") + result.text;
            }
            answers += (answers.empty() ? "OK " : "\nOK ") + result.text;
        }
        return answers.empty() ? "[ERR] no command given, see help" : answers;
    }

    void set_spawner(const flecs::world& world, SpawnFunction spawn)
    {
        if (const auto book = book_of(world))
        {
            book->spawn = std::move(spawn);
        }
    }

    void add_command(const flecs::world& world, HostCommand command)
    {
        if (const auto book = book_of(world))
        {
            std::erase_if(book->commands, [&](const HostCommand& c) { return normalized_name(c.name) == normalized_name(command.name); });
            book->commands.push_back(std::move(command));
        }
    }

    namespace detail
    {
        void register_commands(flecs::world& world)
        {
            world.component<CommandBook>();
            if (!world.try_get<CommandBook>())
            {
                world.set<CommandBook>({ std::make_shared<CommandBook::Data>() });
            }
        }
    } // namespace detail

} // namespace fm::ecs
