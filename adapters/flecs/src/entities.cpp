#include "fm/ecs/entities.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <functional>
#include <utility>

#include "fm/ecs/autopilot.hpp"
#include "fm/names.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr std::size_t kListed = 6; // candidates an error names

        // What a name may stand for.
        struct Candidate
        {
            flecs::entity entity;
            std::string name;
            std::string path; // with its parents
            bool aircraft = false;
        };

        std::string number_of(flecs::entity e)
        {
            return "#" + std::to_string(static_cast<std::uint32_t>(e.id())); // without its generation
        }

        std::string trimmed(std::string_view text)
        {
            constexpr const char* kSpace = " \t\r\n";
            const std::size_t begin = text.find_first_not_of(kSpace);
            return begin == std::string_view::npos ? std::string() : std::string(text.substr(begin, text.find_last_not_of(kSpace) - begin + 1));
        }

        // The entities with a flight AI, the autopilot or the game's transform, each once.
        std::vector<Candidate> candidates(const flecs::world& world, bool aircraft_only)
        {
            std::vector<Candidate> all;
            if (!module_entity(world))
            {
                return all;
            }
            const auto add = [&](flecs::entity e, bool aircraft) {
                if (!e.has(flecs::Prefab))
                {
                    const flecs::string_view name = e.name();
                    all.push_back({ e, name.length() ? name.c_str() : "", name.length() ? e.path("::", "").c_str() : "", aircraft });
                }
            };
            world.each([&](flecs::entity e, const FlightController&) { add(e, true); });
            world.each([&](flecs::entity e, const Autopilot&) {
                if (!e.has<FlightController>())
                {
                    add(e, true);
                }
            });
            const TransformBinding* binding = world.try_get<TransformBinding>();
            if (binding && binding->component && !aircraft_only)
            {
                world.each(binding->component, [&](flecs::entity e) {
                    if (!e.has<FlightController>() && !e.has<Autopilot>())
                    {
                        add(e, false);
                    }
                });
            }
            return all;
        }

        std::string several(const std::string& text, const std::vector<const Candidate*>& found)
        {
            std::string error = "'" + text + "' fits several: ";
            for (std::size_t i = 0; i < std::min(found.size(), kListed); ++i)
            {
                error += (i ? ", " : "") + number_of(found[i]->entity) + (found[i]->name.empty() ? "" : " " + found[i]->name);
            }
            return found.size() > kListed ? error + " and " + std::to_string(found.size() - kListed) + " more" : error;
        }

        std::shared_ptr<std::map<std::string, CallSigns::Entry>> callsigns(const flecs::world& world)
        {
            // Asks for the module first: using the component of a module that is not loaded would
            // register it outside of the module.
            const CallSigns* signs = module_entity(world) ? world.try_get<CallSigns>() : nullptr;
            return signs ? signs->by_name : nullptr;
        }

        bool is_digit(char c)
        {
            return c >= '0' && c <= '9';
        }
        // "12" and "012" are 0012; "0012" is not 12.
        bool same_number(std::string_view digits, std::string_view wanted)
        {
            return digits.ends_with(wanted) && digits.substr(0, digits.size() - wanted.size()).find_first_not_of('0') == std::string_view::npos;
        }

        // By its exact path; not what belongs to Flecs or to the game's code.
        flecs::entity by_path(const flecs::world& world, const std::string& path)
        {
            // Flecs reads paths as names of C++ types too and gives up on these.
            int open = 0;
            for (const char c : path)
            {
                open += c == '<' ? 1 : c == '>' ? -1
                                                : 0;
                if (open < 0 || c == '\\')
                {
                    return {};
                }
            }
            const flecs::entity e = world.lookup(path.c_str());
            const bool code = e && (e.id() < EcsFirstUserEntityId || e.has<flecs::Component>() || e.has(flecs::Module) || e.has(flecs::System) || e.has(flecs::Prefab));
            return code ? flecs::entity() : e;
        }

        // Whether `name` begins with `wanted`, both normalized: "viper1" does not begin "viper12".
        bool begins(const std::string& name, const std::string& wanted)
        {
            return name.starts_with(wanted) && !(name.size() > wanted.size() && is_digit(wanted.back()) && is_digit(name[wanted.size()]));
        }

        // "viper*" and the like, on normalized names.
        bool fits_pattern(const std::string& name, std::string_view pattern)
        {
            std::size_t at = 0;
            bool first = true;
            for (;;)
            {
                const std::size_t star = pattern.find('*');
                const std::string part = normalized_name(pattern.substr(0, star));
                if (star == std::string_view::npos)
                {
                    return name.size() >= at + part.size() && name.ends_with(part);
                }
                const std::size_t found = name.find(part, at);
                if (found == std::string::npos || (first && found != 0))
                {
                    return false;
                }
                at = found + part.size();
                first = false;
                pattern.remove_prefix(star + 1);
            }
        }
    } // namespace

    std::string display_name(flecs::entity e)
    {
        if (e && e.is_alive())
        {
            const flecs::string_view name = e.name();
            if (name.length())
            {
                return name.c_str();
            }
        }
        return number_of(e);
    }

    flecs::entity find_entity(const flecs::world& world, std::string_view name, std::string* error)
    {
        const auto fail = [&](std::string why) {
            if (error)
            {
                *error = std::move(why);
            }
            return flecs::entity();
        };
        const std::string text = trimmed(name);
        const std::string wanted = normalized_name(text);
        if (text.starts_with('#'))
        {
            std::uint32_t id = 0;
            const auto [stop, problem] = std::from_chars(text.data() + 1, text.data() + text.size(), id);
            const flecs::entity e = problem == std::errc {} && stop == text.data() + text.size() && id ? world.get_alive(id) : flecs::entity();
            return e ? e : fail("no entity " + text);
        }
        if (text.empty())
        {
            return fail("no name given");
        }
        if (const std::vector<flecs::entity> own = called(world, text); own.size() == 1)
        {
            return own.front();
        }
        else if (own.size() > 1)
        {
            return fail("'" + text + "' stands for " + std::to_string(own.size()) + " entities");
        }

        const std::vector<Candidate> all = wanted.empty() ? std::vector<Candidate> {} : candidates(world, false);
        // From the best fit to the loosest one; the first that anything fits decides.
        const std::function<bool(const Candidate&)> fits[] = {
            [&](const Candidate& c) { return c.aircraft && c.name == text; },
            [&](const Candidate& c) { return c.aircraft && normalized_name(c.name) == wanted; },
            [&](const Candidate& c) { return c.name == text; },
            [&](const Candidate& c) { return normalized_name(c.name) == wanted; },
            [&](const Candidate& c) { return c.aircraft && begins(normalized_name(c.name), wanted); },
            [&](const Candidate& c) { return c.aircraft && detail::has_parts(c.path, text); },
            [&](const Candidate& c) { return begins(normalized_name(c.name), wanted); },
            [&](const Candidate& c) { return detail::has_parts(c.path, text); },
        };
        for (const auto& fit : fits)
        {
            std::vector<const Candidate*> found;
            for (const Candidate& c : all)
            {
                if (fit(c))
                {
                    found.push_back(&c);
                }
            }
            if (found.size() == 1)
            {
                return found.front()->entity;
            }
            if (!found.empty())
            {
                return fail(several(text, found));
            }
        }
        const flecs::entity e = by_path(world, text);
        return e ? e : fail("no entity called '" + text + "'");
    }

    std::vector<flecs::entity> find_entities(const flecs::world& world, const std::vector<std::string>& names, std::string* error)
    {
        std::vector<flecs::entity> all;
        const auto fail = [&](std::string why) {
            if (error)
            {
                *error = std::move(why);
            }
            return std::vector<flecs::entity> {};
        };
        const auto add = [&](flecs::entity e) {
            if (std::find(all.begin(), all.end(), e) == all.end())
            {
                all.push_back(e);
            }
        };
        if (names.empty())
        {
            return fail("no name given");
        }
        for (const std::string& name : names)
        {
            const std::string wanted = normalized_name(name);
            const bool everyone = wanted == "all";
            if (everyone || name.find('*') != std::string::npos)
            {
                std::vector<Candidate> found = candidates(world, everyone);
                std::erase_if(found, [&](const Candidate& c) { return !everyone && !fits_pattern(normalized_name(c.name), name); });
                if (found.empty())
                {
                    return fail(everyone ? "there are no aircraft" : "nothing is called '" + name + "'");
                }
                std::sort(found.begin(), found.end(), [](const Candidate& a, const Candidate& b) { return a.entity.id() < b.entity.id(); });
                for (const Candidate& c : found)
                {
                    add(c.entity);
                }
                continue;
            }
            const std::vector<flecs::entity> group = called(world, name);
            for (const flecs::entity e : group)
            {
                add(e);
            }
            if (group.empty())
            {
                std::string why;
                const flecs::entity e = find_entity(world, name, &why);
                if (!e)
                {
                    return fail(std::move(why));
                }
                add(e);
            }
        }
        return all;
    }

    std::string set_callsign(const flecs::world& world, std::string_view callsign, const std::vector<flecs::entity>& entities)
    {
        const auto signs = callsigns(world);
        if (!signs)
        {
            return "the flight module is not loaded";
        }
        const std::string key = normalized_name(callsign);
        if (key.empty() || key == "all" || callsign.find('*') != std::string_view::npos)
        {
            return "'" + std::string(callsign) + "' cannot be a call sign";
        }
        if (entities.empty())
        {
            signs->erase(key);
            return {};
        }
        CallSigns::Entry entry { trimmed(callsign), {} };
        for (const flecs::entity& e : entities)
        {
            if (!e || !e.is_alive())
            {
                return "the entity does not exist";
            }
            entry.entities.push_back(e.id());
        }
        for (const Candidate& c : candidates(world, true))
        {
            if (normalized_name(c.name) == key && (entities.size() > 1 || c.entity != entities.front()))
            {
                return "another aircraft is called '" + c.name + "'";
            }
        }
        (*signs)[key] = std::move(entry);
        return {};
    }

    std::string callsign(flecs::entity e)
    {
        const auto signs = e ? callsigns(e.world()) : nullptr;
        if (signs)
        {
            for (const auto& [key, entry] : *signs)
            {
                if (key != kSelected && entry.entities.size() == 1 && entry.entities.front() == e.id())
                {
                    return entry.text;
                }
            }
        }
        return {};
    }

    std::vector<flecs::entity> called(const flecs::world& world, std::string_view callsign)
    {
        std::vector<flecs::entity> all;
        const auto signs = callsigns(world);
        if (!signs || signs->empty())
        {
            return all;
        }
        const auto found = signs->find(normalized_name(callsign));
        if (found == signs->end())
        {
            return all;
        }
        for (const flecs::entity_t id : found->second.entities)
        {
            if (const flecs::entity e(world, id); e.is_alive())
            {
                all.push_back(e);
            }
        }
        return all;
    }

    namespace detail
    {
        void register_entities(flecs::world& world)
        {
            world.component<CallSigns>();
            if (!world.try_get<CallSigns>())
            {
                world.set<CallSigns>({ std::make_shared<std::map<std::string, CallSigns::Entry>>() });
            }
        }

        std::optional<GeoPoint> position_of(flecs::entity e)
        {
            const flecs::world world = e.world();
            const GeoProjection* projection = geo(world);
            if (!projection || !module_entity(world))
            {
                return std::nullopt;
            }
            if (const FlightController* fc = e.try_get<FlightController>(); fc && fc->agent)
            {
                return projection->to_geo(fc->agent->state().position);
            }
            if (const TrackedGeoPose* pose = e.try_get<TrackedGeoPose>())
            {
                return pose->position;
            }
            const TransformBinding* binding = world.try_get<TransformBinding>();
            const std::optional<GeoPose> pose = binding && binding->read ? binding->read(e) : std::nullopt;
            return pose ? std::optional<GeoPoint>({ pose->latitude, pose->longitude, pose->altitude }) : std::nullopt;
        }

        bool is_vehicle(flecs::entity e)
        {
            const TransformBinding* binding = e.world().try_get<TransformBinding>();
            return e.has<FlightController>() || e.has<Autopilot>() || (binding && binding->component && e.has(binding->component));
        }

        std::vector<std::string> pieces_of(std::string_view name)
        {
            std::vector<std::string> pieces;
            enum class Kind
            {
                None,
                Letters,
                Digits,
            } last = Kind::None;
            for (std::size_t i = 0; i < name.size();)
            {
                std::size_t size = 1;
                while (i + size < name.size() && (static_cast<unsigned char>(name[i + size]) & 0xC0) == 0x80)
                {
                    ++size; // the rest of a UTF-8 letter
                }
                const std::string letter = normalized_name(name.substr(i, size));
                i += size;
                const Kind kind = letter.empty() ? Kind::None : is_digit(letter.front()) ? Kind::Digits
                                                                                         : Kind::Letters;
                if (kind != Kind::None && kind != last)
                {
                    pieces.emplace_back();
                }
                if (kind != Kind::None)
                {
                    pieces.back() += letter;
                }
                last = kind;
            }
            return pieces;
        }

        bool has_parts(std::string_view name, std::string_view text)
        {
            const std::vector<std::string> pieces = pieces_of(name);
            const std::vector<std::string> wanted = pieces_of(text);
            std::size_t piece = 0;
            std::size_t at = 0; // in that piece
            for (const std::string& w : wanted)
            {
                for (;; ++piece, at = 0)
                {
                    if (piece == pieces.size())
                    {
                        return false;
                    }
                    if (is_digit(w.front()))
                    {
                        if (same_number(pieces[piece], w))
                        {
                            at = pieces[piece].size();
                            break;
                        }
                    }
                    else if (const std::size_t found = pieces[piece].find(w, at); found != std::string::npos)
                    {
                        at = found + w.size();
                        break;
                    }
                }
            }
            return !wanted.empty();
        }

        bool contains_parts(std::string_view name, std::string_view text)
        {
            const std::string whole = normalized_name(name);
            std::size_t at = 0;
            for (const std::string& w : pieces_of(text))
            {
                const std::size_t found = whole.find(w, at);
                if (found == std::string::npos)
                {
                    return false;
                }
                at = found + w.size();
            }
            return true;
        }
    } // namespace detail

} // namespace fm::ecs
