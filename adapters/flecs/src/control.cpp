#include "fm/ecs/control.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <variant>

#include "fm/ecs/commands.hpp"
#include "fm/presets.hpp"
#include "stage.hpp"

namespace fm::ecs
{

    // Virtual, so that what a Control in another DLL asks for is code of the one that has the flight
    // module: nothing of the caller is left in the queue, or runs on the world.
    struct Control::Data
    {
        struct Pending
        {
            std::function<CommandResult(flecs::world&)> command;
            std::promise<CommandResult> answer;
        };
        OrderBook book; // the runways and events, with a lock of its own
        std::mutex mutex;
        bool connected = true;
        std::shared_ptr<const ControlStatus> status = std::make_shared<ControlStatus>();
        std::vector<Pending> pending;

        Data() = default;
        Data(const Data&) = delete;
        Data& operator=(const Data&) = delete;
        virtual ~Data() = default;

        virtual bool is_connected();
        virtual std::shared_ptr<const ControlStatus> last_status();
        virtual std::vector<OrderEvent> events(std::uint64_t after);
        virtual std::vector<NamedRunway> runways();
        virtual std::future<CommandResult> run(std::function<CommandResult(flecs::world&)> command);
        virtual std::future<CommandResult> order(flecs::entity_t e, std::vector<OrderForm> orders, bool append);
        virtual std::future<CommandResult> cancel_orders(flecs::entity_t id);
        virtual std::future<CommandResult> form_up(flecs::entity_t leader, std::vector<flecs::entity_t> wingmen, FormationShape shape, double spacing);
        virtual std::future<CommandResult> command(std::string text);
        virtual std::future<CommandResult> enable_autopilot(flecs::entity_t id, std::string type, double delay);
        virtual std::future<CommandResult> disable_autopilot(flecs::entity_t id);
        virtual std::future<CommandResult> pause(flecs::entity_t id, bool paused);
        virtual std::future<CommandResult> pause_all(bool paused);
        virtual std::future<CommandResult> identify(flecs::entity_t id);
    };

    // Goes with the world or the module, while Controls may stay.
    struct ControlHub::Owner
    {
        std::shared_ptr<Control::Data> data = std::make_shared<Control::Data>();

        Owner() = default;
        Owner(const Owner&) = delete;
        Owner& operator=(const Owner&) = delete;
        ~Owner()
        {
            std::vector<Control::Data::Pending> pending;
            {
                const std::lock_guard lock(data->mutex);
                data->connected = false;
                data->status = std::make_shared<ControlStatus>();
                pending.swap(data->pending);
            }
            for (Control::Data::Pending& p : pending)
            {
                p.answer.set_value({ false, "not carried out, the flight module was unloaded" });
            }
        }
    };

    namespace
    {
        std::shared_ptr<Control::Data> data_of(const flecs::world& world)
        {
            // Asks for the module first: using the component of a module that is not loaded would
            // register it outside of the module.
            const ControlHub* hub = module_entity(world) ? world.try_get<ControlHub>() : nullptr;
            return hub && hub->owner ? hub->owner->data : nullptr;
        }

        // --- Status ------------------------------------------------------------------------

        void describe_flight(const GeoProjection* projection, const FlightAgent& agent, AircraftStatus& a)
        {
            const FlightState& s = agent.state();
            a.flight_ai = true;
            a.kind = agent.kind();
            a.type = agent.fixed_wing() ? agent.fixed_wing()->params().name : agent.rotorcraft() ? agent.rotorcraft()->params().name
                                                                                                 : agent.ship()->params().name;
            a.mode = agent.mode();
            a.phase = s.phase;
            a.on_ground = s.on_ground;
            a.position.altitude = s.position.z;
            double heading = s.attitude.heading;
            if (projection)
            {
                a.position = projection->to_geo(s.position);
                heading -= projection->convergence(a.position);
            }
            a.heading = rad2deg(wrap_2pi(heading));
            a.height = s.height_above_terrain;
            a.airspeed = s.airspeed;
            a.ground_speed = s.ground_speed;
            a.vertical_speed = s.vertical_speed;
            a.fuel = s.fuel;
        }

        // What the game tells of an entity without a flight AI.
        void describe_transform(flecs::entity e, const WorldFrame& frame, const TransformBinding* binding, AircraftStatus& a)
        {
            const std::optional<GeoPose> pose = binding && binding->read ? binding->read(e) : std::nullopt;
            if (!pose)
            {
                return;
            }
            a.position = { pose->latitude, pose->longitude, pose->altitude };
            a.heading = pose->yaw;
            if (const TerrainHeight* t = e.try_get<TerrainHeight>())
            {
                a.height = pose->altitude - frame.height_to_enu(t->value);
            }
            else if (const HeightAboveGround* h = e.try_get<HeightAboveGround>())
            {
                a.height = h->value / frame.units_per_meter;
            }
        }

        void publish(const flecs::world& world, Control::Data& data)
        {
            std::shared_ptr<const ControlStatus> status = detail::take_status(world);
            const std::lock_guard lock(data.mutex);
            data.status.swap(status); // the old one is freed after the lock
        }

        // --- Commands ----------------------------------------------------------------------

        void carry_out_commands(flecs::world world)
        {
            const std::shared_ptr<Control::Data> data = data_of(world);
            if (!data)
            {
                return;
            }
            std::vector<Control::Data::Pending> pending;
            {
                const std::lock_guard lock(data->mutex);
                pending.swap(data->pending);
            }
            for (Control::Data::Pending& p : pending)
            {
                p.answer.set_value(p.command(world));
            }
        }

        CommandResult failed(std::string why)
        {
            return { false, std::move(why) };
        }

        const char* const kNoEntity = "the entity does not exist";
        const char* const kNotConnected = "not connected, the flight module is not loaded";
    } // namespace

    const AircraftStatus* ControlStatus::find(flecs::entity_t id) const
    {
        const auto found = std::lower_bound(aircraft.begin(), aircraft.end(), id, [](const AircraftStatus& a, flecs::entity_t wanted) { return a.id < wanted; });
        return found != aircraft.end() && found->id == id ? &*found : nullptr;
    }

    CommandResult order_forms(flecs::entity e, const std::vector<OrderForm>& forms, bool append)
    {
        if (!e || !e.is_alive())
        {
            return failed(kNoEntity);
        }
        if (forms.empty())
        {
            return failed("no orders given");
        }
        const flecs::world world = e.world();
        if (!geo(world))
        {
            return failed("no orders without a geodetic origin, call connect() first");
        }
        std::vector<Order> orders;
        for (const OrderForm& form : forms)
        {
            std::string error;
            std::optional<Order> order = make_order(world, form, &error);
            if (!order)
            {
                return failed(std::move(error));
            }
            orders.push_back(std::move(*order));
        }
        if (std::string error = give_orders(e, std::move(orders), append); !error.empty())
        {
            return failed(std::move(error));
        }
        const bool waits = !e.has<FlightController>() && !e.has<Autopilot>();
        return { true, waits ? "OK, but it has neither a flight AI nor the autopilot: the orders wait for one" : "OK" };
    }

    CommandResult order_formation(flecs::entity leader, const std::vector<flecs::entity>& wingmen, FormationShape shape, double spacing)
    {
        if (wingmen.empty())
        {
            return failed("no wingmen given");
        }
        std::string errors;
        int number = 1;
        for (const flecs::entity& e : wingmen)
        {
            const std::string error = give_orders(e, { Formation { leader, shape, number++, spacing } });
            if (!error.empty())
            {
                errors += (errors.empty() ? "" : "; ") + display_name(e) + ": " + error;
            }
        }
        return errors.empty() ? CommandResult { true, "OK" } : failed(std::move(errors));
    }

    Control::Control(std::shared_ptr<Data> data)
        : data_(std::move(data))
    {
    }

    // --- In the DLL of the flight module -------------------------------------------------------

    bool Control::Data::is_connected()
    {
        const std::lock_guard lock(mutex);
        return connected;
    }

    std::shared_ptr<const ControlStatus> Control::Data::last_status()
    {
        const std::lock_guard lock(mutex);
        return status;
    }

    std::vector<OrderEvent> Control::Data::events(std::uint64_t after)
    {
        return detail::order_events(book, after);
    }

    std::vector<NamedRunway> Control::Data::runways()
    {
        return detail::runways(book);
    }

    std::future<CommandResult> Control::Data::run(std::function<CommandResult(flecs::world&)> command)
    {
        std::promise<CommandResult> answer;
        std::future<CommandResult> future = answer.get_future();
        if (command)
        {
            const std::lock_guard lock(mutex);
            if (connected)
            {
                pending.push_back({ std::move(command), std::move(answer) });
                return future;
            }
        }
        answer.set_value(failed(command ? kNotConnected : "no command given"));
        return future;
    }

    std::future<CommandResult> Control::Data::order(flecs::entity_t e, std::vector<OrderForm> orders, bool append)
    {
        return run([e, orders = std::move(orders), append](flecs::world& world) { return order_forms(flecs::entity(world, e), orders, append); });
    }

    std::future<CommandResult> Control::Data::cancel_orders(flecs::entity_t id)
    {
        return run([id](flecs::world& world) {
            const flecs::entity e(world, id);
            if (!e || !e.is_alive())
            {
                return failed(kNoEntity);
            }
            ecs::cancel_orders(e);
            return CommandResult { true, "OK" };
        });
    }

    std::future<CommandResult> Control::Data::form_up(flecs::entity_t leader, std::vector<flecs::entity_t> wingmen, FormationShape shape, double spacing)
    {
        return run([=, wingmen = std::move(wingmen)](flecs::world& world) {
            std::vector<flecs::entity> entities;
            for (const flecs::entity_t id : wingmen)
            {
                entities.emplace_back(world, id);
            }
            return order_formation(flecs::entity(world, leader), entities, shape, spacing);
        });
    }

    std::future<CommandResult> Control::Data::command(std::string text)
    {
        return run([text = std::move(text)](flecs::world& world) {
            std::string answer = ecs::command(world, text);
            const bool ok = answer.starts_with("OK");
            return CommandResult { ok, std::move(answer) };
        });
    }

    std::future<CommandResult> Control::Data::enable_autopilot(flecs::entity_t id, std::string type, double delay)
    {
        return run([id, type = std::move(type), delay](flecs::world& world) {
            const flecs::entity e(world, id);
            const std::optional<VehicleParams> params = presets::find(type);
            if (!params)
            {
                return failed("no aircraft type called '" + type + "'");
            }
            if (const char* why = detail::autopilot_problem(e, delay))
            {
                return failed(why);
            }
            ecs::enable_autopilot(e, *params, delay);
            return CommandResult { true, "OK" };
        });
    }

    std::future<CommandResult> Control::Data::disable_autopilot(flecs::entity_t id)
    {
        return run([id](flecs::world& world) {
            const flecs::entity e(world, id);
            if (!e || !e.is_alive())
            {
                return failed(kNoEntity);
            }
            ecs::disable_autopilot(e);
            return CommandResult { true, "OK" };
        });
    }

    std::future<CommandResult> Control::Data::pause(flecs::entity_t id, bool paused)
    {
        return run([id, paused](flecs::world& world) {
            const flecs::entity e(world, id);
            if (!e || !e.is_alive())
            {
                return failed(kNoEntity);
            }
            paused ? ecs::pause(e) : ecs::resume(e);
            return CommandResult { true, "OK" };
        });
    }

    std::future<CommandResult> Control::Data::pause_all(bool paused)
    {
        return run([paused](flecs::world& world) {
            set_paused(world, paused);
            return CommandResult { true, "OK" };
        });
    }

    std::future<CommandResult> Control::Data::identify(flecs::entity_t id)
    {
        return run([id](flecs::world& world) {
            const flecs::entity e(world, id);
            return e && e.is_alive() ? CommandResult { detail::is_vehicle(e), display_name(e) } : failed("");
        });
    }

    // --- In whichever DLL ----------------------------------------------------------------------

    namespace
    {
        std::future<CommandResult> not_connected()
        {
            std::promise<CommandResult> answer;
            answer.set_value(failed(kNotConnected));
            return answer.get_future();
        }
    } // namespace

    bool Control::connected() const
    {
        return data_ && data_->is_connected();
    }

    std::shared_ptr<const ControlStatus> Control::status() const
    {
        return data_ ? data_->last_status() : std::make_shared<ControlStatus>();
    }

    std::vector<OrderEvent> Control::events(std::uint64_t after) const
    {
        return data_ ? data_->events(after) : std::vector<OrderEvent> {};
    }

    std::vector<NamedRunway> Control::runways() const
    {
        return data_ ? data_->runways() : std::vector<NamedRunway> {};
    }

    std::future<CommandResult> Control::run(std::function<CommandResult(flecs::world&)> command) const
    {
        return data_ ? data_->run(std::move(command)) : not_connected();
    }

    std::future<CommandResult> Control::order(flecs::entity_t e, std::vector<OrderForm> orders) const
    {
        return data_ ? data_->order(e, std::move(orders), false) : not_connected();
    }

    std::future<CommandResult> Control::then(flecs::entity_t e, std::vector<OrderForm> orders) const
    {
        return data_ ? data_->order(e, std::move(orders), true) : not_connected();
    }

    std::future<CommandResult> Control::cancel_orders(flecs::entity_t id) const
    {
        return data_ ? data_->cancel_orders(id) : not_connected();
    }

    std::future<CommandResult> Control::form_up(flecs::entity_t leader, std::vector<flecs::entity_t> wingmen, FormationShape shape, double spacing) const
    {
        return data_ ? data_->form_up(leader, std::move(wingmen), shape, spacing) : not_connected();
    }

    std::future<CommandResult> Control::command(std::string text) const
    {
        return data_ ? data_->command(std::move(text)) : not_connected();
    }

    std::future<CommandResult> Control::enable_autopilot(flecs::entity_t id, std::string type, double delay) const
    {
        return data_ ? data_->enable_autopilot(id, std::move(type), delay) : not_connected();
    }

    std::future<CommandResult> Control::disable_autopilot(flecs::entity_t id) const
    {
        return data_ ? data_->disable_autopilot(id) : not_connected();
    }

    std::future<CommandResult> Control::pause(flecs::entity_t id, bool paused) const
    {
        return data_ ? data_->pause(id, paused) : not_connected();
    }

    std::future<CommandResult> Control::pause_all(bool paused) const
    {
        return data_ ? data_->pause_all(paused) : not_connected();
    }

    std::future<CommandResult> Control::identify(flecs::entity_t id) const
    {
        return data_ ? data_->identify(id) : not_connected();
    }

    Control control(const flecs::world& world)
    {
        const std::shared_ptr<Control::Data> data = data_of(world);
        if (!data)
        {
            return {};
        }
        if (data.use_count() <= 2) // the hub's and this one: nobody was watching
        {
            publish(world, *data);
        }
        return Control(data);
    }

    namespace detail
    {
        std::shared_ptr<const ControlStatus> take_status(const flecs::world& world)
        {
            auto status = std::make_shared<ControlStatus>();
            status->time = world.get_info()->world_time_total;
            status->paused = is_paused(world);
            const GeoProjection* projection = geo(world);
            const WorldFrame& world_frame = frame(world);
            const TransformBinding* binding = world.try_get<TransformBinding>();

            std::unordered_map<flecs::entity_t, std::size_t> places;
            const auto add = [&](flecs::entity e) -> AircraftStatus& {
                places.emplace(e.id(), status->aircraft.size());
                AircraftStatus& a = status->aircraft.emplace_back();
                a.id = e.id();
                a.name = display_name(e);
                a.callsign = callsign(e);
                a.paused = e.has<Paused>();
                if (const Autopilot* ap = e.try_get<Autopilot>())
                {
                    a.autopilot = AutopilotState::Standby;
                    a.kind = static_cast<VehicleKind>(ap->params.index());
                    a.type = std::visit([](const auto& params) { return params.name; }, ap->params);
                    a.on_ground = ap->parked;
                    a.fuel = ap->fuel;
                    if (ap->has_velocity)
                    {
                        a.ground_speed = ap->velocity.xy().length();
                        a.vertical_speed = ap->velocity.z;
                    }
                }
                const FlightController* fc = e.try_get<FlightController>();
                if (fc && fc->agent)
                {
                    a.autopilot = a.autopilot == AutopilotState::Off ? AutopilotState::Off : AutopilotState::Engaged;
                    describe_flight(projection, *fc->agent, a);
                }
                else
                {
                    describe_transform(e, world_frame, binding, a);
                }
                return a;
            };

            world.each([&](flecs::entity e, const FlightController&) {
                if (!e.has(flecs::Prefab))
                {
                    add(e);
                }
            });
            world.each([&](flecs::entity e, const Autopilot&) {
                if (!e.has<FlightController>() && !e.has(flecs::Prefab))
                {
                    add(e);
                }
            });
            detail::each_with_orders(world, [&](flecs::entity e, const std::deque<Order>& orders) {
                const auto found = places.find(e.id());
                AircraftStatus& a = found != places.end() ? status->aircraft[found->second] : add(e);
                a.orders.reserve(orders.size());
                for (const Order& order : orders)
                {
                    a.orders.push_back(to_string(order));
                }
            });
            std::sort(status->aircraft.begin(), status->aircraft.end(), [](const AircraftStatus& a, const AircraftStatus& b) { return a.id < b.id; });
            return status;
        }

        void register_control(flecs::world& world)
        {
            world.component<ControlHub>();
            if (!world.try_get<ControlHub>())
            {
                ControlHub hub { std::make_shared<ControlHub::Owner>() };
                if (const OrderBook* book = world.try_get<OrderBook>())
                {
                    hub.owner->data->book = *book;
                }
                world.set<ControlHub>(std::move(hub));
            }
            // What the commands change is declared, so that the systems after it see it.
            world.system("ControlSystem")
                .kind(flecs::OnUpdate)
                .with<Autopilot>()
                .write()
                .with<FlightController>()
                .write()
                .with<Paused>()
                .write()
                .immediate()
                .run([](flecs::iter& it) {
                    // Commands build on each other (the autopilot on, then orders).
                    detail::change_at_once(it.world(), carry_out_commands);
                    while (it.next())
                    {
                    }
                });
            world.system("StatusSystem")
                .kind(flecs::PostUpdate)
                .with<Autopilot>()
                .read()
                .with<FlightController>()
                .read()
                .run([](flecs::iter& it) {
                    if (const std::shared_ptr<Control::Data> data = data_of(it.world()); data && data.use_count() > 2)
                    {
                        publish(it.world(), *data);
                    }
                    while (it.next())
                    {
                    }
                });
        }
    } // namespace detail

} // namespace fm::ecs
