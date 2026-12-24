#include "fm/qt/flight_link.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <future>
#include <mutex>
#include <utility>

#include <QElapsedTimer>
#include <QHash>
#include <QSet>
#include <QStringList>
#include <QTimer>

#include "fm/ecs/control.hpp"
#include "text.hpp"

namespace fm::qt
{

    namespace
    {
        constexpr std::size_t kEvents = 1000;
        constexpr qint64 kNameAge = 2000; // ms until a name is asked for again

        using Answer = std::future<ecs::CommandResult>;

        struct Request
        {
            int number = 0;
            QString what;
            EntityIds ids;     // one for each answer, or none
            QStringList names; // of these
            std::vector<Answer> answers;
            qulonglong name_of = 0; // asks for a name: no command of the user
        };

        // A finished request.
        struct Reply
        {
            int number = 0;
            QString what;
            bool ok = false;
            QString text;
        };

        bool ready(const Answer& answer)
        {
            return !answer.valid() || answer.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        }

        ecs::CommandResult result_of(Answer& answer)
        {
            try
            {
                return answer.get();
            }
            catch (const std::exception&) // the world went away without an answer
            {
                return { false, "not carried out" };
            }
        }

        // One text for all: "OK", or what is wrong with whom.
        Reply reply_to(Request& request)
        {
            Reply reply { request.number, request.what, true, {} };
            QStringList texts;
            for (std::size_t i = 0; i < request.answers.size(); ++i)
            {
                const ecs::CommandResult result = result_of(request.answers[i]);
                const QString text = text_of(result.text);
                reply.ok = reply.ok && result.ok;
                const bool plain = result.ok && text == QLatin1String("OK");
                if (request.answers.size() == 1)
                {
                    reply.text = text;
                    return reply;
                }
                if (!plain)
                {
                    texts += request.names.value(static_cast<int>(i)) + QLatin1String(": ") + text;
                }
            }
            reply.text = texts.isEmpty() ? QString(QLatin1String("OK")) : texts.join(QLatin1String("; "));
            return reply;
        }
    } // namespace

    struct FlightLink::Data
    {
        // What other threads may change, or the module's code owns.
        mutable std::mutex mutex;
        ecs::Control control;
        std::vector<Request> pending;
        std::vector<Reply> dropped;
        bool replaced = false; // another control since the last poll
        // What `status` is a copy of. Kept, so that the next one has another address: neither the
        // game's time nor anything else in it has to change when an order is given.
        std::shared_ptr<const ecs::ControlStatus> shown;

        // The GUI thread's own copies.
        ecs::ControlStatus status;
        std::vector<ecs::OrderEvent> events;
        std::uint64_t last_event = 0;
        bool connected = false;
        int last_number = 0;
        struct Known
        {
            QString name;
            bool vehicle = true;
            qint64 at = 0; // of `clock`
        };
        QHash<qulonglong, Known> known;
        QSet<qulonglong> asked;
        QTimer timer;
        QElapsedTimer clock;

        // Sends `command` to each of the entities.
        template <typename Command>
        int send(const QString& what, const EntityIds& ids, const QStringList& names, const Command& command)
        {
            Request request;
            request.number = ++last_number;
            request.what = what;
            request.ids = ids;
            request.names = names;
            const std::lock_guard lock(mutex);
            for (const qulonglong id : ids)
            {
                request.answers.push_back(command(control, id));
            }
            if (ids.isEmpty())
            {
                request.answers.push_back(command(control, 0));
            }
            pending.push_back(std::move(request));
            return last_number;
        }
    };

    FlightLink::FlightLink(QObject* parent)
        : QObject(parent)
        , d(std::make_unique<Data>())
    {
        connect(&d->timer, &QTimer::timeout, this, &FlightLink::poll);
        d->timer.start(100);
        d->clock.start();
    }

    FlightLink::~FlightLink() = default;

    void FlightLink::setControl(const ecs::Control& control)
    {
        // Freed after the lock.
        ecs::Control old;
        std::shared_ptr<const ecs::ControlStatus> shown;
        std::vector<Request> pending;
        const std::lock_guard lock(d->mutex);
        old = std::exchange(d->control, control);
        shown.swap(d->shown);
        pending.swap(d->pending);
        for (const Request& r : pending)
        {
            if (!r.name_of)
            {
                d->dropped.push_back({ r.number, r.what, false, tr("not carried out, the flight model was disconnected") });
            }
        }
        d->replaced = true;
    }

    void FlightLink::clearControl()
    {
        setControl(ecs::Control());
    }

    void FlightLink::setInterval(int ms)
    {
        d->timer.setInterval(std::max(ms, 1));
    }

    bool FlightLink::connected() const
    {
        return d->connected;
    }

    const ecs::ControlStatus& FlightLink::status() const
    {
        return d->status;
    }

    const ecs::AircraftStatus* FlightLink::find(qulonglong id) const
    {
        return d->status.find(id);
    }

    const std::vector<ecs::OrderEvent>& FlightLink::events() const
    {
        return d->events;
    }

    std::vector<ecs::NamedRunway> FlightLink::runways() const
    {
        const std::lock_guard lock(d->mutex);
        return d->control.runways();
    }

    int FlightLink::pending() const
    {
        const std::lock_guard lock(d->mutex);
        return static_cast<int>(std::count_if(d->pending.begin(), d->pending.end(), [](const Request& r) { return !r.name_of; }));
    }

    void FlightLink::poll()
    {
        std::vector<Reply> replies;
        bool replaced = false;
        bool connected = false;
        bool changed = false;
        bool news = false;
        {
            const std::lock_guard lock(d->mutex);
            replies.swap(d->dropped);
            replaced = std::exchange(d->replaced, false);
            if (replaced)
            {
                news = !d->events.empty();
                d->events.clear();
                d->last_event = 0;
                d->known.clear();
                d->asked.clear();
            }
            connected = d->control.connected();
            std::shared_ptr<const ecs::ControlStatus> now = d->control.status();
            changed = replaced || (connected ? now != d->shown : d->connected);
            if (changed)
            {
                d->status = *now;
                d->shown = connected ? std::move(now) : nullptr;
            }
            for (ecs::OrderEvent& e : d->control.events(d->last_event))
            {
                d->last_event = e.number;
                d->events.push_back(std::move(e));
                news = true;
            }
            if (d->events.size() > kEvents)
            {
                d->events.erase(d->events.begin(), d->events.end() - static_cast<std::ptrdiff_t>(kEvents));
            }
            for (auto r = d->pending.begin(); r != d->pending.end();)
            {
                if (!std::all_of(r->answers.begin(), r->answers.end(), ready))
                {
                    ++r;
                    continue;
                }
                if (r->name_of)
                {
                    // "+name" or "-name", see name().
                    const ecs::CommandResult result = result_of(r->answers.front());
                    d->asked.remove(r->name_of);
                    Data::Known learnt { number_of(r->name_of), false, d->clock.elapsed() };
                    if (result.ok)
                    {
                        learnt.name = text_of(result.text).mid(1);
                        learnt.vehicle = result.text.front() == '+';
                    }
                    const auto old = d->known.constFind(r->name_of);
                    changed = changed || old == d->known.constEnd() || old->name != learnt.name || old->vehicle != learnt.vehicle;
                    d->known.insert(r->name_of, learnt);
                }
                else
                {
                    replies.push_back(reply_to(*r));
                }
                r = d->pending.erase(r);
            }
        }
        // Without the lock: whoever listens may send commands.
        if (replaced)
        {
            Q_EMIT controlChanged();
        }
        if (connected != d->connected)
        {
            d->connected = connected;
            changed = true;
            Q_EMIT connectedChanged(connected);
        }
        if (changed)
        {
            Q_EMIT statusChanged();
        }
        if (news)
        {
            Q_EMIT eventsChanged();
        }
        for (const Reply& r : replies)
        {
            Q_EMIT answered(r.number, r.what, r.ok, r.text);
        }
    }

    // --- Names -----------------------------------------------------------------------------

    QString FlightLink::name(qulonglong id)
    {
        if (const ecs::AircraftStatus* a = find(id))
        {
            return name_of(*a);
        }
        const auto known = d->known.constFind(id);
        const bool fresh = known != d->known.constEnd() && d->clock.elapsed() - known->at < kNameAge;
        if (id && d->connected && !fresh && !d->asked.contains(id))
        {
            d->asked.insert(id);
            Request request;
            request.name_of = id;
            const std::lock_guard lock(d->mutex);
            request.answers.push_back(d->control.run([id](flecs::world& world) {
                const flecs::entity e(world, id);
                if (!e.is_alive())
                {
                    return ecs::CommandResult { false, "" };
                }
                return ecs::CommandResult { true, (ecs::detail::is_vehicle(e) ? "+" : "-") + ecs::display_name(e) };
            }));
            d->pending.push_back(std::move(request));
        }
        return known != d->known.constEnd() ? known->name : number_of(id);
    }

    QString FlightLink::names(const EntityIds& ids)
    {
        if (ids.size() > 3)
        {
            return tr("%1 aircraft").arg(ids.size());
        }
        QStringList all;
        for (const qulonglong id : ids)
        {
            all += name(id);
        }
        return all.join(QLatin1String(", "));
    }

    bool FlightLink::isNoVehicle(qulonglong id)
    {
        if (find(id))
        {
            return false;
        }
        name(id);
        const auto known = d->known.constFind(id);
        return known != d->known.constEnd() && !known->vehicle;
    }

    // --- Commands --------------------------------------------------------------------------

    namespace
    {
        QStringList names_for(FlightLink& link, const EntityIds& ids)
        {
            QStringList all;
            for (const qulonglong id : ids)
            {
                all += link.name(id);
            }
            return all;
        }
    } // namespace

    int FlightLink::order(const EntityIds& ids, const std::vector<ecs::OrderForm>& forms, bool append)
    {
        QStringList orders;
        for (const ecs::OrderForm& form : forms)
        {
            orders += text_of(form);
        }
        const QString what = names(ids) + (append ? QLatin1String(": then ") : QLatin1String(": ")) + orders.join(QLatin1String("; "));
        return d->send(what, ids, names_for(*this, ids), [&](const ecs::Control& control, qulonglong id) { return append ? control.then(id, forms) : control.order(id, forms); });
    }

    int FlightLink::cancelOrders(const EntityIds& ids)
    {
        return d->send(names(ids) + tr(": cancel orders"), ids, names_for(*this, ids), [](const ecs::Control& control, qulonglong id) { return control.cancel_orders(id); });
    }

    int FlightLink::formUp(qulonglong leader, const EntityIds& wingmen, ecs::FormationShape shape, double spacing)
    {
        std::vector<flecs::entity_t> ids(wingmen.begin(), wingmen.end());
        return d->send(tr("%1: form up behind %2").arg(names(wingmen), name(leader)), {}, {}, [&](const ecs::Control& control, qulonglong) { return control.form_up(leader, ids, shape, spacing); });
    }

    int FlightLink::enableAutopilot(const EntityIds& ids, const QString& type, double delay)
    {
        const QString what = names(ids) + tr(": autopilot on") + (type.isEmpty() ? QString() : QLatin1String(" (") + type + QLatin1Char(')'));
        const std::string name = type.toStdString();
        return d->send(what, ids, names_for(*this, ids), [&](const ecs::Control& control, qulonglong id) {
            // Only the text command knows types by an aircraft's name.
            return name.empty() ? control.command((number_of(id) + QLatin1String(" autopilot delay=") + QString::number(delay)).toStdString()) : control.enable_autopilot(id, name, delay);
        });
    }

    int FlightLink::disableAutopilot(const EntityIds& ids)
    {
        return d->send(names(ids) + tr(": autopilot off"), ids, names_for(*this, ids), [](const ecs::Control& control, qulonglong id) { return control.disable_autopilot(id); });
    }

    int FlightLink::pause(const EntityIds& ids, bool paused)
    {
        return d->send(names(ids) + (paused ? tr(": pause") : tr(": resume")), ids, names_for(*this, ids), [paused](const ecs::Control& control, qulonglong id) { return control.pause(id, paused); });
    }

    int FlightLink::pauseAll(bool paused)
    {
        return d->send(paused ? tr("Pause all") : tr("Resume all"), {}, {}, [paused](const ecs::Control& control, qulonglong) { return control.pause_all(paused); });
    }

    int FlightLink::command(const QString& text)
    {
        return d->send(text, {}, {}, [&](const ecs::Control& control, qulonglong) { return control.command(text.toStdString()); });
    }

} // namespace fm::qt
