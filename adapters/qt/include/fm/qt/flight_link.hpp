// FlightLink: what the widgets of this folder share, the connection to a world's flight model.
// It polls the status, sends commands and reports their answers, all through fm::ecs::Control.
//
//   auto* link = new fm::qt::FlightLink(parent);           // GUI thread
//   link->setControl(fm::ecs::control(world));             // on the world's thread, after connect()
//
//   auto* panel = new fm::qt::FlightPanel(link);           // fm/qt/flight_panel.hpp
//   auto* menu = new fm::qt::FlightMenu(link, parent);     // fm/qt/flight_menu.hpp
//
// Rules:
//  - setControl() and clearControl() can be called on any thread, everything else on the GUI's.
//  - Before the flight module's DLL goes: clearControl(), on any thread. When it returns, the link
//    holds nothing of the module any more. If the widgets are in that DLL too, delete them first.
//  - Commands are answered after the world's next frame: answered() is emitted later, never from
//    inside the call.
// The headers of this folder include neither Flecs nor the flight module.
#pragma once

#include <memory>
#include <vector>

#include <QObject>
#include <QString>
#include <QVector>

namespace fm::ecs
{
    class Control;
    enum class FormationShape;
    struct AircraftStatus;
    struct ControlStatus;
    struct NamedRunway;
    struct OrderEvent;
    struct OrderForm;
} // namespace fm::ecs

namespace fm::qt
{

    // Ids as flecs::entity::id() gives them.
    using EntityIds = QVector<qulonglong>;

    class FlightLink : public QObject
    {
        Q_OBJECT

    public:
        explicit FlightLink(QObject* parent = nullptr);
        ~FlightLink() override;

        // --- Any thread ----------------------------------------------------------------------

        // The world to show, instead of an earlier one.
        void setControl(const ecs::Control& control);
        void clearControl();

        // --- State, as of the last poll ------------------------------------------------------

        // How often the status is read; default 100 ms.
        void setInterval(int ms);
        bool connected() const;
        const ecs::ControlStatus& status() const;
        // nullptr when it is not in the list: no flight AI, no autopilot and no orders.
        const ecs::AircraftStatus* find(qulonglong id) const;
        // The last 1000 events, oldest first.
        const std::vector<ecs::OrderEvent>& events() const;
        std::vector<ecs::NamedRunway> runways() const;

        // The name of any entity, "#612" while it is not known yet or has none: the world is asked
        // for one that is not in the list, statusChanged() follows.
        QString name(qulonglong id);
        // "Viper-1", "Viper-1, Viper-2" or "5 aircraft".
        QString names(const EntityIds& ids);
        // Whether it is known to be nothing that can fly or drive: no game transform, or it is gone.
        bool isNoVehicle(qulonglong id);

        // --- Commands ------------------------------------------------------------------------
        // To all of `ids`. They return the number answered() has.

        int order(const EntityIds& ids, const std::vector<ecs::OrderForm>& forms, bool append = false);
        int cancelOrders(const EntityIds& ids);
        int formUp(qulonglong leader, const EntityIds& wingmen, ecs::FormationShape shape, double spacing = 0.0);
        // `type`: see ecs::vehicle_types(); empty = the one it had, or by its name.
        int enableAutopilot(const EntityIds& ids, const QString& type = QString(), double delay = 2.0);
        int disableAutopilot(const EntityIds& ids);
        int pause(const EntityIds& ids, bool paused);
        int pauseAll(bool paused);
        // A text command or script, see fm/ecs/commands.hpp.
        int command(const QString& text);
        // Commands without an answer yet.
        int pending() const;

    public Q_SLOTS:
        // Reads the state now, as the timer does.
        void poll();

    Q_SIGNALS:
        // Another world, or none: everything from before is gone. The first of its signals.
        void controlChanged();
        void statusChanged();
        void eventsChanged();
        void connectedChanged(bool connected);
        // `what`: "Viper-1: Land Izmir"; `text`: "OK ..." or what is wrong.
        void answered(int number, const QString& what, bool ok, const QString& text);

    private:
        struct Data;
        std::unique_ptr<Data> d;
    };

} // namespace fm::qt
