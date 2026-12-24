// The Qt widgets (adapters/qt) against a world, without a screen. Qt's headers come first and with
// their keywords, as in most programs.
#include <QAbstractItemModel>
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDialog>
#include <QElapsedTimer>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTableView>
#include <QThread>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "fm/ecs/control.hpp"
#include "fm/presets.hpp"
#include "fm/qt/flight_link.hpp"
#include "fm/qt/flight_menu.hpp"
#include "fm/qt/flight_panel.hpp"
#include "fm/qt/order_editor.hpp"
#include "game.hpp"
#include "qt/without_qt.hpp"

using namespace fm;
using namespace game;
using fm::qt::EntityIds;

namespace
{
    struct Answer
    {
        int number = 0;
        QString what;
        bool ok = false;
        QString text;
    };

    // A game with the link of its user interface, on one thread.
    struct Ui : Game
    {
        fm::qt::FlightLink link;
        std::vector<Answer> answers;

        Ui()
        {
            link.setInterval(1'000'000); // polled by frames()
            QObject::connect(&link, &fm::qt::FlightLink::answered, [this](int number, const QString& what, bool ok, const QString& text) { answers.push_back({ number, what, ok, text }); });
            link.setControl(ecs::control(world));
            frames(2);
        }
        ~Ui()
        {
            link.clearControl();
        }

        void frames(int n)
        {
            for (int i = 0; i < n; ++i)
            {
                world.progress(kFrame);
                link.poll();
                QApplication::processEvents();
            }
        }
        Answer answer(int number)
        {
            frames(2);
            for (const Answer& a : answers)
            {
                if (a.number == number)
                {
                    return a;
                }
            }
            CHECK(!"no answer");
            return {};
        }
        QStringList orders_of(flecs::entity e) const
        {
            QStringList all;
            const ecs::AircraftStatus* a = link.find(e.id());
            for (const std::string& o : a ? a->orders : std::vector<std::string> {})
            {
                all += QString::fromStdString(o);
            }
            return all;
        }
    };

    // "Land/Esenboga": the entry of a menu, by the texts on the way to it.
    QAction* entry(QMenu& menu, const QString& path)
    {
        QMenu* in = &menu;
        QAction* found = nullptr;
        for (const QString& part : path.split(QLatin1Char('/')))
        {
            found = nullptr;
            for (QAction* a : in ? in->actions() : QList<QAction*> {})
            {
                if (!found && a->text().startsWith(part))
                {
                    found = a;
                }
            }
            in = found ? found->menu() : nullptr;
        }
        return found;
    }
    bool pick(QMenu& menu, const QString& path)
    {
        QAction* a = entry(menu, path);
        if (!a || !a->isEnabled())
        {
            return false;
        }
        a->trigger();
        return true;
    }

    template <typename T>
    T* child(QWidget& parent, const char* name)
    {
        T* found = parent.findChild<T*>(QLatin1String(name));
        CHECK(found);
        return found;
    }
    QDialog* open_dialog(const char* name)
    {
        for (QWidget* w : QApplication::topLevelWidgets())
        {
            if (w->isVisible() && w->objectName() == QLatin1String(name))
            {
                return qobject_cast<QDialog*>(w);
            }
        }
        return nullptr;
    }
    QMessageBox* open_message()
    {
        for (QWidget* w : QApplication::topLevelWidgets())
        {
            if (auto* box = qobject_cast<QMessageBox*>(w); box && box->isVisible())
            {
                return box;
            }
        }
        return nullptr;
    }
} // namespace

TEST_CASE("qt: the module's headers are the same after Qt's")
{
    ecs::FlightTakeoff takeoff;
    const Layout other = layout_without_qt();
    CHECK(sizeof(takeoff) == other.takeoff);
    CHECK(sizeof(ecs::AircraftStatus) == other.status);
    CHECK(sizeof(flecs::entity) == other.entity);
    // Qt's keywords are back.
#if !defined(slots) || !defined(signals) || !defined(emit)
    CHECK(!"Qt's keywords are gone");
#endif
}

// --- FlightLink --------------------------------------------------------------------------------

TEST_CASE("qt link: status, commands and their answers")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    CHECK(ui.link.connected());
    CHECK(ui.link.find(viper.id()));
    CHECK(ui.link.runways().size() == 3);
    CHECK(ui.link.name(viper.id()) == QLatin1String("Viper 1"));

    const int number = ui.link.order({ viper.id() }, { { "Land", { { "runway", "Konya" } } } });
    CHECK(ui.link.pending() == 1);
    CHECK(ui.answers.empty());
    const Answer good = ui.answer(number);
    CHECK(good.ok);
    CHECK(good.what == QLatin1String("Viper 1: Land Konya"));
    CHECK(good.text == QLatin1String("OK"));
    CHECK(ui.link.pending() == 0);
    CHECK(ui.orders_of(viper).size() == 1);
    CHECK(ui.link.events().size() == 1);

    const Answer bad = ui.answer(ui.link.order({ viper.id() }, { { "Land", { { "runway", "Nowhere" } } } }));
    CHECK(!bad.ok);
    CHECK(bad.text.contains(QLatin1String("Nowhere")));
    CHECK(ui.orders_of(viper).size() == 1);

    CHECK(ui.answer(ui.link.order({ viper.id() }, { { "Loiter", {} } }, true)).ok);
    CHECK(ui.orders_of(viper).size() == 2);
    CHECK(ui.answer(ui.link.cancelOrders({ viper.id() })).ok);
    CHECK(ui.orders_of(viper).isEmpty());

    CHECK(ui.answer(ui.link.pause({ viper.id() }, true)).ok);
    CHECK(ui.link.find(viper.id())->paused);
    CHECK(ui.answer(ui.link.pause({ viper.id() }, false)).ok);
    CHECK(ui.answer(ui.link.pauseAll(true)).ok);
    CHECK(ui.link.status().paused);
    CHECK(ui.answer(ui.link.pauseAll(false)).ok);
    CHECK(!ui.link.status().paused);
    CHECK(ui.answer(ui.link.command(QLatin1String("viper 1 land esenboga"))).ok);
    CHECK(ui.orders_of(viper).first().contains(QLatin1String("Esenboga")));
}

TEST_CASE("qt link: a command for several says who has a problem")
{
    Ui ui;
    flecs::entity one = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    flecs::entity two = ui.flying("Viper 2", presets::fast_jet(), { 40.35, 32.55, 4000.0 }, 90.0, 200.0);
    flecs::entity three = ui.flying("Viper 3", presets::fast_jet(), { 40.40, 32.55, 4000.0 }, 90.0, 200.0);
    ui.frames(2);
    const Answer both = ui.answer(ui.link.order({ one.id(), two.id() }, { { "Hold", {} } }));
    CHECK(both.ok);
    CHECK(both.text == QLatin1String("OK"));
    CHECK(both.what == QLatin1String("Viper 1, Viper 2: Hold"));

    // Gone since the last look at the status.
    three.destruct();
    const Answer mixed = ui.answer(ui.link.order({ one.id(), three.id() }, { { "Loiter", {} } }));
    CHECK(!mixed.ok);
    CHECK(mixed.text.startsWith(QLatin1String("Viper 3: ")));
    CHECK(!mixed.text.contains(QLatin1String("Viper 1")));
    CHECK(ui.orders_of(one).first().startsWith(QLatin1String("Loiter")));

    CHECK(ui.answer(ui.link.formUp(one.id(), { two.id() }, ecs::FormationShape::Trail)).ok);
    CHECK(ui.orders_of(two).first().startsWith(QLatin1String("Formation")));
}

TEST_CASE("qt link: what changes while the game's time stands still")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    ui.world.set_time_scale(0.0f);
    ui.frames(2);
    CHECK(ui.answer(ui.link.order({ viper.id() }, { { "Land", { { "runway", "Konya" } } } })).ok);
    CHECK(ui.orders_of(viper).size() == 1);
    CHECK(ui.answer(ui.link.pause({ viper.id() }, true)).ok);
    CHECK(ui.link.find(viper.id())->paused);
}

TEST_CASE("qt link: an answer that takes its time")
{
    Ui ui;
    std::vector<flecs::entity> all;
    EntityIds ids;
    for (int i = 0; i < 4; ++i)
    {
        all.push_back(ui.flying(("Viper " + std::to_string(i)).c_str(), presets::fast_jet(), { 40.30 + 0.05 * i, 32.55, 4000.0 }, 90.0, 200.0));
        ids += all.back().id();
    }
    ui.frames(2);
    const int number = ui.link.order(ids, { { "Hold", {} } });
    ui.link.poll(); // no frame of the game yet
    CHECK(ui.link.pending() == 1 && ui.answers.empty());
    CHECK(ui.answer(number).what == QLatin1String("4 aircraft: Hold"));
}

TEST_CASE("qt link: names of entities outside the list are asked for once")
{
    Ui ui;
    flecs::entity drone = ui.entity("Drone", kNorth, 0.0);
    flecs::entity gone = ui.world.entity("Gone");
    ui.frames(1);
    CHECK(ui.link.name(drone.id()).startsWith(QLatin1Char('#')));
    CHECK(!ui.link.isNoVehicle(drone.id())); // not known yet
    CHECK(ui.link.pending() == 0);           // nothing the user has asked for
    ui.frames(2);
    CHECK(ui.link.name(drone.id()) == QLatin1String("Drone"));
    CHECK(!ui.link.isNoVehicle(drone.id()));
    const qulonglong id = gone.id();
    gone.destruct();
    ui.link.name(id);
    ui.frames(2);
    CHECK(ui.link.name(id).startsWith(QLatin1Char('#')));
    CHECK(ui.link.isNoVehicle(id));
    CHECK(ui.answers.empty());

    // What is known does not stay so for ever.
    flecs::entity late = ui.world.entity("Late");
    ui.link.name(late.id());
    ui.frames(2);
    CHECK(ui.link.isNoVehicle(late.id()));
    late.set<Transform>({ 40.0, 32.0, 1000.0, 0.0, 0.0, 0.0, 0 });
    QThread::msleep(2100);
    ui.link.name(late.id());
    ui.frames(2);
    CHECK(!ui.link.isNoVehicle(late.id()));
}

TEST_CASE("qt link: cleared on another thread, connected to another world")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    int worlds = 0;
    QObject::connect(&ui.link, &fm::qt::FlightLink::controlChanged, [&] { ++worlds; });
    ui.link.order({ viper.id() }, { { "Land", {} } });
    std::thread([&] { ui.link.clearControl(); }).join();
    CHECK(ui.link.pending() == 0);
    ui.link.poll();
    CHECK(worlds == 1);
    CHECK(!ui.link.connected());
    CHECK(ui.link.status().aircraft.empty());
    CHECK(ui.link.runways().empty());
    CHECK(ui.answers.size() == 1 && !ui.answers.front().ok);
    // Commands to nobody are answered as well.
    const int number = ui.link.pauseAll(true);
    ui.link.poll();
    CHECK(ui.answers.size() == 2 && ui.answers.back().number == number && !ui.answers.back().ok);

    Game other;
    other.flying("Falcon 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.link.setControl(ecs::control(other.world));
    other.world.progress(kFrame);
    other.world.progress(kFrame);
    ui.link.poll();
    CHECK(worlds == 2);
    CHECK(ui.link.connected());
    CHECK(ui.link.status().aircraft.size() == 1);
    CHECK(ui.link.status().aircraft.front().name == "Falcon 1");
    ui.link.clearControl();
}

TEST_CASE("qt link: a world on its own thread that comes and goes")
{
    fm::qt::FlightLink link;
    link.setInterval(1);
    int answers = 0;
    QObject::connect(&link, &fm::qt::FlightLink::answered, [&] { ++answers; });
    fm::qt::FlightPanel panel(&link);
    panel.show();
    std::atomic<bool> running { true };
    std::atomic<int> worlds { 0 };
    std::thread simulation([&] {
        while (running)
        {
            Game g;
            g.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
            link.setControl(ecs::control(g.world));
            for (int i = 0; i < 40 && running; ++i)
            {
                g.world.progress(kFrame);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            // With and without a word before the world goes.
            if (++worlds % 2)
            {
                link.clearControl();
            }
        }
        link.clearControl();
    });
    int sent = 0;
    QElapsedTimer clock;
    clock.start();
    while (worlds < 4 && clock.elapsed() < 20000)
    {
        QApplication::processEvents();
        if (!link.status().aircraft.empty())
        {
            const qulonglong id = link.status().aircraft.front().id;
            panel.selectEntity(id);
            link.order({ id }, { { "Land", { { "runway", "Konya" } } } });
            link.command(QLatin1String("list"));
            link.name(id + 1);
            sent += 2;
        }
    }
    running = false;
    simulation.join();
    link.poll();
    link.poll();
    CHECK(worlds >= 4);
    CHECK(sent > 0);
    CHECK(answers == sent); // every one, whatever became of its world
    CHECK(link.pending() == 0);
    CHECK(!link.connected());
}

TEST_CASE("qt link: a world that ends before the link")
{
    fm::qt::FlightLink link;
    {
        Game g;
        g.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
        link.setControl(ecs::control(g.world));
        g.world.progress(kFrame);
        link.poll();
        CHECK(link.connected());
        link.pauseAll(true);
    }
    link.poll();
    CHECK(!link.connected());
    CHECK(link.pending() == 0);
}

// --- OrderEditor -------------------------------------------------------------------------------

TEST_CASE("qt editor: every order of the catalogue")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    fm::qt::OrderEditor editor(&ui.link);
    for (const ecs::OrderInfo& info : ecs::order_catalogue())
    {
        editor.setOrder(QString::fromStdString(info.name));
        CHECK(editor.order().toStdString() == info.name);
        for (const ecs::ParameterInfo& p : info.parameters)
        {
            const QString name = QString::fromStdString(p.name);
            CHECK(editor.findChild<QWidget*>(name));
            if (!p.required)
            {
                continue;
            }
            CHECK(!editor.problem().isEmpty());
            editor.setValue(name, p.kind == ecs::ParameterKind::Entity ? QString::fromLatin1("#%1").arg(static_cast<quint32>(viper.id())) : QString::fromLatin1("40"));
        }
        CHECK(editor.problem().isEmpty());
        std::string error;
        CHECK(ecs::make_order(ui.world, editor.form(), &error));
        if (!error.empty())
        {
            std::printf("    %s: %s\n", info.name.c_str(), error.c_str());
        }
    }
}

TEST_CASE("qt editor: points, numbers and choices")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    flecs::entity other = ui.flying("Viper 2", presets::fast_jet(), { 40.35, 32.55, 4000.0 }, 90.0, 200.0);
    ui.frames(2);
    fm::qt::OrderEditor editor(&ui.link);
    editor.setAircraft({ viper.id() });
    CHECK(editor.order() == QLatin1String("GoTo"));

    editor.setPoint(40.5, 33.25);
    CHECK(editor.value(QLatin1String("latitude")).toDouble() == 40.5);
    CHECK(editor.value(QLatin1String("longitude")).toDouble() == 33.25);
    editor.setValue(QLatin1String("altitude"), QLatin1String("4500,5"));
    CHECK(editor.form().values.at("altitude") == "4500.5");
    CHECK(editor.problem().isEmpty());
    editor.setValue(QLatin1String("altitude"), QLatin1String("high"));
    CHECK(editor.problem().contains(QLatin1String("high")));
    editor.setValue(QLatin1String("altitude"), QString());
    editor.setValue(QLatin1String("latitude"), QLatin1String("95"));
    CHECK(!editor.problem().isEmpty());
    editor.setValue(QLatin1String("speed_ref"), QLatin1String("mach"));
    CHECK(editor.form().values.at("speed_ref") == "mach");

    // Half a point, where a point can be left out.
    editor.setOrder(QLatin1String("Loiter"));
    CHECK(editor.problem().isEmpty());
    editor.setValue(QLatin1String("latitude"), QLatin1String("40"));
    CHECK(!editor.problem().isEmpty());
    // An order without a point becomes one with it.
    editor.setOrder(QLatin1String("Hold"));
    editor.setPoint(41.0, 32.0);
    CHECK(editor.order() == QLatin1String("GoTo"));

    editor.setOrder(QLatin1String("Land"));
    auto* runway = child<QComboBox>(editor, "runway");
    CHECK(runway->findText(QLatin1String("Esenboga")) >= 0);

    editor.setOrder(QLatin1String("Loiter"));
    editor.setValue(QLatin1String("clockwise"), QLatin1String("false"));
    CHECK(editor.form().values.at("clockwise") == "false");

    // Leaders by name, sent by number; not oneself.
    editor.setOrder(QLatin1String("Follow"));
    auto* leader = child<QComboBox>(editor, "leader");
    CHECK(leader->findText(QLatin1String("Viper 1")) < 0);
    leader->setEditText(QLatin1String("viper 2"));
    CHECK(editor.value(QLatin1String("leader")) == QString::fromLatin1("#%1").arg(static_cast<quint32>(other.id())));

    // "From": its own position, runways, others, the clipboard.
    editor.setOrder(QLatin1String("GoTo"));
    auto* from = editor.findChildren<QMenu*>().first();
    QApplication::clipboard()->setText(QLatin1String("39.95, 32.68"));
    Q_EMIT from->aboutToShow();
    CHECK(pick(*from, QLatin1String("Paste")));
    CHECK(editor.value(QLatin1String("latitude")).toDouble() == 39.95);
    CHECK(pick(*from, QLatin1String("Runway/Konya")));
    CHECK_NEAR(editor.value(QLatin1String("latitude")).toDouble(), 37.97, 1e-6);
    CHECK(pick(*from, QLatin1String("Aircraft/Viper 2")));
    CHECK_NEAR(editor.value(QLatin1String("latitude")).toDouble(), 40.35, 0.01);
    CHECK(pick(*from, QLatin1String("Its own position")));
    CHECK_NEAR(editor.value(QLatin1String("latitude")).toDouble(), 40.30, 0.01);
}

// --- FlightMenu --------------------------------------------------------------------------------

TEST_CASE("qt menu: orders for an aircraft")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    flecs::entity parked = ui.parked("Viper 2", presets::fast_jet(), kWest);
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    // As rpe takes it.
    const std::function<void(qulonglong, QMenu&)> hook = [&](qulonglong id, QMenu& menu) { flight.addTo(id, menu); };

    QMenu menu;
    hook(viper.id(), menu);
    CHECK(menu.actions().size() == 1);
    CHECK(entry(menu, QLatin1String("Flight/Viper 1: ")));
    CHECK(!entry(menu, QLatin1String("Flight/Take off"))); // flies already
    CHECK(pick(menu, QLatin1String("Flight/Land/Konya")));
    ui.frames(2);
    CHECK(ui.orders_of(viper).first().contains(QLatin1String("Konya")));
    CHECK(!entry(menu, QLatin1String("Flight/Cancel"))); // had no orders when it was opened

    QMenu again;
    hook(viper.id(), again);
    CHECK(pick(again, QLatin1String("Flight/After its orders/Take off")));
    ui.frames(2);
    CHECK(ui.orders_of(viper).size() == 2);
    CHECK(pick(again, QLatin1String("Flight/Join formation/Viper 2")));
    ui.frames(2);
    CHECK(ui.orders_of(viper).size() == 1 && ui.orders_of(viper).first().startsWith(QLatin1String("Formation")));
    CHECK(pick(again, QLatin1String("Flight/Cancel orders")));
    CHECK(pick(again, QLatin1String("Flight/Pause")));
    ui.frames(2);
    CHECK(ui.orders_of(viper).isEmpty());
    CHECK(ui.link.find(viper.id())->paused);

    QMenu ground;
    hook(parked.id(), ground);
    CHECK(pick(ground, QLatin1String("Flight/Take off")));
    ui.frames(2);
    CHECK(ui.orders_of(parked).first().startsWith(QLatin1String("Takeoff")));
    CHECK(!open_message());
}

TEST_CASE("qt menu: runways by airport, a submenu that is there already")
{
    Ui ui;
    for (const char* name : { "Middle Field 03C", "Middle Field 21C" })
    {
        CHECK(ecs::add_runway(ui.world, name, { 40.2, 32.7, 900.0 }, 30.0, 3000.0));
    }
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    QMenu menu;
    QMenu* mine = menu.addMenu(QLatin1String("&Flight"));
    mine->addAction(QLatin1String("My own"));
    flight.addTo(viper.id(), menu);
    CHECK(menu.actions().size() == 1);
    CHECK(entry(*mine, QLatin1String("My own")));
    CHECK(pick(*mine, QLatin1String("Land/Middle Field/21C")));
    ui.frames(2);
    CHECK(ui.orders_of(viper).first().contains(QLatin1String("Middle Field 21C")));
}

TEST_CASE("qt menu: entities the flight model does not fly")
{
    Ui ui;
    flecs::entity drone = ui.entity("Drone", kNorth, 0.0);
    flecs::entity tower = ui.world.entity("Tower");
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    QMenu first;
    flight.addTo(tower.id(), first); // not known yet
    ui.frames(2);
    QMenu second;
    flight.addTo(tower.id(), second);
    CHECK(second.isEmpty());

    QMenu menu;
    flight.addTo(drone.id(), menu);
    CHECK(pick(menu, QLatin1String("Flight/Autopilot/As helicopter/Multirotor")));
    ui.frames(2);
    CHECK(ui.link.find(drone.id()) && ui.link.find(drone.id())->autopilot != ecs::AutopilotState::Off);
    QMenu on;
    flight.addTo(drone.id(), on);
    CHECK(entry(on, QLatin1String("Flight/Autopilot: on/As helicopter/Multirotor"))->isChecked());
    CHECK(pick(on, QLatin1String("Flight/Autopilot: on/Switch off")));
    ui.frames(2);
    CHECK(!ui.link.find(drone.id()));

    ui.link.clearControl();
    ui.link.poll();
    QMenu off;
    flight.addTo(drone.id(), off);
    CHECK(entry(off, QLatin1String("Flight/The flight model is not loaded")));
}

TEST_CASE("qt menu: the autopilot takes the type from the name")
{
    Ui ui;
    flecs::entity jet = ui.entity("Airliner jet 7", kNorth, 0.0);
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    QMenu menu;
    flight.addTo(jet.id(), menu);
    CHECK(pick(menu, QLatin1String("Flight/Autopilot/Switch on, type by its name")));
    ui.frames(2);
    CHECK(ui.link.find(jet.id()) && ui.link.find(jet.id())->type == "airliner_jet");
}

TEST_CASE("qt menu: several aircraft form up behind the first")
{
    Ui ui;
    flecs::entity one = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    flecs::entity two = ui.flying("Viper 2", presets::fast_jet(), { 40.35, 32.55, 4000.0 }, 90.0, 200.0);
    flecs::entity three = ui.flying("Viper 3", presets::fast_jet(), { 40.40, 32.55, 4000.0 }, 90.0, 200.0);
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    QMenu menu;
    flight.addTo({ two.id(), one.id(), three.id() }, menu);
    CHECK(pick(menu, QLatin1String("Flight/Form up behind Viper 2/Trail")));
    ui.frames(2);
    CHECK(ui.orders_of(one).first().startsWith(QLatin1String("Formation")));
    CHECK(ui.orders_of(three).first().startsWith(QLatin1String("Formation")));
    CHECK(ui.orders_of(two).isEmpty());
}

TEST_CASE("qt menu: the form stays open until the order is accepted")
{
    Ui ui;
    flecs::entity viper = ui.flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    fm::qt::FlightMenu flight(&ui.link);
    QMenu menu;
    flight.addTo(viper.id(), menu);
    CHECK(pick(menu, QLatin1String("Flight/Order with values/Land...")));
    QDialog* dialog = open_dialog("flightOrder");
    CHECK(dialog);
    if (!dialog)
    {
        return;
    }
    auto* editor = dialog->findChild<fm::qt::OrderEditor*>();
    QPushButton* give = nullptr;
    for (QPushButton* b : dialog->findChildren<QPushButton*>())
    {
        give = b->text() == QLatin1String("Give order") ? b : give;
    }
    CHECK(give && give->isEnabled());
    editor->setValue(QLatin1String("runway"), QLatin1String("Nowhere"));
    give->click();
    CHECK(!give->isEnabled());
    ui.frames(2);
    CHECK(dialog->isVisible());
    CHECK(give->isEnabled());
    CHECK(!open_message()); // said in the form
    editor->setValue(QLatin1String("runway"), QLatin1String("Konya"));
    give->click();
    ui.frames(2);
    CHECK(!open_dialog("flightOrder"));
    CHECK(ui.orders_of(viper).size() == 1);

    editor = nullptr;
    flight.openEditor({ viper.id() }, QLatin1String("GoTo"), true);
    dialog = open_dialog("flightOrder");
    CHECK(dialog);
    for (QPushButton* b : dialog ? dialog->findChildren<QPushButton*>() : QList<QPushButton*> {})
    {
        CHECK(b->text() != QLatin1String("Give order") || !b->isEnabled()); // no point yet
    }
}

TEST_CASE("qt menu: a refused command is shown, without a parent too")
{
    Ui ui;
    flecs::entity thing = ui.entity("Thing", kNorth, 0.0);
    ui.frames(2);
    {
        fm::qt::FlightMenu flight(&ui.link);
        QMenu menu;
        flight.addTo(thing.id(), menu);
        CHECK(pick(menu, QLatin1String("Flight/Autopilot/Switch on"))); // no such type
        ui.frames(2);
        CHECK(open_message());
        flight.openEditor({ thing.id() }, QLatin1String("GoTo"));
    }
    // They go with the menu.
    CHECK(!open_message());
    CHECK(!open_dialog("flightOrder"));
}

// --- FlightPanel -------------------------------------------------------------------------------

namespace
{
    struct PanelUi : Ui
    {
        flecs::entity one = flying("Viper 1", presets::fast_jet(), kNorth, 90.0, 200.0);
        flecs::entity ten = flying("Viper 10", presets::fast_jet(), { 40.35, 32.55, 4000.0 }, 90.0, 200.0);
        flecs::entity two = flying("Viper 2", presets::airliner_jet(), { 40.40, 32.55, 5000.0 }, 90.0, 200.0);
        fm::qt::FlightPanel panel { &link };
        QTableView* table = child<QTableView>(panel, "aircraft");
        std::vector<qulonglong> picked;

        PanelUi()
        {
            QObject::connect(&panel, &fm::qt::FlightPanel::entitySelected, [this](qulonglong id) { picked.push_back(id); });
            panel.resize(600, 700);
            panel.show();
            frames(2);
        }
        QStringList rows() const
        {
            QStringList names;
            for (int i = 0; i < table->model()->rowCount(); ++i)
            {
                names += table->model()->index(i, 0).data().toString();
            }
            return names;
        }
        void click(int row)
        {
            table->selectRow(row);
        }
        QString text(const char* name)
        {
            return child<QLabel>(panel, name)->toolTip();
        }
    };
} // namespace

TEST_CASE("qt panel: the list, sorted and filtered")
{
    PanelUi ui;
    CHECK(ui.rows() == QStringList({ QLatin1String("Viper 1"), QLatin1String("Viper 2"), QLatin1String("Viper 10") }));
    auto* filter = child<QLineEdit>(ui.panel, "filter");
    filter->setText(QLatin1String("airliner"));
    CHECK(ui.rows() == QStringList(QLatin1String("Viper 2")));
    // One that is filtered out is shown when the host selects it.
    ui.panel.selectEntity(ui.ten.id());
    CHECK(filter->text().isEmpty());
    CHECK(ui.rows().size() == 3);
    CHECK(ui.panel.selected() == EntityIds { ui.ten.id() });
    CHECK(ui.picked.empty());
    CHECK(ui.text("title").startsWith(QLatin1String("Viper 10: ")));
}

TEST_CASE("qt panel: orders go to the selected aircraft and nobody else")
{
    PanelUi ui;
    auto* give = child<QPushButton>(ui.panel, "give");
    CHECK(!give->isEnabled());
    ui.click(1);
    CHECK(ui.picked == std::vector<qulonglong> { ui.two.id() });
    CHECK(give->isEnabled());
    give->click(); // GoTo without a point
    CHECK(ui.link.pending() == 0);
    CHECK(!ui.text("message").isEmpty());
    ui.panel.setPoint(40.0, 33.0);
    give->click();
    ui.frames(2);
    CHECK(ui.orders_of(ui.two).size() == 1);
    CHECK(ui.orders_of(ui.one).isEmpty() && ui.orders_of(ui.ten).isEmpty());
    CHECK(ui.text("message").endsWith(QLatin1String("OK")));
    CHECK(ui.text("remaining").contains(QLatin1String("GoTo")));
    child<QPushButton>(ui.panel, "giveAfter")->click();
    ui.frames(2);
    CHECK(ui.orders_of(ui.two).size() == 2);
    child<QPushButton>(ui.panel, "cancel")->click();
    ui.frames(2);
    CHECK(ui.orders_of(ui.two).isEmpty());

    // It goes: the selection must not move on to its neighbour.
    ui.two.destruct();
    ui.frames(2);
    CHECK(ui.rows().size() == 2);
    CHECK(ui.panel.selected().isEmpty());
    CHECK(!give->isEnabled());
    CHECK(ui.picked.size() == 1);
    // Others that come or go leave the selection alone.
    ui.click(1);
    CHECK(ui.panel.selected() == EntityIds { ui.ten.id() });
    ui.one.destruct();
    ui.flying("Alpha", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    CHECK(ui.panel.selected() == EntityIds { ui.ten.id() });
}

TEST_CASE("qt panel: several aircraft, the current one first")
{
    PanelUi ui;
    ui.click(0);
    ui.table->selectionModel()->setCurrentIndex(ui.table->model()->index(2, 0), QItemSelectionModel::Select | QItemSelectionModel::Rows);
    CHECK(ui.panel.selected() == EntityIds({ ui.ten.id(), ui.one.id() }));
    auto* pause = child<QPushButton>(ui.panel, "pause");
    pause->click();
    ui.frames(2);
    CHECK(ui.link.find(ui.one.id())->paused && ui.link.find(ui.ten.id())->paused && !ui.link.find(ui.two.id())->paused);
    CHECK(pause->isChecked());
    pause->click();
    ui.frames(2);
    CHECK(!ui.link.find(ui.one.id())->paused && !ui.link.find(ui.ten.id())->paused);
}

TEST_CASE("qt panel: coupled with a list that reports what is selected in it")
{
    PanelUi ui;
    // rpe's browser: its selectEntity() emits entityIdSelected().
    QObject::connect(&ui.panel, &fm::qt::FlightPanel::entitySelected, &ui.panel, &fm::qt::FlightPanel::selectEntity);
    ui.click(0);
    ui.table->selectionModel()->setCurrentIndex(ui.table->model()->index(2, 0), QItemSelectionModel::Select | QItemSelectionModel::Rows);
    CHECK(ui.panel.selected() == EntityIds({ ui.ten.id(), ui.one.id() }));
    // Somebody else picked there: only that one.
    ui.panel.selectEntity(ui.one.id());
    CHECK(ui.panel.selected() == EntityIds { ui.one.id() });
    ui.panel.selectEntity(ui.two.id());
    CHECK(ui.panel.selected() == EntityIds { ui.two.id() });
}

TEST_CASE("qt panel: the autopilot for an entity that is not in the list")
{
    PanelUi ui;
    flecs::entity drone = ui.entity("Drone", kNorth, 0.0);
    flecs::entity tower = ui.world.entity("Tower");
    ui.panel.selectEntity(drone.id());
    ui.frames(3);
    CHECK(ui.panel.selected() == EntityIds { drone.id() });
    CHECK(ui.text("title") == QLatin1String("Drone: No flight AI"));
    auto* type = child<QComboBox>(ui.panel, "type");
    type->setCurrentIndex(type->findData(QLatin1String("multirotor")));
    child<QPushButton>(ui.panel, "autopilotOn")->click();
    ui.frames(3);
    CHECK(ui.rows().size() == 4);
    CHECK(!ui.table->selectionModel()->selectedRows().isEmpty());
    CHECK(ui.panel.selected() == EntityIds { drone.id() });
    CHECK(ui.picked.empty());

    ui.panel.selectEntity(tower.id());
    ui.frames(3);
    CHECK(ui.text("title") == QLatin1String("Tower: Nothing that flies"));
    CHECK(!child<QPushButton>(ui.panel, "give")->isEnabled());
}

TEST_CASE("qt panel: event log and console")
{
    PanelUi ui;
    auto* log = child<QPlainTextEdit>(ui.panel, "log");
    ui.link.order({ ui.one.id() }, { { "Land", { { "runway", "Konya" } } } });
    ui.frames(2);
    CHECK(log->toPlainText().contains(QLatin1String("Viper 1: Land Konya started")));
    const int lines = log->document()->blockCount();
    ui.frames(3);
    CHECK(log->document()->blockCount() == lines);

    auto* console = child<QPlainTextEdit>(ui.panel, "console");
    auto* line = child<QLineEdit>(ui.panel, "command");
    line->setText(QLatin1String("viper 1 land esenboga"));
    Q_EMIT line->returnPressed();
    CHECK(line->text().isEmpty());
    ui.frames(2);
    CHECK(console->toPlainText().startsWith(QLatin1String("> viper 1 land esenboga\nOK")));
    CHECK(ui.orders_of(ui.one).first().contains(QLatin1String("Esenboga")));

    // Another world: nothing of the first one is left.
    ui.link.clearControl();
    ui.link.poll();
    CHECK(ui.rows().isEmpty());
    CHECK(!log->toPlainText().contains(QLatin1String("Konya")));
    CHECK(ui.text("title") == QLatin1String("The flight model is not loaded"));
}

TEST_CASE("qt panel: its context menu and the one of \"More\"")
{
    std::unique_ptr<PanelUi> ui = std::make_unique<PanelUi>();
    ui->click(1);
    auto* more = child<QPushButton>(ui->panel, "more");
    Q_EMIT more->menu()->aboutToShow();
    CHECK(pick(*more->menu(), QLatin1String("Land/Konya")));
    ui->frames(2);
    CHECK(ui->orders_of(ui->two).size() == 1 && ui->orders_of(ui->one).isEmpty());

    const auto open = [&](int row) {
        Q_EMIT ui->table->customContextMenuRequested(ui->table->visualRect(ui->table->model()->index(row, 0)).center());
        return qobject_cast<QMenu*>(QApplication::activePopupWidget());
    };
    QMenu* popup = open(1);
    CHECK(popup && pick(*popup, QLatin1String("Cancel orders")));
    ui->frames(2);
    CHECK(ui->orders_of(ui->two).isEmpty());
    if (popup)
    {
        popup->close();
    }
    ui->frames(1);
    // Nobody there.
    Q_EMIT ui->table->customContextMenuRequested(QPoint(5, ui->table->height() - 5));
    CHECK(!QApplication::activePopupWidget());
    // The panel goes while its menu is open.
    CHECK(open(1));
    ui.reset();
    QApplication::processEvents();
    CHECK(!QApplication::activePopupWidget());
}

TEST_CASE("qt panel: how orders end, and the commands typed before")
{
    PanelUi ui;
    auto* log = child<QPlainTextEdit>(ui.panel, "log");
    auto* line = child<QLineEdit>(ui.panel, "command");
    const auto type = [&](const char* text) {
        line->setText(QLatin1String(text));
        Q_EMIT line->returnPressed();
        ui.frames(2);
    };
    ui.parked("Eagle", presets::fast_jet(), kWest);
    type("viper 1 wait 0.2");
    type("eagle takeoff konya"); // stands somewhere else
    ui.frames(10);
    CHECK(log->toPlainText().contains(QLatin1String("Viper 1: Wait 0.2 finished")));
    CHECK(log->toPlainText().contains(QLatin1String("Eagle: Takeoff konya failed (not at Konya)")));

    const auto key = [&](int code) {
        QKeyEvent press(QEvent::KeyPress, code, Qt::NoModifier);
        QApplication::sendEvent(line, &press);
        return line->text();
    };
    CHECK(key(Qt::Key_Up) == QLatin1String("eagle takeoff konya"));
    CHECK(key(Qt::Key_Up) == QLatin1String("viper 1 wait 0.2"));
    CHECK(key(Qt::Key_Up) == QLatin1String("viper 1 wait 0.2"));
    CHECK(key(Qt::Key_Down) == QLatin1String("eagle takeoff konya"));
    CHECK(key(Qt::Key_Down).isEmpty());
}

TEST_CASE("qt panel: many aircraft")
{
    PanelUi ui;
    for (int i = 0; i < 500; ++i)
    {
        ui.flying(("Heron " + std::to_string(i)).c_str(), presets::light_propeller(), { 39.0 + 0.004 * i, 33.0, 2000.0 + i }, 90.0, 60.0);
    }
    ui.frames(2);
    CHECK(ui.rows().size() == 503);
    ui.table->sortByColumn(3, Qt::DescendingOrder); // altitude: changes all the time
    double ms = 0.0;
    for (int i = 0; i < 20; ++i)
    {
        ui.world.progress(kFrame);
        QElapsedTimer clock;
        clock.start();
        ui.link.poll();
        QApplication::processEvents();
        ms += static_cast<double>(clock.nsecsElapsed()) / 1e6 / 20;
    }
    std::printf("    %.1f ms for each refresh of 503 aircraft\n", ms);
    CHECK(ms < 100.0); // it is polled every 100 ms
}

TEST_CASE("qt panel: brought up to date when it is shown")
{
    PanelUi ui;
    ui.panel.hide();
    ui.flying("Viper 3", presets::fast_jet(), kNorth, 90.0, 200.0);
    ui.frames(2);
    CHECK(ui.rows().size() == 3);
    ui.panel.show();
    CHECK(ui.rows().size() == 4);
}
