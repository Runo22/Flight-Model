// The Qt widgets with a small game: its world runs on a thread of its own, the window has a list of
// entities with the flight model's context menu and the panel in a dock. Run it and send somebody
// somewhere: "Viper 1" stands at a runway, "Carrier" is a ship, "Drone" has no flight AI yet.
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

#include <QApplication>
#include <QDockWidget>
#include <QListWidget>
#include <QMainWindow>
#include <QMenu>

#include "fm/ecs/control.hpp"
#include "fm/presets.hpp"
#include "fm/qt/flight_link.hpp"
#include "fm/qt/flight_menu.hpp"
#include "fm/qt/flight_panel.hpp"

namespace
{
    // The game's transform component.
    struct Transform
    {
        double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg;
    };

    struct Game
    {
        flecs::world world;
        flecs::entity viper, wingman, airliner, carrier, drone, tower;

        Game()
        {
            fm::ecs::connect<Transform>(world, 40.0, 32.8);
            const fm::GeoPoint west { 40.0672, 32.5559, 857.0 };
            fm::ecs::add_runway(world, "West 03", west, 34.0, 3000.0);
            fm::ecs::add_runway(world, "East 03L", { 40.1141, 32.9828, 953.0 }, 34.0, 3750.0);
            fm::ecs::add_runway(world, "East 03R", { 40.1101, 32.9999, 953.0 }, 34.0, 3750.0);

            viper = add("Viper 1", west, 34.0);
            fm::ecs::attach_geo(viper, fm::presets::fast_jet(), west, 34.0, 0.0, true);
            const fm::GeoPoint north { 40.30, 32.55, 4000.0 };
            wingman = add("Viper 2", north, 120.0);
            fm::ecs::attach_geo(wingman, fm::presets::fast_jet(), north, 120.0, 200.0, false);
            const fm::GeoPoint high { 39.90, 33.20, 9000.0 };
            airliner = add("Airliner", high, 300.0);
            fm::ecs::attach_geo(airliner, fm::presets::airliner_jet(), high, 300.0, 230.0, false);
            // Nobody flies these yet: "Autopilot" in their menu.
            carrier = add("Carrier", { 41.60, 32.20, 0.0 }, 90.0);
            drone = add("Drone", { 40.02, 32.70, 1500.0 }, 0.0);
            tower = world.entity("Tower");
        }

        flecs::entity add(const char* name, const fm::GeoPoint& at, double yaw)
        {
            return world.entity(name).set<Transform>({ at.latitude, at.longitude, at.altitude, 0.0, 0.0, yaw });
        }
    };
} // namespace

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    QMainWindow window;
    window.setWindowTitle(QStringLiteral("Flight model"));

    auto* link = new fm::qt::FlightLink(&window);
    auto* menu = new fm::qt::FlightMenu(link, &window);
    auto* panel = new fm::qt::FlightPanel(link);
    auto* dock = new QDockWidget(QStringLiteral("Flight"), &window);
    dock->setWidget(panel);
    window.addDockWidget(Qt::RightDockWidgetArea, dock);

    Game game;
    // The game's list of entities, whatever it is: rpe's browser, a scene tree ...
    auto* list = new QListWidget(&window);
    window.setCentralWidget(list);
    for (const flecs::entity& e : { game.viper, game.wingman, game.airliner, game.carrier, game.drone, game.tower })
    {
        auto* item = new QListWidgetItem(QString::fromUtf8(e.name().c_str()), list);
        item->setData(Qt::UserRole, static_cast<qulonglong>(e.id()));
    }
    list->setContextMenuPolicy(Qt::CustomContextMenu);
    QObject::connect(list, &QListWidget::customContextMenuRequested, menu, [list, menu](const QPoint& at) {
        if (const QListWidgetItem* item = list->itemAt(at))
        {
            QMenu popup;
            menu->addTo(item->data(Qt::UserRole).toULongLong(), popup);
            if (!popup.isEmpty())
            {
                popup.exec(list->viewport()->mapToGlobal(at));
            }
        }
    });
    QObject::connect(list, &QListWidget::currentItemChanged, panel, [panel](const QListWidgetItem* item) { panel->selectEntity(item->data(Qt::UserRole).toULongLong()); });
    QObject::connect(panel, &fm::qt::FlightPanel::entitySelected, list, [list](qulonglong id) {
        for (int i = 0; i < list->count(); ++i)
        {
            if (list->item(i)->data(Qt::UserRole).toULongLong() == id)
            {
                const QSignalBlocker quiet(list);
                list->setCurrentRow(i);
            }
        }
    });

    // From here on only this thread touches the world.
    std::atomic<bool> running { true };
    std::thread simulation([&] {
        link->setControl(fm::ecs::control(game.world));
        auto next = std::chrono::steady_clock::now();
        while (running)
        {
            game.world.progress(1.0f / 60.0f);
            next += std::chrono::microseconds(16667);
            std::this_thread::sleep_until(next);
        }
        link->clearControl();
    });

    window.resize(1000, 760);
    window.show();
    const int result = QApplication::exec();
    running = false;
    simulation.join();
    return result;
}
