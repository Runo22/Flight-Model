#include "fm/qt/flight_menu.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QInputDialog>
#include <QLabel>
#include <QMenu>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QSet>
#include <QVBoxLayout>

#include "fm/ecs/control.hpp"
#include "fm/qt/order_editor.hpp"
#include "text.hpp"

namespace fm::qt
{

    namespace
    {
        constexpr std::size_t kLeaders = 15; // offered in a menu, the closest ones

        // As the text of a menu entry.
        QString entry(QString text)
        {
            return text.replace(QLatin1Char('&'), QLatin1String("&&"));
        }

        QMenu* submenu(QMenu& menu, const QString& title)
        {
            for (const QAction* a : menu.actions())
            {
                if (a->menu() && QString(a->text()).remove(QLatin1Char('&')) == QString(title).remove(QLatin1Char('&')))
                {
                    return a->menu();
                }
            }
            return menu.addMenu(title);
        }

        void add_label(QMenu& menu, const QString& text)
        {
            menu.addAction(entry(text))->setEnabled(false);
        }
    } // namespace

    struct FlightMenu::Data
    {
        FlightMenu* self = nullptr;
        QPointer<FlightLink> link;
        QString title;
        bool show_problems = true;
        double spacing = 0.0; // m, of formations; 0 = suits the aircraft
        QSet<int> sent;       // commands whose problems are shown here
        std::vector<QPointer<QDialog>> dialogs;

        QWidget* window() const
        {
            auto* widget = qobject_cast<QWidget*>(self->parent());
            return widget ? widget->window() : nullptr;
        }

        void keep(QDialog* dialog)
        {
            dialog->setAttribute(Qt::WA_DeleteOnClose);
            dialogs.erase(std::remove(dialogs.begin(), dialogs.end(), nullptr), dialogs.end());
            dialogs.emplace_back(dialog);
        }

        // An entry that sends a command.
        QAction* add(QMenu& menu, const QString& text, const std::function<int(FlightLink&)>& command)
        {
            return menu.addAction(entry(text), self, [this, command] {
                if (link)
                {
                    sent.insert(command(*link));
                }
            });
        }
        QAction* add_order(QMenu& menu, const QString& text, const EntityIds& ids, const ecs::OrderForm& form, bool append)
        {
            return add(menu, text, [ids, form, append](FlightLink& l) { return l.order(ids, { form }, append); });
        }
        void add_editor(QMenu& menu, const QString& text, const EntityIds& ids, const QString& order, bool append)
        {
            menu.addAction(text, self, [this, ids, order, append] { self->openEditor(ids, order, append); });
        }

        void add_landing(QMenu& menu, const EntityIds& ids, bool append)
        {
            QMenu* land = menu.addMenu(tr("Land"));
            add_order(*land, tr("Nearest runway"), ids, { "Land", {} }, append);
            const std::vector<Airport> airports = airports_of(link->runways());
            if (!airports.empty())
            {
                land->addSeparator();
            }
            const auto on = [](const QString& runway) { return ecs::OrderForm { "Land", { { "runway", runway.toStdString() } } }; };
            for (const Airport& airport : airports)
            {
                if (airport.runways.size() == 1)
                {
                    add_order(*land, airport.runways.front(), ids, on(airport.runways.front()), append);
                    continue;
                }
                QMenu* runways = land->addMenu(entry(airport.name));
                for (const QString& runway : airport.runways)
                {
                    add_order(*runways, runway.mid(airport.name.size() + 1), ids, on(runway), append);
                }
            }
        }

        // Follow or Formation: behind one of the closest aircraft.
        void add_leaders(QMenu& menu, const QString& text, const EntityIds& ids, const std::string& order, bool append)
        {
            QMenu* leaders = menu.addMenu(text);
            const ecs::AircraftStatus* own = link->find(ids.front());
            struct Leader
            {
                const ecs::AircraftStatus* status;
                double distance;
            };
            std::vector<Leader> all;
            for (const ecs::AircraftStatus& a : link->status().aircraft)
            {
                if (!ids.contains(a.id))
                {
                    const double away = own ? distance(own->position, a.position) : 0.0;
                    all.push_back({ &a, std::isfinite(away) ? away : 1e12 });
                }
            }
            std::stable_sort(all.begin(), all.end(), [](const Leader& a, const Leader& b) { return a.distance < b.distance; });
            all.resize(std::min(all.size(), kLeaders));
            for (const Leader& l : all)
            {
                const QString where = own && l.distance < 1e12 ? QLatin1Char('\t') + number(l.distance / 1000.0, 1, " km") : QString();
                add_order(*leaders, name_of(*l.status) + where, ids, { order, { { "leader", number_of(l.status->id).toStdString() } } }, append);
            }
            if (!all.empty())
            {
                leaders->addSeparator();
            }
            add_editor(*leaders, tr("Other..."), ids, text_of(order), append);
        }

        void add_orders(QMenu& menu, const EntityIds& ids, bool append)
        {
            // What the first one is, as far as it is known.
            const ecs::AircraftStatus* a = link->find(ids.front());
            const bool ship = a && !a->type.empty() && a->kind == VehicleKind::Ship;
            if (!ship)
            {
                if (append || ids.size() > 1 || !a || !a->flight_ai || a->on_ground)
                {
                    add_order(menu, tr("Take off"), ids, { "Takeoff", {} }, append);
                }
                add_landing(menu, ids, append);
            }
            add_editor(menu, tr("Go to..."), ids, QLatin1String("GoTo"), append);
            add_order(menu, tr("Loiter here"), ids, { "Loiter", {} }, append);
            add_order(menu, tr("Hold course and altitude"), ids, { "Hold", {} }, append);
            add_leaders(menu, tr("Follow"), ids, "Follow", append);
            add_leaders(menu, tr("Join formation"), ids, "Formation", append);
            QMenu* all = menu.addMenu(tr("Order with values"));
            for (const ecs::OrderInfo& info : ecs::order_catalogue())
            {
                add_editor(*all, title_of(info.name) + QLatin1String("..."), ids, text_of(info.name), append);
            }
        }

        void add_formation(QMenu& menu, const EntityIds& ids)
        {
            const ecs::OrderInfo* formation = ecs::order_info("Formation");
            QMenu* shapes = menu.addMenu(entry(tr("Form up behind %1").arg(link->name(ids.front()))));
            for (const ecs::ParameterInfo& p : formation->parameters)
            {
                for (std::size_t i = 0; p.name == "shape" && i < p.choices.size(); ++i)
                {
                    add(*shapes, title_of(p.choices[i]), [this, ids, i](FlightLink& l) { return l.formUp(ids.front(), ids.mid(1), static_cast<ecs::FormationShape>(i), spacing); });
                }
            }
            shapes->addSeparator();
            shapes->addAction(spacing > 0.0 ? tr("Spacing: %1 m...").arg(spacing) : tr("Spacing: automatic..."), self, [this] {
                bool ok = false;
                const double chosen = QInputDialog::getDouble(window(), tr("Formation"), tr("Between neighbours, m (0 = suits the aircraft):"), spacing, 0.0, 10000.0, 0, &ok);
                spacing = ok ? chosen : spacing;
            });
        }

        void add_autopilot(QMenu& menu, const EntityIds& ids)
        {
            const ecs::AircraftStatus* a = link->find(ids.front());
            const bool on = a && a->autopilot != ecs::AutopilotState::Off;
            QMenu* autopilot = menu.addMenu(on ? tr("Autopilot: on") : tr("Autopilot: off"));
            autopilot->setToolTipsVisible(true);
            if (on)
            {
                add(*autopilot, tr("Switch off"), [ids](FlightLink& l) { return l.disableAutopilot(ids); });
                autopilot->addSeparator();
            }
            else
            {
                add(*autopilot, tr("Switch on, type by its name"), [ids](FlightLink& l) { return l.enableAutopilot(ids); })->setToolTip(tr("Flies it when the game stops moving it"));
            }
            const std::pair<VehicleKind, QString> kinds[] = { { VehicleKind::FixedWing, tr("As aeroplane") }, { VehicleKind::Rotorcraft, tr("As helicopter or multirotor") }, { VehicleKind::Ship, tr("As ship") } };
            for (const auto& [kind, name] : kinds)
            {
                QMenu* types = autopilot->addMenu(name);
                types->setToolTipsVisible(true);
                for (const ecs::VehicleType& type : ecs::vehicle_types())
                {
                    if (type.kind != kind)
                    {
                        continue;
                    }
                    const QString id = text_of(type.name);
                    QAction* act = add(*types, title_of(type.name), [ids, id](FlightLink& l) { return l.enableAutopilot(ids, id); });
                    act->setCheckable(true);
                    act->setChecked(on && a->type == type.name);
                    QStringList aircraft;
                    for (const std::string& other : type.aircraft)
                    {
                        aircraft += text_of(other);
                    }
                    act->setToolTip(aircraft.isEmpty() ? id : aircraft.join(QLatin1String(", ")));
                }
            }
        }
    };

    FlightMenu::FlightMenu(FlightLink* link, QObject* parent)
        : QObject(parent)
        , d(std::make_unique<Data>())
    {
        d->self = this;
        d->link = link;
        d->title = tr("Flight");
        connect(link, &FlightLink::answered, this, [this](int number, const QString& what, bool ok, const QString& text) {
            // "OK, but ..." is worth reading too.
            if (!d->sent.remove(number) || !d->show_problems || (ok && !text.contains(QLatin1String("OK, but"))))
            {
                return;
            }
            auto* box = new QMessageBox(ok ? QMessageBox::Information : QMessageBox::Warning, d->title, what, QMessageBox::Ok, d->window());
            box->setInformativeText(text);
            d->keep(box);
            box->setModal(false);
            box->show();
        });
    }

    FlightMenu::~FlightMenu()
    {
        for (const QPointer<QDialog>& dialog : d->dialogs)
        {
            delete dialog;
        }
    }

    void FlightMenu::setTitle(const QString& title)
    {
        d->title = title;
    }

    void FlightMenu::setShowProblems(bool on)
    {
        d->show_problems = on;
    }

    void FlightMenu::addTo(qulonglong id, QMenu& menu)
    {
        addTo(EntityIds { id }, menu);
    }

    void FlightMenu::addTo(const EntityIds& ids, QMenu& menu)
    {
        if (!d->link || ids.isEmpty() || (ids.size() == 1 && (!ids.front() || d->link->isNoVehicle(ids.front()))))
        {
            return;
        }
        fill(ids, *submenu(menu, d->title));
    }

    void FlightMenu::fill(const EntityIds& ids, QMenu& menu)
    {
        if (!d->link || ids.isEmpty())
        {
            return;
        }
        FlightLink& link = *d->link;
        if (!link.connected())
        {
            add_label(menu, tr("The flight model is not loaded"));
            return;
        }
        const ecs::AircraftStatus* a = link.find(ids.front());
        const bool one = ids.size() == 1;
        QString title = link.names(ids);
        if (one)
        {
            title += QLatin1String(": ") + (a ? state_of(*a) : tr("No flight AI"));
        }
        add_label(menu, title);
        if (one && a && !a->orders.empty())
        {
            const int more = static_cast<int>(a->orders.size()) - 1;
            add_label(menu, text_of(a->orders.front()) + (more ? tr(" (%1 more)").arg(more) : QString()));
        }
        menu.addSeparator();

        // Without either of them nobody would carry out orders.
        const bool flown = std::any_of(ids.begin(), ids.end(), [&](qulonglong id) {
            const ecs::AircraftStatus* s = link.find(id);
            return s && (s->flight_ai || s->autopilot != ecs::AutopilotState::Off);
        });
        if (!flown)
        {
            d->add_autopilot(menu, ids);
            menu.addSeparator();
        }
        d->add_orders(menu, ids, false);
        const bool ordered = std::any_of(ids.begin(), ids.end(), [&](qulonglong id) {
            const ecs::AircraftStatus* s = link.find(id);
            return s && !s->orders.empty();
        });
        if (ordered)
        {
            menu.addSeparator();
            d->add_orders(*menu.addMenu(tr("After its orders")), ids, true);
            d->add(menu, tr("Cancel orders"), [ids](FlightLink& l) { return l.cancelOrders(ids); });
        }
        menu.addSeparator();
        if (!one)
        {
            d->add_formation(menu, ids);
        }
        if (flown)
        {
            d->add_autopilot(menu, ids);
        }
        const bool paused = a && a->paused;
        d->add(menu, paused ? tr("Resume") : tr("Pause"), [ids, paused](FlightLink& l) { return l.pause(ids, !paused); });
    }

    void FlightMenu::openEditor(const EntityIds& ids, const QString& order, bool append)
    {
        if (!d->link || ids.isEmpty())
        {
            return;
        }
        auto* dialog = new QDialog(d->window());
        dialog->setObjectName(QLatin1String("flightOrder"));
        dialog->setWindowTitle(tr("Order: %1").arg(d->link->names(ids)));
        d->keep(dialog);
        auto* layout = new QVBoxLayout(dialog);
        auto* editor = new OrderEditor(d->link, dialog);
        editor->setAircraft(ids);
        editor->setOrder(order);
        auto* after = new QCheckBox(tr("After the orders it has"), dialog);
        after->setChecked(append);
        auto* message = new QLabel(dialog);
        message->setWordWrap(true);
        message->setMinimumWidth(320);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
        QPushButton* send = buttons->button(QDialogButtonBox::Ok);
        send->setText(tr("Give order"));
        layout->addWidget(editor);
        layout->addWidget(after);
        layout->addStretch(1);
        layout->addWidget(message);
        layout->addWidget(buttons);

        const auto check = [editor, message, send] {
            const QString problem = editor->problem();
            message->setPalette(QPalette());
            message->setText(problem);
            send->setEnabled(problem.isEmpty());
        };
        connect(editor, &OrderEditor::changed, dialog, check);
        check();
        connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
        // Stays open until the order is accepted.
        connect(buttons, &QDialogButtonBox::accepted, dialog, [this, dialog, editor, after, message, send, ids] {
            if (d->link)
            {
                dialog->setProperty("number", d->link->order(ids, { editor->form() }, after->isChecked()));
                message->setPalette(QPalette());
                message->setText(tr("Waiting for the game's next frame"));
                send->setEnabled(false);
            }
        });
        connect(d->link, &FlightLink::answered, dialog, [dialog, message, send](int number, const QString&, bool ok, const QString& text) {
            if (dialog->property("number").toInt() != number)
            {
                return;
            }
            if (ok && !text.contains(QLatin1String("OK, but")))
            {
                dialog->accept();
                return;
            }
            QPalette palette;
            palette.setColor(QPalette::WindowText, ok ? palette.color(QPalette::WindowText) : error_colour());
            message->setPalette(palette);
            message->setText(text);
            send->setEnabled(!ok);
        });
        dialog->show();
        dialog->raise();
        dialog->activateWindow();
    }

} // namespace fm::qt
