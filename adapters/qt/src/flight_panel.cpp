#include "fm/qt/flight_panel.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QPlainTextEdit>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSet>
#include <QSplitter>
#include <QTableView>
#include <QTabWidget>
#include <QVBoxLayout>

#include "aircraft_model.hpp"
#include "fm/ecs/control.hpp"
#include "fm/qt/flight_menu.hpp"
#include "fm/qt/order_editor.hpp"
#include "text.hpp"

namespace fm::qt
{

    namespace
    {
        constexpr int kLogLines = 1000;

        // A line of text that never makes the panel wider; all of it is in the tooltip.
        class Line : public QLabel
        {
        public:
            explicit Line(QWidget* parent)
                : QLabel(parent)
            {
                setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
                setTextFormat(Qt::PlainText);
                setTextInteractionFlags(Qt::NoTextInteraction);
                set_line(QString());
            }

            void set_line(const QString& text, bool error = false)
            {
                full_ = text;
                QPalette colours;
                if (error)
                {
                    colours.setColor(QPalette::WindowText, error_colour());
                }
                setPalette(colours);
                setToolTip(text);
                elide();
            }

        protected:
            void resizeEvent(QResizeEvent* event) override
            {
                QLabel::resizeEvent(event);
                elide();
            }

        private:
            void elide()
            {
                // A space keeps the height of an empty one.
                const QString line = QString(full_).replace(QLatin1Char('\n'), QLatin1Char(' '));
                setText(line.isEmpty() ? QString(QLatin1Char(' ')) : fontMetrics().elidedText(line, Qt::ElideRight, width()));
            }

            QString full_;
        };

        // Scrolls up and down only, and asks for the room its widget wants.
        class Page : public QScrollArea
        {
        public:
            Page(QWidget* widget, QWidget* parent)
                : QScrollArea(parent)
            {
                setWidget(widget);
                setWidgetResizable(true);
                setFrameShape(QFrame::NoFrame);
                setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
            }

            QSize sizeHint() const override
            {
                return widget()->sizeHint() + QSize(verticalScrollBar()->sizeHint().width(), 0);
            }
            QSize minimumSizeHint() const override
            {
                return { widget()->minimumSizeHint().width() + verticalScrollBar()->sizeHint().width(), 80 };
            }
        };

        // A command line: Up and Down go through what was sent.
        class CommandLine : public QLineEdit
        {
        public:
            using QLineEdit::QLineEdit;

            QString take()
            {
                const QString line = text().trimmed();
                clear();
                if (!line.isEmpty() && (history_.isEmpty() || history_.last() != line))
                {
                    history_ += line;
                }
                at_ = static_cast<int>(history_.size());
                return line;
            }

        protected:
            void keyPressEvent(QKeyEvent* event) override
            {
                const int step = event->key() == Qt::Key_Up ? -1 : event->key() == Qt::Key_Down ? 1
                                                                                                : 0;
                if (!step)
                {
                    QLineEdit::keyPressEvent(event);
                    return;
                }
                const int size = static_cast<int>(history_.size());
                at_ = std::clamp(at_ + step, 0, size);
                setText(at_ < size ? history_.at(at_) : QString());
            }

        private:
            QStringList history_;
            int at_ = 0;
        };

        QPlainTextEdit* log_view(QWidget* parent, const char* name)
        {
            auto* view = new QPlainTextEdit(parent);
            view->setObjectName(QLatin1String(name));
            view->setReadOnly(true);
            view->setMaximumBlockCount(kLogLines);
            view->setUndoRedoEnabled(false);
            return view;
        }

        void append(QPlainTextEdit& view, const QString& text, bool error = false)
        {
            // Follows the end unless the user has scrolled up.
            QScrollBar* bar = view.verticalScrollBar();
            const bool follow = bar->value() >= bar->maximum() - 1;
            QTextCursor end(view.document());
            end.movePosition(QTextCursor::End);
            QTextCharFormat format;
            if (error)
            {
                format.setForeground(error_colour());
            }
            if (!view.document()->isEmpty())
            {
                end.insertBlock();
            }
            end.insertText(text, format);
            if (follow)
            {
                bar->setValue(bar->maximum());
            }
        }
    } // namespace

    struct FlightPanel::Data
    {
        FlightPanel* self = nullptr;
        QPointer<FlightLink> link;
        FlightMenu* menu = nullptr;

        AircraftModel* model = nullptr;
        AircraftFilter* filter = nullptr;
        QLineEdit* search = nullptr;
        QTableView* table = nullptr;
        QLabel* time = nullptr;
        QPushButton* pause_all = nullptr;

        Line* title = nullptr;
        Line* details = nullptr;
        Line* remaining = nullptr;
        Line* message = nullptr;

        OrderEditor* editor = nullptr;
        QPushButton* give = nullptr;
        QPushButton* give_after = nullptr;
        QPushButton* cancel = nullptr;
        QPushButton* more = nullptr;
        QWidget* autopilot = nullptr;
        QComboBox* type = nullptr;
        QDoubleSpinBox* delay = nullptr;
        QPushButton* autopilot_off = nullptr;
        QPushButton* pause = nullptr;

        QPlainTextEdit* log = nullptr;
        QPlainTextEdit* console = nullptr;
        CommandLine* line = nullptr;

        qulonglong outside = 0;  // selected by the host, not in the list
        qulonglong reported = 0; // by entitySelected()
        bool reporting = false;  // entitySelected() is being emitted
        bool quiet = false;      // the selection is changed here, not by the user
        bool stale = true;       // changed while hidden
        std::uint64_t last_event = 0;
        QSet<int> typed; // commands of the console

        QPushButton* button(const char* name, const QString& text, const QString& help, const std::function<void()>& action)
        {
            auto* b = new QPushButton(text, self);
            b->setObjectName(QLatin1String(name));
            b->setToolTip(help);
            b->setAutoDefault(false);
            connect(b, &QPushButton::clicked, self, [this, action] {
                if (link)
                {
                    action();
                }
            });
            return b;
        }

        QWidget* top()
        {
            auto* widget = new QWidget(self);
            auto* layout = new QVBoxLayout(widget);
            layout->setContentsMargins(0, 0, 0, 0);
            auto* row = new QHBoxLayout;
            search = new QLineEdit(widget);
            search->setObjectName(QLatin1String("filter"));
            search->setPlaceholderText(tr("Filter by name, call sign or type"));
            search->setClearButtonEnabled(true);
            time = new QLabel(widget);
            time->setToolTip(tr("Time of the world"));
            pause_all = button("pauseAll", tr("Pause all"), tr("Stops the flight model for all aircraft"), [this] { link->pauseAll(pause_all->isChecked()); });
            pause_all->setCheckable(true);
            row->addWidget(search, 1);
            row->addWidget(time);
            row->addWidget(pause_all);
            layout->addLayout(row);

            model = new AircraftModel(self);
            filter = new AircraftFilter(self);
            filter->setSourceModel(model);
            table = new QTableView(widget);
            table->setObjectName(QLatin1String("aircraft"));
            table->setModel(filter);
            table->setSelectionBehavior(QAbstractItemView::SelectRows);
            table->setSelectionMode(QAbstractItemView::ExtendedSelection);
            table->setSortingEnabled(true);
            table->sortByColumn(AircraftModel::Name, Qt::AscendingOrder);
            table->setShowGrid(false);
            table->setWordWrap(false);
            table->setContextMenuPolicy(Qt::CustomContextMenu);
            table->verticalHeader()->hide();
            table->verticalHeader()->setDefaultSectionSize(table->fontMetrics().height() + 8);
            QHeaderView* header = table->horizontalHeader();
            header->setHighlightSections(false);
            header->setSectionsMovable(true);
            const int digit = table->fontMetrics().horizontalAdvance(QLatin1Char('0'));
            const int widths[] = { 16, 16, 24, 10, 10, 9, 15 }; // characters
            for (int i = 0; i < AircraftModel::Columns; ++i)
            {
                header->resizeSection(i, widths[i] * digit);
            }
            layout->addWidget(table, 1);

            connect(search, &QLineEdit::textChanged, self, [this](const QString& text) { filter->set_text(text); });
            connect(table->selectionModel(), &QItemSelectionModel::selectionChanged, self, [this] { selection_changed(); });
            connect(table, &QTableView::customContextMenuRequested, self, [this](const QPoint& at) {
                const EntityIds ids = self->selected();
                if (link && table->indexAt(at).isValid() && !ids.isEmpty())
                {
                    // Without exec(): the panel may be deleted while it is open.
                    auto* popup = new QMenu(self);
                    popup->setAttribute(Qt::WA_DeleteOnClose);
                    menu->fill(ids, *popup);
                    popup->popup(table->viewport()->mapToGlobal(at));
                }
            });
            return widget;
        }

        QWidget* orders_page()
        {
            auto* page = new QWidget(self);
            auto* layout = new QVBoxLayout(page);
            editor = new OrderEditor(link, page);
            layout->addWidget(editor);

            const auto send = [this](bool append) {
                if (const QString problem = editor->problem(); !problem.isEmpty())
                {
                    message->set_line(problem, true);
                    return;
                }
                link->order(self->selected(), { editor->form() }, append);
            };
            give = button("give", tr("Give order"), tr("Instead of the orders it has"), [send] { send(false); });
            give_after = button("giveAfter", tr("Add after"), tr("After the orders it has"), [send] { send(true); });
            cancel = button("cancel", tr("Cancel orders"), tr("Drops all of its orders"), [this] { link->cancelOrders(self->selected()); });
            pause = button("pause", tr("Pause"), tr("Stops the flight model for the selected aircraft"), [this] { link->pause(self->selected(), pause->isChecked()); });
            pause->setCheckable(true);
            more = button("more", tr("More"), tr("What the context menu offers"), [] {});
            auto* actions = new QMenu(more);
            more->setMenu(actions);
            connect(actions, &QMenu::aboutToShow, self, [this, actions] {
                actions->clear();
                menu->fill(self->selected(), *actions);
            });
            // Two by two: narrow enough for a dock.
            auto* buttons = new QGridLayout;
            buttons->addWidget(give, 0, 0);
            buttons->addWidget(give_after, 0, 1);
            buttons->addWidget(pause, 0, 2);
            buttons->addWidget(cancel, 1, 0, 1, 2);
            buttons->addWidget(more, 1, 2);
            layout->addLayout(buttons);

            autopilot = new QWidget(page);
            auto* pilot = new QGridLayout(autopilot);
            pilot->setContentsMargins(0, 0, 0, 0);
            type = new QComboBox(autopilot);
            type->setObjectName(QLatin1String("type"));
            type->setToolTip(tr("What it flies as"));
            type->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
            type->setMinimumContentsLength(8);
            type->addItem(tr("By its name"), QString());
            for (const ecs::VehicleType& t : ecs::vehicle_types())
            {
                type->addItem(title_of(t.name), text_of(t.name));
                QStringList aircraft;
                for (const std::string& other : t.aircraft)
                {
                    aircraft += text_of(other);
                }
                type->setItemData(type->count() - 1, aircraft.join(QLatin1String(", ")), Qt::ToolTipRole);
            }
            delay = new QDoubleSpinBox(autopilot);
            delay->setObjectName(QLatin1String("delay"));
            delay->setToolTip(tr("Takes over when the game has not moved it for this long"));
            delay->setRange(0.1, 3600.0);
            delay->setDecimals(1);
            delay->setValue(2.0);
            delay->setSuffix(tr(" s"));
            autopilot_off = button("autopilotOff", tr("Off"), tr("Leaves it to the game"), [this] { link->disableAutopilot(self->selected()); });
            pilot->addWidget(new QLabel(tr("Autopilot"), autopilot), 0, 0);
            pilot->addWidget(type, 0, 1, 1, 3);
            pilot->addWidget(delay, 1, 1);
            pilot->addWidget(button("autopilotOn", tr("On"), tr("Flies it when the game stops moving it"), [this] {
                                 link->enableAutopilot(self->selected(), type->currentData().toString(), delay->value());
                             }),
                             1,
                             2);
            pilot->addWidget(autopilot_off, 1, 3);
            pilot->setColumnStretch(1, 1);
            layout->addWidget(autopilot);
            layout->addStretch(1);

            return new Page(page, self);
        }

        QWidget* console_page()
        {
            auto* page = new QWidget(self);
            auto* layout = new QVBoxLayout(page);
            console = log_view(page, "console");
            console->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
            line = new CommandLine(page);
            line->setObjectName(QLatin1String("command"));
            line->setPlaceholderText(tr("Command, \"help\" lists them"));
            layout->addWidget(console, 1);
            layout->addWidget(line);
            connect(line, &QLineEdit::returnPressed, self, [this] {
                const QString text = line->take();
                if (link && !text.isEmpty())
                {
                    append(*console, QLatin1String("> ") + text);
                    typed.insert(link->command(text));
                }
            });
            return page;
        }

        void selection_changed()
        {
            if (quiet)
            {
                return;
            }
            const QModelIndexList rows = table->selectionModel()->selectedRows();
            outside = rows.isEmpty() ? outside : 0;
            show_selected();
            const EntityIds ids = self->selected();
            const qulonglong id = ids.isEmpty() ? 0 : ids.front();
            if (id != reported)
            {
                reported = id;
                if (id)
                {
                    reporting = true;
                    Q_EMIT self->entitySelected(id);
                    reporting = false;
                }
            }
        }

        // Without entitySelected().
        void select(const QModelIndex& source)
        {
            const QSignalBlocker keep(search); // the filter is set by hand below
            if (source.isValid() && !filter->mapFromSource(source).isValid())
            {
                search->clear();
                filter->set_text(QString());
            }
            quiet = true;
            if (source.isValid())
            {
                const QModelIndex index = filter->mapFromSource(source);
                table->selectionModel()->setCurrentIndex(index, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
                table->scrollTo(index);
                outside = 0;
            }
            else
            {
                table->clearSelection();
            }
            quiet = false;
        }

        void refresh()
        {
            if (!link)
            {
                return;
            }
            if (!self->isVisible())
            {
                stale = true;
                return;
            }
            stale = false;
            const ecs::ControlStatus& status = link->status();
            model->update(status.aircraft);
            if (outside)
            {
                // It has an autopilot or orders now.
                if (const QModelIndex source = model->index_of(outside); source.isValid())
                {
                    select(source);
                }
            }
            time->setText(time_of(status.time));
            pause_all->setChecked(status.paused);
            pause_all->setEnabled(link->connected());
            show_selected();
            show_events();
        }

        void show_selected()
        {
            if (!link)
            {
                return;
            }
            const EntityIds ids = self->selected();
            const ecs::AircraftStatus* a = ids.isEmpty() ? nullptr : link->find(ids.front());
            editor->setAircraft(ids);

            const bool usable = link->connected() && !ids.isEmpty() && !(ids.size() == 1 && link->isNoVehicle(ids.front()));
            bool ordered = false;
            bool piloted = false;
            for (const qulonglong id : ids)
            {
                const ecs::AircraftStatus* s = link->find(id);
                ordered = ordered || (s && !s->orders.empty());
                piloted = piloted || (s && s->autopilot != ecs::AutopilotState::Off);
            }
            give->setEnabled(usable);
            give_after->setEnabled(usable);
            cancel->setEnabled(usable && ordered);
            more->setEnabled(usable);
            autopilot->setEnabled(usable);
            autopilot_off->setEnabled(usable && piloted);
            pause->setChecked(a && a->paused);

            QString head;
            QString numbers;
            QString orders;
            if (!link->connected())
            {
                head = tr("The flight model is not loaded");
            }
            else if (ids.isEmpty())
            {
                head = tr("No aircraft selected");
            }
            else if (ids.size() > 1)
            {
                QStringList names;
                for (const qulonglong id : ids)
                {
                    names += link->name(id);
                }
                head = tr("%1 aircraft").arg(ids.size()) + QLatin1String(": ") + names.join(QLatin1String(", "));
            }
            else
            {
                head = link->name(ids.front()) + QLatin1String(": ") + (a ? state_of(*a) : usable ? tr("No flight AI")
                                                                                                  : tr("Nothing that flies"));
            }
            if (a && ids.size() == 1)
            {
                // What is known.
                QStringList known;
                const auto add = [&known](const QString& what, double value, int decimals, const char* unit) {
                    if (std::isfinite(value))
                    {
                        known += what.arg(number(value, decimals, unit));
                    }
                };
                add(tr("%1"), a->position.altitude, 0, " m");
                add(tr("%1 above ground"), a->height, 0, " m");
                add(tr("%1"), std::isfinite(a->airspeed) ? a->airspeed : a->ground_speed, 0, " m/s");
                add(tr("heading %1"), a->heading, 0, "\u00b0");
                add(tr("climb %1"), a->vertical_speed, 1, " m/s");
                add(tr("fuel %1"), a->fuel, 0, " kg");
                numbers = known.join(QLatin1String(", "));
                for (const std::string& o : a->orders)
                {
                    orders += (orders.isEmpty() ? tr("Orders: ") : QString(QLatin1String("; "))) + text_of(o);
                }
                orders = orders.isEmpty() ? tr("No orders") : orders;
            }
            title->set_line(head);
            details->set_line(numbers);
            remaining->set_line(orders);
        }

        void show_events()
        {
            for (const ecs::OrderEvent& e : link->events())
            {
                if (e.number <= last_event)
                {
                    continue;
                }
                last_event = e.number;
                const auto what = [&] {
                    switch (e.type)
                    {
                    case ecs::OrderEventType::Started:
                        return tr("started");
                    case ecs::OrderEventType::Finished:
                        return tr("finished");
                    case ecs::OrderEventType::Failed:
                        return tr("failed");
                    default:
                        return tr("cancelled");
                    }
                }();
                const QString why = e.text.empty() ? QString() : QLatin1String(" (") + text_of(e.text) + QLatin1Char(')');
                append(*log, time_of(e.time) + QLatin1String("  ") + text_of(e.name) + QLatin1String(": ") + text_of(e.order) + QLatin1Char(' ') + what + why, e.type == ecs::OrderEventType::Failed);
            }
        }
    };

    FlightPanel::FlightPanel(FlightLink* link, QWidget* parent)
        : QWidget(parent)
        , d(std::make_unique<Data>())
    {
        d->self = this;
        d->link = link;
        d->menu = new FlightMenu(link, this);
        d->menu->setShowProblems(false); // in the line below

        auto* below = new QWidget(this);
        auto* layout = new QVBoxLayout(below);
        layout->setContentsMargins(0, 0, 0, 0);
        d->title = new Line(below);
        d->title->setObjectName(QLatin1String("title"));
        QFont bold = d->title->font();
        bold.setBold(true);
        d->title->setFont(bold);
        d->details = new Line(below);
        d->details->setObjectName(QLatin1String("details"));
        d->remaining = new Line(below);
        d->remaining->setObjectName(QLatin1String("remaining"));
        d->message = new Line(below);
        d->message->setObjectName(QLatin1String("message"));
        QWidget* above = d->top();
        auto* tabs = new QTabWidget(below);
        tabs->setObjectName(QLatin1String("tabs"));
        tabs->addTab(d->orders_page(), tr("Orders"));
        d->log = log_view(this, "log");
        tabs->addTab(d->log, tr("Log"));
        tabs->addTab(d->console_page(), tr("Console"));
        layout->addWidget(d->title);
        layout->addWidget(d->details);
        layout->addWidget(d->remaining);
        layout->addWidget(tabs, 1);
        layout->addWidget(d->message);

        auto* splitter = new QSplitter(Qt::Vertical, this);
        splitter->addWidget(above);
        splitter->addWidget(below);
        splitter->setChildrenCollapsible(false);
        splitter->setStretchFactor(0, 1);
        splitter->setStretchFactor(1, 0);
        auto* all = new QVBoxLayout(this);
        all->addWidget(splitter);

        connect(link, &FlightLink::statusChanged, this, [this] { d->refresh(); });
        connect(link, &FlightLink::eventsChanged, this, [this] { d->refresh(); });
        connect(link, &FlightLink::controlChanged, this, [this] {
            // Ids and events of another world.
            d->outside = 0;
            d->reported = 0;
            d->last_event = 0;
            d->log->clear();
            d->quiet = true;
            d->model->update({});
            d->quiet = false;
        });
        connect(link, &FlightLink::answered, this, [this](int number, const QString& what, bool ok, const QString& text) {
            if (d->typed.remove(number))
            {
                append(*d->console, text, !ok);
                return;
            }
            const QString answer = what + QLatin1String(" - ") + text;
            d->message->set_line(answer, !ok);
            append(*d->log, time_of(d->link->status().time) + QLatin1String("  ") + answer, !ok);
        });
        d->show_selected();
    }

    FlightPanel::~FlightPanel() = default;

    EntityIds FlightPanel::selected() const
    {
        const QItemSelectionModel* selection = d->table->selectionModel();
        EntityIds ids;
        for (const QModelIndex& row : selection->selectedRows())
        {
            const qulonglong id = row.data(AircraftModel::kIdRole).toULongLong();
            if (row.row() == selection->currentIndex().row())
            {
                ids.prepend(id);
            }
            else
            {
                ids.append(id);
            }
        }
        if (ids.isEmpty() && d->outside)
        {
            ids.append(d->outside);
        }
        return ids;
    }

    void FlightPanel::selectEntity(qulonglong id)
    {
        if (d->reporting && id == d->reported)
        {
            return; // the host's list answers entitySelected(); several may be selected here
        }
        d->reported = id;
        if (d->link)
        {
            d->model->update(d->link->status().aircraft);
        }
        const QModelIndex source = d->model->index_of(id);
        d->outside = source.isValid() ? 0 : id;
        d->select(source);
        d->show_selected();
    }

    void FlightPanel::setPoint(double latitude, double longitude)
    {
        d->editor->setPoint(latitude, longitude);
    }

    void FlightPanel::showEvent(QShowEvent* event)
    {
        QWidget::showEvent(event);
        if (d->stale)
        {
            d->refresh();
        }
    }

} // namespace fm::qt
