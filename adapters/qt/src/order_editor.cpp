#include "fm/qt/order_editor.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QCompleter>
#include <QFocusEvent>
#include <QFormLayout>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMenu>
#include <QPointer>
#include <QPushButton>
#include <QRegularExpression>
#include <QVBoxLayout>

#include "fm/ecs/control.hpp"
#include "text.hpp"

namespace fm::qt
{

    namespace
    {
        // Entries in a menu of runways or aircraft before it becomes one of submenus or is cut.
        constexpr int kMenuEntries = 25;

        // A combo box to choose from or to type into, filled when it is about to be used.
        class ChoiceBox : public QComboBox
        {
        public:
            using Choices = std::vector<std::pair<QString, QString>>; // shown, value

            explicit ChoiceBox(std::function<Choices()> choices)
                : choices_(std::move(choices))
            {
                setEditable(true);
                setInsertPolicy(QComboBox::NoInsert);
                setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
                setMinimumContentsLength(12);
                completer()->setFilterMode(Qt::MatchContains);
                completer()->setCompletionMode(QCompleter::PopupCompletion);
                refill();
            }

            void refill()
            {
                const QString text = currentText();
                const QSignalBlocker quiet(this);
                clear();
                for (const auto& [shown, value] : choices_())
                {
                    addItem(shown, value);
                }
                setCurrentIndex(findText(text));
                setEditText(text);
            }

            QString value() const
            {
                const QString text = currentText().trimmed();
                const int i = findText(text, Qt::MatchFixedString);
                return i >= 0 ? itemData(i).toString() : text;
            }
            void set_value(const QString& value)
            {
                refill();
                const int i = findData(value);
                setCurrentIndex(i);
                setEditText(i >= 0 ? itemText(i) : value);
            }

        protected:
            void showPopup() override
            {
                refill();
                QComboBox::showPopup();
            }
            void focusInEvent(QFocusEvent* event) override
            {
                if (event->reason() != Qt::PopupFocusReason)
                {
                    refill();
                }
                QComboBox::focusInEvent(event);
            }

        private:
            std::function<Choices()> choices_;
        };

        // What the values of a choice are called.
        QString title_of_choice(const std::string& choice)
        {
            static constexpr std::pair<const char*, const char*> kTitles[] = {
                { "tas", "m/s TAS" },
                { "cas", "m/s CAS" },
                { "mach", "Mach" },
                { "ktas", "kt TAS" },
                { "kcas", "kt CAS" },
                { "msl", "above sea level" },
                { "agl", "above ground" },
                { "keep", "as it is now" },
            };
            for (const auto& [name, title] : kTitles)
            {
                if (choice == name)
                {
                    return QLatin1String(title);
                }
            }
            return title_of(choice);
        }

        // "40,3" is 40.3 too: here nothing else has a comma.
        QString plain_number(const QString& text)
        {
            QString plain = text.trimmed();
            return plain.contains(QLatin1Char('.')) ? plain : plain.replace(QLatin1Char(','), QLatin1Char('.'));
        }

        // "40.1234, 32.5678", as maps copy it.
        bool read_point(const QString& text, double& latitude, double& longitude)
        {
            static const QRegularExpression pattern(QString(QLatin1String(R"(^\s*([-+]?\d+(?:\.\d+)?)\s*[,;\s]\s*([-+]?\d+(?:\.\d+)?)\s*$)")));
            const QRegularExpressionMatch match = pattern.match(text);
            latitude = match.captured(1).toDouble();
            longitude = match.captured(2).toDouble();
            return match.hasMatch() && std::abs(latitude) <= 90.0 && std::abs(longitude) <= 180.0;
        }
    } // namespace

    struct OrderEditor::Data
    {
        struct Field
        {
            ecs::ParameterInfo info;
            QWidget* widget = nullptr;
        };

        OrderEditor* self = nullptr;
        QPointer<FlightLink> link;
        EntityIds aircraft;
        QComboBox* orders = nullptr;
        QLabel* help = nullptr;
        QWidget* form = nullptr;
        std::vector<Field> fields;

        const Field* field(const QString& name) const
        {
            const auto found = std::find_if(fields.begin(), fields.end(), [&](const Field& f) { return text_of(f.info.name) == name; });
            return found == fields.end() ? nullptr : &*found;
        }

        static QString value(const Field& f)
        {
            if (const auto* edit = qobject_cast<const QLineEdit*>(f.widget))
            {
                return plain_number(edit->text());
            }
            if (const auto* box = qobject_cast<const QCheckBox*>(f.widget))
            {
                return QLatin1String(box->isChecked() ? "true" : "false");
            }
            if (const auto* choice = dynamic_cast<const ChoiceBox*>(f.widget))
            {
                return choice->value();
            }
            return qobject_cast<const QComboBox*>(f.widget)->currentData().toString();
        }

        static void set_value(const Field& f, const QString& text)
        {
            if (auto* edit = qobject_cast<QLineEdit*>(f.widget))
            {
                edit->setText(text);
                edit->setCursorPosition(0);
            }
            else if (auto* box = qobject_cast<QCheckBox*>(f.widget))
            {
                box->setChecked(text == QLatin1String("true"));
            }
            else if (auto* choice = dynamic_cast<ChoiceBox*>(f.widget))
            {
                choice->set_value(text);
            }
            else if (auto* combo = qobject_cast<QComboBox*>(f.widget))
            {
                combo->setCurrentIndex(std::max(0, combo->findData(text)));
            }
        }

        // What is wrong with a field, empty = nothing.
        static QString problem(const Field& f)
        {
            const QString text = value(f);
            const QString name = title_of(f.info.name);
            if (text.isEmpty())
            {
                return f.info.required ? tr("%1 is needed").arg(name) : QString();
            }
            if (f.info.kind != ecs::ParameterKind::Number && f.info.kind != ecs::ParameterKind::Integer)
            {
                return {};
            }
            bool ok = false;
            const double number = f.info.kind == ecs::ParameterKind::Integer ? text.toInt(&ok) : QLocale::c().toDouble(text, &ok);
            if (!ok || !std::isfinite(number))
            {
                return tr("%1: '%2' is not a number").arg(name, text);
            }
            if (number < f.info.min || number > f.info.max)
            {
                return number < f.info.min ? tr("%1 is less than %2").arg(name).arg(f.info.min) : tr("%1 is more than %2").arg(name).arg(f.info.max);
            }
            return {};
        }

        ChoiceBox::Choices runways() const
        {
            ChoiceBox::Choices all;
            for (const Airport& airport : airports_of(link ? link->runways() : std::vector<ecs::NamedRunway> {}))
            {
                if (airport.runways.size() > 1)
                {
                    all.emplace_back(airport.name, airport.name);
                }
                for (const QString& runway : airport.runways)
                {
                    all.emplace_back(runway, runway);
                }
            }
            return all;
        }

        ChoiceBox::Choices leaders() const
        {
            ChoiceBox::Choices all;
            if (link)
            {
                for (const ecs::AircraftStatus& a : link->status().aircraft)
                {
                    if (!aircraft.contains(a.id))
                    {
                        all.emplace_back(name_of(a), number_of(a.id));
                    }
                }
            }
            std::sort(all.begin(), all.end(), [](const auto& a, const auto& b) { return in_order(a.first, b.first); });
            return all;
        }

        void add_field(const ecs::ParameterInfo& p, QWidget* parent)
        {
            Field f { p, nullptr };
            const auto changed = [this] { Q_EMIT self->changed(); };
            switch (p.kind)
            {
            case ecs::ParameterKind::Number:
            case ecs::ParameterKind::Integer:
            {
                auto* edit = new QLineEdit(parent);
                edit->setPlaceholderText(p.required ? tr("needed") : p.default_value.empty() ? tr("optional")
                                                                                             : text_of(p.default_value));
                edit->setMinimumWidth(60);
                connect(edit, &QLineEdit::textChanged, self, changed);
                f.widget = edit;
                break;
            }
            case ecs::ParameterKind::Flag:
            {
                auto* box = new QCheckBox(parent);
                box->setChecked(p.default_value == "true");
                connect(box, &QCheckBox::toggled, self, changed);
                f.widget = box;
                break;
            }
            case ecs::ParameterKind::Choice:
            {
                auto* combo = new QComboBox(parent);
                combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
                combo->setMinimumContentsLength(10);
                for (const std::string& choice : p.choices)
                {
                    combo->addItem(title_of_choice(choice), text_of(choice));
                }
                combo->setCurrentIndex(std::max(0, combo->findData(text_of(p.default_value))));
                connect(combo, &QComboBox::currentTextChanged, self, changed);
                f.widget = combo;
                break;
            }
            case ecs::ParameterKind::Runway:
            case ecs::ParameterKind::Entity:
            {
                const bool runway = p.kind == ecs::ParameterKind::Runway;
                auto* box = new ChoiceBox([this, runway] { return runway ? runways() : leaders(); });
                box->setParent(parent);
                box->lineEdit()->setPlaceholderText(p.required ? tr("needed") : tr("optional"));
                connect(box, &QComboBox::editTextChanged, self, changed);
                f.widget = box;
                break;
            }
            }
            f.widget->setObjectName(text_of(p.name));
            f.widget->setToolTip(text_of(p.help));
            fields.push_back(std::move(f));
        }

        QPushButton* point_button(QWidget* parent)
        {
            auto* button = new QPushButton(tr("From"), parent);
            button->setObjectName(QLatin1String("point"));
            button->setAutoDefault(false);
            button->setToolTip(tr("Take the point from an aircraft, a runway or the clipboard"));
            auto* menu = new QMenu(button);
            button->setMenu(menu);
            connect(menu, &QMenu::aboutToShow, self, [this, menu] { fill_points(*menu); });
            return button;
        }

        void fill_points(QMenu& menu)
        {
            menu.clear();
            const auto add = [this](QMenu& into, const QString& name, const GeoPoint& at) {
                into.addAction(name, self, [this, at] { self->setPoint(at.latitude, at.longitude); });
            };
            const ecs::AircraftStatus* own = link && aircraft.size() == 1 ? link->find(aircraft.front()) : nullptr;
            if (own && std::isfinite(own->position.latitude))
            {
                add(menu, tr("Its own position"), own->position);
            }
            double latitude = 0.0;
            double longitude = 0.0;
            QAction* paste = menu.addAction(tr("Paste \"latitude, longitude\""));
            paste->setEnabled(read_point(QGuiApplication::clipboard()->text(), latitude, longitude));
            connect(paste, &QAction::triggered, self, [this, latitude, longitude] { self->setPoint(latitude, longitude); });

            QMenu* near_runway = menu.addMenu(tr("Runway"));
            const std::vector<ecs::NamedRunway> all = link ? link->runways() : std::vector<ecs::NamedRunway> {};
            for (const Airport& airport : airports_of(all))
            {
                const auto runway = std::find_if(all.begin(), all.end(), [&](const ecs::NamedRunway& r) { return text_of(r.name) == airport.runways.front(); });
                add(*near_runway, airport.name, runway->threshold);
            }
            near_runway->setEnabled(!all.empty());

            QMenu* others = menu.addMenu(tr("Aircraft"));
            for (const auto& [name, number] : leaders())
            {
                for (const ecs::AircraftStatus& a : link->status().aircraft)
                {
                    if (number_of(a.id) == number && std::isfinite(a.position.latitude) && others->actions().size() < kMenuEntries)
                    {
                        add(*others, name, a.position);
                    }
                }
            }
            others->setEnabled(!others->isEmpty());
        }

        void build()
        {
            const ecs::OrderInfo* info = ecs::order_info(orders->currentData().toString().toStdString());
            fields.clear();
            auto* fresh = new QWidget(self);
            auto* rows = new QFormLayout(fresh);
            rows->setContentsMargins(0, 0, 0, 0);
            rows->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            help->setText(info ? text_of(info->help) : QString());
            for (const ecs::ParameterInfo& p : info ? info->parameters : std::vector<ecs::ParameterInfo> {})
            {
                add_field(p, fresh);
            }
            const auto widget = [this](const std::string& name) -> QWidget* {
                const Field* f = field(text_of(name));
                return f ? f->widget : nullptr;
            };
            const auto beside = [fresh](std::initializer_list<QWidget*> widgets) {
                auto* row = new QHBoxLayout;
                for (QWidget* w : widgets)
                {
                    if (w)
                    {
                        row->addWidget(w, qobject_cast<QLineEdit*>(w) ? 1 : 0);
                    }
                }
                return row;
            };
            for (const Field& f : fields)
            {
                const std::string& name = f.info.name;
                auto* label = new QLabel(title_of(name) + (f.info.required ? QLatin1String(" *") : QLatin1String("")), fresh);
                label->setToolTip(text_of(f.info.help));
                if (name == "latitude" && widget("longitude"))
                {
                    label->setText(tr("Position") + (f.info.required ? QLatin1String(" *") : QLatin1String("")));
                    rows->addRow(label, beside({ f.widget, widget("longitude"), point_button(fresh) }));
                    continue;
                }
                // "speed_ref" says what "speed" is: beside it.
                if (name == "longitude" || (name.size() > 4 && name.ends_with("_ref") && widget(name.substr(0, name.size() - 4))))
                {
                    delete label;
                    continue;
                }
                QWidget* ref = widget(name + "_ref");
                QLabel* unit = f.info.unit.empty() || name == "speed" ? nullptr : new QLabel(text_of(f.info.unit), fresh);
                rows->addRow(label, beside({ f.widget, unit, ref }));
            }
            if (const Field* latitude = field(QLatin1String("latitude")))
            {
                auto* edit = qobject_cast<QLineEdit*>(latitude->widget);
                auto* longitude = qobject_cast<QLineEdit*>(widget("longitude"));
                if (edit && longitude)
                {
                    edit->setPlaceholderText(latitude->info.required ? tr("latitude") : tr("here"));
                    longitude->setPlaceholderText(latitude->info.required ? tr("longitude") : tr("here"));
                }
            }
            if (form)
            {
                delete self->layout()->replaceWidget(form, fresh); // the item of the old one
                form->hide();
                form->deleteLater();
            }
            else
            {
                self->layout()->addWidget(fresh);
            }
            form = fresh;
        }
    };

    OrderEditor::OrderEditor(FlightLink* link, QWidget* parent)
        : QWidget(parent)
        , d(std::make_unique<Data>())
    {
        d->self = this;
        d->link = link;
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(0, 0, 0, 0);
        d->orders = new QComboBox(this);
        d->orders->setObjectName(QLatin1String("order"));
        for (const ecs::OrderInfo& info : ecs::order_catalogue())
        {
            d->orders->addItem(title_of(info.name), text_of(info.name));
            d->orders->setItemData(d->orders->count() - 1, text_of(info.help), Qt::ToolTipRole);
        }
        d->help = new QLabel(this);
        d->help->setWordWrap(true);
        layout->addWidget(d->orders);
        layout->addWidget(d->help);
        connect(d->orders, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] {
            d->build();
            Q_EMIT changed();
        });
        setOrder(QLatin1String("GoTo"));
        if (!d->form)
        {
            d->build();
        }
    }

    OrderEditor::~OrderEditor() = default;

    void OrderEditor::setAircraft(const EntityIds& ids)
    {
        d->aircraft = ids;
    }

    QString OrderEditor::order() const
    {
        return d->orders->currentData().toString();
    }

    QString OrderEditor::value(const QString& parameter) const
    {
        const Data::Field* f = d->field(parameter);
        return f ? Data::value(*f) : QString();
    }

    void OrderEditor::setValue(const QString& parameter, const QString& text)
    {
        if (const Data::Field* f = d->field(parameter))
        {
            Data::set_value(*f, text);
        }
    }

    ecs::OrderForm OrderEditor::form() const
    {
        ecs::OrderForm form { order().toStdString(), {} };
        for (const Data::Field& f : d->fields)
        {
            if (const QString text = Data::value(f); !text.isEmpty())
            {
                form.values[f.info.name] = text.toStdString();
            }
        }
        return form;
    }

    QString OrderEditor::problem() const
    {
        for (const Data::Field& f : d->fields)
        {
            if (const QString what = Data::problem(f); !what.isEmpty())
            {
                return what;
            }
        }
        // Half a point is none.
        if (d->field(QLatin1String("latitude")) && value(QLatin1String("latitude")).isEmpty() != value(QLatin1String("longitude")).isEmpty())
        {
            return tr("The position needs latitude and longitude");
        }
        return {};
    }

    void OrderEditor::setOrder(const QString& name)
    {
        const int i = d->orders->findData(name, Qt::UserRole, Qt::MatchFixedString);
        if (i >= 0)
        {
            d->orders->setCurrentIndex(i);
        }
    }

    void OrderEditor::setPoint(double latitude, double longitude)
    {
        if (!d->field(QLatin1String("latitude")))
        {
            setOrder(QLatin1String("GoTo"));
        }
        setValue(QLatin1String("latitude"), QString::number(latitude, 'f', 6));
        setValue(QLatin1String("longitude"), QString::number(longitude, 'f', 6));
    }

} // namespace fm::qt
