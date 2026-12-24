// OrderEditor: a form for one order: which one, and a field for each of its parameters. Built from
// ecs::order_catalogue(), so a new order of the flight model appears by itself.
//
//   auto* editor = new fm::qt::OrderEditor(link);
//   editor->setAircraft({ id });
//   editor->setOrder("Loiter");
//   connect(map, &Map::clicked, editor, &fm::qt::OrderEditor::setPoint); // latitude, longitude
//   ...
//   if (editor->problem().isEmpty()) { link->order({ id }, { editor->form() }); }
#pragma once

#include <memory>

#include <QWidget>

#include "fm/qt/flight_link.hpp"

namespace fm::qt
{

    class OrderEditor : public QWidget
    {
        Q_OBJECT

    public:
        // `link` must outlive it.
        explicit OrderEditor(FlightLink* link, QWidget* parent = nullptr);
        ~OrderEditor() override;

        // Whom the order is for: "its own position" is theirs, and they are not offered as leaders.
        void setAircraft(const EntityIds& ids);

        QString order() const;
        // The value of a parameter as text, empty = left out.
        QString value(const QString& parameter) const;
        void setValue(const QString& parameter, const QString& text);

        ecs::OrderForm form() const;
        // What is missing or wrong, empty = nothing that can be told here.
        QString problem() const;

    public Q_SLOTS:
        void setOrder(const QString& name);
        // Into an order that takes a point; another one becomes a GoTo.
        void setPoint(double latitude, double longitude);

    Q_SIGNALS:
        void changed();

    private:
        struct Data;
        std::unique_ptr<Data> d;
    };

} // namespace fm::qt
