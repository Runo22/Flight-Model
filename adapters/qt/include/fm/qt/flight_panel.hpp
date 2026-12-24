// FlightPanel: the flight model as one widget, for a window or a dock. The aircraft and what they
// do, orders with their values, the autopilot, the event log, a console for text commands.
//
//   auto* panel = new fm::qt::FlightPanel(link);
//   dock->setWidget(panel);
//
//   // Together with another list of entities, e.g. rpe's:
//   connect(browser, &Browser::entityIdSelected, panel, &fm::qt::FlightPanel::selectEntity);
//   connect(panel, &fm::qt::FlightPanel::entitySelected, browser, qOverload<qulonglong>(&Browser::selectEntity));
//   // A click into a map or the 3D view, as the point of the order being filled in:
//   connect(view, &View::clicked, panel, &fm::qt::FlightPanel::setPoint);
//
// It is only refreshed while it is visible. It has the colours of the application.
#pragma once

#include <memory>

#include <QWidget>

#include "fm/qt/flight_link.hpp"

namespace fm::qt
{

    class FlightPanel : public QWidget
    {
        Q_OBJECT

    public:
        // `link` must outlive it.
        explicit FlightPanel(FlightLink* link, QWidget* parent = nullptr);
        ~FlightPanel() override;

        // Whom orders go to: the selected aircraft, the current one first.
        EntityIds selected() const;

    public Q_SLOTS:
        // Any entity, also one that is not in the list yet: the autopilot can be switched on for it.
        void selectEntity(qulonglong id);
        // Degrees; into the order form.
        void setPoint(double latitude, double longitude);

    Q_SIGNALS:
        // The user picked an aircraft here; not emitted by selectEntity().
        void entitySelected(qulonglong id);

    protected:
        void showEvent(QShowEvent* event) override;

    private:
        struct Data;
        std::unique_ptr<Data> d;
    };

} // namespace fm::qt
