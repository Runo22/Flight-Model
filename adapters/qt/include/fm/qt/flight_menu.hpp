// FlightMenu: the flight model's entries for the context menu of an entity: take off, land, go to,
// loiter, hold, follow, formation, orders after these, autopilot, pause.
//
//   auto* menu = new fm::qt::FlightMenu(link, window);
//
//   // Any menu of yours:
//   QMenu popup;
//   menu->addTo(entity_id, popup);                  // as a submenu "Flight"
//
//   // The entity list of rpe (its hook has the same arguments; no dependency on rpe here):
//   const int hook = browser->addEntityMenuHook([menu](qulonglong id, QMenu& m) { menu->addTo(id, m); });
//   ...
//   browser->removeMenuHook(hook);                  // before `menu` is deleted
//
// Entries with "..." open a form (OrderEditor). What went wrong is shown in a message box, see
// setShowProblems(). On the GUI thread.
#pragma once

#include <memory>

#include <QObject>
#include <QString>

#include "fm/qt/flight_link.hpp"

class QMenu;

namespace fm::qt
{

    class FlightMenu : public QObject
    {
        Q_OBJECT

    public:
        // `link` must outlive it. When `parent` is a widget, the forms belong to its window.
        explicit FlightMenu(FlightLink* link, QObject* parent = nullptr);
        // Closes the forms that are still open.
        ~FlightMenu() override;

        // A submenu for the entity, or for several (the first one leads a formation). Nothing for
        // an entity that is known to have no game transform. A submenu of that title that is there
        // already is used.
        void addTo(qulonglong id, QMenu& menu);
        void addTo(const EntityIds& ids, QMenu& menu);
        // The same entries without a submenu.
        void fill(const EntityIds& ids, QMenu& menu);

        void setTitle(const QString& title);
        // false: the host shows the answers, see FlightLink::answered().
        void setShowProblems(bool on);

        // The form for an order.
        void openEditor(const EntityIds& ids, const QString& order, bool append = false);

    private:
        struct Data;
        std::unique_ptr<Data> d;
    };

} // namespace fm::qt
