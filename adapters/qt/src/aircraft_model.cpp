#include "aircraft_model.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <QCoreApplication>

#include "text.hpp"

namespace fm::qt
{

    namespace
    {
        double sortable(double value)
        {
            return std::isfinite(value) ? value : -1e12;
        }
    } // namespace

    AircraftModel::Row AircraftModel::row_of(const ecs::AircraftStatus& a)
    {
        Row row;
        row.id = a.id;
        row.cells[Name] = name_of(a);
        row.cells[Type] = a.type.empty() ? QString(QLatin1Char('-')) : text_of(a.type);
        row.cells[State] = state_of(a);
        if (!a.orders.empty())
        {
            row.cells[Order] = text_of(a.orders.front()) + (a.orders.size() > 1 ? QString(QLatin1String(" (+%1)")).arg(a.orders.size() - 1) : QString());
            for (const std::string& o : a.orders)
            {
                row.orders += (row.orders.isEmpty() ? QString() : QString(QLatin1Char('\n'))) + text_of(o);
            }
        }
        const double speed = std::isfinite(a.airspeed) ? a.airspeed : a.ground_speed;
        row.cells[Altitude] = number(a.position.altitude, 0, " m");
        row.cells[Speed] = number(speed, 0, " m/s");
        row.cells[Heading] = number(a.heading, 0, "\u00b0");
        row.altitude = sortable(a.position.altitude);
        row.speed = sortable(speed);
        row.heading = sortable(a.heading);
        return row;
    }

    void AircraftModel::update(const std::vector<ecs::AircraftStatus>& aircraft)
    {
        // Both are sorted by id: side by side.
        int at = 0;
        for (const ecs::AircraftStatus& a : aircraft)
        {
            int gone = at;
            while (gone < static_cast<int>(rows_.size()) && rows_[static_cast<std::size_t>(gone)].id < a.id)
            {
                ++gone;
            }
            if (gone > at)
            {
                beginRemoveRows({}, at, gone - 1);
                rows_.erase(rows_.begin() + at, rows_.begin() + gone);
                endRemoveRows();
            }
            Row row = row_of(a);
            if (at == static_cast<int>(rows_.size()) || rows_[static_cast<std::size_t>(at)].id != a.id)
            {
                beginInsertRows({}, at, at);
                rows_.insert(rows_.begin() + at, std::move(row));
                endInsertRows();
            }
            else
            {
                Row& old = rows_[static_cast<std::size_t>(at)];
                const bool same = std::equal(std::begin(row.cells), std::end(row.cells), std::begin(old.cells)) && row.orders == old.orders;
                old = std::move(row);
                if (!same)
                {
                    Q_EMIT dataChanged(index(at, 0), index(at, Columns - 1));
                }
            }
            ++at;
        }
        if (at < static_cast<int>(rows_.size()))
        {
            beginRemoveRows({}, at, static_cast<int>(rows_.size()) - 1);
            rows_.erase(rows_.begin() + at, rows_.end());
            endRemoveRows();
        }
    }

    QModelIndex AircraftModel::index_of(qulonglong id) const
    {
        const auto found = std::lower_bound(rows_.begin(), rows_.end(), id, [](const Row& r, qulonglong wanted) { return r.id < wanted; });
        return found != rows_.end() && found->id == id ? index(static_cast<int>(found - rows_.begin()), 0) : QModelIndex();
    }

    int AircraftModel::rowCount(const QModelIndex& parent) const
    {
        return parent.isValid() ? 0 : static_cast<int>(rows_.size());
    }

    int AircraftModel::columnCount(const QModelIndex& parent) const
    {
        return parent.isValid() ? 0 : Columns;
    }

    QVariant AircraftModel::data(const QModelIndex& index, int role) const
    {
        if (!index.isValid() || index.row() >= static_cast<int>(rows_.size()))
        {
            return {};
        }
        const Row& row = rows_[static_cast<std::size_t>(index.row())];
        const int column = index.column();
        switch (role)
        {
        case Qt::DisplayRole:
            return row.cells[column];
        case Qt::ToolTipRole:
            return column == Name ? number_of(row.id) + QLatin1Char(' ') + row.cells[Name] : column == Order ? row.orders
                                                                                                             : row.cells[column];
        case Qt::TextAlignmentRole:
            return is_number(column) ? QVariant(static_cast<int>(Qt::AlignRight | Qt::AlignVCenter)) : QVariant();
        case kIdRole:
            return row.id;
        case kSortRole:
            return column == Altitude ? QVariant(row.altitude) : column == Speed ? QVariant(row.speed)
                : column == Heading                                              ? QVariant(row.heading)
                                                                                 : QVariant(row.cells[column]);
        default:
            return {};
        }
    }

    QVariant AircraftModel::headerData(int section, Qt::Orientation orientation, int role) const
    {
        static constexpr const char* kTitles[Columns] = { "Aircraft", "State", "Order", "Altitude", "Speed", "Heading", "Type" };
        if (orientation != Qt::Horizontal || role != Qt::DisplayRole || section < 0 || section >= Columns)
        {
            return {};
        }
        return QCoreApplication::translate("fm::qt", kTitles[section]);
    }

    // --- Filter ----------------------------------------------------------------------------

    AircraftFilter::AircraftFilter(QObject* parent)
        : QSortFilterProxyModel(parent)
    {
        setSortRole(AircraftModel::kSortRole);
        setDynamicSortFilter(true);
    }

    void AircraftFilter::set_text(const QString& text)
    {
        text_ = text.toStdString();
        invalidateFilter();
    }

    bool AircraftFilter::lessThan(const QModelIndex& a, const QModelIndex& b) const
    {
        if (AircraftModel::is_number(a.column()))
        {
            return a.data(AircraftModel::kSortRole).toDouble() < b.data(AircraftModel::kSortRole).toDouble();
        }
        return in_order(a.data().toString(), b.data().toString());
    }

    bool AircraftFilter::filterAcceptsRow(int row, const QModelIndex& parent) const
    {
        const auto cell = [&](int column) { return sourceModel()->index(row, column, parent).data().toString().toStdString(); };
        return text_.empty() || ecs::detail::contains_parts(cell(AircraftModel::Name), text_) || ecs::detail::contains_parts(cell(AircraftModel::Type), text_);
    }

} // namespace fm::qt
