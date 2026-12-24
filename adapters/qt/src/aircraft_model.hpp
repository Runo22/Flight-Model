// The aircraft of a status as a table.
#pragma once

#include <vector>

#include <QAbstractTableModel>
#include <QSortFilterProxyModel>
#include <QStringList>
#include <QVariant>

#include "fm/ecs/control.hpp"

namespace fm::qt
{

    class AircraftModel : public QAbstractTableModel
    {
    public:
        enum Column
        {
            Name,
            State,
            Order,
            Altitude,
            Speed,
            Heading,
            Type,
            Columns,
        };
        static constexpr bool is_number(int column)
        {
            return column >= Altitude && column <= Heading;
        }
        static constexpr int kIdRole = Qt::UserRole;       // qulonglong
        static constexpr int kSortRole = Qt::UserRole + 1; // a text or a number

        using QAbstractTableModel::QAbstractTableModel;

        // `aircraft` is sorted by id. Rows that stay keep their selection.
        void update(const std::vector<ecs::AircraftStatus>& aircraft);
        QModelIndex index_of(qulonglong id) const;

        int rowCount(const QModelIndex& parent = {}) const override;
        int columnCount(const QModelIndex& parent = {}) const override;
        QVariant data(const QModelIndex& index, int role) const override;
        QVariant headerData(int section, Qt::Orientation orientation, int role) const override;

    private:
        struct Row
        {
            qulonglong id = 0;
            QString cells[Columns];
            QString orders; // all of them, one on a line
            double altitude = 0.0;
            double speed = 0.0;
            double heading = 0.0;
        };
        static Row row_of(const ecs::AircraftStatus& a);

        std::vector<Row> rows_;
    };

    // Sorted ("Viper-2" before "Viper-10") and filtered by parts of name, call sign or type.
    class AircraftFilter : public QSortFilterProxyModel
    {
    public:
        explicit AircraftFilter(QObject* parent = nullptr);
        void set_text(const QString& text);

    protected:
        bool lessThan(const QModelIndex& a, const QModelIndex& b) const override;
        bool filterAcceptsRow(int row, const QModelIndex& parent) const override;

    private:
        std::string text_;
    };

} // namespace fm::qt
