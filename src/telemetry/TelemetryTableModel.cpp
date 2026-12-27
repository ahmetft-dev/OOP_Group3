#include "telemetry/TelemetryTableModel.h"
#include <cmath>
#include <type_traits>

#include <QString>

namespace
{

    QString uavTypeToString(UAVType type)
    {
        switch (type)
        {
        case UAVType::Recon:
            return QStringLiteral("Recon");
        case UAVType::Cargo:
            return QStringLiteral("Cargo");
        case UAVType::Relay:
            return QStringLiteral("Relay");
        }
        return QStringLiteral("Unknown");
    }

    QString flightModeToString(FlightMode mode)
    {
        switch (mode)
        {
        case FlightMode::Idle:
            return QStringLiteral("Idle");
        case FlightMode::FollowingRoute:
            return QStringLiteral("FollowingRoute");
        case FlightMode::Evading:
            return QStringLiteral("Evading");
        case FlightMode::ReturningHome:
            return QStringLiteral("ReturningHome");
        case FlightMode::Completed:
            return QStringLiteral("Completed");
        case FlightMode::Emergency:
            return QStringLiteral("Emergency");
        }
        return QStringLiteral("Unknown");
    }

    QString commStatusToString(CommStatus status)
    {
        switch (status)
        {
        case CommStatus::Connected:
            return QStringLiteral("Connected");
        case CommStatus::Relayed:
            return QStringLiteral("Relayed");
        case CommStatus::Disconnected:
            return QStringLiteral("Disconnected");
        }
        return QStringLiteral("Unknown");
    }

} // namespace

namespace
{
    template <typename T, typename = void>
    struct HasLandedAtBase : std::false_type {};

    template <typename T>
    struct HasLandedAtBase<T, std::void_t<decltype(std::declval<const T &>().landedAtBase)>> : std::true_type {};

    template <typename T>
    bool isLandedAtBase(const T &uav)
    {
        if constexpr (HasLandedAtBase<T>::value)
        {
            return uav.landedAtBase;
        }
        else
        {
            (void)uav;
            return false;
        }
    }
} // namespace
TelemetryTableModel::TelemetryTableModel(QObject *parent)
    : QAbstractTableModel(parent) {}

int TelemetryTableModel::rowCount(const QModelIndex &parent) const
{
    if (parent.isValid())
    {
        return 0;
    }
    return static_cast<int>(rows_.size());
}

int TelemetryTableModel::columnCount(const QModelIndex &parent) const
{
    if (parent.isValid())
    {
        return 0;
    }
    return ColCount;
}

QVariant TelemetryTableModel::data(const QModelIndex &index, int role) const
{
    if (!index.isValid() || role != Qt::DisplayRole)
    {
        return {};
    }

    const int row = index.row();
    if (row < 0 || row >= static_cast<int>(rows_.size()))
    {
        return {};
    }

    const UAVSnapshot &uav = rows_[static_cast<std::size_t>(row)];
    switch (index.column())
    {
    case ColId:
        return uav.id;
    case ColType:
        return uavTypeToString(uav.type);
    case ColPosition:
        return QStringLiteral("(%1, %2)")
            .arg(uav.position.x, 0, 'f', 1)
            .arg(uav.position.y, 0, 'f', 1);
    case ColSpeed:
        return QStringLiteral("%1 m/s").arg(uav.speed, 0, 'f', 1);
    case ColAltitude:
        if (isLandedAtBase(uav))
        {
            return QStringLiteral("0.0 m");
        }
        if (std::isfinite(uav.altitude) && uav.altitude > 0.0)
        {
            return QStringLiteral("%1 m").arg(uav.altitude, 0, 'f', 1);
        }
        return QStringLiteral("\u2014");
    case ColBattery:
        return QStringLiteral("%1%").arg(uav.batteryPct, 0, 'f', 1);
    case ColMode:
        return flightModeToString(uav.flightMode);
    case ColComm:
        return commStatusToString(uav.commStatus);
    default:
        return {};
    }
}

QVariant TelemetryTableModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (role != Qt::DisplayRole)
    {
        return {};
    }

    if (orientation == Qt::Vertical)
    {
        return section + 1;
    }

    switch (section)
    {
    case ColId:
        return QStringLiteral("ID");
    case ColType:
        return QStringLiteral("Type");
    case ColPosition:
        return QStringLiteral("Position");
    case ColSpeed:
        return QStringLiteral("Speed");
    case ColAltitude:
        return QStringLiteral("Altitude");
    case ColBattery:
        return QStringLiteral("Battery");
    case ColMode:
        return QStringLiteral("Mode");
    case ColComm:
        return QStringLiteral("Comm");
    default:
        return {};
    }
}

void TelemetryTableModel::updateFromSnapshot(const WorldSnapshot &snapshot)
{
    updateFromUavs(snapshot.uavs);
}

void TelemetryTableModel::updateFromFrame(const RecordedFrame &frame)
{
    updateFromUavs(frame.uavs);
}

void TelemetryTableModel::updateFromUavs(const std::vector<UAVSnapshot> &uavs)
{
    if (rows_.size() != uavs.size())
    {
        beginResetModel();
        rows_ = uavs;
        endResetModel();
        return;
    }

    rows_ = uavs;
    if (!rows_.empty())
    {
        emit dataChanged(index(0, 0),
                         index(static_cast<int>(rows_.size()) - 1, ColCount - 1),
                         {Qt::DisplayRole});
    }
}

void TelemetryTableModel::clear()
{
    if (rows_.empty())
    {
        return;
    }
    beginResetModel();
    rows_.clear();
    endResetModel();
}

int TelemetryTableModel::uavIdAtRow(int row) const
{
    if (row < 0 || row >= static_cast<int>(rows_.size()))
    {
        return -1;
    }
    return rows_[static_cast<std::size_t>(row)].id;
}

int TelemetryTableModel::rowForUavId(int uavId) const
{
    for (std::size_t i = 0; i < rows_.size(); ++i)
    {
        if (rows_[i].id == uavId)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}
