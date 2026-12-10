#ifndef TELEMETRY_TABLE_MODEL_H
#define TELEMETRY_TABLE_MODEL_H

#include "core/Types.h"
#include "telemetry/RecordedFrame.h"

#include <QAbstractTableModel>
#include <vector>

class TelemetryTableModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    enum Column
    {
        ColId = 0,
        ColType,
        ColPosition,
        ColSpeed,
        ColAltitude,
        ColBattery,
        ColMode,
        ColComm,
        ColCount
    };

    explicit TelemetryTableModel(QObject *parent = nullptr);

    int rowCount(const QModelIndex &parent = QModelIndex()) const override;
    int columnCount(const QModelIndex &parent = QModelIndex()) const override;
    QVariant data(const QModelIndex &index, int role = Qt::DisplayRole) const override;
    QVariant headerData(int section, Qt::Orientation orientation,
                        int role = Qt::DisplayRole) const override;

    void updateFromSnapshot(const WorldSnapshot &snapshot);
    void updateFromFrame(const RecordedFrame &frame);
    void updateFromUavs(const std::vector<UAVSnapshot> &uavs);
    void clear();

    int uavIdAtRow(int row) const;
    int rowForUavId(int uavId) const;

private:
    std::vector<UAVSnapshot> rows_;
};

#endif // TELEMETRY_TABLE_MODEL_H