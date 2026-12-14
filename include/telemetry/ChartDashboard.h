#ifndef CHART_DASHBOARD_H
#define CHART_DASHBOARD_H

#include "core/Types.h"
#include "telemetry/RecordedFrame.h"

#include <QWidget>
#include <cstddef>
#include <deque>
#include <map>

class QComboBox;
class QChart;
class QChartView;
class QLineSeries;
class QValueAxis;

class ChartDashboard : public QWidget
{
    Q_OBJECT

public:
    explicit ChartDashboard(QWidget *parent = nullptr,
                            std::size_t maxSamplesPerUav = 600);

    void updateFromSnapshot(const WorldSnapshot &snapshot);
    void updateFromFrame(const RecordedFrame &frame);
    void selectUav(int uavId);
    void clear();

    int selectedUavId() const;
    int batteryPointCount() const;
    int speedPointCount() const;

signals:
    void uavSelectionChanged(int uavId);

private:
    struct SamplePoint
    {
        double timeSec = 0.0;
        double batteryPct = 0.0;
        double speed = 0.0;
    };

    void appendSampleData(double timeSec, const std::vector<UAVSnapshot> &uavs);
    void syncSelectorItems();
    void rebuildActiveSeries();

    std::size_t maxSamplesPerUav_ = 600;
    int selectedUavId_ = -1;
    std::map<int, std::deque<SamplePoint>> history_;

    QComboBox *uavSelector_ = nullptr;
    QChart *batteryChart_ = nullptr;
    QChart *speedChart_ = nullptr;
    QChartView *batteryChartView_ = nullptr;
    QChartView *speedChartView_ = nullptr;
    QLineSeries *batterySeries_ = nullptr;
    QLineSeries *speedSeries_ = nullptr;
    QValueAxis *batteryAxisX_ = nullptr;
    QValueAxis *batteryAxisY_ = nullptr;
    QValueAxis *speedAxisX_ = nullptr;
    QValueAxis *speedAxisY_ = nullptr;
};

#endif // CHART_DASHBOARD_H