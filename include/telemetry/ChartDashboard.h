#ifndef CHART_DASHBOARD_H
#define CHART_DASHBOARD_H

#include "core/Types.h"
#include "telemetry/RecordedFrame.h"

#include <QList>
#include <QPointF>
#include <QWidget>
#include <cstddef>
#include <deque>
#include <map>
#include <vector>

class QComboBox;
class QChart;
class QChartView;
class QLineSeries;
class QValueAxis;
class TelemetryRecorder;

class ChartDashboard : public QWidget
{
    Q_OBJECT

public:
    explicit ChartDashboard(QWidget *parent = nullptr,
                            std::size_t maxSamplesPerUav = 600);

    void updateFromSnapshot(const WorldSnapshot &snapshot);
    void updateFromFrame(const RecordedFrame &frame);
    void updateFromReplayWindow(const TelemetryRecorder &recorder, std::size_t currentIndex);
    void updateFromReplayFrames(const std::vector<RecordedFrame> &frames);
    void exitReplayView();
    void selectUav(int uavId);
    void clear();

    int selectedUavId() const;
    int batteryPointCount() const;
    int speedPointCount() const;
    QList<QPointF> batteryPoints() const;
    QList<QPointF> speedPoints() const;
    bool isInReplayView() const;

signals:
    void uavSelectionChanged(int uavId);

private:
    struct SamplePoint
    {
        double timeSec = 0.0;
        double batteryPct = 0.0;
        double speed = 0.0;
    };

    using HistoryMap = std::map<int, std::deque<SamplePoint>>;

    void appendSampleToHistory(HistoryMap &target,
                               double timeSec,
                               const std::vector<UAVSnapshot> &uavs,
                               bool truncateFutureOnRewind);
    const HistoryMap &activeHistory() const;
    void ensureValidSelection();
    void syncSelectorItems();
    void rebuildActiveSeries();

    std::size_t maxSamplesPerUav_ = 600;
    int selectedUavId_ = -1;
    bool inReplayView_ = false;
    HistoryMap liveHistory_;
    HistoryMap replayHistory_;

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