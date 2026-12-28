#include "telemetry/ChartDashboard.h"
#include "telemetry/TelemetryRecorder.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QtCharts/QChart>
#include <QtCharts/QChartView>
#include <QtCharts/QLineSeries>
#include <QtCharts/QValueAxis>

#include <algorithm>
#include <cmath>

ChartDashboard::ChartDashboard(QWidget *parent, std::size_t maxSamplesPerUav)
    : QWidget(parent),
      maxSamplesPerUav_(maxSamplesPerUav > 0 ? maxSamplesPerUav : 600)
{
    auto *mainLayout = new QVBoxLayout(this);

    auto *headerLayout = new QHBoxLayout();
    auto *label = new QLabel(QStringLiteral("Selected UAV:"), this);
    uavSelector_ = new QComboBox(this);
    headerLayout->addWidget(label);
    headerLayout->addWidget(uavSelector_, 1);
    mainLayout->addLayout(headerLayout);

    // Battery vs Time chart
    batterySeries_ = new QLineSeries(this);
    batterySeries_->setName(QStringLiteral("Battery (%)"));

    batteryChart_ = new QChart();
    batteryChart_->addSeries(batterySeries_);
    batteryChart_->setTitle(QStringLiteral("Battery vs Time"));
    batteryChart_->legend()->hide();

    batteryAxisX_ = new QValueAxis(batteryChart_);
    batteryAxisX_->setTitleText(QStringLiteral("Time (s)"));
    batteryAxisX_->setRange(0.0, 10.0);

    batteryAxisY_ = new QValueAxis(batteryChart_);
    batteryAxisY_->setTitleText(QStringLiteral("Battery (%)"));
    batteryAxisY_->setRange(0.0, 100.0);

    batteryChart_->addAxis(batteryAxisX_, Qt::AlignBottom);
    batteryChart_->addAxis(batteryAxisY_, Qt::AlignLeft);
    batterySeries_->attachAxis(batteryAxisX_);
    batterySeries_->attachAxis(batteryAxisY_);

    batteryChartView_ = new QChartView(batteryChart_, this);
    batteryChartView_->setRenderHint(QPainter::Antialiasing);

    // Speed vs Time chart
    speedSeries_ = new QLineSeries(this);
    speedSeries_->setName(QStringLiteral("Speed (m/s)"));

    speedChart_ = new QChart();
    speedChart_->addSeries(speedSeries_);
    speedChart_->setTitle(QStringLiteral("Speed vs Time"));
    speedChart_->legend()->hide();

    speedAxisX_ = new QValueAxis(speedChart_);
    speedAxisX_->setTitleText(QStringLiteral("Time (s)"));
    speedAxisX_->setRange(0.0, 10.0);

    speedAxisY_ = new QValueAxis(speedChart_);
    speedAxisY_->setTitleText(QStringLiteral("Speed (m/s)"));
    speedAxisY_->setRange(0.0, 60.0);

    speedChart_->addAxis(speedAxisX_, Qt::AlignBottom);
    speedChart_->addAxis(speedAxisY_, Qt::AlignLeft);
    speedSeries_->attachAxis(speedAxisX_);
    speedSeries_->attachAxis(speedAxisY_);

    speedChartView_ = new QChartView(speedChart_, this);
    speedChartView_->setRenderHint(QPainter::Antialiasing);

    mainLayout->addWidget(batteryChartView_, 1);
    mainLayout->addWidget(speedChartView_, 1);

    connect(uavSelector_, &QComboBox::currentIndexChanged, this, [this](int idx)
            {
        if (idx < 0) {
            return;
        }
        const int uavId = uavSelector_->itemData(idx).toInt();
        selectUav(uavId); });
}

void ChartDashboard::updateFromSnapshot(const WorldSnapshot &snapshot)
{
    if (!std::isfinite(snapshot.simTimeSec))
    {
        return;
    }

    if (inReplayView_)
    {
        inReplayView_ = false;
        replayHistory_.clear();
    }

    appendSampleToHistory(liveHistory_, snapshot.simTimeSec, snapshot.uavs, true);
    ensureValidSelection();
    syncSelectorItems();
    rebuildActiveSeries();
}

void ChartDashboard::updateFromFrame(const RecordedFrame &frame)
{
    if (!std::isfinite(frame.timestampSec))
    {
        return;
    }

    inReplayView_ = true;
    appendSampleToHistory(replayHistory_, frame.timestampSec, frame.uavs, true);
    ensureValidSelection();
    syncSelectorItems();
    rebuildActiveSeries();
}

void ChartDashboard::updateFromReplayWindow(const TelemetryRecorder &recorder, std::size_t currentIndex)
{
    inReplayView_ = true;
    replayHistory_.clear();

    const std::size_t total = recorder.frameCount();
    if (total > 0)
    {
        const std::size_t endIdx = std::min(currentIndex, total - 1);
        for (std::size_t i = 0; i <= endIdx; ++i)
        {
            const auto frame = recorder.frameAt(i);
            if (!frame.has_value() || !std::isfinite(frame->timestampSec))
            {
                continue;
            }
            appendSampleToHistory(replayHistory_, frame->timestampSec, frame->uavs, true);
        }
    }

    ensureValidSelection();
    syncSelectorItems();
    rebuildActiveSeries();
}

void ChartDashboard::updateFromReplayFrames(const std::vector<RecordedFrame> &frames)
{
    inReplayView_ = true;
    replayHistory_.clear();

    for (const auto &frame : frames)
    {
        if (!std::isfinite(frame.timestampSec))
        {
            continue;
        }
        appendSampleToHistory(replayHistory_, frame.timestampSec, frame.uavs, true);
    }

    ensureValidSelection();
    syncSelectorItems();
    rebuildActiveSeries();
}

void ChartDashboard::exitReplayView()
{
    if (!inReplayView_)
    {
        return;
    }
    inReplayView_ = false;
    replayHistory_.clear();
    ensureValidSelection();
    syncSelectorItems();
    rebuildActiveSeries();
}

void ChartDashboard::appendSampleToHistory(HistoryMap &target,
                                           double timeSec,
                                           const std::vector<UAVSnapshot> &uavs,
                                           bool truncateFutureOnRewind)
{
    constexpr double kTimeEpsilon = 1e-9;

    for (const auto &uav : uavs)
    {
        auto it = target.find(uav.id);
        if (it == target.end())
        {
            it = target.emplace(uav.id, std::deque<SamplePoint>{}).first;
        }

        auto &samples = it->second;
        if (truncateFutureOnRewind)
        {
            while (!samples.empty() && samples.back().timeSec > timeSec + kTimeEpsilon)
            {
                samples.pop_back();
            }
        }

        if (!samples.empty() && std::abs(samples.back().timeSec - timeSec) <= kTimeEpsilon)
        {
            samples.back() = SamplePoint{timeSec, uav.batteryPct, uav.speed};
        }
        else
        {
            samples.push_back(SamplePoint{timeSec, uav.batteryPct, uav.speed});
            while (samples.size() > maxSamplesPerUav_)
            {
                samples.pop_front();
            }
        }
    }
}

const ChartDashboard::HistoryMap &ChartDashboard::activeHistory() const
{
    return inReplayView_ ? replayHistory_ : liveHistory_;
}

void ChartDashboard::ensureValidSelection()
{
    const auto &history = activeHistory();
    if (history.empty())
    {
        selectedUavId_ = -1;
        return;
    }
    if (selectedUavId_ == -1 || history.find(selectedUavId_) == history.end())
    {
        selectedUavId_ = history.begin()->first;
    }
}

void ChartDashboard::selectUav(int uavId)
{
    if (selectedUavId_ == uavId)
    {
        return;
    }
    selectedUavId_ = uavId;
    syncSelectorItems();
    rebuildActiveSeries();
    emit uavSelectionChanged(selectedUavId_);
}

void ChartDashboard::clear()
{
    liveHistory_.clear();
    replayHistory_.clear();
    inReplayView_ = false;
    selectedUavId_ = -1;
    {
        QSignalBlocker blocker(uavSelector_);
        uavSelector_->clear();
    }
    batterySeries_->clear();
    speedSeries_->clear();
    batteryAxisX_->setRange(0.0, 10.0);
    speedAxisX_->setRange(0.0, 10.0);
    speedAxisY_->setRange(0.0, 60.0);
}

int ChartDashboard::selectedUavId() const
{
    return selectedUavId_;
}

int ChartDashboard::batteryPointCount() const
{
    return batterySeries_->count();
}

int ChartDashboard::speedPointCount() const
{
    return speedSeries_->count();
}

bool ChartDashboard::isInReplayView() const
{
    return inReplayView_;
}

QList<QPointF> ChartDashboard::batteryPoints() const
{
    return batterySeries_->points();
}

QList<QPointF> ChartDashboard::speedPoints() const
{
    return speedSeries_->points();
}

void ChartDashboard::syncSelectorItems()
{
    const auto &history = activeHistory();

    bool sameIds = (uavSelector_->count() == static_cast<int>(history.size()));
    int activeIdx = -1;
    int idx = 0;
    for (const auto &entry : history)
    {
        if (sameIds && uavSelector_->itemData(idx).toInt() != entry.first)
        {
            sameIds = false;
        }
        if (entry.first == selectedUavId_)
        {
            activeIdx = idx;
        }
        ++idx;
    }

    QSignalBlocker blocker(uavSelector_);
    if (!sameIds)
    {
        uavSelector_->clear();
        for (const auto &entry : history)
        {
            uavSelector_->addItem(QStringLiteral("UAV %1").arg(entry.first), entry.first);
        }
    }

    if (activeIdx >= 0 && uavSelector_->currentIndex() != activeIdx)
    {
        uavSelector_->setCurrentIndex(activeIdx);
    }
}

void ChartDashboard::rebuildActiveSeries()
{
    const auto &history = activeHistory();
    const auto it = history.find(selectedUavId_);
    if (it == history.end() || it->second.empty())
    {
        batterySeries_->clear();
        speedSeries_->clear();
        batteryAxisX_->setRange(0.0, 10.0);
        speedAxisX_->setRange(0.0, 10.0);
        speedAxisY_->setRange(0.0, 60.0);
        return;
    }

    const auto &samples = it->second;
    const qsizetype count = static_cast<qsizetype>(samples.size());
    QList<QPointF> batteryPts;
    QList<QPointF> speedPts;
    batteryPts.reserve(count);
    speedPts.reserve(count);

    double maxSpeed = 10.0;
    for (const auto &pt : samples)
    {
        batteryPts.emplace_back(pt.timeSec, pt.batteryPct);
        speedPts.emplace_back(pt.timeSec, pt.speed);
        maxSpeed = std::max(maxSpeed, pt.speed);
    }

    batterySeries_->replace(batteryPts);
    speedSeries_->replace(speedPts);

    const double minT = samples.front().timeSec;
    double maxT = samples.back().timeSec;
    if (maxT <= minT)
    {
        maxT = minT + 1.0;
    }

    batteryAxisX_->setRange(minT, maxT);
    speedAxisX_->setRange(minT, maxT);
    speedAxisY_->setRange(0.0, std::max(60.0, maxSpeed * 1.15));
}
