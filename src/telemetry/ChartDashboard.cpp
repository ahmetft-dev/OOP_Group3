#include "telemetry/ChartDashboard.h"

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
    appendSampleData(snapshot.simTimeSec, snapshot.uavs);
}

void ChartDashboard::updateFromFrame(const RecordedFrame &frame)
{
    appendSampleData(frame.timestampSec, frame.uavs);
}

void ChartDashboard::appendSampleData(double timeSec, const std::vector<UAVSnapshot> &uavs)
{
    bool newUavAdded = false;
    for (const auto &uav : uavs)
    {
        auto it = history_.find(uav.id);
        if (it == history_.end())
        {
            it = history_.emplace(uav.id, std::deque<SamplePoint>{}).first;
            newUavAdded = true;
        }

        auto &samples = it->second;
        if (!samples.empty() && samples.back().timeSec == timeSec)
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

    if (selectedUavId_ == -1 && !history_.empty())
    {
        selectedUavId_ = history_.begin()->first;
        newUavAdded = true;
    }

    if (newUavAdded)
    {
        syncSelectorItems();
    }

    rebuildActiveSeries();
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
    history_.clear();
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

void ChartDashboard::syncSelectorItems()
{
    QSignalBlocker blocker(uavSelector_);
    uavSelector_->clear();

    int activeIdx = -1;
    int idx = 0;
    for (const auto &entry : history_)
    {
        uavSelector_->addItem(QStringLiteral("UAV %1").arg(entry.first), entry.first);
        if (entry.first == selectedUavId_)
        {
            activeIdx = idx;
        }
        ++idx;
    }

    if (activeIdx >= 0)
    {
        uavSelector_->setCurrentIndex(activeIdx);
    }
}

void ChartDashboard::rebuildActiveSeries()
{
    batterySeries_->clear();
    speedSeries_->clear();

    const auto it = history_.find(selectedUavId_);
    if (it == history_.end() || it->second.empty())
    {
        return;
    }

    const auto &samples = it->second;
    double minT = samples.front().timeSec;
    double maxT = samples.back().timeSec;
    double maxSpeed = 10.0;

    for (const auto &pt : samples)
    {
        batterySeries_->append(pt.timeSec, pt.batteryPct);
        speedSeries_->append(pt.timeSec, pt.speed);
        maxSpeed = std::max(maxSpeed, pt.speed);
    }

    if (maxT <= minT)
    {
        maxT = minT + 1.0;
    }

    batteryAxisX_->setRange(minT, maxT);
    speedAxisX_->setRange(minT, maxT);
    speedAxisY_->setRange(0.0, std::max(60.0, maxSpeed * 1.15));
}