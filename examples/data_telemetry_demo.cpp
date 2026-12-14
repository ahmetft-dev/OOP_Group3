#include "io/ScenarioManager.h"
#include "navigation/NavigationRuntime.h"
#include "telemetry/ChartDashboard.h"
#include "telemetry/ReplayController.h"
#include "telemetry/TelemetryRecorder.h"
#include "telemetry/TelemetryTableModel.h"

#include <QApplication>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QSlider>
#include <QSplitter>
#include <QTableView>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <iostream>

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);

    ScenarioManager manager;
    const std::string scenarioPath = "data/scenarios/demo.json";
    if (!manager.loadScenario(scenarioPath))
    {
        QString msg = QStringLiteral("Failed to load scenario:\n");
        for (const auto &err : manager.lastErrors())
        {
            msg += QString::fromStdString(err) + "\n";
        }
        QMessageBox::critical(nullptr, QStringLiteral("AeroGrid Error"), msg);
        return 1;
    }

    NavigationRuntime runtime(*manager.activeScenario());
    TelemetryRecorder recorder(0.25, 3600);
    ReplayController replay(recorder);

    recorder.startRecording();
    runtime.start();

    QMainWindow window;
    window.setWindowTitle(QStringLiteral("AeroGrid — Live Telemetry & Replay Demo (Core + Navigation + Data)"));
    window.resize(1180, 680);

    auto *central = new QWidget(&window);
    auto *rootLayout = new QVBoxLayout(central);

    auto *splitter = new QSplitter(Qt::Horizontal, central);

    auto *tableModel = new TelemetryTableModel(central);
    auto *tableView = new QTableView(splitter);
    tableView->setModel(tableModel);
    tableView->setSelectionBehavior(QAbstractItemView::SelectRows);
    tableView->setSelectionMode(QAbstractItemView::SingleSelection);
    tableView->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);

    auto *charts = new ChartDashboard(splitter);

    splitter->addWidget(tableView);
    splitter->addWidget(charts);
    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);
    rootLayout->addWidget(splitter, 1);

    auto *controlsLayout = new QHBoxLayout();
    auto *playPauseBtn = new QPushButton(QStringLiteral("Pause Live"), central);
    auto *replayBtn = new QPushButton(QStringLiteral("Enter Replay"), central);
    auto *replaySlider = new QSlider(Qt::Horizontal, central);
    replaySlider->setEnabled(false);
    auto *statusLabel = new QLabel(QStringLiteral("LIVE | t = 0.0 s | Frames: 0"), central);

    controlsLayout->addWidget(playPauseBtn);
    controlsLayout->addWidget(replayBtn);
    controlsLayout->addWidget(replaySlider, 1);
    controlsLayout->addWidget(statusLabel);
    rootLayout->addLayout(controlsLayout);

    window.setCentralWidget(central);

    QObject::connect(tableView, &QTableView::clicked, charts,
                     [tableModel, charts](const QModelIndex &idx)
                     {
                         const int uavId = tableModel->uavIdAtRow(idx.row());
                         if (uavId >= 0)
                         {
                             charts->selectUav(uavId);
                         }
                     });

    QObject::connect(playPauseBtn, &QPushButton::clicked, &window,
                     [&runtime, &replay, playPauseBtn]()
                     {
                         if (replay.isInReplayMode())
                         {
                             return;
                         }
                         if (runtime.isRunning())
                         {
                             runtime.pause();
                             playPauseBtn->setText(QStringLiteral("Resume Live"));
                         }
                         else
                         {
                             runtime.start();
                             playPauseBtn->setText(QStringLiteral("Pause Live"));
                         }
                     });

    QObject::connect(replayBtn, &QPushButton::clicked, &window,
                     [&runtime, &recorder, &replay, replayBtn, playPauseBtn,
                      replaySlider, tableModel, statusLabel]()
                     {
                         if (!replay.isInReplayMode())
                         {
                             if (!replay.enterReplay())
                             {
                                 return;
                             }
                             runtime.pause();
                             recorder.stopRecording();
                             playPauseBtn->setEnabled(false);
                             replayBtn->setText(QStringLiteral("Exit Replay"));
                             replaySlider->setEnabled(true);
                             replaySlider->setRange(0, static_cast<int>(replay.totalFrames()) - 1);
                             replaySlider->setValue(static_cast<int>(replay.totalFrames()) - 1);
                             replay.seek(replay.totalFrames() - 1);
                             if (auto frame = replay.currentFrame())
                             {
                                 tableModel->updateFromFrame(*frame);
                                 statusLabel->setText(
                                     QStringLiteral("REPLAY | Frame %1 / %2 | t = %3 s")
                                         .arg(replay.currentIndex() + 1)
                                         .arg(replay.totalFrames())
                                         .arg(frame->timestampSec, 0, 'f', 2));
                             }
                         }
                         else
                         {
                             replay.exitReplay();
                             replaySlider->setEnabled(false);
                             playPauseBtn->setEnabled(true);
                             playPauseBtn->setText(QStringLiteral("Pause Live"));
                             replayBtn->setText(QStringLiteral("Enter Replay"));
                             recorder.startRecording();
                             runtime.start();
                         }
                     });

    QObject::connect(replaySlider, &QSlider::valueChanged, &window,
                     [&replay, tableModel, statusLabel](int value)
                     {
                         if (!replay.isInReplayMode() || value < 0)
                         {
                             return;
                         }
                         if (replay.seek(static_cast<std::size_t>(value)))
                         {
                             if (auto frame = replay.currentFrame())
                             {
                                 tableModel->updateFromFrame(*frame);
                                 statusLabel->setText(
                                     QStringLiteral("REPLAY | Frame %1 / %2 | t = %3 s")
                                         .arg(replay.currentIndex() + 1)
                                         .arg(replay.totalFrames())
                                         .arg(frame->timestampSec, 0, 'f', 2));
                             }
                         }
                     });

    auto *timer = new QTimer(&window);
    QObject::connect(timer, &QTimer::timeout, &window,
                     [&runtime, &recorder, &replay, tableModel, charts, statusLabel]()
                     {
                         if (replay.isInReplayMode() || !runtime.isRunning())
                         {
                             return;
                         }
                         runtime.step(0.1);
                         const WorldSnapshot snap = runtime.getSnapshot();
                         recorder.recordIfDue(snap);
                         tableModel->updateFromSnapshot(snap);
                         charts->updateFromSnapshot(snap);
                         statusLabel->setText(
                             QStringLiteral("LIVE | t = %1 s | Frames: %2")
                                 .arg(snap.simTimeSec, 0, 'f', 1)
                                 .arg(recorder.frameCount()));
                     });
    timer->start(100);

    window.show();
    return app.exec();
}