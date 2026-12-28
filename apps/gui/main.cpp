#include <QApplication>
#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <QStatusBar>

#include "gui/CoreEngineAdapter.h"
#include "gui/MainWindow.h"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);

    CoreEngineAdapter engine;
    const QString appDir = QCoreApplication::applicationDirPath();

    QStringList candidates;
    if (argc > 1 && argv[1] != nullptr && argv[1][0] != '\0') {
        candidates << QString::fromLocal8Bit(argv[1]);
    }
    candidates << QDir(appDir).filePath("data/scenarios/demo.json")
               << QDir::current().filePath("data/scenarios/demo.json")
               << QDir(appDir).filePath("../../../data/scenarios/demo.json");

    QString loadedPath;
    QString startupNotice;
    for (const QString& path : candidates) {
        if (QFileInfo::exists(path)) {
            QString err;
            if (engine.loadScenario(path, err)) {
                loadedPath = path;
            } else {
                startupNotice = QStringLiteral("Başlangıç senaryosu yüklenemedi (%1); yerleşik varsayılan dünya aktif.").arg(err);
                qWarning() << startupNotice;
            }
            break;
        }
    }

    if (loadedPath.isEmpty() && startupNotice.isEmpty()) {
        startupNotice = QStringLiteral("Başlangıç senaryo dosyası bulunamadı; yerleşik varsayılan 6 İHA dünyası aktif.");
        qInfo() << startupNotice;
    }

    MainWindow w;
    w.bindEngine(&engine);
    if (!startupNotice.isEmpty() && w.statusBar()) {
        w.statusBar()->showMessage(startupNotice, 8000);
    } else if (!loadedPath.isEmpty() && w.statusBar()) {
        w.statusBar()->showMessage(QStringLiteral("Senaryo yüklendi: %1").arg(loadedPath), 4000);
    }
    w.show();

    return app.exec();
}