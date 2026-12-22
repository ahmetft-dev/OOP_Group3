#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QDebug>
#include "..\..\include\gui\MainWindow.h"
#include "..\..\include\gui\CoreEngineAdapter.h"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);

    CoreEngineAdapter engine;

    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QDir::current().filePath("data/scenarios/demo.json"),
        QDir(appDir).filePath("../../../data/scenarios/demo.json")
    };

    for (const QString& path : candidates) {
        if (QFileInfo::exists(path)) {
            QString err;
            if (!engine.loadScenario(path, err)) {
                qWarning() << "Baslangic senaryosu yuklenemedi:" << err;
            }
            break;
        }
    }

    MainWindow w;
    w.bindEngine(&engine);
    w.show();

    return app.exec();
}