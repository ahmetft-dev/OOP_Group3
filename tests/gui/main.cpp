#include <QApplication>
#include "..\..\include\gui\MainWindow.h"
#include "..\..\include\gui\SimulationTypes.h"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);

    MockSimulationEngine mockEngine;
    MainWindow w;
    w.bindEngine(&mockEngine);
    w.show();

    return app.exec();
}