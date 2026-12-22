#include <QApplication>
#include "..\..\include\gui\MainWindow.h"
#include "..\..\include\gui\CoreEngineAdapter.h"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);

    CoreEngineAdapter engine;
    MainWindow w;
    w.bindEngine(&engine);
    w.show();

    return app.exec();
}