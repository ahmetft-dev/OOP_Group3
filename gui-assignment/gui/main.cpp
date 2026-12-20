#include "MainWindow.h"
#include "Theme.h"

#include <QApplication>
#include <QStyleFactory>

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName("Parking Lot Simulator");
    app.setOrganizationName("AeroGrid Group 3");

    app.setStyle(QStyleFactory::create("Fusion"));
    ParkTheme::applyPalette(app);

    MainWindow window;
    window.show();
    return app.exec();
}
