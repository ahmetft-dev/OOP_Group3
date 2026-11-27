#ifndef AEROGRID_MAINWINDOW_H
#define AEROGRID_MAINWINDOW_H

#include <QMainWindow>

class QGraphicsScene;
class QGraphicsView;
class QComboBox;
class QLabel;
class QAction;
class QActionGroup;
class QTableWidget;

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override = default;

private slots:
    void onLoadJson();
    void onStart();
    void onPause();
    void onReset();
    void onFormationChanged(const QString& formation);
    void onInteractionModeChanged(QAction* action);

private:
    void applyDarkTheme();
    void setupToolBar();
    void setupCentralMap();
    void setupRightPanel();
    void setupBottomPanel();
    void drawBackgroundGrid(int width, int height, int step);
    void loadMockScenario(const QString& filePath);

    QGraphicsScene* m_scene = nullptr;
    QGraphicsView* m_view = nullptr;
    QComboBox* m_formationCombo = nullptr;
    QLabel* m_selectedUavLabel = nullptr;
    QActionGroup* m_modeGroup = nullptr;
    QTableWidget* m_telemetryTable = nullptr;
};

#endif // AEROGRID_MAINWINDOW_H