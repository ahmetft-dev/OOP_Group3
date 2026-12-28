#ifndef AEROGRID_ADD_UAV_DIALOG_H
#define AEROGRID_ADD_UAV_DIALOG_H

#include <QDialog>
#include <QString>
#include "io/Scenario.h"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QSpinBox;

class AddUavDialog : public QDialog {
    Q_OBJECT
public:
    explicit AddUavDialog(const Scenario& currentScenario, QWidget* parent = nullptr);

    UAVSpec resultSpec() const { return result_; }

    static bool validateSpec(const Scenario& scenario, const UAVSpec& spec, QString& errorOut);
    static bool parsePatrolWaypoints(const QString& text, std::vector<Vec2>& out, QString& errorOut);

private slots:
    void onTypeChanged(int index);
    void onAcceptClicked();

private:
    const Scenario& scenario_;
    UAVSpec result_;

    QSpinBox* idSpin_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QDoubleSpinBox* posXSpin_ = nullptr;
    QDoubleSpinBox* posYSpin_ = nullptr;
    QDoubleSpinBox* targetXSpin_ = nullptr;
    QDoubleSpinBox* targetYSpin_ = nullptr;
    QDoubleSpinBox* maxSpeedSpin_ = nullptr;
    QDoubleSpinBox* batterySpin_ = nullptr;
    QDoubleSpinBox* commRangeSpin_ = nullptr;
    QDoubleSpinBox* maxAccelSpin_ = nullptr;
    QDoubleSpinBox* maxTurnSpin_ = nullptr;

    // Tipe özel alanlar
    QLabel* sensorDutyLabel_ = nullptr;
    QDoubleSpinBox* sensorDutySpin_ = nullptr;
    QLabel* patrolLabel_ = nullptr;
    QLineEdit* patrolEdit_ = nullptr;

    QLabel* payloadLabel_ = nullptr;
    QDoubleSpinBox* payloadSpin_ = nullptr;

    QLabel* relayNoteLabel_ = nullptr;
};

#endif