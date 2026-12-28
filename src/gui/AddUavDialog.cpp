#include "gui/AddUavDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QSpinBox>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace {

bool isStrictlyInsideMap(const MapSpec& map, const Vec2& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) &&
           p.x >= 0.0 && p.x < map.width &&
           p.y >= 0.0 && p.y < map.height;
}

int nextAvailableUavId(const Scenario& s) {
    int maxId = 0;
    for (const auto& u : s.uavs) {
        maxId = std::max(maxId, u.id);
    }
    return maxId + 1;
}

} // namespace

AddUavDialog::AddUavDialog(const Scenario& currentScenario, QWidget* parent)
    : QDialog(parent),
      scenario_(currentScenario) {
    setWindowTitle(QStringLiteral("Yeni İHA Ekle (Uçuş Öncesi)"));
    setModal(true);
    setMinimumWidth(420);

    const double mapW = std::max(10.0, scenario_.map.width);
    const double mapH = std::max(10.0, scenario_.map.height);

    auto* mainLayout = new QVBoxLayout(this);
    auto* form = new QFormLayout();

    idSpin_ = new QSpinBox(this);
    idSpin_->setRange(1, 9999);
    idSpin_->setValue(nextAvailableUavId(scenario_));

    typeCombo_ = new QComboBox(this);
    typeCombo_->addItem(QStringLiteral("Recon"), static_cast<int>(UAVType::Recon));
    typeCombo_->addItem(QStringLiteral("Cargo"), static_cast<int>(UAVType::Cargo));
    typeCombo_->addItem(QStringLiteral("Relay"), static_cast<int>(UAVType::Relay));

    posXSpin_ = new QDoubleSpinBox(this);
    posXSpin_->setRange(-1000.0, mapW + 1000.0);
    posXSpin_->setDecimals(1);
    posXSpin_->setValue(std::clamp(scenario_.base.position.x + 40.0, 10.0, mapW - 10.0));

    posYSpin_ = new QDoubleSpinBox(this);
    posYSpin_->setRange(-1000.0, mapH + 1000.0);
    posYSpin_->setDecimals(1);
    posYSpin_->setValue(std::clamp(scenario_.base.position.y, 10.0, mapH - 10.0));

    targetXSpin_ = new QDoubleSpinBox(this);
    targetXSpin_->setRange(-1000.0, mapW + 1000.0);
    targetXSpin_->setDecimals(1);
    targetXSpin_->setValue(std::clamp(mapW * 0.75, 10.0, mapW - 10.0));

    targetYSpin_ = new QDoubleSpinBox(this);
    targetYSpin_->setRange(-1000.0, mapH + 1000.0);
    targetYSpin_->setDecimals(1);
    targetYSpin_->setValue(std::clamp(mapH * 0.5, 10.0, mapH - 10.0));

    maxSpeedSpin_ = new QDoubleSpinBox(this);
    maxSpeedSpin_->setRange(0.1, 250.0);
    maxSpeedSpin_->setDecimals(1);
    maxSpeedSpin_->setSuffix(QStringLiteral(" m/s"));
    maxSpeedSpin_->setValue(40.0);

    batterySpin_ = new QDoubleSpinBox(this);
    batterySpin_->setRange(1.0, 100.0);
    batterySpin_->setDecimals(1);
    batterySpin_->setSuffix(QStringLiteral(" %"));
    batterySpin_->setValue(100.0);

    commRangeSpin_ = new QDoubleSpinBox(this);
    commRangeSpin_->setRange(0.0, 5000.0);
    commRangeSpin_->setDecimals(1);
    commRangeSpin_->setSuffix(QStringLiteral(" m"));
    commRangeSpin_->setValue(300.0);

    maxAccelSpin_ = new QDoubleSpinBox(this);
    maxAccelSpin_->setRange(0.1, 500.0);
    maxAccelSpin_->setDecimals(1);
    maxAccelSpin_->setSuffix(QStringLiteral(" m/s²"));
    maxAccelSpin_->setValue(60.0);

    maxTurnSpin_ = new QDoubleSpinBox(this);
    maxTurnSpin_->setRange(0.05, 20.0);
    maxTurnSpin_->setDecimals(3);
    maxTurnSpin_->setSuffix(QStringLiteral(" rad/s"));
    maxTurnSpin_->setValue(3.142);

    sensorDutyLabel_ = new QLabel(QStringLiteral("Sensör Görev Oranı [0..1]:"), this);
    sensorDutySpin_ = new QDoubleSpinBox(this);
    sensorDutySpin_->setRange(0.0, 1.0);
    sensorDutySpin_->setSingleStep(0.1);
    sensorDutySpin_->setDecimals(2);
    sensorDutySpin_->setValue(0.5);

    patrolLabel_ = new QLabel(QStringLiteral("Devriye Noktaları (x,y; ...):"), this);
    patrolEdit_ = new QLineEdit(this);
    patrolEdit_->setPlaceholderText(QStringLiteral("İsteğe bağlı, örn: 300,150; 500,250"));

    payloadLabel_ = new QLabel(QStringLiteral("Kargo Yükü (kg):"), this);
    payloadSpin_ = new QDoubleSpinBox(this);
    payloadSpin_->setRange(0.0, 500.0);
    payloadSpin_->setDecimals(2);
    payloadSpin_->setSuffix(QStringLiteral(" kg"));
    payloadSpin_->setValue(5.0);

    relayNoteLabel_ = new QLabel(
        QStringLiteral("Relay aracı bağlantı kopan İHA'lara röle desteği için yukarıdaki iletişim menzilini kullanır."),
        this);
    relayNoteLabel_->setWordWrap(true);

    form->addRow(QStringLiteral("Benzersiz ID:"), idSpin_);
    form->addRow(QStringLiteral("İHA Tipi:"), typeCombo_);
    form->addRow(QStringLiteral("Başlangıç X:"), posXSpin_);
    form->addRow(QStringLiteral("Başlangıç Y:"), posYSpin_);
    form->addRow(QStringLiteral("Hedef X:"), targetXSpin_);
    form->addRow(QStringLiteral("Hedef Y:"), targetYSpin_);
    form->addRow(QStringLiteral("Azami Hız:"), maxSpeedSpin_);
    form->addRow(QStringLiteral("Batarya:"), batterySpin_);
    form->addRow(QStringLiteral("İletişim Menzili:"), commRangeSpin_);
    form->addRow(QStringLiteral("Azami İvme:"), maxAccelSpin_);
    form->addRow(QStringLiteral("Azami Dönüş Hızı:"), maxTurnSpin_);
    form->addRow(sensorDutyLabel_, sensorDutySpin_);
    form->addRow(patrolLabel_, patrolEdit_);
    form->addRow(payloadLabel_, payloadSpin_);

    mainLayout->addLayout(form);
    mainLayout->addWidget(relayNoteLabel_);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    mainLayout->addWidget(buttons);

    connect(typeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &AddUavDialog::onTypeChanged);
    connect(buttons, &QDialogButtonBox::accepted, this, &AddUavDialog::onAcceptClicked);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    onTypeChanged(typeCombo_->currentIndex());
}

void AddUavDialog::onTypeChanged(int index) {
    const auto type = static_cast<UAVType>(typeCombo_->itemData(index).toInt());
    const bool isRecon = (type == UAVType::Recon);
    const bool isCargo = (type == UAVType::Cargo);
    const bool isRelay = (type == UAVType::Relay);

    sensorDutyLabel_->setVisible(isRecon);
    sensorDutySpin_->setVisible(isRecon);
    patrolLabel_->setVisible(isRecon);
    patrolEdit_->setVisible(isRecon);

    payloadLabel_->setVisible(isCargo);
    payloadSpin_->setVisible(isCargo);

    relayNoteLabel_->setVisible(isRelay);
}

bool AddUavDialog::parsePatrolWaypoints(const QString& text,
                                        std::vector<Vec2>& out,
                                        QString& errorOut) {
    out.clear();
    errorOut.clear();
    const QString trimmed = text.trimmed();
    if (trimmed.isEmpty()) return true;

    const QStringList entries = trimmed.split(';', Qt::SkipEmptyParts);
    for (const QString& rawEntry : entries) {
        const QString entry = rawEntry.trimmed();
        if (entry.isEmpty()) continue;
        const QStringList coords = entry.split(',', Qt::SkipEmptyParts);
        if (coords.size() != 2) {
            errorOut = QStringLiteral("Geçersiz devriye noktası biçimi: '%1' (beklenen: x,y)").arg(entry);
            return false;
        }
        bool okX = false;
        bool okY = false;
        const double x = coords[0].trimmed().toDouble(&okX);
        const double y = coords[1].trimmed().toDouble(&okY);
        if (!okX || !okY || !std::isfinite(x) || !std::isfinite(y)) {
            errorOut = QStringLiteral("Devriye noktası sayısal değil: '%1'").arg(entry);
            return false;
        }
        out.push_back({x, y});
    }
    return true;
}

bool AddUavDialog::validateSpec(const Scenario& scenario,
                                const UAVSpec& spec,
                                QString& errorOut) {
    errorOut.clear();
    if (spec.id <= 0) {
        errorOut = QStringLiteral("İHA ID pozitif bir tam sayı olmalıdır.");
        return false;
    }
    for (const auto& existing : scenario.uavs) {
        if (existing.id == spec.id) {
            errorOut = QStringLiteral("U%1 ID'si zaten kullanımda. Benzersiz bir ID seçin.").arg(spec.id);
            return false;
        }
    }
    if (!isStrictlyInsideMap(scenario.map, spec.position)) {
        errorOut = QStringLiteral("Başlangıç konumu harita sınırları içinde olmalıdır (0 <= x < %1, 0 <= y < %2).")
                       .arg(scenario.map.width, 0, 'f', 0)
                       .arg(scenario.map.height, 0, 'f', 0);
        return false;
    }
    if (!isStrictlyInsideMap(scenario.map, spec.target)) {
        errorOut = QStringLiteral("Hedef konumu harita sınırları içinde olmalıdır (0 <= x < %1, 0 <= y < %2).")
                       .arg(scenario.map.width, 0, 'f', 0)
                       .arg(scenario.map.height, 0, 'f', 0);
        return false;
    }
    if (!std::isfinite(spec.maxSpeed) || spec.maxSpeed <= 0.0) {
        errorOut = QStringLiteral("Azami hız 0'dan büyük olmalıdır.");
        return false;
    }
    if (!std::isfinite(spec.batteryPct) || spec.batteryPct <= 0.0 || spec.batteryPct > 100.0) {
        errorOut = QStringLiteral("Batarya yüzdesi (0, 100] aralığında olmalıdır.");
        return false;
    }
    if (!std::isfinite(spec.commRange) || spec.commRange < 0.0) {
        errorOut = QStringLiteral("İletişim menzili negatif olamaz.");
        return false;
    }
    if (!std::isfinite(spec.maxAcceleration) || spec.maxAcceleration <= 0.0) {
        errorOut = QStringLiteral("Azami ivme 0'dan büyük olmalıdır.");
        return false;
    }
    if (!std::isfinite(spec.maxTurnRateRadPerSec) || spec.maxTurnRateRadPerSec <= 0.0) {
        errorOut = QStringLiteral("Azami dönüş hızı 0'dan büyük olmalıdır.");
        return false;
    }
    if (spec.type == UAVType::Recon) {
        if (!std::isfinite(spec.sensorDuty) || spec.sensorDuty < 0.0 || spec.sensorDuty > 1.0) {
            errorOut = QStringLiteral("Recon sensör görev oranı [0, 1] aralığında olmalıdır.");
            return false;
        }
        for (std::size_t i = 0; i < spec.patrolWaypoints.size(); ++i) {
            if (!isStrictlyInsideMap(scenario.map, spec.patrolWaypoints[i])) {
                errorOut = QStringLiteral("Devriye noktası #%1 harita sınırları dışında.").arg(i + 1);
                return false;
            }
        }
    } else if (spec.type == UAVType::Cargo) {
        if (!std::isfinite(spec.payloadWeightKg) || spec.payloadWeightKg < 0.0) {
            errorOut = QStringLiteral("Cargo yük ağırlığı negatif olamaz.");
            return false;
        }
    }
    return true;
}

void AddUavDialog::onAcceptClicked() {
    UAVSpec spec;
    spec.id = idSpin_->value();
    spec.type = static_cast<UAVType>(typeCombo_->currentData().toInt());
    spec.position = {posXSpin_->value(), posYSpin_->value()};
    spec.target = {targetXSpin_->value(), targetYSpin_->value()};
    spec.maxSpeed = maxSpeedSpin_->value();
    spec.batteryPct = batterySpin_->value();
    spec.commRange = commRangeSpin_->value();
    spec.maxAcceleration = maxAccelSpin_->value();
    spec.maxTurnRateRadPerSec = maxTurnSpin_->value();

    QString err;
    if (spec.type == UAVType::Recon) {
        spec.sensorDuty = sensorDutySpin_->value();
        if (!parsePatrolWaypoints(patrolEdit_->text(), spec.patrolWaypoints, err)) {
            QMessageBox::warning(this, QStringLiteral("Doğrulama Hatası"), err);
            return;
        }
    } else if (spec.type == UAVType::Cargo) {
        spec.payloadWeightKg = payloadSpin_->value();
    }

    if (!validateSpec(scenario_, spec, err)) {
        QMessageBox::warning(this, QStringLiteral("Doğrulama Hatası"), err);
        return;
    }

    result_ = std::move(spec);
    accept();
}