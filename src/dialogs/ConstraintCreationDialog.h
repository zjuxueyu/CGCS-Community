#pragma once

#include <array>
#include <QDialog>
#include <QString>
#include <QVector3D>
#include <vector>

#include "model/GuiModel.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;

namespace gt::ui {
class UnitValueWidget;
class JointStiffnessWidget;
}

class ConstraintCreationDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        QString typeKey;
        gt::model::JointStiffness stiffness;
        gt::model::JointMotors motors;
        std::vector<int> subnodeIds;
        std::array<bool, 3> fixedTranslations = {true, true, true};
        QVector3D supportPosition = QVector3D(0.0f, 0.0f, 0.0f);
        std::array<bool, 3> fixedRotations = {false, false, false};
    };

    explicit ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                      const std::vector<int>& preferredSubnodeIds,
                                      QWidget* parent = nullptr);
    explicit ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                      int preferredSubnodeA = 0,
                                      int preferredSubnodeB = 0,
                                      QWidget* parent = nullptr);
    explicit ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                      const Result& initialValue,
                                      QWidget* parent = nullptr);

    Result result() const;

private:
    static constexpr std::size_t kMaxTargets = 7;

    struct TargetOption {
        QString text;
        int subnodeId = 0;
    };

    void populateTargetCombos(const gt::model::GuiModel& guiModel,
                              const std::vector<int>& preferredSubnodeIds);
    void populateTargetCombo(std::size_t idx);
    void updateUiState();
    QStringList visibleTargetLabels() const;

    std::vector<int> preferredSubnodeIds_;
    std::vector<TargetOption> targetOptions_;
    std::array<bool, kMaxTargets> targetComboPopulated_{};
    gt::ui::JointStiffnessWidget* stiffnessWidget_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QGroupBox* targetGroup_ = nullptr;
    QGroupBox* supportGroup_ = nullptr;
    std::array<QLabel*, kMaxTargets> targetLabels_{};
    std::array<QComboBox*, kMaxTargets> targetCombos_{};
    QCheckBox* fixXCheck_ = nullptr;
    QCheckBox* fixYCheck_ = nullptr;
    QCheckBox* fixZCheck_ = nullptr;
    QCheckBox* fixRxCheck_ = nullptr;
    QCheckBox* fixRyCheck_ = nullptr;
    QCheckBox* fixRzCheck_ = nullptr;
    gt::ui::UnitValueWidget* valueXSpin_ = nullptr;
    gt::ui::UnitValueWidget* valueYSpin_ = nullptr;
    gt::ui::UnitValueWidget* valueZSpin_ = nullptr;
};
