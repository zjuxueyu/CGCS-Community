#pragma once

#include <QDialog>
#include <QString>

#include "export/CalculationReportGenerator.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QSpinBox;

namespace gt::dialogs {

class CalculationReportDialog : public QDialog {
    Q_OBJECT

public:
    struct AvailabilitySummary {
        int designTaskCount = 0;
        int staticTaskCount = 0;
        int modalTaskCount = 0;
        int stabilityTaskCount = 0;
        int dynamicTaskCount = 0;
        int constructionStageCount = 0;
    };

    explicit CalculationReportDialog(const QString& defaultProjectName,
                                     const AvailabilitySummary& availability,
                                     QWidget* parent = nullptr);

    gt::exporting::CalculationReportConfig buildConfig() const;

private:
    void loadSavedDefaults();
    void saveUserDefaults() const;

    // 项目信息
    QLineEdit* projectNameEdit_ = nullptr;
    QLineEdit* projectCodeEdit_ = nullptr;
    QComboBox* structureTypeCombo_ = nullptr;
    QComboBox* designStageCombo_ = nullptr;
    QLineEdit* designUnitEdit_ = nullptr;
    QLineEdit* designerEdit_ = nullptr;
    QLineEdit* checkerEdit_ = nullptr;
    QLineEdit* approverEdit_ = nullptr;

    // 规范参数
    QComboBox* steelGradeCombo_ = nullptr;
    QDoubleSpinBox* muSpin_ = nullptr;
    QDoubleSpinBox* compSlenderSpin_ = nullptr;
    QDoubleSpinBox* tensSlenderSpin_ = nullptr;
    QDoubleSpinBox* cableStrengthSpin_ = nullptr;
    QDoubleSpinBox* cableSafetySpin_ = nullptr;
    QDoubleSpinBox* deflectionDivisorSpin_ = nullptr;
    QDoubleSpinBox* stabilityLimitSpin_ = nullptr;

    // 章节可选模块
    QCheckBox* chkOverview_ = nullptr;
    QCheckBox* chkModelInfo_ = nullptr;
    QCheckBox* chkLoads_ = nullptr;
    QCheckBox* chkFormForce_ = nullptr;
    QCheckBox* chkStatic_ = nullptr;
    QCheckBox* chkModal_ = nullptr;
    QCheckBox* chkStability_ = nullptr;
    QCheckBox* chkDynamic_ = nullptr;
    QCheckBox* chkConstruction_ = nullptr;
    QCheckBox* chkCodeCheck_ = nullptr;
    QCheckBox* chkConclusion_ = nullptr;

    // 图像与版式设置
    QCheckBox* chkInclude3D_ = nullptr;
    QCheckBox* chkWhiteBg_ = nullptr;
    QComboBox* resolutionCombo_ = nullptr;
    QSpinBox* modalFigureCountSpin_ = nullptr;
    QSpinBox* topMemberLimitSpin_ = nullptr;
};

} // namespace gt::dialogs
