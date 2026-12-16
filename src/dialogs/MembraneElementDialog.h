#pragma once

#include <QDialog>
#include <QString>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QFormLayout;
class QSpinBox;
class QLabel;
class QDialogButtonBox;
class QWidget;

namespace gt::ui {
class UnitValueWidget;
}

class MembraneElementDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        int analysisType = 0;
        double forceValue = 1.0;
        double stiffness = 1000.0;
        double poissonRatio = 0.3;
        double rhoOverE = 0.0;
        double elasticModulus = 1.0e9;
        double thickness = 0.001;
        double density = 0.0;
        double surfaceDensity = 0.0;
        QString materialModel = QStringLiteral("isotropic");
        double membraneE1 = 1.0e9;
        double membraneE2 = 1.0e9;
        double membraneG12 = 3.846153846153846e8;
        double membraneNu12 = 0.3;
        double membraneMaterialAngle = 0.0;
        QString membraneE1Unit = QStringLiteral("GPa");
        QString membraneE2Unit = QStringLiteral("GPa");
        QString membraneG12Unit = QStringLiteral("GPa");
        QString elasticModulusUnit = QStringLiteral("GPa");
        QString thicknessUnit = QStringLiteral("mm");
        QString densityUnit = QStringLiteral("kg/m3");
        bool resetReferenceMetricToCurrent = true;
        int divisionCount = 4;
        bool overwriteAnalysisType = true;
        bool overwriteForceValue = true;
        bool overwriteStiffness = true;
        bool overwritePoissonRatio = true;
        bool overwriteRhoOverE = true;
        bool overwriteReferenceMetric = true;
        bool overwriteMaterialModel = true;
        bool overwriteOrthotropicParameters = true;
        bool overwriteMaterialAngle = true;
    };

    explicit MembraneElementDialog(QWidget* parent = nullptr);
    explicit MembraneElementDialog(QWidget* parent, bool batchMode);
    explicit MembraneElementDialog(const Result& initialValue, QWidget* parent = nullptr);
    explicit MembraneElementDialog(const Result& initialValue, QWidget* parent, bool batchMode);

    Result result() const;
    void setDialogTitles(const QString& windowTitle, const QString& headline);
    void setEmbeddedMode(bool embedded);

private:
    static Result sanitizedResult(Result value);
    void updateUiState();
    QWidget* makeLabelWidget(const QString& text, QCheckBox** checkBoxOut);
    void setFormRowVisible(QWidget* field, bool visible);

    bool batchMode_ = false;
    QFormLayout* formLayout_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QComboBox* materialModelCombo_ = nullptr;
    gt::ui::UnitValueWidget* forceSpin_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusSpin_ = nullptr;
    gt::ui::UnitValueWidget* membraneE1Spin_ = nullptr;
    gt::ui::UnitValueWidget* membraneE2Spin_ = nullptr;
    gt::ui::UnitValueWidget* membraneG12Spin_ = nullptr;
    gt::ui::UnitValueWidget* thicknessSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QDoubleSpinBox* poissonRatioSpin_ = nullptr;
    QDoubleSpinBox* membraneNu12Spin_ = nullptr;
    QDoubleSpinBox* materialAngleSpin_ = nullptr;
    QSpinBox* divisionSpin_ = nullptr;
    QCheckBox* resetReferenceMetricCheck_ = nullptr;
    QCheckBox* analysisTypeCheck_ = nullptr;
    QCheckBox* forceCheck_ = nullptr;
    QCheckBox* materialModelCheck_ = nullptr;
    QCheckBox* elasticModulusCheck_ = nullptr;
    QCheckBox* membraneE1Check_ = nullptr;
    QCheckBox* membraneE2Check_ = nullptr;
    QCheckBox* membraneG12Check_ = nullptr;
    QCheckBox* thicknessCheck_ = nullptr;
    QCheckBox* poissonRatioCheck_ = nullptr;
    QCheckBox* membraneNu12Check_ = nullptr;
    QCheckBox* materialAngleCheck_ = nullptr;
    QCheckBox* densityCheck_ = nullptr;
    QCheckBox* referenceMetricCheck_ = nullptr;
    QLabel* titleLabel_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
};
