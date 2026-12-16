#pragma once

#include <QDialog>
#include <QJsonObject>
#include <QString>

namespace gt::ui {
class UnitValueWidget;
}

class QCheckBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

class BeamElementBatchEditDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        double elasticModulus = 2.06e11;
        double area = 1.0e-4;
        double inertiaY = 1.0e-8;
        double inertiaZ = 1.0e-8;
        double torsionConstant = 1.0e-8;
        double density = 0.0;
        double poissonRatio = 0.3;
        QString sectionLibraryKind;
        QString sectionName;
        QJsonObject sectionParameters;
        bool overwriteElasticModulus = false;
        bool overwriteArea = false;
        bool overwriteInertiaY = false;
        bool overwriteInertiaZ = false;
        bool overwriteTorsionConstant = false;
        bool overwriteDensity = false;
        bool overwritePoissonRatio = false;
        bool overwriteSection = false;
    };

    explicit BeamElementBatchEditDialog(const Result& initialValue,
                                        int beamCount,
                                        QWidget* parent = nullptr);

    Result result() const;

private:
    QWidget* makeLabelWidget(const QString& text, QCheckBox** checkBoxOut);
    void updateUiState();
    void chooseSection();
    void updateSectionLabel();

    gt::ui::UnitValueWidget* elasticModulusSpin_ = nullptr;
    gt::ui::UnitValueWidget* areaSpin_ = nullptr;
    gt::ui::UnitValueWidget* inertiaYSpin_ = nullptr;
    gt::ui::UnitValueWidget* inertiaZSpin_ = nullptr;
    gt::ui::UnitValueWidget* torsionSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QDoubleSpinBox* poissonRatioSpin_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;
    QCheckBox* elasticModulusCheck_ = nullptr;
    QCheckBox* areaCheck_ = nullptr;
    QCheckBox* inertiaYCheck_ = nullptr;
    QCheckBox* inertiaZCheck_ = nullptr;
    QCheckBox* torsionCheck_ = nullptr;
    QCheckBox* densityCheck_ = nullptr;
    QCheckBox* poissonRatioCheck_ = nullptr;
    QCheckBox* sectionCheck_ = nullptr;
    QLabel* titleLabel_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
};
