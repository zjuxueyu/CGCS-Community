#pragma once

#include <QDialog>
#include <QJsonObject>
#include <QString>
#include <vector>

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;

namespace gt::ui {
class UnitValueWidget;
}

class ElementCreationDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        int analysisType = 1;
        QString role;
        double forceValue = 0.0;
        double stiffness = 10000.0;
        double restLength = 1.0;
        double initialStrain = 0.0;
        double rhoOverE = 0.0;
        double elasticModulus = 2.06e11;
        double area = 10000.0 / 2.06e11;
        double density = 0.0;
        QString sectionLibraryKind;
        QString sectionName;
        QJsonObject sectionParameters;
        QString forceUnit;
        QString elasticModulusUnit = QStringLiteral("GPa");
        QString areaUnit = QStringLiteral("mm2");
        QString restLengthUnit;
        QString densityUnit;
        bool overwriteAnalysisType = true;
        bool overwriteRole = true;
        bool overwriteForceValue = true;
        bool overwriteStiffness = true;
        bool overwriteRestLength = true;
        bool overwriteInitialStrain = true;
        bool overwriteRhoOverE = true;
        bool overwriteElasticModulus = true;
        bool overwriteArea = true;
        bool overwriteDensity = true;
        bool overwriteSection = true;
    };

    explicit ElementCreationDialog(QWidget* parent = nullptr, bool batchMode = false);
    explicit ElementCreationDialog(const Result& initialValue, QWidget* parent = nullptr, bool batchMode = false);

    Result result() const;
    void setDialogTitles(const QString& windowTitle, const QString& headline);

private:
    void updateUiState();
    void chooseSection();
    void updateSectionLabel();

    bool batchMode_ = false;
    QComboBox* typeCombo_ = nullptr;
    QComboBox* roleCombo_ = nullptr;
    gt::ui::UnitValueWidget* forceSpin_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusSpin_ = nullptr;
    gt::ui::UnitValueWidget* areaSpin_ = nullptr;
    QDoubleSpinBox* initialStrainSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;
    QCheckBox* analysisTypeCheck_ = nullptr;
    QCheckBox* roleCheck_ = nullptr;
    QCheckBox* forceCheck_ = nullptr;
    QCheckBox* elasticModulusCheck_ = nullptr;
    QCheckBox* areaCheck_ = nullptr;
    QCheckBox* initialStrainCheck_ = nullptr;
    QCheckBox* densityCheck_ = nullptr;
    QCheckBox* sectionCheck_ = nullptr;
    QLabel* titleLabel_ = nullptr;
    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
};
