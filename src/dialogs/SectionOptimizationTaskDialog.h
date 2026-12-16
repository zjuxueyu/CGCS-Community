#pragma once

#include <QDialog>

#include <vector>

#include "analysis/SectionOptimizationService.h"

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;
class QSpinBox;
class QTableWidget;

class SectionOptimizationTaskDialog : public QDialog {
    Q_OBJECT

public:
    struct LoadGroupOption {
        int id = 0;
        QString name;
        int loadCount = 0;
    };

    explicit SectionOptimizationTaskDialog(QWidget* parent = nullptr);

    void setLoadGroupOptions(const std::vector<LoadGroupOption>& groups);
    gt::analysis::SectionOptimizationService::Options options() const;
    QString targetScope() const;
    bool optimizeCableTargets() const;
    bool optimizeStrutTargets() const;
    bool optimizeBeamTargets() const;

private:
    using LoadFactor = gt::analysis::SectionOptimizationService::LoadCase::LoadFactor;

    struct LoadCaseDraft {
        QString name;
        std::vector<LoadFactor> loadFactors;
    };

    void buildUi();
    void rebuildLoadGroupFactorTable();
    void addLoadCaseFromCurrentFactors();
    void removeSelectedLoadCase();
    void refreshLoadCaseList();
    QString loadGroupNameById(int groupId) const;
    QString formatLoadFactors(const std::vector<LoadFactor>& factors) const;
    std::vector<gt::analysis::SectionOptimizationService::LoadCase> selectedLoadCases() const;

    std::vector<LoadGroupOption> loadGroups_;
    std::vector<LoadCaseDraft> loadCaseDrafts_;
    QComboBox* targetScopeCombo_ = nullptr;
    QTableWidget* loadGroupFactorTable_ = nullptr;
    QListWidget* loadCaseList_ = nullptr;
    QPushButton* addLoadCaseButton_ = nullptr;
    QPushButton* removeLoadCaseButton_ = nullptr;
    QCheckBox* optimizeCableCheck_ = nullptr;
    QCheckBox* optimizeStrutCheck_ = nullptr;
    QCheckBox* optimizeBeamCheck_ = nullptr;
    QDoubleSpinBox* targetUtilizationSpin_ = nullptr;
    QDoubleSpinBox* beamAllowableStressSpin_ = nullptr;
    QDoubleSpinBox* lineAllowableStressSpin_ = nullptr;
    QDoubleSpinBox* cableSafetyFactorSpin_ = nullptr;
    QComboBox* designCodeCombo_ = nullptr;
    QComboBox* structurePresetCombo_ = nullptr;
    QComboBox* steelGradeCombo_ = nullptr;
    QDoubleSpinBox* effectiveLengthFactorSpin_ = nullptr;
    QDoubleSpinBox* beamEffectiveLengthFactorSpin_ = nullptr;
    QComboBox* stabilityCurveCombo_ = nullptr;
    QDoubleSpinBox* compressionSlendernessSpin_ = nullptr;
    QDoubleSpinBox* tensionSlendernessSpin_ = nullptr;
    QCheckBox* checkLocalBucklingCheck_ = nullptr;
    QSpinBox* maxIterationsSpin_ = nullptr;
    QCheckBox* includeBeamBendingCheck_ = nullptr;
    QCheckBox* applyFinalSectionsCheck_ = nullptr;
    QCheckBox* enforceSymmetryCheck_ = nullptr;
    QComboBox* lineLibraryKindCombo_ = nullptr;
    QLineEdit* beamLibraryKeywordEdit_ = nullptr;
    QLineEdit* lineLibraryKeywordEdit_ = nullptr;
    QLabel* loadHintLabel_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
};
