#pragma once

#include <QDialog>
#include <QPointer>
#include <array>
#include <functional>
#include <vector>

#include "SceneViewportWidget.h"
#include "model/GuiModel.h"

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QStackedWidget;

namespace gt::ui {
class UnitValueWidget;
class JointStiffnessWidget;
}

class ConstraintCreationManager : public QObject {
    Q_OBJECT

public:
    struct Callbacks {
        std::function<bool()> captureUndoSnapshot;
        std::function<void()> discardUndoSnapshot;
        std::function<void()> refreshModelView;
        std::function<void(const QString&)> setStatusText;
        std::function<void()> clearStatusText;
    };

    struct OwnerInfo {
        int ownerId = 0;
        QString ownerLabel;
    };

    struct TargetInfo {
        int subnodeId = 0;
        int ownerId = 0;
        QString ownerLabel;
        QString subnodeLabel;
        bool isValid() const noexcept { return subnodeId > 0 && ownerId > 0; }
    };

    ConstraintCreationManager(gt::model::GuiModel& guiModel,
                              SceneViewportWidget* viewport,
                              QWidget* ownerWidget,
                              Callbacks callbacks);
    ~ConstraintCreationManager() override;

    void open();
    void openWithInitialSelection(const QVector<int>& subnodeIds);
    void setSupportTargetsFromBoxSelection(const QVector<int>& subnodeIds);
    void close();
    bool isOpen() const noexcept;

private slots:
    void handleTypeChanged(int index);
    void handleOwnerPicked(int ownerId);
    void handleSubnodePicked(int subnodeId);
    void applySupport();
    void handleCandidateRowChanged(int row);
    void confirmCandidateSelection();
    void startManualSelectionForCurrentType();

private:
    enum class ConstraintType {
        Support = 0,
        Spherical,
        Revolute,
        Cylindrical,
        Prismatic
    };

    struct CandidateItem {
        QString summary;
        std::vector<int> orderedSubnodeIds;
        bool skipAlignment = false;
    };

    void ensureDialog();
    void buildDialog();
    void buildSupportPage();
    void buildJointPage();
    void resetState();
    void setActiveType(ConstraintType type, bool shouldStartPick);
    void restartFlow();
    void updateUiForType();
    void refreshLabels();
    void refreshPreview();
    void clearViewportGuidance();
    void setHint(const QString& text);

    void startSupportTargetSelection();
    void startOwnerSelection(int slotIdx);
    void startTargetSelection(int slotIdx);
    bool tryUseDetectedCandidate();
    void openCandidateDialog(const QString& title, const std::vector<CandidateItem>& candidateItems);
    void closeCandidateDialog();
    bool applyCurrentConstraint(bool skipAlignment);
    bool applyBatchSupportConstraints();
    bool createConstraint(const std::vector<int>& subnodeIds,
                          const std::array<bool, 3>& fixedTranslations,
                          const QVector3D& prescribedTranslation,
                          const std::array<bool, 3>& fixedRotations,
                          const QVector3D& prescribedRotation,
                          bool skipAlignment);
    bool createSingleConstraint(const std::vector<int>& subnodeIds,
                                const std::array<bool, 3>& fixedTranslations,
                                const QVector3D& prescribedTranslation,
                                const std::array<bool, 3>& fixedRotations,
                                const QVector3D& prescribedRotation,
                                bool skipAlignment,
                                int constraintIndex,
                                int* constraintIdOut,
                                QString* messageOut);

    QString activeTypeKey() const;
    QString activeTypeTitle() const;
    int activeTargetCount() const;
    QStringList activeAnchorPrefixes() const;
    QString bodyPrompt(int slotIdx) const;
    QString subnodePrompt(int slotIdx) const;
    OwnerInfo expectedOwnerForTargetSlot(int slotIdx) const;
    QString wrongOwnerMessage(int slotIdx) const;
    TargetInfo resolveTarget(int subnodeId) const;
    OwnerInfo resolveOwner(int ownerId) const;
    void setSupportTargetsFromSubnodeIds(const QVector<int>& subnodeIds);
    std::vector<int> currentTargetIds() const;
    bool currentTargetsComplete() const;

    gt::model::GuiModel& guiModel_;
    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;

    QPointer<QDialog> dialog_;
    QPointer<QDialog> candidateDialog_;
    gt::ui::JointStiffnessWidget* stiffnessWidget_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QStackedWidget* pageStack_ = nullptr;

    QLabel* supportOwnerLabel_ = nullptr;
    QLabel* supportSubnodeLabel_ = nullptr;
    QCheckBox* supportFixX_ = nullptr;
    QCheckBox* supportFixY_ = nullptr;
    QCheckBox* supportFixZ_ = nullptr;
    QCheckBox* supportFixRx_ = nullptr;
    QCheckBox* supportFixRy_ = nullptr;
    QCheckBox* supportFixRz_ = nullptr;
    gt::ui::UnitValueWidget* supportValueX_ = nullptr;
    gt::ui::UnitValueWidget* supportValueY_ = nullptr;
    gt::ui::UnitValueWidget* supportValueZ_ = nullptr;
    QPushButton* supportApplyButton_ = nullptr;

    std::array<QLabel*, 2> jointBodyLabels_{};
    std::array<QLabel*, 7> jointAnchorLabels_{};
    QPushButton* jointRestartButton_ = nullptr;

    QLabel* candidateTitleLabel_ = nullptr;
    QListWidget* candidateList_ = nullptr;

    ConstraintType activeType_ = ConstraintType::Support;
    std::array<OwnerInfo, 2> currentOwners_{};
    std::array<TargetInfo, 7> currentTargets_{};
    QVector<TargetInfo> batchSupportTargets_;
    std::vector<CandidateItem> candidateItems_;
    int ownerPickSlot_ = 0;
    int targetPickSlot_ = 0;
    bool suppressCandidateReject_ = false;
};
