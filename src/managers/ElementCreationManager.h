#pragma once

#include <QDialog>
#include <QHash>
#include <QJsonObject>
#include <QPointer>
#include <QVector3D>
#include <array>
#include <functional>

#include "SceneViewportWidget.h"
#include "model/GuiModel.h"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QPushButton;
class QCheckBox;
class LengthRangeSlider;

namespace gt::ui {
class UnitValueWidget;
}

class ElementCreationManager : public QObject {
    Q_OBJECT

public:
    struct Callbacks {
        std::function<bool()> captureUndoSnapshot;
        std::function<void()> discardUndoSnapshot;
        std::function<void()> refreshModelView;
        std::function<void(const QString&)> setStatusText;
        std::function<void()> clearStatusText;
    };

    struct TargetInfo {
        int subnodeId = 0;
        int ownerId = 0;
        QString ownerLabel;
        QString subnodeLabel;
        QVector3D coord = QVector3D(0.0f, 0.0f, 0.0f);
        bool isValid() const noexcept { return subnodeId > 0 && ownerId > 0; }
    };

    struct BatchCandidate {
        int subnodeIdA = 0;
        int subnodeIdB = 0;
        double length = 0.0;
    };

    struct SimilarCandidate {
        int subnodeIdA = 0;
        int subnodeIdB = 0;
        double length = 0.0;
        int stepIndex = 0;
    };

    ElementCreationManager(gt::model::GuiModel& guiModel,
                           SceneViewportWidget* viewport,
                           QWidget* ownerWidget,
                           Callbacks callbacks);
    ~ElementCreationManager() override;

    void open();
    void openWithInitialSelection(const QVector<int>& subnodeIds);
    void setBatchSelectionFromBox(const QVector<int>& subnodeIds);
    void close();
    bool isOpen() const noexcept;

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
    void handleSubnodePicked(int subnodeId);
    void handleRoleChanged();
    void handleBatchControlsChanged();
    void applyElement();
    void applySimilarElements();
    void chooseSection();

private:
    void ensureDialog();
    void buildDialog();
    void resetState();
    void refreshUiState();
    void refreshPreview();
    void refreshBatchCandidates();
    void refreshSimilarCandidates();
    QVector<SimilarCandidate> buildSimilarCandidates(const QString& axis, int order, double tolerance) const;
    void syncBatchRangeSliderFromSpin();
    double batchLengthSliderUpperBound() const;
    void clearViewportGuidance();
    void closeAmbiguityDialog(bool refreshPreview);
    void setHint(const QString& text);
    void startPicking();
    void undoLastSelection();
    void clearSelection();
    void restartFlow();
    void rebuildOverlapCandidateCache();
    QVector<int> lookupOverlapCandidateIds(const QVector3D& point) const;
    QString makeOverlapPointKey(const QVector3D& point, double tolerance) const;
    double computeOverlapTolerance() const;
    QVector<TargetInfo> collectOverlappingCandidates(const TargetInfo& baseTarget) const;
    void openAmbiguityDialog(const QVector<TargetInfo>& candidates);
    void previewAmbiguityCandidate(int index);
    void confirmAmbiguityCandidate();
    void commitTargetSelection(const TargetInfo& target);
    TargetInfo resolveTarget(int subnodeId) const;
    bool hasExistingTwoNodeElement(int subnodeIdA, int subnodeIdB) const;
    QVector3D rotatePointAroundGlobalAxis(const QVector3D& point, const QString& axis, double angleRadians) const;
    int findNearestInteractiveSubnode(const QVector3D& targetPoint, double tolerance) const;
    bool hasSimilarCandidate(int subnodeIdA, int subnodeIdB) const;
    QString pickPrompt() const;
    bool canApplyElement() const;
    QString formatSelectionSequence() const;

    gt::model::GuiModel& guiModel_;
    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;

    QPointer<QDialog> dialog_;
    QPointer<QDialog> ambiguityDialog_;
    QLabel* sequenceLabel_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    QListWidget* ambiguityList_ = nullptr;
    QPushButton* startPickButton_ = nullptr;
    QPushButton* undoButton_ = nullptr;
    QPushButton* clearButton_ = nullptr;
    QPushButton* applyButton_ = nullptr;
    QPushButton* applySimilarButton_ = nullptr;
    QComboBox* typeCombo_ = nullptr;
    QComboBox* roleCombo_ = nullptr;
    gt::ui::UnitValueWidget* forceSpin_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusSpin_ = nullptr;
    gt::ui::UnitValueWidget* areaSpin_ = nullptr;
    QDoubleSpinBox* initialStrainSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;
    QCheckBox* batchModeCheck_ = nullptr;
    QDoubleSpinBox* batchMinLengthSpin_ = nullptr;
    QDoubleSpinBox* batchMaxLengthSpin_ = nullptr;
    LengthRangeSlider* batchLengthRangeSlider_ = nullptr;
    QLabel* batchSummaryLabel_ = nullptr;

    QVector<TargetInfo> selectedTargets_;
    QVector<BatchCandidate> batchCandidates_;
    QVector<SimilarCandidate> similarCandidates_;
    QVector<TargetInfo> ambiguityCandidates_;
    TargetInfo pendingCandidate_;
    QHash<QString, QVector<int>> overlapCandidateMap_;
    double overlapTolerance_ = 1.0e-6;
    int ambiguitySelectedIndex_ = -1;
    bool isPicking_ = false;
    bool syncingBatchLengthSlider_ = false;
    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
};
