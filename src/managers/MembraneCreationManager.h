#pragma once

#include <QDialog>
#include <QPointer>
#include <QVector3D>

#include <atomic>
#include <functional>
#include <memory>
#include <vector>

#include "SceneViewportWidget.h"
#include "dialogs/MembraneElementDialog.h"
#include "model/GuiModel.h"
#include "model/MembranePatchBuilder.h"

class QLabel;
class QPushButton;
class QTimer;

class MembraneCreationManager : public QObject {
    Q_OBJECT

public:
    struct Callbacks {
        std::function<bool()> captureUndoSnapshot;
        std::function<void()> discardUndoSnapshot;
        std::function<void()> refreshModelView;
        std::function<void(const QString&)> setStatusText;
        std::function<void()> clearStatusText;
        // With commitModel set, Create builds the membranes on a model copy in a worker thread:
        // confirmModelChange asks up front (results that the change would clear), and the
        // finished model is handed to commitModel unless modelVersion changed meanwhile.
        // Without it, Create runs synchronously on the bound model.
        std::function<bool()> confirmModelChange;
        std::function<quint64()> modelVersion;
        std::function<bool(gt::model::GuiModel&&)> commitModel;
        std::function<void(bool running, int loopsDone, int loopCount)> backgroundProgress;
    };

    struct BoundaryTarget {
        enum class Kind {
            Subnode = 0,
            Element,
            BeamElement
        };

        Kind kind = Kind::Subnode;
        int id = 0;
        QString label;
        std::vector<int> chainSubnodeIds;
        int sourceElementId = 0;
        int sourceBeamElementId = 0;

        bool isValid() const noexcept { return id > 0 && chainSubnodeIds.size() >= 2; }
    };

    struct BatchOutcome {
        bool ok = false;
        bool stopped = false;
        QString failureText;
        QString errorMessage;
        int loopCount = 0;
        gt::model::MembranePatchCreateResult created;
    };

    // Model-only helpers shared by the dialog and the AI tool (no UI state; createPatches is
    // safe on a worker thread over a model copy).
    static BoundaryTarget elementTarget(const gt::model::GuiModel& model, int elementId);
    static BoundaryTarget beamElementTarget(const gt::model::GuiModel& model, int beamElementId);
    // The minimal closed loops among the given boundary segments, as offered after a box pick.
    static std::vector<std::vector<BoundaryTarget>> findClosedLoops(const gt::model::GuiModel& model,
                                                                    const std::vector<BoundaryTarget>& targets,
                                                                    bool* searchTruncated = nullptr);
    // One membrane patch per loop; loopsDone counts finished loops, stopRequested is checked
    // between loops.
    static BatchOutcome createPatches(gt::model::GuiModel& model,
                                      const std::vector<std::vector<BoundaryTarget>>& loops,
                                      const MembraneElementDialog::Result& settings,
                                      std::atomic_int* loopsDone = nullptr,
                                      const std::atomic_bool* stopRequested = nullptr);
    static QString batchSummary(const BatchOutcome& outcome);

    MembraneCreationManager(gt::model::GuiModel& guiModel,
                            SceneViewportWidget* viewport,
                            QWidget* ownerWidget,
                            Callbacks callbacks);
    ~MembraneCreationManager() override;

    void open();
    void openWithInitialSelection(const QVector<int>& subnodeIds);
    void close();
    bool isOpen() const noexcept;
    bool trySetBoundaryFromElements(const QVector<int>& elementIds, QString* errorMessage = nullptr);
    bool trySetBoundaryFromElements(const QVector<int>& elementIds,
                                    const QVector<int>& beamElementIds,
                                    QString* errorMessage = nullptr);
    bool isBackgroundRunning() const noexcept { return backgroundRunning_; }
    // Stops a background Create between loops; the model is left unchanged.
    void cancelBackgroundRun();

private slots:
    void handleSubnodePicked(int subnodeId);
    void handleElementPicked(int elementId);
    void handleBeamElementPicked(int beamElementId);
    void applyMembrane();

private:
    void ensureDialog();
    void buildDialog();
    void clearDialogPointers();
    void resetState();
    void refreshUiState();
    void refreshPreview();
    void clearViewportGuidance();
    void setHint(const QString& text);
    void startPicking();
    void undoLastSelection();
    void clearSelection();
    void restartFlow();
    void commitSubnodeSelection(int subnodeId);
    void commitElementSelection(int elementId);
    void commitBeamElementSelection(int beamElementId);
    bool appendBoundaryChain(const std::vector<int>& chainSubnodeIds,
                             int sourceElementId,
                             int sourceBeamElementId,
                             const QString& label,
                             QString* errorMessage = nullptr);
    std::vector<int> currentBoundaryLoop() const;
    bool isBoundaryClosed() const;
    bool hasSelectedBoundaryLoops() const;
    bool canApplyMembrane() const;
    QString pickPrompt() const;
    QString formatSelectionSequence() const;
    QString boundarySummaryText() const;
    BoundaryTarget makeElementTarget(int elementId) const;
    BoundaryTarget makeBeamElementTarget(int beamElementId) const;
    void startBackgroundRun(std::vector<std::vector<BoundaryTarget>> loops,
                            const MembraneElementDialog::Result& settings);
    void reportBackgroundProgress();
    void showResultText(const QString& text);

    gt::model::GuiModel& guiModel_;
    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;

    QPointer<QDialog> dialog_;
    QPointer<QLabel> sequenceLabel_;
    QPointer<QLabel> summaryLabel_;
    QPointer<QPushButton> startPickButton_;
    QPointer<QPushButton> undoButton_;
    QPointer<QPushButton> clearButton_;
    QPointer<QPushButton> applyButton_;
    QPointer<MembraneElementDialog> membraneDialog_;

    std::vector<BoundaryTarget> selectedBoundaryTargets_;
    std::vector<std::vector<BoundaryTarget>> selectedBoundaryLoops_;
    int pendingStartSubnodeId_ = 0;
    QString pendingStartLabel_;
    bool isPicking_ = false;

    bool backgroundRunning_ = false;
    int backgroundLoopCount_ = 0;
    std::shared_ptr<std::atomic_int> backgroundLoopsDone_;
    std::shared_ptr<std::atomic_bool> backgroundStopRequested_;
    QPointer<QTimer> backgroundProgressTimer_;
};
