#pragma once

#include <QDialog>
#include <QJsonObject>

#include <functional>
#include <memory>

#include "analysis/StructuralOptimizationService.h"

class QCloseEvent;
class QShowEvent;
class SceneViewportWidget;

// 工程结构优化 APP: owns a frozen baseline, the optimization settings, the
// last result, its own viewport and the worker. Picking, running and reading
// the result never touch the project model; only applying does, through the
// apply handler.
class StructuralOptimizationWindow final : public QDialog {
    Q_OBJECT
public:
    using Options = gt::analysis::StructuralOptimizationService::Options;
    // Solver settings for the form-finding solve (loads are added per load
    // case) and an optional warm start.
    using SolverSettingsProvider =
        std::function<void(gt::analysis::FormFindingOptions* formFinding, gt::model::SolutionGuess* guess)>;
    // Writes `optimized` (built on `baseline`) into the project model; returns
    // false with the reason in `message` when refused.
    using ApplyHandler = std::function<bool(const gt::model::GuiModel& baseline,
                                            const gt::model::GuiModel& optimized,
                                            const Options& options,
                                            QString* message)>;

    StructuralOptimizationWindow(const gt::model::GuiModel& baseline,
                                 QString baselineName,
                                 QJsonObject savedState = {},
                                 QWidget* parent = nullptr);
    ~StructuralOptimizationWindow() override;

    QJsonObject state() const;
    bool isRunning() const;
    void setDisplayAppearance(const SceneViewportWidget& source);
    // Asked before a run; a non-empty text refuses it (e.g. the main window is solving).
    void setRunBlocker(std::function<QString()> blocker);
    // "以当前模型重建基准" takes the project's current model.
    void setBaselineProvider(std::function<bool(gt::model::GuiModel*, QString*)> provider);
    void setSolverSettingsProvider(SolverSettingsProvider provider);
    void setApplyHandler(ApplyHandler handler);
    // Runs `options` on a new baseline the way 运行 does (iteration monitor,
    // worker, before/after comparison); the settings and any result are
    // replaced. For the AI tool, so a failed run reports through runFinished
    // instead of a message box. False with the reason when no run starts.
    bool startRun(const gt::model::GuiModel& baseline,
                  const QString& baselineName,
                  const Options& options,
                  QString* error);
    // 应用到模型 without message boxes; false with the reason when refused
    // (empty when the user declined).
    bool applyResult(QString* message);

signals:
    void stateChanged(const QJsonObject& state);
    void runningChanged(bool running);
    // Every run ends with this, before a pending close of the window.
    void runFinished(const gt::analysis::StructuralOptimizationService::Result& result, bool stopped);

protected:
    void closeEvent(QCloseEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void reject() override;

private:
    struct Impl;
    std::unique_ptr<Impl> d;
};
