#pragma once

#include <QDialog>
#include <QJsonObject>
#include <functional>
#include <memory>

namespace gt::model { class GuiModel; }
class QCloseEvent;
class QShowEvent;
class SceneViewportWidget;

// Owns a frozen baseline, construction settings, results, viewport and worker.
// Editing this APP never mutates the model supplied by the main window.
class ConstructionSimulationDialog final : public QDialog {
    Q_OBJECT
public:
    ConstructionSimulationDialog(const gt::model::GuiModel& baseline,
                                 QString baselineName,
                                 QJsonObject savedState = {},
                                 QWidget* parent = nullptr);
    ~ConstructionSimulationDialog() override;
    QJsonObject state() const;
    bool isRunning() const;
    void setCurrentBaseline(const gt::model::GuiModel& baseline, const QString& name);
    void setDisplayAppearance(const SceneViewportWidget& source);

    // 供主窗口 AI 读写施工方案（窗口与主窗口同时存在）。
    const gt::model::GuiModel& baselineModel() const;
    QString baselineLabel() const;
    // 含当前阶段尚未提交的界面编辑。
    QJsonObject planSettings();
    int resultFrameCount() const;
    // 替换整个方案并清除旧结果；正在计算、有弹窗在编辑或存档无法读取时拒绝。
    bool applyPlanSettings(const QJsonObject& settings, int focusStage, QString* error = nullptr);
    // 开始计算前询问；返回非空字符串表示暂不能计算（如主窗口正在求解）。
    void setRunBlocker(std::function<QString()> blocker);
    // “以当前模型重建基准”时取主窗口的最新基准模型。
    void setBaselineProvider(std::function<bool(gt::model::GuiModel*, QString*)> provider);

signals:
    void stateChanged(const QJsonObject& state);
    void runningChanged(bool running);

protected:
    void closeEvent(QCloseEvent* event) override;
    void showEvent(QShowEvent* event) override;
    void reject() override;

private:
    struct Impl;
    std::unique_ptr<Impl> d;
};
