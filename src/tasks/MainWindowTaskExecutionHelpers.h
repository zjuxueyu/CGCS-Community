#pragma once

#include <QString>
#include <QTreeWidget>

#include <vector>

#include "analysis/DrivenSimulationTypes.h"
#include "analysis/FormFindingTypes.h"
#include "dialogs/StaticAnalysisTaskDialog.h"

namespace gt::model {
class GuiModel;
}

// MainWindow 任务树/任务执行共用的小助手：MainWindow.cpp 与
// tasks/MainWindowTaskExecution.cpp 两个编译单元都要用（原先在 MainWindow.cpp
// 的匿名命名空间里，拆分任务执行块时提出）。
namespace gt::mainwindow_tasks {

// 任务树 item 数据角色。
inline constexpr int kTaskItemKindRole = Qt::UserRole + 1;
inline constexpr int kTaskIdRole = Qt::UserRole + 2;
inline constexpr int kTaskPreviewKindRole = Qt::UserRole + 3;

QString drivenTargetSummary(const std::vector<int>& ids);
QString drivenInflationTargetSummary(const std::vector<int>& ids);
QString drivenJointTargetSummary(const std::vector<gt::analysis::DrivenJointDriveRange>& ranges);
QString drivenSupportTargetSummary(const std::vector<gt::analysis::DrivenSupportDriveRange>& ranges);

QTreeWidgetItem* findDesignTaskTreeItem(QTreeWidget* tree, int taskId);
QTreeWidgetItem* findAnalysisTaskTreeItem(QTreeWidget* tree, int taskId);

std::vector<StaticAnalysisTaskDialog::LoadGroupOption> staticLoadGroupOptions(
    const gt::model::GuiModel& guiModel);

QString formFindingIterationSummaryText(const gt::analysis::FormFindingIteration& iteration);
QString formFindingIterationSummaryText(const gt::analysis::FormFindingIteration& iteration,
                                        const QString& solverAlgorithm);
bool isMembraneLmAlgorithm(const QString& solverAlgorithm);

} // namespace gt::mainwindow_tasks
