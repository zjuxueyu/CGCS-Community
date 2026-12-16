#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>

#include "model/GuiModel.h"

namespace gt::construction {

struct ConstructionPlanEditResult {
    bool ok = false;
    QJsonObject settings;
    QString error;
    // 自动跳过的构件（已安装再安装、未安装再拆除）等说明。
    QStringList notes;
    // 最后改动的阶段（0 起），-1 表示初始状态。
    int focusStage = -1;
};

// 供 AI 按自然语言编辑施工方案：构件选择器（编号、分组、“剩余未安装”等）展开为
// element:/beam: 键，按施工顺序推演每步开始时的安装状态并检查操作是否合法。
// 只检查方案本身，不求解；计算时 ConstructionSimulationService 仍会完整校验。
class ConstructionPlanEditor {
public:
    // 新方案：只有初始状态，全部构件未安装。
    static QJsonObject defaultSettings(const gt::model::GuiModel& baseline);

    // 按顺序执行 operations；任一步出错或结果方案不合法时整体不生效。
    // groupSource：按名称查找分组用的模型（默认就是 baseline）。施工基准是快照，之后在主窗口
    // 新建或改名的分组只在建模模型里；构件编号一致时可传建模模型，按它的分组名选构件。
    static ConstructionPlanEditResult apply(const gt::model::GuiModel& baseline,
                                           const QJsonObject& settings,
                                           const QJsonArray& operations,
                                           const gt::model::GuiModel* groupSource = nullptr);

    // 空字符串表示通过。
    static QString validate(const gt::model::GuiModel& baseline, const QJsonObject& settings);

    // 给 AI 看的方案摘要：各阶段操作的构件数、所含分组、张拉/提升/荷载，以及可用分组。
    static QJsonObject summarize(const gt::model::GuiModel& baseline,
                                 const QJsonObject& settings,
                                 const gt::model::GuiModel* groupSource = nullptr);
};

} // namespace gt::construction
