#include "MainWindow.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QSet>

#include "construction/ConstructionPlanEditor.h"

namespace {

// 施工基准与当前建模模型的构件编号是否一致：一致时 query.find_items 查到的编号可直接用于施工方案。
bool sameMemberIds(const gt::model::GuiModel& baseline, const gt::model::GuiModel& model) {
    if (baseline.elements().size() != model.elements().size()
        || baseline.beamElements().size() != model.beamElements().size()) {
        return false;
    }
    QSet<int> elementIds;
    for (const auto& element : model.elements()) elementIds.insert(element.id);
    for (const auto& element : baseline.elements()) {
        if (!elementIds.contains(element.id)) return false;
    }
    QSet<int> beamIds;
    for (const auto& beam : model.beamElements()) beamIds.insert(beam.id);
    for (const auto& beam : baseline.beamElements()) {
        if (!beamIds.contains(beam.id)) return false;
    }
    return true;
}

} // namespace

void MainWindow::registerAiConstructionTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("construction.query_plan"),
         QStringLiteral("读取施工过程模拟的施工方案摘要：初始状态已安装构件、各阶段安装/拆除构件（数量、完整包含的分组、前 40 个构件键）、"
                        "张拉、支座提升、阶段荷载，最终仍未安装的构件，以及模型中的分组和荷载组。也报告施工窗口是否打开、是否正在计算、"
                        "已有结果帧数、施工基准与当前建模模型构件编号是否一致（idsMatchModellingModel）。修改方案前先调用。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) -> gt::ai::ToolResult {
            ConstructionPlanContext context;
            QString error;
            if (!constructionPlanContext(&context, &error)) {
                return gt::ai::toolError(error, QStringLiteral("construction_unavailable"), false);
            }
            // 构件编号一致时按建模模型的分组名选构件：施工基准是快照，之后新建/改名的分组只在建模模型里。
            const bool idsMatch = sameMemberIds(context.baseline, guiModel_);
            QJsonObject data = gt::construction::ConstructionPlanEditor::summarize(context.baseline, context.settings,
                                                                                   idsMatch ? &guiModel_ : nullptr);
            data.insert(QStringLiteral("appOpen"), context.appOpen);
            data.insert(QStringLiteral("running"), context.running);
            data.insert(QStringLiteral("resultFrames"), context.frameCount);
            data.insert(QStringLiteral("baselineName"), context.baselineName);
            data.insert(QStringLiteral("idsMatchModellingModel"), idsMatch);
            return {true, QStringLiteral("已读取施工方案（%1 个阶段）。").arg(data.value(QStringLiteral("stages")).toArray().size()), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("construction.update_plan"),
         QStringLiteral(
             "按顺序编辑施工过程模拟的施工方案（施工窗口打开时直接更新窗口，关闭时写入工程）。operations 全部成功且方案合法才生效，"
             "否则整体不改并返回原因。方案一改旧结果即作废，需在施工窗口重新开始模拟（本工具不运行计算）。\n"
             "op 列表：set_initial{installed:选择器, mode:replace|add|remove} 设初始已安装构件（新方案默认全部未安装）；"
             "set_initial_loads{loads}；add_stage{name, position?, install?, remove?, installMode?, installLengthDelta?, tension?, lift?, loads?, substeps?} "
             "追加或在 position(1 起)插入阶段；update_stage{stage, ...同上字段} 改写指定阶段（给出 install/remove/tension/lift 即替换该类操作）；"
             "delete_stage{stage}；move_stage{stage, to}；clear_stages；set_name{name}。stage 为阶段编号（1 起，不含初始状态；窗口列表中显示为第 stage+1 步）或阶段名称。\n"
             "构件选择器：对象 {keys:[\"element:12\",\"beam:3\"], elementIds, lineElementIds, membraneElementIds, beamIds, groups:[分组名或编号], "
             "elementGroups, beamGroups, all:true, remaining:true, exclude:选择器}，或字符串 \"all\"/\"remaining\"。remaining 在 install 中指此刻尚未安装的全部构件，"
             "在 remove 中指此刻已安装的全部构件。安装时已安装的构件、拆除时未安装的构件会自动跳过并在 notes 中说明。\n"
             "installMode：preserve(默认，保留原长/参考态)|stress_free(按上一平衡构形无应力安装)|custom_length(仅弹性索杆，需 installLengthDelta，单位 m)。"
             "tension：[{members:选择器 或直接写 lineElementIds 等, mode:rest_length|length_delta|initial_strain, value}]，只能作用于本阶段结束时已安装的弹性索杆，"
             "length_delta 负值为缩短。lift：[{constraintIds:[支座编号], dx, dy, dz}] 支座位移增量（m），只能沿已约束方向。有张拉或提升的阶段按 substeps(默认 10) 分子步。"
             "loads：{groupFactors:[{group:荷载组名或编号, factor}], considerSelfWeight} 为该阶段结束时的目标荷载（自重用 considerSelfWeight，不作荷载组），"
             "\"inherit\" 表示沿用上一阶段。openApp 默认 true：完成后打开施工窗口并定位到最后改动的阶段。"),
         gt::ai::toolSchema(R"JSON({"type":"object","required":["operations"],"properties":{
            "operations":{"type":"array","items":{"type":"object","required":["op"],"properties":{
                "op":{"type":"string","enum":["set_initial","set_initial_loads","add_stage","update_stage","delete_stage","move_stage","clear_stages","set_name"]},
                "name":{"type":"string"},
                "position":{"type":"integer"},
                "to":{"type":"integer"},
                "mode":{"type":"string"},
                "installMode":{"type":"string","enum":["preserve","stress_free","custom_length"]},
                "installLengthDelta":{"type":"number"},
                "substeps":{"type":"integer"},
                "tension":{"type":"array","items":{"type":"object"}},
                "lift":{"type":"array","items":{"type":"object"}}}}},
            "openApp":{"type":"boolean"}}})JSON")},
        [this](const QJsonObject& parameters) -> gt::ai::ToolResult {
            if (constructionSimulationRunning()) {
                return gt::ai::toolError(QStringLiteral("施工过程正在计算，请等待计算结束或在施工窗口停止后再修改方案。"),
                                         QStringLiteral("blocked_by_construction_run"), false);
            }
            ConstructionPlanContext context;
            QString error;
            if (!constructionPlanContext(&context, &error)) {
                return gt::ai::toolError(error, QStringLiteral("construction_unavailable"), false);
            }
            const gt::model::GuiModel* groupSource = sameMemberIds(context.baseline, guiModel_) ? &guiModel_ : nullptr;
            const gt::construction::ConstructionPlanEditResult edit = gt::construction::ConstructionPlanEditor::apply(
                context.baseline, context.settings, parameters.value(QStringLiteral("operations")).toArray(), groupSource);
            if (!edit.ok) {
                return gt::ai::toolError(QStringLiteral("施工方案未修改：%1").arg(edit.error), QStringLiteral("invalid_plan"), true);
            }
            if (!storeConstructionPlan(context, edit.settings, edit.focusStage, &error)) {
                return gt::ai::toolError(error, QStringLiteral("construction_unavailable"), false);
            }
            if (parameters.value(QStringLiteral("openApp")).toBool(true)) {
                openConstructionSimulationTool();
            }
            QJsonObject data;
            data.insert(QStringLiteral("summary"),
                        gt::construction::ConstructionPlanEditor::summarize(context.baseline, edit.settings, groupSource));
            data.insert(QStringLiteral("notes"), QJsonArray::fromStringList(edit.notes));
            data.insert(QStringLiteral("resultsCleared"), context.frameCount > 0);
            data.insert(QStringLiteral("focusStage"), edit.focusStage + 1);
            QString message = QStringLiteral("施工方案已更新，共 %1 个阶段。")
                                  .arg(edit.settings.value(QStringLiteral("stages")).toArray().size());
            if (context.frameCount > 0) {
                message += QStringLiteral("原有计算结果已作废，需要在施工窗口重新开始模拟。");
            }
            if (!edit.notes.isEmpty()) {
                message += QStringLiteral("注意：") + edit.notes.join(QStringLiteral("；"));
            }
            return {true, message, data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("construction.open"),
         QStringLiteral("打开（或切到）施工过程模拟窗口。窗口与主窗口同时存在，用户在窗口里检查方案并点“开始模拟”。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) -> gt::ai::ToolResult {
            if (analysisBaselineModel() == nullptr && constructionSimulationState_.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("当前没有模型，无法打开施工过程模拟。"),
                                         QStringLiteral("construction_unavailable"), false);
            }
            openConstructionSimulationTool();
            return {true, QStringLiteral("已打开施工过程模拟窗口。"), {}};
        });
}
