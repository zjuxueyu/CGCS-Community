#include "MainWindow.h"

#include <QJsonArray>
#include <QJsonObject>

#include <algorithm>

void MainWindow::registerAiGuideTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("guide.query"), QStringLiteral("查询 CGCS AI 能力说明或工具指南。参数: query, maxChars。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{
             "query":{"type":"string","description":"要查的关键词，空格或逗号分隔"},
             "maxChars":{"type":"integer","description":"摘录上限字符数，1000~20000，默认 6000"}}})JSON")},
        [this](const QJsonObject& parameters) {
            const QString query = parameters.value(QStringLiteral("query")).toString().trimmed();
            const int maxChars = std::clamp(parameters.value(QStringLiteral("maxChars")).toInt(6000), 1000, 20000);
            const QString excerpt = aiCapabilityGuideExcerpt(query, maxChars);
            QJsonObject data;
            data.insert(QStringLiteral("query"), query);
            data.insert(QStringLiteral("excerpt"), excerpt);
            data.insert(QStringLiteral("chars"), excerpt.size());
            return gt::ai::ToolResult{!excerpt.trimmed().isEmpty(),
                                      excerpt.trimmed().isEmpty()
                                          ? QStringLiteral("未找到相关说明。")
                                          : QStringLiteral("已返回说明摘要。"),
                                      data};
        });

    // The model loads the modules it needs instead of a separate routing
    // request. The packs are added to the conversation before the next
    // request (after this batch's tool results, keeping the prefix cached).
    aiToolRegistry_.registerTool(
        {QStringLiteral("guide.load_packs"),
         QStringLiteral("加载 CGCS 指南包（模块工作流规则和工具契约），只改程序内的指南状态，不改模型。"
                        "要用的模块不在已加载的指南里时先调用它；包名见任务路由规则。加载的内容出现在下一轮消息中。"),
         gt::ai::toolSchema(R"JSON({"type":"object","required":["packs"],"properties":{
             "packs":{"type":"array","items":{"type":"string"},
                      "description":"指南包名，如 modelling、loads_constraints、static_analysis、result_reading"}}})JSON")},
        [this](const QJsonObject& parameters) {
            const QStringList known = aiKnownGuidePacks();
            QStringList packs;
            QStringList alreadyLoaded;
            QStringList unknown;
            for (const QJsonValue& value : parameters.value(QStringLiteral("packs")).toArray()) {
                const QString pack = value.toString().trimmed();
                if (pack.isEmpty()) continue;
                if (!known.contains(pack)) {
                    unknown << pack;
                } else if (aiLoadedGuidePacks_.contains(pack)) {
                    alreadyLoaded << pack;
                } else if (!packs.contains(pack)) {
                    packs << pack;
                }
            }
            QJsonObject data{{QStringLiteral("packs"), QJsonArray::fromStringList(packs)},
                             {QStringLiteral("alreadyLoaded"), QJsonArray::fromStringList(alreadyLoaded)},
                             {QStringLiteral("unknown"), QJsonArray::fromStringList(unknown)}};
            if (packs.isEmpty() && alreadyLoaded.isEmpty()) {
                data.insert(QStringLiteral("availablePacks"), QJsonArray::fromStringList(known));
                return gt::ai::toolError(QStringLiteral("没有可加载的指南包：%1 不存在。").arg(unknown.join(QStringLiteral(", "))),
                                         QStringLiteral("unknown_guide_pack"), true, data);
            }
            return gt::ai::ToolResult{true,
                                      packs.isEmpty() ? QStringLiteral("这些指南包已在上下文中。")
                                                      : QStringLiteral("指南包将随下一轮消息加载：%1。").arg(packs.join(QStringLiteral(", "))),
                                      data};
        });
}
