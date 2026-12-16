#include "MainWindow.h"

#include <QJsonArray>
#include <QJsonObject>

void MainWindow::registerAiCacheTools() {
    aiToolRegistry_.registerTool({
        QStringLiteral("cache.list"),
        QStringLiteral("列出 AI 临时内存缓存中的条目（最近使用的在前）：cacheId、工具、参数和顶层 path。条目的完整摘要用 cache.read 不带 path 读取。缓存只在当前程序内存中存在，不写入工程文件。"),
        QJsonObject{
            {QStringLiteral("type"), QStringLiteral("object")},
            {QStringLiteral("additionalProperties"), false},
            {QStringLiteral("properties"), QJsonObject{}}
        }
    }, [this](const QJsonObject&) -> gt::ai::ToolResult {
        return {true, QStringLiteral("已列出 AI 临时缓存。"), aiToolCacheOverviewJson()};
    });

    aiToolRegistry_.registerTool({
        QStringLiteral("cache.read"),
        QStringLiteral("读取 AI 临时缓存中的一个小片段。用于大模型/结果查询后按 cacheId、path、offset、limit 分批读取，避免把完整数据塞入上下文。"
                       "每页只返回不超过大小上限的整项，未读完时返回 nextOffset。"),
        QJsonObject{
            {QStringLiteral("type"), QStringLiteral("object")},
            {QStringLiteral("additionalProperties"), false},
            {QStringLiteral("required"), QJsonArray{QStringLiteral("cacheId")}},
            {QStringLiteral("properties"), QJsonObject{
                {QStringLiteral("cacheId"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("description"), QStringLiteral("cache.list 或大工具结果摘要返回的缓存 ID。")}
                }},
                {QStringLiteral("path"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("description"), QStringLiteral("可选。用点号访问对象/数组，例如 nodes、elements、items.0。为空时返回摘要。")}
                }},
                {QStringLiteral("offset"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("integer")},
                    {QStringLiteral("description"), QStringLiteral("path 指向数组时为起始下标，指向长文本时为字符起点；默认 0。")}
                }},
                {QStringLiteral("limit"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("integer")},
                    {QStringLiteral("description"), QStringLiteral("当 path 指向数组时读取数量，默认 50，最大 200。")}
                }}
            }}
        }
    }, [this](const QJsonObject& parameters) -> gt::ai::ToolResult {
        return readAiToolCacheForTool(parameters);
    });

    aiToolRegistry_.registerTool({
        QStringLiteral("cache.clear"),
        QStringLiteral("清空 AI 临时内存缓存。不给 cacheId 时清空全部；给 cacheId 时只清空指定条目。"),
        QJsonObject{
            {QStringLiteral("type"), QStringLiteral("object")},
            {QStringLiteral("additionalProperties"), false},
            {QStringLiteral("properties"), QJsonObject{
                {QStringLiteral("cacheId"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("description"), QStringLiteral("可选。指定要清空的缓存 ID。")}
                }}
            }}
        }
    }, [this](const QJsonObject& parameters) -> gt::ai::ToolResult {
        return clearAiToolCacheForTool(parameters);
    });
}
