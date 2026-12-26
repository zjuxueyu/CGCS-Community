#include "MainWindow.h"

#include <QDateTime>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>

#include <algorithm>

namespace {

constexpr qsizetype kCacheThresholdBytes = 12 * 1024;
constexpr qsizetype kMaxSingleCacheBytes = 10 * 1024 * 1024;
constexpr qsizetype kMaxTotalCacheBytes = 32 * 1024 * 1024;
constexpr int kMaxCacheEntries = 32;
// Evicted records carry no data, so many are kept: the AI's tool history
// still names their ids long after the data is gone.
constexpr int kMaxEvictedEntries = 256;
constexpr int kListedEvictedEntries = 20;
// Measured from the last read, so an entry the AI keeps paging stays.
constexpr qint64 kCacheTtlMsecs = 30 * 60 * 1000;
// One cache.read page stays well under the transcript's 30000-char cut
// (UTF-8 bytes never undercount characters): a cut page loses items
// without telling the AI where to resume.
constexpr qsizetype kMaxReadPageBytes = 24 * 1024;
constexpr int kReadStringChars = 8000;

qsizetype jsonByteSize(const QJsonObject& object) {
    return QJsonDocument(object).toJson(QJsonDocument::Compact).size();
}

qsizetype jsonValueByteSize(const QJsonValue& value) {
    if (value.isObject()) return jsonByteSize(value.toObject());
    if (value.isArray()) return QJsonDocument(value.toArray()).toJson(QJsonDocument::Compact).size();
    if (value.isString()) return value.toString().toUtf8().size() + 2;
    return 24;
}

// Pure reads of the current model and results: re-running one with the same
// parameters gives the current data, so a stale or evicted entry is refreshed
// instead of failing. Results of other tools record what that call did.
bool isRefreshableAiQuery(const QString& toolName) {
    if (toolName.startsWith(QStringLiteral("cache."))) {
        return false;
    }
    if (toolName.startsWith(QStringLiteral("query.")) || toolName.startsWith(QStringLiteral("diagnose."))
        || toolName == QStringLiteral("analysis.read_drives") || toolName == QStringLiteral("analysis.get_driven_task")
        || toolName == QStringLiteral("analysis.read_robot_drives")
        || toolName.startsWith(QStringLiteral("post.query")) || toolName.startsWith(QStringLiteral("post.read"))
        || toolName.startsWith(QStringLiteral("post.summarize"))) {
        return true;
    }
    // group.query / load.query_groups / analysis.query_tasks / section.query_* 等
    const int dotIndex = toolName.indexOf(QLatin1Char('.'));
    return dotIndex > 0 && toolName.mid(dotIndex + 1).startsWith(QStringLiteral("query"));
}

// Queries whose answer changes without a model change: re-run on every read
// (the selection follows clicks, which do not mark the project dirty).
bool isVolatileAiQuery(const QString& toolName) {
    return toolName == QStringLiteral("query.selection");
}

QString truncatedString(const QString& text, int maxChars = 160) {
    if (text.size() <= maxChars) {
        return text;
    }
    return text.left(maxChars) + QStringLiteral("...");
}

QString compactParameters(const QJsonObject& parameters, int maxChars = 400) {
    return truncatedString(QString::fromUtf8(QJsonDocument(parameters).toJson(QJsonDocument::Compact)), maxChars);
}

QJsonValue summarizeValue(const QJsonValue& value, int depth = 0) {
    QJsonObject summary;
    if (value.isArray()) {
        const QJsonArray array = value.toArray();
        summary.insert(QStringLiteral("type"), QStringLiteral("array"));
        summary.insert(QStringLiteral("count"), array.size());
        if (depth < 2) {
            QJsonArray samples;
            const int sampleCount = std::min<int>(static_cast<int>(array.size()), 3);
            for (int i = 0; i < sampleCount; ++i) {
                samples.push_back(summarizeValue(array.at(i), depth + 1));
            }
            if (!samples.isEmpty()) {
                summary.insert(QStringLiteral("samples"), samples);
            }
        }
        return summary;
    }
    if (value.isObject()) {
        const QJsonObject object = value.toObject();
        summary.insert(QStringLiteral("type"), QStringLiteral("object"));
        summary.insert(QStringLiteral("keyCount"), object.size());
        QJsonArray keys;
        int keyCounter = 0;
        for (auto it = object.constBegin(); it != object.constEnd() && keyCounter < 24; ++it, ++keyCounter) {
            keys.push_back(it.key());
        }
        summary.insert(QStringLiteral("keys"), keys);
        if (depth < 2) {
            QJsonObject fields;
            int fieldCounter = 0;
            for (auto it = object.constBegin(); it != object.constEnd() && fieldCounter < 12; ++it, ++fieldCounter) {
                fields.insert(it.key(), summarizeValue(it.value(), depth + 1));
            }
            if (!fields.isEmpty()) {
                summary.insert(QStringLiteral("fields"), fields);
            }
        }
        return summary;
    }
    if (value.isString()) {
        summary.insert(QStringLiteral("type"), QStringLiteral("string"));
        summary.insert(QStringLiteral("value"), truncatedString(value.toString()));
        return summary;
    }
    if (value.isDouble()) {
        summary.insert(QStringLiteral("type"), QStringLiteral("number"));
        summary.insert(QStringLiteral("value"), value.toDouble());
        return summary;
    }
    if (value.isBool()) {
        summary.insert(QStringLiteral("type"), QStringLiteral("boolean"));
        summary.insert(QStringLiteral("value"), value.toBool());
        return summary;
    }
    summary.insert(QStringLiteral("type"), value.isNull() ? QStringLiteral("null") : QStringLiteral("undefined"));
    return summary;
}

QJsonObject cacheSummaryForResult(const QString& toolName, const gt::ai::ToolResult& result, qsizetype approxBytes) {
    QJsonObject summary;
    summary.insert(QStringLiteral("tool"), toolName);
    summary.insert(QStringLiteral("message"), result.message);
    summary.insert(QStringLiteral("approxBytes"), static_cast<double>(approxBytes));
    summary.insert(QStringLiteral("data"), summarizeValue(result.data).toObject());
    return summary;
}

QJsonValue valueAtPath(const QJsonObject& root, const QString& path, QString* errorMessage) {
    QJsonValue current(root);
    const QString trimmedPath = path.trimmed();
    if (trimmedPath.isEmpty()) {
        return current;
    }
    const QStringList parts = trimmedPath.split(QLatin1Char('.'), Qt::SkipEmptyParts);
    for (const QString& part : parts) {
        if (current.isObject()) {
            const QJsonObject object = current.toObject();
            if (!object.contains(part)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("缓存路径不存在: %1").arg(part);
                }
                return {};
            }
            current = object.value(part);
            continue;
        }
        if (current.isArray()) {
            bool ok = false;
            const int index = part.toInt(&ok);
            const QJsonArray array = current.toArray();
            if (!ok || index < 0 || index >= array.size()) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("数组路径索引无效: %1").arg(part);
                }
                return {};
            }
            current = array.at(index);
            continue;
        }
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("路径 %1 之前已经不是对象或数组。").arg(part);
        }
        return {};
    }
    return current;
}

int boundedInt(const QJsonObject& parameters, const QString& key, int defaultValue, int minValue, int maxValue) {
    int value = defaultValue;
    const QJsonValue jsonValue = parameters.value(key);
    if (jsonValue.isDouble()) {
        value = jsonValue.toInt(defaultValue);
    } else if (jsonValue.isString()) {
        bool ok = false;
        const int parsed = jsonValue.toString().trimmed().toInt(&ok);
        if (ok) {
            value = parsed;
        }
    }
    return std::clamp(value, minValue, maxValue);
}

} // namespace

gt::ai::ToolResult MainWindow::cacheAiToolResultIfNeeded(const QString& toolName,
                                                         const gt::ai::ToolResult& result,
                                                         const QJsonObject& parameters) {
    if (!result.ok || result.data.isEmpty() || toolName.startsWith(QStringLiteral("cache."))) {
        return result;
    }

    const qsizetype approxBytes = jsonByteSize(result.data);
    if (approxBytes <= kCacheThresholdBytes) {
        return result;
    }

    const QJsonObject summary = cacheSummaryForResult(toolName, result, approxBytes);
    if (approxBytes > kMaxSingleCacheBytes) {
        gt::ai::ToolResult compact = result;
        compact.message = QStringLiteral("工具结果过大，已返回摘要；完整结果超过 AI 临时缓存单条上限，请用更小范围重新查询。");
        compact.data = {
            {QStringLiteral("cached"), false},
            {QStringLiteral("cacheRejectedReason"), QStringLiteral("too_large")},
            {QStringLiteral("approxBytes"), static_cast<double>(approxBytes)},
            {QStringLiteral("summary"), summary}
        };
        return compact;
    }

    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    AiToolCacheEntry entry;
    entry.id = QStringLiteral("ai_cache_%1").arg(++aiToolCacheSequence_);
    entry.toolName = toolName;
    entry.parameters = parameters;
    entry.message = result.message;
    entry.data = result.data;
    entry.summary = summary;
    entry.approxBytes = approxBytes;
    entry.modelRevision = aiToolCacheModelRevision_;
    entry.createdMsecs = now;
    entry.lastAccessMsecs = now;
    aiToolCache_.push_back(entry);
    pruneAiToolCache(now);

    gt::ai::ToolResult compact = result;
    compact.message = QStringLiteral("工具结果较大，完整 data 已保存在 AI 临时内存缓存中；上下文仅返回摘要。");
    compact.data = {
        {QStringLiteral("cached"), true},
        {QStringLiteral("cacheId"), entry.id},
        {QStringLiteral("originalTool"), toolName},
        {QStringLiteral("approxBytes"), static_cast<double>(approxBytes)},
        {QStringLiteral("modelRevision"), aiToolCacheModelRevision_},
        {QStringLiteral("summary"), summary},
        {QStringLiteral("readHint"), isRefreshableAiQuery(toolName)
             ? QStringLiteral("需要完整内容时调用 cache.read，指定 cacheId 和 path/offset/limit 读取小片段；模型修改后读取时程序会按原参数自动重新查询。")
             : QStringLiteral("需要完整内容时调用 cache.read，指定 cacheId 和 path/offset/limit 读取小片段。")}
    };
    return compact;
}

void MainWindow::pruneAiToolCache(qint64 nowMsecs) {
    // The evicted entry keeps its call but not its data.
    const auto evict = [this](int index) {
        AiToolCacheEntry evicted = aiToolCache_.takeAt(index);
        evicted.data = {};
        evicted.summary = {};
        aiToolCacheEvicted_.push_back(std::move(evicted));
    };
    for (int i = aiToolCache_.size() - 1; i >= 0; --i) {
        if (nowMsecs - aiToolCache_[i].lastAccessMsecs > kCacheTtlMsecs) {
            evict(i);
        }
    }
    qsizetype totalBytes = 0;
    for (const AiToolCacheEntry& cacheEntry : aiToolCache_) {
        totalBytes += cacheEntry.approxBytes;
    }
    // Least recently read first: an entry still being paged through stays.
    while (aiToolCache_.size() > 1 && (aiToolCache_.size() > kMaxCacheEntries || totalBytes > kMaxTotalCacheBytes)) {
        int oldest = 0;
        for (int i = 1; i < aiToolCache_.size(); ++i) {
            if (aiToolCache_[i].lastAccessMsecs < aiToolCache_[oldest].lastAccessMsecs) {
                oldest = i;
            }
        }
        totalBytes -= aiToolCache_[oldest].approxBytes;
        evict(oldest);
    }
    while (aiToolCacheEvicted_.size() > kMaxEvictedEntries) {
        aiToolCacheEvicted_.pop_front();
    }
}

void MainWindow::clearAiToolCache() {
    aiToolCache_.clear();
    aiToolCacheEvicted_.clear();
    aiToolCacheClearedThrough_ = aiToolCacheSequence_;
}

// Every model or project change lands here, including the AI's own edits a
// moment after a large query. Entries stay: reading a stale query re-runs it,
// and other results are served as the record of what that call returned.
void MainWindow::invalidateAiToolCache(const QString&) {
    ++aiToolCacheModelRevision_;
}

// Compact and most recently used first: the list has to fit in one tool
// result, and a cut would drop exactly the newest ids the AI is looking for.
// The full summary of an entry is what cache.read returns without a path.
QJsonObject MainWindow::aiToolCacheOverviewJson() const {
    QVector<const AiToolCacheEntry*> recent;
    for (const AiToolCacheEntry& entry : aiToolCache_) {
        recent.push_back(&entry);
    }
    std::stable_sort(recent.begin(), recent.end(), [](const AiToolCacheEntry* a, const AiToolCacheEntry* b) {
        return a->lastAccessMsecs > b->lastAccessMsecs;
    });
    QJsonArray entries;
    for (const AiToolCacheEntry* entry : recent) {
        QJsonObject object;
        object.insert(QStringLiteral("cacheId"), entry->id);
        object.insert(QStringLiteral("tool"), entry->toolName);
        object.insert(QStringLiteral("parameters"), compactParameters(entry->parameters, 120));
        object.insert(QStringLiteral("message"), truncatedString(entry->message, 80));
        object.insert(QStringLiteral("approxBytes"), static_cast<double>(entry->approxBytes));
        object.insert(QStringLiteral("stale"), entry->modelRevision != aiToolCacheModelRevision_);
        object.insert(QStringLiteral("refreshable"), isRefreshableAiQuery(entry->toolName));
        QJsonArray paths;
        for (const QJsonValue& key : entry->summary.value(QStringLiteral("data")).toObject()
                                         .value(QStringLiteral("keys")).toArray()) {
            if (paths.size() >= 12) break;
            paths.push_back(key);
        }
        object.insert(QStringLiteral("paths"), paths);
        entries.push_back(object);
    }
    QJsonArray evicted;
    for (int i = static_cast<int>(aiToolCacheEvicted_.size()) - 1;
         i >= 0 && evicted.size() < kListedEvictedEntries; --i) {
        const AiToolCacheEntry& entry = aiToolCacheEvicted_[i];
        evicted.push_back(QJsonObject{{QStringLiteral("cacheId"), entry.id},
                                      {QStringLiteral("tool"), entry.toolName},
                                      {QStringLiteral("refreshable"), isRefreshableAiQuery(entry.toolName)}});
    }
    return {
        {QStringLiteral("entryCount"), entries.size()},
        {QStringLiteral("currentModelRevision"), aiToolCacheModelRevision_},
        {QStringLiteral("entries"), entries},
        {QStringLiteral("evictedCount"), aiToolCacheEvicted_.size()},
        {QStringLiteral("evicted"), evicted}
    };
}

gt::ai::ToolResult MainWindow::readAiToolCacheForTool(const QJsonObject& parameters) {
    const QString cacheId = parameters.value(QStringLiteral("cacheId")).toString().trimmed();
    if (cacheId.isEmpty()) {
        return {false, QStringLiteral("缺少 cacheId。"), aiToolCacheOverviewJson()};
    }

    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    const auto indexOf = [&cacheId](const QVector<AiToolCacheEntry>& entries) {
        for (int i = 0; i < entries.size(); ++i) {
            if (entries[i].id == cacheId) {
                return i;
            }
        }
        return -1;
    };
    // Ids are numbered in order, so an id without an entry or a record is
    // still told apart: cleared, dropped long ago, or never issued.
    const auto unknownIdMessage = [this, &cacheId]() {
        const QString prefix = QStringLiteral("ai_cache_");
        bool ok = false;
        const int sequence = cacheId.startsWith(prefix) ? cacheId.mid(prefix.size()).toInt(&ok) : 0;
        if (!ok || sequence <= 0 || sequence > aiToolCacheSequence_) {
            return QStringLiteral("找不到指定 cacheId：程序没有生成过这个 ID，请使用工具结果或 cache.list 给出的 cacheId。");
        }
        if (sequence <= aiToolCacheClearedThrough_) {
            return QStringLiteral("该缓存已被清空（cache.clear 或清空对话），数据和记录都已不在；"
                                  "需要其中的信息时请用查询工具读取当前状态。");
        }
        return QStringLiteral("该 cacheId 是本对话较早的结果，已因容量、超时或 cache.clear 被移除，记录也不再保留，"
                              "无法读取或重建；需要其中的信息时请用查询工具读取当前状态。");
    };
    int index = indexOf(aiToolCache_);
    bool wasEvicted = false;
    if (index < 0) {
        const int evictedIndex = indexOf(aiToolCacheEvicted_);
        if (evictedIndex < 0) {
            return {false, unknownIdMessage(), aiToolCacheOverviewJson()};
        }
        const QString evictedTool = aiToolCacheEvicted_[evictedIndex].toolName;
        if (!isRefreshableAiQuery(evictedTool)) {
            return {false,
                    QStringLiteral("该缓存因容量或超时已被淘汰，它记录的是 %1 当时的返回结果，无法重建。"
                                   "如仍需要其中的信息，请用查询工具读取当前状态，不要为此重复执行 %1。")
                        .arg(evictedTool),
                    {{QStringLiteral("cacheId"), cacheId}, {QStringLiteral("tool"), evictedTool},
                     {QStringLiteral("reason"), QStringLiteral("evicted")}}};
        }
        aiToolCache_.push_back(aiToolCacheEvicted_.takeAt(evictedIndex)); // no data: refreshed below
        index = aiToolCache_.size() - 1;
        wasEvicted = true;
    }

    bool refreshed = false;
    bool stale = false;
    bool modelChanged = false;
    {
        AiToolCacheEntry& entry = aiToolCache_[index];
        modelChanged = entry.modelRevision != aiToolCacheModelRevision_;
        if (modelChanged || entry.data.isEmpty() || isVolatileAiQuery(entry.toolName)) {
            if (isRefreshableAiQuery(entry.toolName)) {
                const gt::ai::ToolResult fresh = aiToolRegistry_.execute({entry.toolName, entry.parameters});
                const qsizetype freshBytes = fresh.ok ? jsonByteSize(fresh.data) : 0;
                if (!fresh.ok || freshBytes > kMaxSingleCacheBytes) {
                    const QJsonObject failure{{QStringLiteral("cacheId"), cacheId},
                                              {QStringLiteral("tool"), entry.toolName},
                                              {QStringLiteral("parameters"), compactParameters(entry.parameters)}};
                    const QString message = (fresh.ok
                        ? QStringLiteral("按原参数重新查询的结果超过 AI 临时缓存单条上限，请用更小范围重新查询。")
                        : QStringLiteral("缓存需要按原参数重新查询，但查询失败：%1").arg(fresh.message))
                        + QStringLiteral("（该缓存条目仍保留，条件满足后可再次读取。）");
                    // The entry stays, so reading it again retries the query
                    // instead of reporting an unknown id.
                    if (wasEvicted) {
                        aiToolCacheEvicted_.push_back(aiToolCache_.takeAt(index));
                    } else {
                        entry.lastAccessMsecs = now;
                    }
                    return {false, message, failure};
                }
                if (modelChanged || entry.data.isEmpty() || fresh.data != entry.data) {
                    entry.message = fresh.message;
                    entry.data = fresh.data;
                    entry.approxBytes = freshBytes;
                    entry.summary = cacheSummaryForResult(entry.toolName, fresh, freshBytes);
                    refreshed = true;
                }
                entry.modelRevision = aiToolCacheModelRevision_;
            } else {
                stale = true;
            }
        }
        entry.lastAccessMsecs = now;
    }
    // A copy: pruning may move or evict entries (the data is shared, not copied).
    const AiToolCacheEntry entry = aiToolCache_[index];
    if (refreshed) {
        pruneAiToolCache(now);
    }

    QString note;
    if (refreshed) {
        note = wasEvicted
            ? QStringLiteral("该缓存曾因容量或超时被淘汰，已按原参数重新查询，数据为当前模型状态。")
            : modelChanged
            ? QStringLiteral("模型在缓存后已修改（或打开了其他工程），已按原参数重新查询，数据为当前模型状态（条目数量和顺序可能与之前的摘要不同）。")
            : QStringLiteral("选择集在缓存后已变化，已重新读取，数据为当前选择集。");
    } else if (stale) {
        note = QStringLiteral("注意：这是 %1 调用当时的返回结果，之后模型已修改（或打开了其他工程），其中的 id 和数值可能已过时；"
                              "需要当前状态时请用查询工具重新读取。")
                   .arg(entry.toolName);
    }

    const QString path = parameters.value(QStringLiteral("path")).toString().trimmed();
    QString pathError;
    const QJsonValue selected = valueAtPath(entry.data, path, &pathError);
    if (!pathError.isEmpty()) {
        return {false, note + pathError, { {QStringLiteral("cacheId"), cacheId}, {QStringLiteral("summary"), entry.summary} }};
    }

    QJsonObject data;
    data.insert(QStringLiteral("cacheId"), cacheId);
    data.insert(QStringLiteral("path"), path);
    data.insert(QStringLiteral("tool"), entry.toolName);
    if (refreshed) {
        data.insert(QStringLiteral("refreshed"), true);
    }
    if (stale) {
        data.insert(QStringLiteral("stale"), true);
    }
    if (entry.toolName == QStringLiteral("project.import_workflow"))
        data.insert(QStringLiteral("importRevision"), entry.data.value(QStringLiteral("revision")));
    if (selected.isArray()) {
        const QJsonArray array = selected.toArray();
        const int arraySize = static_cast<int>(array.size());
        const int offset = boundedInt(parameters, QStringLiteral("offset"), 0, 0, std::max<int>(0, arraySize));
        const int limit = boundedInt(parameters, QStringLiteral("limit"), 50, 1, 200);
        const int end = std::min<int>(arraySize, offset + limit);
        // Whole items up to the page budget; the AI resumes at nextOffset.
        QJsonArray items;
        qsizetype pageBytes = 0;
        int next = offset;
        for (; next < end; ++next) {
            const qsizetype itemBytes = jsonValueByteSize(array.at(next)) + 1;
            if (pageBytes + itemBytes > kMaxReadPageBytes) {
                break;
            }
            items.push_back(array.at(next));
            pageBytes += itemBytes;
        }
        data.insert(QStringLiteral("total"), arraySize);
        data.insert(QStringLiteral("offset"), offset);
        data.insert(QStringLiteral("limit"), limit);
        data.insert(QStringLiteral("items"), items);
        if (items.isEmpty() && offset < end) {
            // One item over the page budget: point at it instead of an empty page.
            const QString itemPath = path.isEmpty() ? QString::number(offset)
                                                    : QStringLiteral("%1.%2").arg(path).arg(offset);
            data.insert(QStringLiteral("itemPath"), itemPath);
            data.insert(QStringLiteral("itemSummary"), summarizeValue(array.at(offset)));
            next = offset + 1;
            data.insert(QStringLiteral("truncated"), next < arraySize);
            if (next < arraySize) data.insert(QStringLiteral("nextOffset"), next);
            return {true, note + QStringLiteral("第 %1 项本身较大，未整项返回；请用 path=%2 细读该项。").arg(offset).arg(itemPath),
                    data};
        }
        data.insert(QStringLiteral("truncated"), next < arraySize);
        if (next < arraySize) data.insert(QStringLiteral("nextOffset"), next);
        return {true,
                note + (next < end ? QStringLiteral("已读取缓存数组片段；本页已到大小上限，请从 nextOffset 继续读取。")
                                   : QStringLiteral("已读取缓存数组片段。")),
                data};
    }

    if (selected.isString() && selected.toString().size() > kReadStringChars) {
        const QString text = selected.toString();
        const int length = static_cast<int>(text.size());
        const int offset = boundedInt(parameters, QStringLiteral("offset"), 0, 0, length);
        int chunkEnd = std::min(length, offset + kReadStringChars);
        if (chunkEnd < length && chunkEnd > offset && text.at(chunkEnd - 1).isHighSurrogate()) {
            --chunkEnd;
        }
        data.insert(QStringLiteral("value"), text.mid(offset, chunkEnd - offset));
        data.insert(QStringLiteral("length"), length);
        data.insert(QStringLiteral("offset"), offset);
        data.insert(QStringLiteral("truncated"), chunkEnd < length);
        if (chunkEnd < length) data.insert(QStringLiteral("nextOffset"), chunkEnd);
        return {true, note + QStringLiteral("已读取缓存长文本片段（offset 为字符起点）。"), data};
    }

    if (selected.isObject()) {
        const QJsonObject object = selected.toObject();
        const qsizetype selectedBytes = jsonByteSize(object);
        if (selectedBytes <= kCacheThresholdBytes) {
            data.insert(QStringLiteral("value"), object);
            return {true, note + QStringLiteral("已读取缓存对象。"), data};
        }
        data.insert(QStringLiteral("truncated"), true);
        data.insert(QStringLiteral("summary"), summarizeValue(object));
        return {true, note + QStringLiteral("缓存对象仍然较大，已返回摘要；请继续指定更细的 path。"), data};
    }

    data.insert(QStringLiteral("value"), selected);
    return {true, note + QStringLiteral("已读取缓存值。"), data};
}

gt::ai::ToolResult MainWindow::clearAiToolCacheForTool(const QJsonObject& parameters) {
    const QString cacheId = parameters.value(QStringLiteral("cacheId")).toString().trimmed();
    if (cacheId.isEmpty()) {
        clearAiToolCache();
        return {true, QStringLiteral("AI 临时缓存已全部清空。"), aiToolCacheOverviewJson()};
    }
    for (int i = 0; i < aiToolCache_.size(); ++i) {
        if (aiToolCache_[i].id == cacheId) {
            aiToolCache_.removeAt(i);
            return {true, QStringLiteral("指定 AI 临时缓存已清空。"), aiToolCacheOverviewJson()};
        }
    }
    for (int i = 0; i < aiToolCacheEvicted_.size(); ++i) {
        if (aiToolCacheEvicted_[i].id == cacheId) {
            aiToolCacheEvicted_.removeAt(i);
            return {true, QStringLiteral("指定 AI 临时缓存已清空。"), aiToolCacheOverviewJson()};
        }
    }
    return {false, QStringLiteral("找不到指定 cacheId。"), aiToolCacheOverviewJson()};
}
