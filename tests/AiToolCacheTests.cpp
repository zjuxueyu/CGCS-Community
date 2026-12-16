// The AI's temporary cache for large tool results, driven through the real
// MainWindow registry: a model change (the AI's own edit included) must not
// make a cached query unreadable, evicted queries are rebuilt from their
// call, and results of model-changing tools are never re-executed. Pages,
// the list and the transcript cut stay within one tool result, a failed
// refresh keeps its entry, and a project switch or selection change re-runs
// cached queries.
//
// python tests/run_solid_modeling_integration_tests.py --source tests/AiToolCacheTests.cpp --work-dir build/ai-tool-cache-tests
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QSettings>
#include <QTemporaryDir>
#include <QThread>

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, aiToolRegistry_)
ACCESS(CacheResult, gt::ai::ToolResult (MainWindow::*)(const QString&, const gt::ai::ToolResult&, const QJsonObject&),
       cacheAiToolResultIfNeeded)
ACCESS(Invalidate, void (MainWindow::*)(const QString&), invalidateAiToolCache)
ACCESS(MarkDirty, void (MainWindow::*)(), markProjectDirty)
ACCESS(Install, bool (MainWindow::*)(gt::io::ProjectWorkspace&, const QString&, QString*), installProjectWorkspace)
#undef ACCESS

namespace {
int checks = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}

int gCount = 100;          // items the probe query returns: "the current model"
bool gFail = false;        // the probe query fails
int gWriteRuns = 0;        // executions of the model-changing probe
int gSelected = 100;       // items in the probe selection

QJsonObject bigData(int count, const QString& tag) {
    QJsonArray items;
    for (int i = 0; i < count; ++i) {
        items.append(QJsonObject{{QStringLiteral("i"), i}, {QStringLiteral("pad"), QString(200, QLatin1Char('x'))}});
    }
    return {{QStringLiteral("tag"), tag}, {QStringLiteral("count"), count}, {QStringLiteral("items"), items}};
}
} // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiToolCacheRegression"));
    QCoreApplication::setApplicationName(QStringLiteral("AiToolCacheTests"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    int exitCode = 0;
    try {
        MainWindow window;
        gt::ai::ToolRegistry& registry = window.*member(Registry());
        registry.registerTool(
            {QStringLiteral("query.cache_probe"), QStringLiteral("test query"),
             gt::ai::toolSchema(R"({"type":"object","properties":{"tag":{"type":"string"}}})")},
            [](const QJsonObject& parameters) {
                if (gFail) return gt::ai::ToolResult{false, QStringLiteral("probe failed"), {}};
                return gt::ai::ToolResult{true, QStringLiteral("probe"),
                                          bigData(gCount, parameters.value(QStringLiteral("tag")).toString())};
            });
        registry.registerTool(
            {QStringLiteral("model.cache_probe_write"), QStringLiteral("test write"),
             gt::ai::toolSchema(R"({"type":"object","properties":{}})")},
            [](const QJsonObject&) {
                ++gWriteRuns;
                return gt::ai::ToolResult{true, QStringLiteral("written"), bigData(100, QStringLiteral("write"))};
            });
        const auto run = [&](const QString& tool, const QJsonObject& parameters) {
            const gt::ai::ToolResult raw = registry.execute({tool, parameters});
            return (window.*member(CacheResult()))(tool, raw, parameters);
        };
        const auto read = [&](const QString& id, const QString& path, int limit = 5, int offset = 0) {
            return registry.execute({QStringLiteral("cache.read"),
                                     {{QStringLiteral("cacheId"), id}, {QStringLiteral("path"), path},
                                      {QStringLiteral("limit"), limit}, {QStringLiteral("offset"), offset}}});
        };
        const auto listedIds = [&]() {
            QStringList ids;
            const auto listed = registry.execute({QStringLiteral("cache.list"), {}});
            for (const QJsonValue& entry : listed.data.value(QStringLiteral("entries")).toArray())
                ids << entry.toObject().value(QStringLiteral("cacheId")).toString();
            return ids;
        };
        const auto pause = []() { QThread::msleep(3); }; // distinct access times for LRU

        // Small results go straight into the context.
        gCount = 1;
        check(!run(QStringLiteral("query.cache_probe"), {}).data.contains(QStringLiteral("cached")), "small result not cached");

        gCount = 100;
        const auto first = run(QStringLiteral("query.cache_probe"), {{QStringLiteral("tag"), QStringLiteral("A")}});
        check(first.data.value(QStringLiteral("cached")).toBool(), "large query result cached");
        const QString queryId = first.data.value(QStringLiteral("cacheId")).toString();
        auto page = read(queryId, QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("total")).toInt() == 100, "cached page readable");
        check(!page.data.contains(QStringLiteral("refreshed")) && !page.data.contains(QStringLiteral("stale")),
              "unchanged model: plain read");

        // A model change (the AI's own edit) used to wipe the cache.
        gCount = 120;
        (window.*member(Invalidate()))(QStringLiteral("test"));
        page = read(queryId, QStringLiteral("items"));
        check(page.ok, "query readable after a model change");
        check(page.data.value(QStringLiteral("refreshed")).toBool(), "stale query re-run");
        check(page.data.value(QStringLiteral("total")).toInt() == 120, "refreshed data is the current model");
        check(page.message.contains(QStringLiteral("重新查询")), "refresh stated in the message");
        page = read(queryId, QStringLiteral("tag"));
        check(page.ok && page.data.value(QStringLiteral("value")).toString() == QStringLiteral("A"),
              "refresh re-ran the original parameters");
        check(!page.data.contains(QStringLiteral("refreshed")), "refresh happens once per change");

        // The real trigger: every modelling mutation marks the project dirty.
        gCount = 130;
        (window.*member(MarkDirty()))();
        page = read(queryId, QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("total")).toInt() == 130, "markProjectDirty keeps the query readable");

        // Results of model-changing tools are records, never re-executed.
        pause();
        const auto written = run(QStringLiteral("model.cache_probe_write"), {});
        check(written.data.value(QStringLiteral("cached")).toBool() && gWriteRuns == 1, "write result cached");
        const QString writeId = written.data.value(QStringLiteral("cacheId")).toString();
        (window.*member(Invalidate()))(QStringLiteral("test"));
        page = read(writeId, QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("stale")).toBool(), "stale write result served and flagged");
        check(page.data.value(QStringLiteral("total")).toInt() == 100 && gWriteRuns == 1, "write tool not re-run");

        // Capacity: least recently read entries are evicted, queries rebuilt.
        std::vector<QString> ids;
        for (int i = 0; i < 40; ++i) {
            pause();
            ids.push_back(run(QStringLiteral("query.cache_probe"), {{QStringLiteral("tag"), QStringLiteral("T%1").arg(i)}})
                              .data.value(QStringLiteral("cacheId")).toString());
        }
        QStringList cached = listedIds();
        check(cached.size() == 32, "entry count bounded");
        check(!cached.contains(queryId) && !cached.contains(writeId) && !cached.contains(ids[0]), "oldest entries evicted");
        page = read(writeId, QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("无法重建")) && gWriteRuns == 1,
              "evicted write result reported, not re-executed");
        pause();
        page = read(ids[0], QStringLiteral("tag"));
        check(page.ok && page.data.value(QStringLiteral("refreshed")).toBool()
                  && page.data.value(QStringLiteral("value")).toString() == QStringLiteral("T0"),
              "evicted query rebuilt from its call");
        check(page.message.contains(QStringLiteral("淘汰")), "rebuild after eviction stated");
        cached = listedIds();
        check(cached.size() == 32 && cached.contains(ids[0]) && !cached.contains(ids[8]), "rebuilt entry back, LRU evicted");

        pause();
        check(read(ids[9], QStringLiteral("tag")).ok, "touch T9");
        pause();
        run(QStringLiteral("query.cache_probe"), {{QStringLiteral("tag"), QStringLiteral("T40")}});
        cached = listedIds();
        check(cached.contains(ids[9]) && !cached.contains(ids[10]), "recently read entry survives eviction");

        // A refresh that fails is reported, not served stale, and the entry
        // stays: reading it again retries instead of reporting an unknown id.
        gFail = true;
        (window.*member(Invalidate()))(QStringLiteral("test"));
        page = read(ids[9], QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("查询失败")), "failed refresh reported");
        page = read(ids[9], QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("查询失败")), "failed refresh keeps the entry");
        check(listedIds().contains(ids[9]), "failed entry still listed");
        page = read(ids[1], QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("查询失败")), "failed rebuild of an evicted query reported");
        page = read(ids[1], QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("查询失败")), "failed rebuild keeps the evicted record");
        gFail = false;
        pause();
        page = read(ids[9], QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("refreshed")).toBool(), "kept entry refreshed once the query works");
        pause();
        page = read(ids[1], QStringLiteral("tag"));
        check(page.ok && page.data.value(QStringLiteral("value")).toString() == QStringLiteral("T1"),
              "kept record rebuilt once the query works");

        // The list fits one tool result (a cut drops the newest ids), most
        // recently used first; evicted records are only sampled.
        const auto listed = registry.execute({QStringLiteral("cache.list"), {}});
        const QJsonArray listedEntries = listed.data.value(QStringLiteral("entries")).toArray();
        check(listedEntries.size() == 32, "list holds every entry");
        check(listedEntries.first().toObject().value(QStringLiteral("cacheId")).toString() == ids[1],
              "most recently used listed first");
        check(gt::ai::toolResultToText(listed).size() < 20000, "cache.list stays compact");
        check(listed.data.value(QStringLiteral("evicted")).toArray().size() <= 20
                  && listed.data.value(QStringLiteral("evictedCount")).toInt() >= 10,
              "evicted records sampled, count reported");

        // Array pages hold whole items within a byte budget and say where to resume.
        gCount = 300;
        const QString wideId = run(QStringLiteral("query.cache_probe"), {{QStringLiteral("tag"), QStringLiteral("W")}})
                                   .data.value(QStringLiteral("cacheId")).toString();
        page = read(wideId, QStringLiteral("items"), 200);
        const int pageItems = static_cast<int>(page.data.value(QStringLiteral("items")).toArray().size());
        check(page.ok && pageItems > 0 && pageItems < 200, "page bounded by size, not only by limit");
        check(page.data.value(QStringLiteral("nextOffset")).toInt() == pageItems, "nextOffset follows the page");
        check(gt::ai::toolResultToText(page).size() < 30000, "page fits one tool result");
        page = read(wideId, QStringLiteral("items"), 200, pageItems);
        check(page.ok && page.data.value(QStringLiteral("items")).toArray().first().toObject()
                                 .value(QStringLiteral("i")).toInt() == pageItems,
              "next page resumes at nextOffset");

        // An item over the budget is pointed at; long text is read in chunks.
        registry.registerTool(
            {QStringLiteral("query.cache_probe_text"), QStringLiteral("test text query"),
             gt::ai::toolSchema(R"({"type":"object","properties":{}})")},
            [](const QJsonObject&) {
                const QJsonArray rows{QJsonObject{{QStringLiteral("blob"), QString(30000, QLatin1Char('z'))}},
                                      QJsonObject{{QStringLiteral("i"), 1}}};
                return gt::ai::ToolResult{true, QStringLiteral("text"),
                                          {{QStringLiteral("text"), QString(30000, QLatin1Char('y'))},
                                           {QStringLiteral("rows"), rows}}};
            });
        const QString textId = run(QStringLiteral("query.cache_probe_text"), {}).data.value(QStringLiteral("cacheId")).toString();
        page = read(textId, QStringLiteral("rows"));
        check(page.ok && page.data.value(QStringLiteral("itemPath")).toString() == QStringLiteral("rows.0")
                  && page.data.value(QStringLiteral("nextOffset")).toInt() == 1
                  && gt::ai::toolResultToText(page).size() < 30000,
              "oversized item pointed at by path");
        page = read(textId, QStringLiteral("text"));
        check(page.ok && page.data.value(QStringLiteral("value")).toString().size() < 30000
                  && page.data.value(QStringLiteral("length")).toInt() == 30000
                  && page.data.value(QStringLiteral("nextOffset")).toInt() > 0,
              "long text read in chunks");
        page = read(textId, QStringLiteral("text"), 5, 25000);
        check(page.ok && page.data.value(QStringLiteral("value")).toString().size() == 5000
                  && !page.data.contains(QStringLiteral("nextOffset")),
              "last text chunk");

        // Opening a project never marks it dirty; cached queries must still re-run.
        gCount = 80;
        const QString openId = run(QStringLiteral("query.cache_probe"), {{QStringLiteral("tag"), QStringLiteral("P")}})
                                   .data.value(QStringLiteral("cacheId")).toString();
        check(!openId.isEmpty(), "probe before opening cached");
        gCount = 90;
        {
            QTemporaryDir projectDirectory;
            gt::io::ProjectWorkspace workspace;
            QString error;
            check((window.*member(Install()))(workspace, projectDirectory.filePath(QStringLiteral("opened.cgcs")), &error),
                  "empty workspace installed");
        }
        page = read(openId, QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("refreshed")).toBool()
                  && page.data.value(QStringLiteral("total")).toInt() == 90,
              "opening a project re-runs cached queries");

        // The selection changes without a model change: re-read on every read.
        registry.registerTool(
            {QStringLiteral("query.selection"), QStringLiteral("test selection"),
             gt::ai::toolSchema(R"({"type":"object","properties":{}})")},
            [](const QJsonObject&) {
                return gt::ai::ToolResult{true, QStringLiteral("selection"), bigData(gSelected, QStringLiteral("sel"))};
            });
        const QString selectionId = run(QStringLiteral("query.selection"), {}).data.value(QStringLiteral("cacheId")).toString();
        page = read(selectionId, QStringLiteral("items"));
        check(page.ok && !page.data.contains(QStringLiteral("refreshed")), "unchanged selection: plain read");
        gSelected = 150;
        page = read(selectionId, QStringLiteral("items"));
        check(page.ok && page.data.value(QStringLiteral("refreshed")).toBool()
                  && page.data.value(QStringLiteral("total")).toInt() == 150
                  && page.message.contains(QStringLiteral("选择集")),
              "changed selection re-read");

        // The transcript cut never sends the AI to a cache that holds nothing.
        gt::ai::NativeTranscript transcript;
        transcript.appendToolResult(QStringLiteral("c1"), QString(40000, QLatin1Char('x')));
        const QString cut = transcript.last()->content;
        check(cut.size() < 30500 && cut.contains(QStringLiteral("截断")) && !cut.contains(QStringLiteral("cache.read")),
              "transcript cut does not point at the cache");

        // Missing ids are told apart: never issued, removed earlier, cleared.
        page = read(QStringLiteral("ai_cache_999999"), QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("没有生成过")), "never-issued id");
        check(registry.execute({QStringLiteral("cache.clear"), {{QStringLiteral("cacheId"), wideId}}}).ok, "clear one entry");
        page = read(wideId, QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("本对话较早")), "removed id of this conversation");

        check(registry.execute({QStringLiteral("cache.clear"), {}}).ok, "cache.clear");
        page = read(ids[0], QStringLiteral("items"));
        check(!page.ok && page.message.contains(QStringLiteral("清空")), "cleared cache: id reported cleared");
        check(listedIds().isEmpty(), "nothing left after clear");

        std::cout << "AiToolCacheTests passed (" << checks << " checks)" << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "AiToolCacheTests failed after " << checks << " checks: " << error.what() << std::endl;
        exitCode = 1;
    }
    std::fflush(stdout);
    std::fflush(stderr);
    std::_Exit(exitCode); // skip MainWindow teardown (unsaved-project prompt)
}
