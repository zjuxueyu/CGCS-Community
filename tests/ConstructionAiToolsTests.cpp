// 真实 MainWindow：AI 施工工具（construction.query_plan / update_plan / open）在施工窗口关闭和打开两种
// 状态下读写方案，施工窗口非模态；query.find_items 的方向、分组过滤。
// 与 AiNativeRuntimeTests 一样链接应用的全部目标文件构建（不含 main.cpp）。
#include "MainWindow.h"
#include "construction/ConstructionSimulationStorage.h"
#include "dialogs/AutoGroupDialog.h"
#include "io/ProjectFileService.h"

#include <QApplication>
#include <QDialog>
#include <QInputDialog>
#include <QLineEdit>
#include <QTimer>
#include <QTreeView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QListWidget>
#include <QTemporaryDir>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, aiToolRegistry_)
ACCESS(ConstructionDialog, QPointer<QDialog> MainWindow::*, constructionSimulationDialog_)
ACCESS(ConstructionState, QJsonObject MainWindow::*, constructionSimulationState_)
ACCESS(RefuseSolve, bool (MainWindow::*)(), refuseSolveWhileConstructionRunning)
ACCESS(RenameGroup, void (MainWindow::*)(const ModelTreeModel::ItemRef&), renameModelTreeGroup)
ACCESS(ModelTree, QTreeView* MainWindow::*, modelTree_)
ACCESS(TreeModel, ModelTreeModel* MainWindow::*, modelTreeModel_)
ACCESS(GuideText, QString (MainWindow::*)(const QStringList&, bool, const QStringList&) const, aiGuideTextForPacks)

namespace {
using gt::math::Vector3;
using gt::model::GuiModel;
int checks = 0;

void check(bool ok, const char* message) {
    ++checks;
    std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl;
    if (!ok) throw std::runtime_error(message);
}

int subnodeOf(GuiModel& model, const Vector3& point) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("N"), point);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}

GuiModel buildModel() {
    GuiModel model;
    const double a = 6.0;
    const double h = 4.0;
    const Vector3 corners[4] = {{0, 0, 0}, {a, 0, 0}, {a, a, 0}, {0, a, 0}};
    int base[4];
    int top[4];
    std::vector<int> columns;
    std::vector<int> grid;
    std::vector<int> membranes;
    for (int i = 0; i < 4; ++i) {
        base[i] = subnodeOf(model, corners[i]);
        top[i] = subnodeOf(model, corners[i] + Vector3(0, 0, h));
    }
    for (int i = 0; i < 4; ++i) {
        columns.push_back(model.addBeamElement(QStringLiteral("柱"), base[i], top[i], 2.06e11, 4.0e-3, 2.0e-5, 2.0e-5, 4.0e-5, 0.0, 0.3));
        model.addSupportConstraint(QStringLiteral("柱脚"), base[i], {true, true, true}, QVector3D(), {true, true, true});
    }
    for (int i = 0; i < 4; ++i) {
        grid.push_back(model.addElement(QStringLiteral("撑杆"), top[i], top[(i + 1) % 4], 1, QStringLiteral("Strut"), 2.06e11 * 2.0e-3, a));
    }
    grid.push_back(model.addElement(QStringLiteral("交叉索"), top[0], top[2], 1, QStringLiteral("Cable"), 8.0e7, a * std::sqrt(2.0)));
    grid.push_back(model.addElement(QStringLiteral("交叉索"), top[1], top[3], 1, QStringLiteral("Cable"), 8.0e7, a * std::sqrt(2.0)));
    membranes.push_back(model.addMembraneElement(QStringLiteral("膜"), {top[0], top[1], top[2]}, 0, 1.0e6, 2000.0));
    membranes.push_back(model.addMembraneElement(QStringLiteral("膜"), {top[0], top[2], top[3]}, 0, 1.0e6, 2000.0));
    model.setBeamElementGroups({gt::model::ItemGroup{0, QStringLiteral("柱"), QStringLiteral("beam"), {columns.begin(), columns.end()}, {}}});
    model.setElementGroups({gt::model::ItemGroup{0, QStringLiteral("网架"), QStringLiteral("element"), {grid.begin(), grid.end()}, {}},
                            gt::model::ItemGroup{0, QStringLiteral("膜"), QStringLiteral("element"), {membranes.begin(), membranes.end()}, {}}});
    return model;
}

gt::ai::ToolResult call(MainWindow& window, const char* tool, const char* json = "{}") {
    const QJsonObject parameters = QJsonDocument::fromJson(QByteArray(json)).object();
    const gt::ai::ToolResult result = (window.*member(Registry{})).execute({QString::fromUtf8(tool), parameters});
    if (!result.ok) {
        std::cerr << "  [" << tool << "] " << result.message.toStdString() << std::endl;
    }
    return result;
}

gt::ai::ToolResult callObject(MainWindow& window, const char* tool, const QJsonObject& parameters) {
    const gt::ai::ToolResult result = (window.*member(Registry{})).execute({QString::fromUtf8(tool), parameters});
    if (!result.ok) {
        std::cerr << "  [" << tool << "] " << result.message.toStdString() << std::endl;
    }
    return result;
}

QJsonObject storedStage(MainWindow& window, int index) {
    gt::construction::ConstructionSimulationState state;
    if (!gt::construction::ConstructionSimulationStorage::decode(window.*member(ConstructionState{}), state)) return {};
    return state.settings.value(QStringLiteral("stages")).toArray().at(index).toObject();
}

// 模型树是否有某行文字（逐层展开懒加载的子项）。
bool treeHasText(ModelTreeModel* model, const QString& text, const QModelIndex& parent = {}) {
    for (int row = 0; row < model->rowCount(parent); ++row) {
        const QModelIndex index = model->index(row, 0, parent);
        if (model->data(index, Qt::DisplayRole).toString() == text) return true;
        model->ensureChildrenLoaded(index);
        if (treeHasText(model, text, index)) return true;
    }
    return false;
}

int stageListRows(QDialog* dialog) {
    auto* list = dialog ? dialog->findChild<QListWidget*>(QStringLiteral("constructionStageList")) : nullptr;
    return list ? list->count() : -1;
}

int storedStageCount(MainWindow& window) {
    gt::construction::ConstructionSimulationState state;
    if (!gt::construction::ConstructionSimulationStorage::decode(window.*member(ConstructionState{}), state)) return -1;
    return static_cast<int>(state.settings.value(QStringLiteral("stages")).toArray().size());
}

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    int status = 0;
    try {
        QTemporaryDir dir;
        const QString path = dir.filePath(QStringLiteral("construction_ai.cgcs"));
        gt::io::ProjectWorkspace workspace;
        workspace.modellingModel = buildModel();
        QString error;
        check(gt::io::ProjectFileService::saveProjectWorkspace(path, workspace, &error), "save fixture project");

        MainWindow window;
        window.show();
        check(window.loadProjectFromPath(path, &error), "load fixture project");
        for (int i = 0; i < 10; ++i) app.processEvents();

        // query.find_items：方向、分组。
        auto columns = call(window, "query.find_items", R"({"itemType":"beamElements","direction":[0,0,1]})");
        check(columns.ok && columns.data.value(QStringLiteral("matchedCount")).toInt(columns.data.value(QStringLiteral("count")).toInt()) == 4,
              "find_items: vertical beams = 4 columns");
        auto grid = call(window, "query.find_items", R"({"itemType":"lineElements","groupNames":["网架"]})");
        check(grid.ok && grid.data.value(QStringLiteral("matchedCount")).toInt(grid.data.value(QStringLiteral("count")).toInt()) == 6,
              "find_items: group 网架 = 6 line elements");
        auto xStruts = call(window, "query.find_items", R"({"itemType":"lineElements","direction":[1,0,0],"maxAngleDeg":5})");
        check(xStruts.ok && xStruts.data.value(QStringLiteral("matchedCount")).toInt(xStruts.data.value(QStringLiteral("count")).toInt()) == 2,
              "find_items: struts along x = 2");
        auto badGroup = call(window, "query.find_items", R"({"itemType":"lineElements","groupNames":["屋面"]})");
        check(!badGroup.ok && badGroup.data.value(QStringLiteral("availableGroups")).toArray().size() == 2,
              "find_items: unknown group lists available element groups");

        // 施工窗口关闭：读写工程里的施工状态。
        auto plan = call(window, "construction.query_plan");
        check(plan.ok && !plan.data.value(QStringLiteral("appOpen")).toBool()
                  && plan.data.value(QStringLiteral("stages")).toArray().isEmpty()
                  && plan.data.value(QStringLiteral("members")).toObject().value(QStringLiteral("total")).toInt() == 12
                  && plan.data.value(QStringLiteral("idsMatchModellingModel")).toBool(),
              "query_plan with APP closed: new plan, 12 members, ids match");
        auto first = call(window, "construction.update_plan", R"({"openApp":false,"operations":[
            {"op":"add_stage","name":"安装柱","install":{"groups":["柱"]}},
            {"op":"add_stage","name":"安装网架","install":{"groups":["网架"]},"installMode":"stress_free"}]})");
        check(first.ok && (window.*member(ConstructionDialog{})).isNull() && storedStageCount(window) == 2,
              "update_plan with APP closed writes the project state");
        plan = call(window, "construction.query_plan");
        check(plan.ok && plan.data.value(QStringLiteral("stages")).toArray().size() == 2, "query_plan reads the stored plan");

        // 打开施工窗口：非模态，显示已写入的阶段。
        check(call(window, "construction.open").ok, "construction.open");
        app.processEvents();
        QDialog* dialog = (window.*member(ConstructionDialog{})).data();
        check(dialog != nullptr && dialog->isVisible(), "construction APP is open");
        check(dialog->windowModality() == Qt::NonModal && !dialog->isModal(), "construction APP is non-modal");
        check(stageListRows(dialog) == 3, "APP lists initial state + 2 stages");

        // 施工窗口打开：AI 直接更新窗口；主窗口的其他工具照常可用。
        auto second = call(window, "construction.update_plan", R"({"operations":[
            {"op":"add_stage","name":"张拉交叉索","tension":[{"groups":["网架"],"mode":"length_delta","value":-0.01}]},
            {"op":"add_stage","name":"装膜","install":"remaining"}]})");
        for (int i = 0; i < 5; ++i) app.processEvents();
        check(second.ok && stageListRows(dialog) == 5, "update_plan with APP open refreshes the APP");
        check(storedStageCount(window) == 4, "APP publishes the new plan to the project state");
        auto* list = dialog->findChild<QListWidget*>(QStringLiteral("constructionStageList"));
        check(list && list->currentRow() == 4, "APP focuses the last changed stage");
        check(call(window, "query.model_summary").ok, "other AI tools work while the APP is open");

        auto rejected = call(window, "construction.update_plan", R"({"operations":[{"op":"move_stage","stage":"张拉交叉索","to":1}]})");
        for (int i = 0; i < 5; ++i) app.processEvents();
        check(!rejected.ok && stageListRows(dialog) == 5 && storedStageCount(window) == 4, "invalid edit leaves the plan untouched");
        check(!(window.*member(RefuseSolve{}))(), "main-window solves allowed while the APP is idle");

        // 分组命名：建组、重名拒绝、改名；节点组合并；施工方案按建模模型里的新分组名选构件。
        auto cables = call(window, "query.find_items", R"({"itemType":"lineElements","role":"Cable"})");
        const QJsonArray cableIds = cables.data.value(QStringLiteral("lineElementIds")).toArray();
        check(cables.ok && cableIds.size() == 2, "find the two cables");
        auto created = callObject(window, "group.create",
                                  QJsonObject{{QStringLiteral("targetType"), QStringLiteral("elements")},
                                              {QStringLiteral("ids"), cableIds},
                                              {QStringLiteral("name"), QStringLiteral("环索")}});
        check(created.ok && created.data.value(QStringLiteral("name")).toString() == QStringLiteral("环索"),
              "group.create builds a named group");
        auto duplicate = call(window, "group.create", R"({"targetType":"elements","ids":[1],"name":"环索"})");
        check(!duplicate.ok && duplicate.message.contains(QStringLiteral("已有名为")), "duplicate group name refused");
        auto renamed = call(window, "group.rename", R"({"targetType":"elements","oldName":"环索","name":"交叉索"})");
        check(renamed.ok, "group.rename by old name");
        auto clash = call(window, "group.rename", R"({"targetType":"elements","oldName":"交叉索","name":"网架"})");
        check(!clash.ok && clash.message.contains(QStringLiteral("已有名为")), "rename onto an existing name refused");
        auto byNewName = call(window, "construction.update_plan", R"({"openApp":false,"operations":[
            {"op":"update_stage","stage":"张拉交叉索","tension":[{"groups":["交叉索"],"mode":"length_delta","value":-0.02}]}]})");
        check(byNewName.ok && storedStage(window, 2).value(QStringLiteral("lineChanges")).toArray().size() == 2,
              "construction selects members by a group renamed after the APP opened");
        // 界面：模型树右键/F2 重命名（输入框自动填写），自动分组弹窗带名称。
        check((window.*member(ModelTree{}))->contextMenuPolicy() == Qt::CustomContextMenu, "model tree has a context menu");
        const int cableGroupId = created.data.value(QStringLiteral("groupId")).toInt();
        QTimer driver;
        QObject::connect(&driver, &QTimer::timeout, [&]() {
            for (QWidget* top : QApplication::topLevelWidgets()) {
                if (auto* input = qobject_cast<QInputDialog*>(top); input && input->isVisible()) {
                    input->setTextValue(QStringLiteral("拉索"));
                    input->accept();
                }
            }
        });
        driver.start(20);
        (window.*member(RenameGroup{}))(ModelTreeModel::ItemRef{ModelTreeModel::ItemKind::ElementGroup, cableGroupId});
        driver.stop();
        const QByteArray elementGroupJson =
            QJsonDocument(call(window, "group.query", R"({"targetType":"elements"})").data).toJson();
        check(elementGroupJson.contains("拉索") && !elementGroupJson.contains("交叉索"), "rename dialog renames the group");
        check(treeHasText(window.*member(TreeModel{}), QStringLiteral("拉索 (2)")), "model tree shows the group name");
        {
            AutoGroupDialog autoDialog;
            autoDialog.findChild<QLineEdit*>(QStringLiteral("autoGroupName"))->setText(QStringLiteral("  网架  "));
            check(autoDialog.result().name == QStringLiteral("网架"), "auto-group dialog returns the trimmed group name");
        }
        auto nodeA = call(window, "group.create", R"({"targetType":"nodes","ids":[1,3],"name":"柱脚A"})");
        auto nodeB = call(window, "group.create", R"({"targetType":"nodes","ids":[5],"name":"柱脚B"})");
        auto nodeGroups = call(window, "group.query", R"({"targetType":"nodes"})");
        const QByteArray nodeGroupJson = QJsonDocument(nodeGroups.data).toJson();
        check(nodeA.ok && nodeB.ok && nodeGroupJson.contains("柱脚A") && nodeGroupJson.contains("柱脚B"),
              "node groups merge instead of replacing earlier ones");
        auto autoNamed = call(window, "group.auto_group", R"({"targetType":"beams","ids":[1,2,3,4],"name":"柱"})");
        const QJsonArray autoGroups = autoNamed.data.value(QStringLiteral("groups")).toArray();
        check(autoNamed.ok && !autoGroups.isEmpty()
                  && autoGroups[0].toObject().value(QStringLiteral("name")).toString().startsWith(QStringLiteral("柱")),
              "auto_group applies the requested name");
        check(treeHasText(window.*member(TreeModel{}), QStringLiteral("柱脚A (2)"))
                  && treeHasText(window.*member(TreeModel{}), QStringLiteral("%1 (%2)")
                                                               .arg(autoGroups[0].toObject().value(QStringLiteral("name")).toString())
                                                               .arg(autoGroups[0].toObject().value(QStringLiteral("memberIds")).toArray().size())),
              "model tree shows node and beam group names");
        auto guide = call(window, "guide.load_packs", R"({"packs":["construction_simulation"]})");
        check(guide.ok && guide.data.value(QStringLiteral("packs")).toArray().contains(QStringLiteral("construction_simulation")),
              "construction guide pack is known to guide.load_packs");
        const QString guideText = (window.*member(GuideText{}))({QStringLiteral("construction_simulation")}, false, {});
        check(guideText.contains(QStringLiteral("construction.update_plan")), "construction guide text loads");
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << " after " << checks << " checks" << std::endl;
        status = 1;
    }
    if (status == 0) std::cerr << checks << " checks passed" << std::endl;
    std::cerr.flush();
    std::_Exit(status);
}
