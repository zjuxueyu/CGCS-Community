// ConstructionPlanEditor：AI 用的施工方案编辑（选择器、操作、按施工顺序校验、摘要），
// 以及生成的方案能被 ConstructionSimulationService 直接计算。
// 与 ConstructionSimulationTests 一样链接应用的目标文件构建。
#include "construction/ConstructionPlanEditor.h"
#include "construction/ConstructionSimulationService.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonDocument>

#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::construction;
using gt::math::Vector3;
using gt::model::GuiModel;
int checks = 0;

void check(bool ok, const char* message) {
    ++checks;
    std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl;
    if (!ok) throw std::runtime_error(message);
}

struct Fixture {
    GuiModel model;
    std::vector<int> columns;
    std::vector<int> grid;
    std::vector<int> membranes;
    int topSupport = 0;
    int baseSupport = 0;
};

int subnodeOf(GuiModel& model, const Vector3& point) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("N"), point);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}

// 4 根柱（梁）+ 顶部网架（4 根撑杆 + 2 根交叉索）+ 顶面膜；柱脚固结，一个柱顶临时竖向支座。
Fixture buildFixture() {
    Fixture f;
    const double a = 6.0;
    const double h = 4.0;
    const Vector3 corners[4] = {{0, 0, 0}, {a, 0, 0}, {a, a, 0}, {0, a, 0}};
    int base[4];
    int top[4];
    for (int i = 0; i < 4; ++i) {
        base[i] = subnodeOf(f.model, corners[i]);
        top[i] = subnodeOf(f.model, corners[i] + Vector3(0, 0, h));
    }
    for (int i = 0; i < 4; ++i) {
        f.columns.push_back(f.model.addBeamElement(QStringLiteral("柱"), base[i], top[i], 2.06e11, 4.0e-3, 2.0e-5, 2.0e-5,
                                                   4.0e-5, 0.0, 0.3));
        const int support = f.model.addSupportConstraint(QStringLiteral("柱脚"), base[i], {true, true, true},
                                                         QVector3D(), {true, true, true});
        if (i == 0) f.baseSupport = support;
    }
    for (int i = 0; i < 4; ++i) {
        f.grid.push_back(f.model.addElement(QStringLiteral("撑杆"), top[i], top[(i + 1) % 4], 1, QStringLiteral("Strut"),
                                            2.06e11 * 2.0e-3, a));
    }
    const double diagonal = a * std::sqrt(2.0);
    f.grid.push_back(f.model.addElement(QStringLiteral("交叉索"), top[0], top[2], 1, QStringLiteral("Cable"), 1.6e11 * 5.0e-4, diagonal));
    f.grid.push_back(f.model.addElement(QStringLiteral("交叉索"), top[1], top[3], 1, QStringLiteral("Cable"), 1.6e11 * 5.0e-4, diagonal));
    f.membranes.push_back(f.model.addMembraneElement(QStringLiteral("膜"), {top[0], top[1], top[2]}, 0, 1.0e6, 2000.0));
    f.membranes.push_back(f.model.addMembraneElement(QStringLiteral("膜"), {top[0], top[2], top[3]}, 0, 1.0e6, 2000.0));
    f.topSupport = f.model.addSupportConstraint(QStringLiteral("临时支撑"), top[1], {false, false, true}, QVector3D());
    const int loads = f.model.addLoadGroup(QStringLiteral("施工荷载"));
    for (int i = 0; i < 4; ++i) {
        f.model.addPointLoad(QStringLiteral("P"), top[i], loads, QVector3D(0.0f, 0.0f, -500.0f));
    }
    f.model.setBeamElementGroups({gt::model::ItemGroup{0, QStringLiteral("柱"), QStringLiteral("beam"),
                                                       {f.columns.begin(), f.columns.end()}, {}}});
    f.model.setElementGroups({gt::model::ItemGroup{0, QStringLiteral("网架"), QStringLiteral("element"),
                                                   {f.grid.begin(), f.grid.end()}, {}},
                              gt::model::ItemGroup{0, QStringLiteral("膜"), QStringLiteral("element"),
                                                   {f.membranes.begin(), f.membranes.end()}, {}}});
    return f;
}

QJsonArray ops(const char* json) {
    return QJsonDocument::fromJson(QByteArray(json)).array();
}

QJsonArray stages(const QJsonObject& settings) {
    return settings.value(QStringLiteral("stages")).toArray();
}

int countActivation(const QJsonObject& stage, bool active) {
    int count = 0;
    for (const auto& value : stage.value(QStringLiteral("activation")).toArray()) {
        if (value.toObject().value(QStringLiteral("active")).toBool() == active) ++count;
    }
    return count;
}

void testBuildSequence(const Fixture& f) {
    const QJsonObject empty = ConstructionPlanEditor::defaultSettings(f.model);
    check(empty.value(QStringLiteral("initialInactive")).toArray().size() == 12, "new plan: all 12 members uninstalled");

    auto r = ConstructionPlanEditor::apply(f.model, empty, ops(R"([
        {"op":"add_stage","name":"安装柱","install":{"groups":["柱"]}},
        {"op":"add_stage","name":"安装网架","install":{"groups":["网架"]},"installMode":"stress_free"},
        {"op":"add_stage","name":"张拉交叉索","tension":[{"groups":["网架"],"exclude":{"lineElementIds":[]},"mode":"length_delta","value":-0.01}],"substeps":4},
        {"op":"add_stage","name":"装膜","install":"remaining"}
    ])"));
    check(r.ok, "build sequence by groups / remaining");
    if (!r.ok) std::cerr << r.error.toStdString() << std::endl;
    const QJsonArray s = stages(r.settings);
    check(s.size() == 4, "four stages");
    check(countActivation(s[0].toObject(), true) == 4, "stage 1 installs 4 columns");
    check(countActivation(s[1].toObject(), true) == 6, "stage 2 installs 6 grid members");
    check(s[1].toObject().value(QStringLiteral("activation")).toArray()[0].toObject()
              .value(QStringLiteral("installation")).toString() == QStringLiteral("stress_free"),
          "install mode stress_free");
    check(s[2].toObject().value(QStringLiteral("lineChanges")).toArray().size() == 6, "tension on 6 elastic grid members");
    check(s[2].toObject().value(QStringLiteral("substeps")).toInt() == 4, "substeps stored");
    check(countActivation(s[3].toObject(), true) == 2, "remaining installs the 2 membranes");
    check(r.focusStage == 3, "focus on last added stage");
    check(ConstructionPlanEditor::validate(f.model, r.settings).isEmpty(), "result validates");

    const QJsonObject summary = ConstructionPlanEditor::summarize(f.model, r.settings);
    const QJsonObject stage1 = summary.value(QStringLiteral("stages")).toArray()[0].toObject();
    check(stage1.value(QStringLiteral("install")).toObject().value(QStringLiteral("fullGroups")).toArray()[0]
              .toObject().value(QStringLiteral("name")).toString() == QStringLiteral("柱"),
          "summary names the full group");
    check(summary.value(QStringLiteral("uninstalledAtEnd")).toObject().value(QStringLiteral("count")).toInt() == 0,
          "summary: nothing left uninstalled");
    check(summary.value(QStringLiteral("stages")).toArray()[2].toObject().value(QStringLiteral("tension")).toArray()[0]
              .toObject().value(QStringLiteral("count")).toInt() == 6,
          "summary groups tension by mode/value");

    // 生成的方案能被计算服务直接计算。
    const ConstructionRunResult run = ConstructionSimulationService::run(f.model, r.settings);
    std::cerr << "  service run: success " << run.success << ", frames " << run.frames.size() << ", "
              << run.message.toStdString() << std::endl;
    check(run.success, "service runs the generated plan");
}

void testSkipsAndErrors(const Fixture& f) {
    auto base = ConstructionPlanEditor::apply(f.model, ConstructionPlanEditor::defaultSettings(f.model), ops(R"([
        {"op":"add_stage","name":"安装柱","install":{"groups":["柱"]}},
        {"op":"add_stage","name":"安装网架","install":{"groups":["网架"]}}
    ])"));
    check(base.ok, "base plan");

    auto again = ConstructionPlanEditor::apply(f.model, base.settings,
                                               ops(R"([{"op":"add_stage","name":"再装柱","install":{"groups":["柱"]}}])"));
    check(again.ok && countActivation(stages(again.settings)[2].toObject(), true) == 0, "already installed members skipped");
    check(!again.notes.isEmpty() && again.notes.join(QString()).contains(QStringLiteral("已安装")), "skip reported in notes");

    auto removeMissing = ConstructionPlanEditor::apply(f.model, base.settings,
                                                       ops(R"([{"op":"add_stage","name":"拆膜","remove":{"groups":["膜"]}}])"));
    check(removeMissing.ok && countActivation(stages(removeMissing.settings)[2].toObject(), false) == 0,
          "removing uninstalled members skipped");

    const QString tensionBeamJson =
        QStringLiteral(R"([{"op":"update_stage","stage":2,"tension":[{"beamIds":[%1],"mode":"length_delta","value":-0.01}]}])")
            .arg(f.columns.front());
    auto tensionBeam = ConstructionPlanEditor::apply(f.model, base.settings,
                                                     QJsonDocument::fromJson(tensionBeamJson.toUtf8()).array());
    check(!tensionBeam.ok && tensionBeam.error.contains(QStringLiteral("弹性索杆")), "tension on a beam refused");

    auto tensionEarly = ConstructionPlanEditor::apply(f.model, base.settings, ops(R"([
        {"op":"update_stage","stage":"安装柱","tension":[{"groups":["网架"],"mode":"initial_strain","value":0.001}]}])"));
    check(!tensionEarly.ok && tensionEarly.error.contains(QStringLiteral("未安装")), "tension before installation refused");

    // 先拆后装：移动阶段后顺序不合法，整体不生效。
    auto withRemoval = ConstructionPlanEditor::apply(f.model, base.settings,
                                                     ops(R"([{"op":"add_stage","name":"拆网架","remove":{"groups":["网架"]}}])"));
    check(withRemoval.ok, "remove after install");
    auto badMove = ConstructionPlanEditor::apply(f.model, withRemoval.settings,
                                                 ops(R"([{"op":"move_stage","stage":"拆网架","to":1}])"));
    check(!badMove.ok && badMove.error.contains(QStringLiteral("不能拆除")), "illegal order after move refused");

    auto overlap = ConstructionPlanEditor::apply(f.model, base.settings, ops(R"([
        {"op":"add_stage","name":"矛盾","install":"remaining","remove":{"groups":["柱"]},"installMode":"preserve"},
        {"op":"add_stage","name":"再拆柱","remove":{"groups":["柱"]}}])"));
    check(overlap.ok && countActivation(stages(overlap.settings)[3].toObject(), false) == 0
              && overlap.notes.join(QString()).contains(QStringLiteral("尚未安装")),
          "second removal of already removed members skipped with a note");

    QString topSupportJson = QStringLiteral(R"([{"op":"add_stage","name":"提升","lift":[{"constraintIds":[%1],"dz":0.02}]}])")
                                 .arg(f.topSupport);
    auto lift = ConstructionPlanEditor::apply(f.model, base.settings,
                                              QJsonDocument::fromJson(topSupportJson.toUtf8()).array());
    check(lift.ok && stages(lift.settings)[2].toObject().value(QStringLiteral("supportChanges")).toArray().size() == 1,
          "support lift along a fixed direction");
    QString badLiftJson = QStringLiteral(R"([{"op":"add_stage","name":"提升","lift":[{"constraintIds":[%1],"dx":"0.02"}]}])")
                              .arg(f.topSupport);
    auto badLift = ConstructionPlanEditor::apply(f.model, base.settings,
                                                 QJsonDocument::fromJson(badLiftJson.toUtf8()).array());
    check(!badLift.ok && badLift.error.contains(QStringLiteral("未约束")), "lift along a free direction refused (string number parsed)");

    auto loads = ConstructionPlanEditor::apply(f.model, base.settings, ops(R"([
        {"op":"update_stage","stage":2,"loads":{"groupFactors":[{"group":"施工荷载","factor":0.5}],"considerSelfWeight":true}}])"));
    check(loads.ok, "stage loads by load group name");
    const QJsonObject stageLoads = stages(loads.settings)[1].toObject().value(QStringLiteral("loads")).toObject();
    check(stageLoads.value(QStringLiteral("groupFactors")).toArray()[0].toObject().value(QStringLiteral("factor")).toDouble() == 0.5
              && stageLoads.value(QStringLiteral("considerSelfWeight")).toBool(),
          "stage loads stored normalized");
    auto inherit = ConstructionPlanEditor::apply(f.model, loads.settings,
                                                 ops(R"([{"op":"update_stage","stage":2,"loads":"inherit"}])"));
    check(inherit.ok && !stages(inherit.settings)[1].toObject().contains(QStringLiteral("loads")), "loads inherit removes stage loads");

    auto unknownGroup = ConstructionPlanEditor::apply(f.model, base.settings,
                                                      ops(R"([{"op":"add_stage","install":{"groups":["屋面"]}}])"));
    check(!unknownGroup.ok && unknownGroup.error.contains(QStringLiteral("网架")), "unknown group lists available groups");
    auto unknownField = ConstructionPlanEditor::apply(f.model, base.settings,
                                                      ops(R"([{"op":"add_stage","install":{"group":["柱"]}}])"));
    check(!unknownField.ok && unknownField.error.contains(QStringLiteral("未知字段")), "unknown selector field reported");
    auto unknownOp = ConstructionPlanEditor::apply(f.model, base.settings, ops(R"([{"op":"run"}])"));
    check(!unknownOp.ok && unknownOp.error.contains(QStringLiteral("add_stage")), "unknown op lists available ops");
    auto missingId = ConstructionPlanEditor::apply(f.model, base.settings,
                                                   ops(R"([{"op":"add_stage","install":{"beamIds":[999]}}])"));
    check(!missingId.ok && missingId.error.contains(QStringLiteral("beam:999")), "missing member id reported");

    auto initial = ConstructionPlanEditor::apply(f.model, ConstructionPlanEditor::defaultSettings(f.model), ops(R"([
        {"op":"set_initial","installed":{"groups":["柱"]}},
        {"op":"add_stage","name":"装其余","install":"remaining"}])"));
    check(initial.ok && initial.settings.value(QStringLiteral("initialInactive")).toArray().size() == 8
              && countActivation(stages(initial.settings)[0].toObject(), true) == 8,
          "set_initial installs columns; remaining covers the rest");
    auto clear = ConstructionPlanEditor::apply(f.model, initial.settings,
                                               ops(R"([{"op":"clear_stages"},{"op":"set_name","name":"方案B"}])"));
    check(clear.ok && stages(clear.settings).isEmpty()
              && clear.settings.value(QStringLiteral("name")).toString() == QStringLiteral("方案B"),
          "clear stages and rename");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        const Fixture fixture = buildFixture();
        testBuildSequence(fixture);
        testSkipsAndErrors(fixture);
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << " after " << checks << " checks" << std::endl;
        return 1;
    }
    std::cerr << checks << " checks passed" << std::endl;
    return 0;
}
