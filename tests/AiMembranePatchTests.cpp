// AI 膜片工具 membrane.create_patches：由边界索围成的闭合框建膜片（与界面「膜片创建」同一逻辑）、
// 角点子节点环、参数错误，以及无膜平衡 → 写入 → 铺膜 → 同伦找形 → 写入 → 默认容差复算。
// 构建运行（offscreen 不弹窗口；在原生窗口下跑时别去关求解监视窗，关掉会被当成停止求解）：
//   QT_QPA_PLATFORM=offscreen python tests/run_solid_modeling_integration_tests.py --source tests/AiMembranePatchTests.cpp
//          --work-dir build/ai-membrane-patch-tests
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QPointer>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(DesignedModel, gt::model::GuiModel MainWindow::*, MainWindow::designedModel_)
ACCESS(DesignState, gt::design::ParameterDesignState MainWindow::*, MainWindow::parameterDesignState_)
ACCESS(Context, QString (MainWindow::*)() const, MainWindow::currentWorkspaceContextText)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const, MainWindow::aiGuidePacksForRequest)
#undef ACCESS

int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

gt::ai::ToolResult tool(MainWindow& window, const QString& name, const QJsonObject& parameters = {}) {
    return (window.*member(Registry{})).execute({name, parameters});
}

std::string text(const gt::ai::ToolResult& result) {
    return (result.message + QStringLiteral(" ")
            + QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

// Creates corner nodes and returns their subnode ids.
std::vector<int> corners(MainWindow& window, const std::vector<std::array<double, 3>>& points) {
    QJsonArray nodes;
    for (const auto& p : points) {
        nodes.push_back(QJsonObject{{QStringLiteral("x"), p[0]}, {QStringLiteral("y"), p[1]}, {QStringLiteral("z"), p[2]}});
    }
    const auto result = tool(window, QStringLiteral("model.create_single_nodes"), {{QStringLiteral("nodes"), nodes}});
    check(result.ok, "corner nodes created: " + text(result));
    std::vector<int> subnodeIds;
    for (const QJsonValue& value : result.data.value(QStringLiteral("created")).toArray()) {
        subnodeIds.push_back(value.toObject().value(QStringLiteral("subnodeId")).toInt());
    }
    return subnodeIds;
}

std::vector<int> cables(MainWindow& window, const std::vector<std::pair<int, int>>& ends) {
    const gt::model::GuiModel& model = window.*member(WindowModel{});
    std::set<int> before;
    for (const auto& element : model.elements()) before.insert(element.id);
    QJsonArray elements;
    for (const auto& [a, b] : ends) {
        elements.push_back(QJsonObject{{QStringLiteral("subnodeIds"), QJsonArray{a, b}},
                                       {QStringLiteral("role"), QStringLiteral("Cable")},
                                       {QStringLiteral("analysisType"), 0},
                                       {QStringLiteral("forceValue"), 20000.0},
                                       {QStringLiteral("E"), 1.6e11},
                                       {QStringLiteral("A"), 3.0e-4}});
    }
    const auto result = tool(window, QStringLiteral("model.create_line_elements"), {{QStringLiteral("elements"), elements}});
    check(result.ok, "boundary cables created: " + text(result));
    std::vector<int> ids;
    for (const auto& element : model.elements()) {
        if (!before.contains(element.id)) ids.push_back(element.id);
    }
    return ids;
}

QJsonArray nested(const QJsonArray& inner) {
    QJsonArray outer;
    outer.push_back(inner);
    return outer;
}

std::vector<const gt::model::Element*> membranes(const gt::model::GuiModel& model) {
    std::vector<const gt::model::Element*> list;
    for (const auto& element : model.elements()) {
        if (gt::model::isMembraneElement(element)) list.push_back(&element);
    }
    return list;
}

void supports(MainWindow& window, const std::vector<int>& subnodeIds) {
    QJsonArray list;
    for (int id : subnodeIds) {
        list.push_back(QJsonObject{{QStringLiteral("targetSubnodeId"), id},
                                   {QStringLiteral("fixX"), true},
                                   {QStringLiteral("fixY"), true},
                                   {QStringLiteral("fixZ"), true}});
    }
    const auto result = tool(window, QStringLiteral("constraint.create_supports"), {{QStringLiteral("supports"), list}});
    check(result.ok, "corner supports created: " + text(result));
}

void testBoundaryCablesAndFormFinding(MainWindow& window) {
    std::cout << "hypar from four boundary cables, then form finding\n";
    const gt::model::GuiModel& model = window.*member(WindowModel{});
    const std::vector<int> c = corners(window, {{0, 0, 0}, {10, 0, 2}, {10, 10, 0}, {0, 10, 2}});
    const std::vector<int> edgeIds = cables(window, {{c[0], c[1]}, {c[1], c[2]}, {c[2], c[3]}, {c[3], c[0]}});
    check(edgeIds.size() == 4, "four boundary cables");
    supports(window, c);

    const QJsonObject workflow{{"workflow", "parameter"}, {"includeStability", false}};
    const auto apply = [&] {
        return tool(window, "design.apply_designed_model", {{"workflow", "parameter"}});
    };
    const auto setSolver = [&](const QString& algorithm, bool automatic) {
        QJsonObject options{{"workflow","parameter"}, {"stepKey","equilibrium"},
                            {"solverAlgorithm",algorithm}, {"autoResidualTolerance",automatic}};
        if (!automatic) options.insert("residualTolerance", 1.0e-3);
        const auto updated = tool(window, "design.update_task_options", options);
        check(updated.ok, "set solver: " + algorithm.toStdString());
    };
    const auto solve = [&] {
        const auto result = tool(window, "design.run_workflow", workflow);
        std::cout << "    " << text(result) << '\n';
        check(result.ok && result.data.value("hasDesignedModel").toBool(), "parameter workflow converged");
        return result.data;
    };
    const auto equilibriumStep = [](const QJsonObject& data) {
        for (const auto& item : data.value("steps").toArray()) {
            const auto step = item.toObject();
            if (step.value("stepKey") == "equilibrium") return step;
        }
        return QJsonObject{};
    };
    const auto equilibrium = [&]() -> const gt::design::ParameterDesignTask& {
        const auto& state = window.*member(DesignState{});
        return state.tasks.at(gt::design::findStepIndex(state, "equilibrium"));
    };

    check(!apply().ok && model.findElement(edgeIds.front())->analysisType == 0,
          "write-back without a converged result is rejected");
    setSolver("lm_membrane", true);
    const auto frame = solve();
    check(frame.value("nextStep").toString().contains("design.apply_designed_model")
          && model.findElement(edgeIds.front())->analysisType == 0, "frame solve alone leaves modelling cables unchanged");
    const auto frameWrite = apply();
    check(frameWrite.ok && frameWrite.data.value("type1CableCount").toInt() == 4
          && frameWrite.data.value("type1MembraneCount").toInt(-1) == 0, "write frame equilibrium before adding membrane");
    check(!apply().ok, "consumed design result cannot be applied twice");
    for (int id : edgeIds) {
        const auto* cable = model.findElement(id);
        check(cable && cable->analysisType == 1 && cable->restLength > 0
              && std::abs(cable->stiffness * (model.sequenceLength(cable->subnodeIds) / cable->restLength - 1) - 20000) < 1e-3,
              "elastic cable retains 20 kN after write-back");
    }

    QJsonArray boundary;
    for (int id : edgeIds) boundary.push_back(id);
    const auto result = tool(window, QStringLiteral("membrane.create_patches"),
                             {{QStringLiteral("boundaryElementIds"), boundary},
                              {QStringLiteral("divisionCount"), 4},
                              {QStringLiteral("density"), 1200.0}});
    std::cout << "    " << text(result) << '\n';
    check(result.ok, "membrane.create_patches succeeds on four boundary cables");
    check(result.data.value(QStringLiteral("patchCount")).toInt() == 1, "one closed loop -> one patch");
    const auto list = membranes(model);
    check(!list.empty() && static_cast<int>(list.size()) == result.data.value(QStringLiteral("membraneCount")).toInt(),
          "membrane count in the result matches the model (" + std::to_string(list.size()) + ")");
    check(list.size() >= 16, "the patch is meshed, not one triangle per corner");
    check(std::all_of(list.begin(), list.end(), [](const auto* m) {
              return m->analysisType == 0 && std::abs(m->forceValue - 2000.0) < 1e-9;
          }),
          "membranes default to type0 with 2000 N/m");
    for (int id : edgeIds) {
        check(model.findElement(id) == nullptr, "original boundary cable #" + std::to_string(id) + " was split");
    }
    int segments = 0;
    for (const auto& element : model.elements()) {
        if (!gt::model::isMembraneElement(element) && element.membraneBoundarySegment) {
            check(element.analysisType == 1 && element.restLength > 0.0
                  && std::abs(element.stiffness * (model.sequenceLength(element.subnodeIds) / element.restLength - 1) - 20000) < 1e-3,
                  "split edge stays elastic and prestressed");
            ++segments;
        }
    }
    check(segments == 16, "each cable split into divisionCount segments (" + std::to_string(segments) + ")");
    check(result.data.value(QStringLiteral("replacedLineElementIds")).toArray().size() == 4, "replaced cable ids reported");
    check(result.data.value(QStringLiteral("nextStep")).toString().contains(QStringLiteral("design.run_workflow")),
          "result tells the AI to form-find next");
    // Interior mesh nodes start on the corner-defined surface, not flat at z=0.
    double maxZ = 0.0;
    for (const auto* m : list) {
        for (int id : m->subnodeIds) {
            if (const auto* s = model.findSubnode(id)) maxZ = std::max(maxZ, static_cast<double>(s->preciseLocalCoord.z()));
        }
    }
    check(maxZ > 1.0, "initial membrane shape follows the raised corners");

    check(result.data.value("type0CableCount").toInt(-1) == 0, "no constant-force cable in membrane solve");
    setSolver("lm_membrane", false);
    const auto membraneRun = solve();
    const auto membraneStep = equilibriumStep(membraneRun);
    check(membraneStep.value("actualAlgorithm") == "lm_membrane"
          && membraneStep.value("autoResidualTolerance") == false
          && membraneStep.value("residualTolerance").toDouble() == 1e-3
          && membraneStep.value("rmsResidual").toDouble(1.0) <= 1e-3,
          "AI receives actual membrane algorithm, manual tolerance and residual");
    const auto& membraneTask = equilibrium();
    const auto& history = membraneTask.formFindingResult.output.history;
    check(!membraneTask.formFindingOptions.autoResidualTolerance
          && membraneTask.formFindingOptions.residualTolerance == 1e-3
          && membraneTask.formFindingResult.output.algorithm == "lm_membrane"
          && std::any_of(history.begin(), history.end(), [](const auto& it) { return it.lmxGradientShift > 0; })
          && history.back().lmxGradientShift == 0.0, "membrane homotopy reaches zero with relaxed tolerance");
    check(membraneRun.value("nextStep").toString().contains("design.apply_designed_model")
          && membranes(model).front()->analysisType == 0, "membranes remain type0 until second write");
    const auto membraneWrite = apply();
    check(membraneWrite.ok && membraneWrite.data.value("type1MembraneCount").toInt() == static_cast<int>(list.size())
          && membraneWrite.data.value("nextStep").toString().contains("improved_lm"), "second write restores elastic membrane");
    check(std::all_of(model.elements().begin(), model.elements().end(), [](const auto& e) {return e.analysisType == 1;}),
          "all modelling elements now type1");

    setSolver("improved_lm", true);
    const auto finalRun = solve();
    const auto finalStep = equilibriumStep(finalRun);
    check(finalStep.value("actualAlgorithm") == "improved_lm"
          && finalStep.value("autoResidualTolerance") == true && !finalStep.contains("residualTolerance")
          && finalStep.value("rmsResidual").isDouble(),
          "AI receives the final residual without the previous manual tolerance");
    const auto& finalTask = equilibrium();
    check(finalTask.formFindingOptions.autoResidualTolerance
          && finalTask.formFindingResult.output.algorithm == "improved_lm"
          && finalTask.formFindingResult.exitFlag > 0 && !finalRun.contains("nextStep"),
          "default solver and automatic tolerance converge without requesting another write");
    const auto found = membranes(window.*member(DesignedModel{}));
    check(!found.empty() && std::all_of(found.begin(), found.end(), [](const auto* e) {return e->analysisType == 1;}),
          "final design retains the elastic membranes");
}

void testFrameGeometryWriteBack(MainWindow& window) {
    check(tool(window, "model.clear_all").ok, "clear before solving a free cable junction");
    const auto& model = window.*member(WindowModel{});
    const auto c = corners(window, {{-5,0,0}, {5,0,0}, {0,-5,0}, {0,5,0}, {0.2,0.3,1}});
    cables(window, {{c[0],c[4]}, {c[1],c[4]}, {c[2],c[4]}, {c[3],c[4]}});
    supports(window, {c[0],c[1],c[2],c[3]});
    const auto settings = tool(window, "design.update_task_options",
        {{"workflow","parameter"}, {"stepKey","equilibrium"}, {"solverAlgorithm","lm_membrane"},
         {"autoResidualTolerance",true}});
    check(settings.ok, "enable homotopy on the unsupported type0 junction");
    const auto run = tool(window, "design.run_workflow", {{"workflow","parameter"}, {"includeStability",false}});
    check(run.ok, "free junction converges: " + text(run));
    const auto solved = (window.*member(DesignedModel{})).findSubnode(c[4])->preciseLocalCoord;
    check(solved.norm() < 1e-6 && model.findSubnode(c[4])->preciseLocalCoord.z() == 1.0,
          "the junction moves to the centre only in the design model");
    const auto write = tool(window, "design.apply_designed_model", {{"workflow","parameter"}});
    check(write.ok && model.findSubnode(c[4])->preciseLocalCoord.isApprox(solved)
          && write.data.value("type1CableCount").toInt() == 4, "write-back transfers solved geometry and elastic cables");
}

void testSubnodeLoop(MainWindow& window) {
    std::cout << "corner-subnode loop reuses cables between neighbouring corners\n";
    check(tool(window, QStringLiteral("model.clear_all")).ok, "model cleared");
    const gt::model::GuiModel& model = window.*member(WindowModel{});
    const std::vector<int> c = corners(window, {{0, 0, 0}, {6, 0, 1}, {6, 6, 0}, {0, 6, 1}});
    const std::vector<int> edgeIds = cables(window, {{c[0], c[1]}, {c[2], c[3]}});
    const auto result = tool(window, QStringLiteral("membrane.create_patches"),
                             {{QStringLiteral("loops"), nested(QJsonArray{c[0], c[1], c[2], c[3]})},
                              {QStringLiteral("divisionCount"), 3}});
    std::cout << "    " << text(result) << '\n';
    check(result.ok, "membrane.create_patches succeeds on a subnode loop");
    std::set<int> replaced;
    for (const QJsonValue& value : result.data.value(QStringLiteral("replacedLineElementIds")).toArray()) {
        replaced.insert(value.toInt());
    }
    check(replaced == std::set<int>(edgeIds.begin(), edgeIds.end()), "both existing cables used as boundary and split");
    check(!membranes(model).empty(), "membranes created");
    check(result.data.value("type0CableCount").toInt() == 6
          && result.data.value("nextStep").toString().contains("无膜")
          && (window.*member(Context{}))().contains("分阶段找形"),
          "mixed type0 cables and membranes produce a staged-workflow warning");

    const auto bad = tool(window, QStringLiteral("membrane.create_patches"),
                          {{QStringLiteral("loops"), nested(QJsonArray{c[0], c[1]})}});
    check(!bad.ok, "a two-point loop is rejected: " + text(bad));

    const std::size_t before = model.elements().size();
    const auto open = tool(window, QStringLiteral("membrane.create_patches"),
                           {{QStringLiteral("boundaryElementIds"), QJsonArray{999991, 999992, 999993}}});
    check(!open.ok && model.elements().size() == before, "non-existent boundary ids fail without changing the model");

    const auto negative = tool(window, QStringLiteral("membrane.create_patches"),
                               {{QStringLiteral("loops"), nested(QJsonArray{c[0], c[1], c[2]})},
                                {QStringLiteral("forceValue"), -5.0}});
    check(!negative.ok && model.elements().size() == before, "negative membrane force rejected");
}

void testMembraneInputs(MainWindow& window) {
    const auto& registry = window.*member(Registry{});
    const auto& model = window.*member(WindowModel{});
    const QString direct = "model.create_membrane_elements";
    const QString patch = "membrane.create_patches";
    for (const auto& name : {direct, patch}) {
        const auto* spec = registry.find(name);
        check(spec && gt::ai::nativeToolDefinitions({*spec}, true).first().toObject().value("strict") == QJsonValue(false),
              "Responses supports optional membrane arguments");
    }
    for (const auto* message : {"索膜找形", "在四条边界索上张膜", "三角膜", "膜屋盖", "给这几个点加膜"}) {
        check((window.*member(Route{}))(QString::fromUtf8(message), {}).contains("membranes"),
              std::string("membrane routing: ") + message);
    }
    const auto packs = (window.*member(Route{}))(QStringLiteral("索膜设计"), {});
    check(packs.contains("membranes") && packs.contains("design_formfinding") && packs.contains("line_elements"),
          "cable-membrane design routes to staged form finding even without a separate solve request");
    check(tool(window, "model.clear_all").ok, "clear before input validation");
    auto c = corners(window, {{0,0,0}, {2,0,0}, {2,2,0}, {0,2,0}});
    QJsonObject base{{"subnodeIds", QJsonArray{c[0], c[1], c[2]}}};
    auto add = [&](const QJsonArray& items) {return tool(window, direct, {{"membranes", items}});};
    check(!add({base}).ok, "reject elastic triangle with no thickness");
    base.insert("thickness", "0.002");
    const auto invalid = [&](const QJsonObject& fields) {
        auto item = base;
        for (auto i = fields.begin(); i != fields.end(); ++i) item.insert(i.key(), i.value());
        return !add({item}).ok && model.elements().empty();
    };
    check(invalid({{"forceValue", -1}}), "negative membrane force");
    check(invalid({{"analysisType",1},{"forceValue",3000}}), "type1 force conflict");
    check(invalid({{"E",0}}) && invalid({{"thickness",-0.1}}) && invalid({{"density",-1}})
          && invalid({{"poissonRatio",0.8}}), "reject invalid isotropic parameters");
    check(invalid({{"materialModel","orthotropic"},{"E1",1e9},{"E2",-1},{"G12",1e8}})
          && invalid({{"materialModel","orthotropic"},{"E1",1e8},{"E2",1e9},{"G12",1e8},{"nu12",0.5}})
          && invalid({{"materialModel","orthotropic"},{"E1",1e9},{"E2",1e9},{"G12",0}}),
          "reject invalid orthotropic parameters");
    check(invalid({{"subnodeIds",QJsonArray{c[0],c[1],c[2],c[0]}}}), "do not deduplicate malformed triangles");
    auto bad = base;
    bad.insert("subnodeIds",QJsonArray{c[0],c[1],999999});
    check(!add({base,bad}).ok && model.elements().empty(), "bad second triangle rolls back first");
    auto reversed = base;
    reversed.insert("subnodeIds", QJsonArray{c[2],c[1],c[0]});
    check(!add({base,reversed}).ok && model.elements().empty(), "reverse winding duplicate in one batch");
    base.insert("forceValue","3000");
    const auto good = add({base});
    const auto props = good.data.value("created").toArray().at(0).toObject();
    check(good.ok && props.value("forceValue").toDouble()==3000 && model.elements().front().analysisType==0
          && props.value("thickness").toDouble()==0.002 && good.data.value("needsFormFinding").toBool(),
          "force infers type0 and numbers as strings work");
    check(!add({reversed}).ok && model.elements().size()==1, "existing triangle duplicate");
    check(tool(window,"model.clear_all").ok, "reset for patch validation");
    c = corners(window, {{0,0,0}, {2,0,0}, {2,2,0}, {0,2,0}});
    const auto ring = QJsonArray{c[0],c[1],c[2],c[3]};
    const auto flipped = QJsonArray{c[0],c[3],c[2],c[1]};
    const auto create = [&](const QJsonArray& rings) {
        return tool(window,patch,{{"loops",rings},{"divisionCount","2"},{"analysisType","1"},{"thickness","0.003"}});
    };
    check(!create({ring,flipped}).ok && model.elements().empty(), "no duplicate loops in batch");
    check(!create({ring,QJsonArray{c[0],c[1],999999}}).ok && model.elements().empty(), "bad loop aborts batch");
    check(!create({QJsonArray{c[0],c[1],c[2],c[1],c[3]}}).ok && model.elements().empty(), "repeated interior corner");
    check(!tool(window,patch,{{"loops",nested(ring)},{"analysisType",1},{"forceValue",2}}).ok, "no ignored patch force");
    const auto first = create(nested(ring));
    const auto material = first.data.value("material").toObject();
    check(first.ok && first.data.value("divisionCount").toInt()==2 && material.value("analysisType").toInt()==1
          && material.value("thickness").toDouble()==0.003 && material.value("forceValue").isNull(),
          "patch returns effective material and type");
    const auto count = model.elements().size();
    check(!create(nested(flipped)).ok && model.elements().size()==count, "existing patch duplicate");

    // A closed contour can also be the rim of a different surface in 3D.
    check(tool(window, "model.clear_all").ok, "reset before capping");
    c = corners(window, {{0,0,0}, {6,0,0}, {3,6,0}, {3,2,4}});
    QJsonArray sides;
    for (int i = 0; i < 3; ++i) {
        sides.append(QJsonObject{{"subnodeIds",QJsonArray{c[i], c[(i+1)%3], c[3]}},
                                 {"thickness",0.002},{"materialModel","orthotropic"},
                                 {"E1",1.5e9},{"E2",8e8},{"G12",2.5e8},{"nu12",0.25},{"materialAngle",0.1}});
    }
    const auto sideResult = add(sides);
    check(sideResult.ok && sideResult.data.value("created").toArray().at(0).toObject().value("E2").toDouble()==8e8,
          "orthotropic side material is reported");
    const auto cap = create(nested(QJsonArray{c[0],c[1],c[2]}));
    check(cap.ok, "a different 3D sheet on the same rim may be capped: "+text(cap));
}

void testBoundaryLoads(MainWindow& window) {
    using namespace gt::model;
    check(tool(window,"model.clear_all").ok, "clear before boundary load test");
    auto& model = window.*member(WindowModel{});
    const auto c = corners(window, {{0,0,0}, {6,0,0}, {6,6,0}, {0,6,0}});
    QJsonObject line{{"subnodeIds",QJsonArray{c[0],c[1]}},{"analysisType",1},{"initialStrain",0.001},
                     {"E",1.6e11},{"A",0.0001}};
    check(tool(window,"model.create_line_elements",{{"elements",QJsonArray{line}}}).ok, "elastic line");
    const int cable = model.elements().front().id;
    const int beam = model.addBeamElement("beam",c[2],c[3],2e11,0.01,1e-5,1e-5,2e-5,7850,0.3);
    const int group = model.addLoadGroup("test-loads",false);
    check(beam>0 && model.addLineLoad("c",LineLoadTargetKind::LineElement,cable,group,QVector3D(0,0,-100))>0
          && model.addLineLoad("b",LineLoadTargetKind::BeamElement,beam,group,QVector3D(0,0,-200))>0,
          "both distributed loads added");
    const int temp = model.addTemperatureLoad("temp",{{TemperatureLoadTargetKind::LineElement,cable},
        {TemperatureLoadTargetKind::BeamElement,beam}},group,20,1.2e-5);
    check(temp>0 && model.temperatureLoads().front().targets.size()==2, "one thermal load targets both");
    auto result=tool(window,"membrane.create_patches",{{"loops",nested(QJsonArray{c[0],c[1],c[2],c[3]})},{"divisionCount",3}});
    check(result.ok, "loaded boundary split: "+text(result));
    std::set<std::pair<bool,int>> loaded, heated;
    std::set<int> ids;
    double beamForce=0, cableForce=0;
    for (const auto& load : model.lineLoads()) {
        const bool isBeam = load.targetKind == LineLoadTargetKind::BeamElement;
        check(load.groupId==group && ids.insert(load.id).second && load.referenceLength>0
              && (isBeam ? model.findBeamElement(load.targetElementId)!=nullptr
                         : model.findElement(load.targetElementId)!=nullptr), "valid segment target, group and unique ID");
        loaded.emplace(isBeam,load.targetElementId);
        (isBeam ? beamForce : cableForce) += load.referenceLength*load.preciseLoad.z();
    }
    check(loaded.size()==6 && std::abs(beamForce+1200)<1e-7 && std::abs(cableForce+600)<1e-7,
          "beam and cable resultants conserved independently");
    const auto* thermal = model.findTemperatureLoad(temp);
    check(thermal && thermal->groupId==group && thermal->deltaTemperature==20
          && thermal->thermalExpansionCoefficient==1.2e-5, "thermal load retained");
    for (const auto& target : thermal->targets)
        heated.emplace(target.kind==TemperatureLoadTargetKind::BeamElement,target.elementId);
    check(heated==loaded && thermal->targets.size()==6, "every segment inherits thermal target once");
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiMembranePatch"));
    QCoreApplication::setApplicationName(QStringLiteral("AiMembranePatch"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();

    QTimer modalCloser;
    QPointer<QWidget> seenBox;
    QObject::connect(&modalCloser, &QTimer::timeout, [&seenBox]() {
        auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (box == nullptr) {
            seenBox.clear();
        } else if (seenBox != box) {
            seenBox = box;
        } else {
            std::cout << "    (closed box: " << box->windowTitle().toStdString() << ")\n";
            seenBox.clear();
            box->done(QMessageBox::Yes);
        }
    });
    modalCloser.start(50);

    // A solver stop request comes from closing the solve monitor; report who closes it.
    struct CloseWatcher : QObject {
        bool eventFilter(QObject* object, QEvent* event) override {
            if (event->type() == QEvent::Close
                && QString::fromLatin1(object->metaObject()->className()).contains(QStringLiteral("SolveMonitor"))) {
                std::cout << "    (close event on " << object->metaObject()->className() << ", spontaneous="
                          << event->spontaneous() << ")\n";
            }
            return false;
        }
    } closeWatcher;
    app.installEventFilter(&closeWatcher);

    int code = 0;
    try {
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        drainEvents(200);
        testBoundaryCablesAndFormFinding(window);
        testFrameGeometryWriteBack(window);
        testSubnodeLoop(window);
        testMembraneInputs(window);
        testBoundaryLoads(window);
        std::cout << "ALL " << checks << " CHECKS PASSED\n";
    } catch (const std::exception& ex) {
        std::cout << "FAILED: " << ex.what() << '\n';
        code = 1;
    }
    std::_Exit(code);
}
