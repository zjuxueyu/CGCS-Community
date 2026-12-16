// 张弦桁架模板测试：覆盖倒三角/矩形/正三角截面、单索/双索、单榀/多榀、
// 拓扑体检（无重合点/无重杆/无共线重叠）、type1/type0 索力精度、分组与静力求解收敛。
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/StringTrussTemplateTests.cpp --work-dir <dir>
#include "analysis/FormFindingService.h"
#include "templates/StringTrussTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QTextStream>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace {
using namespace gt::model;
using namespace gt::templates;
using gt::math::Vector3;

int checks = 0;
void require(bool ok, const QString& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message.toStdString());
    }
}

Vector3 coordOf(const GuiModel& model, int subnodeId) {
    const Subnode* subnode = model.findSubnode(subnodeId);
    require(subnode != nullptr, QStringLiteral("subnode %1 exists").arg(subnodeId));
    return subnode->preciseLocalCoord;
}

// 拓扑体检：无重合节点、无重复/零长杆件、每个节点都被引用、同一节点处无共线重叠杆件。
void checkTopology(const GuiModel& model, const QString& label) {
    std::map<std::tuple<long long, long long, long long>, int> byCoord;
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            const Vector3& p = subnode.preciseLocalCoord;
            const auto key = std::make_tuple(std::llround(p.x() * 1e4),
                                             std::llround(p.y() * 1e4),
                                             std::llround(p.z() * 1e4));
            require(byCoord.emplace(key, subnode.id).second,
                    label + QStringLiteral(": coincident nodes near subnode %1").arg(subnode.id));
        }
    }

    std::set<std::pair<int, int>> edges;
    std::map<int, std::vector<Vector3>> directions;
    auto addEdge = [&](int a, int b, const QString& what) {
        require(a != b, label + QStringLiteral(": %1 with identical ends").arg(what));
        require(edges.insert(std::minmax(a, b)).second,
                label + QStringLiteral(": duplicate %1 %2-%3").arg(what).arg(a).arg(b));
        const Vector3 d = coordOf(model, b) - coordOf(model, a);
        require(d.norm() > 1e-4, label + QStringLiteral(": zero-length %1").arg(what));
        directions[a].push_back(d.normalized());
        directions[b].push_back(-d.normalized());
    };
    for (const auto& beam : model.beamElements()) {
        addEdge(beam.startSubnodeId, beam.endSubnodeId, QStringLiteral("beam"));
    }
    for (const auto& element : model.elements()) {
        require(element.subnodeIds.size() >= 2, label + QStringLiteral(": line element has at least two nodes"));
        for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
            addEdge(element.subnodeIds[idx - 1], element.subnodeIds[idx], QStringLiteral("line element"));
        }
    }
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            const auto it = directions.find(subnode.id);
            require(it != directions.end() && !it->second.empty(),
                    label + QStringLiteral(": dangling subnode %1").arg(subnode.id));
            const auto& dirs = it->second;
            for (std::size_t i = 0; i < dirs.size(); ++i) {
                for (std::size_t j = i + 1; j < dirs.size(); ++j) {
                    require(dirs[i].dot(dirs[j]) < 0.99999,
                            label + QStringLiteral(": overlapping collinear members at subnode %1").arg(subnode.id));
                }
            }
        }
    }
}

void checkCableAndStrutProperties(const GuiModel& model,
                                  const StringTrussTemplateOptions& options,
                                  const StringTrussTemplateResult& result,
                                  const QString& label) {
    require(!result.cableElementIds.empty(), label + QStringLiteral(": cables created"));
    require(!result.strutElementIds.empty(), label + QStringLiteral(": struts created"));

    for (int id : result.cableElementIds) {
        const Element* element = model.findElement(id);
        require(element != nullptr && isCableRole(element->role),
                label + QStringLiteral(": element %1 is cable").arg(id));
        require(element->analysisType == options.cableAnalysisType,
                label + QStringLiteral(": cable analysisType matches"));
        if (options.continuousSlidingCable) {
            require(element->subnodeIds.size() >= 3,
                    label + QStringLiteral(": continuous sliding cable %1 has >=3 nodes").arg(id));
            double totalLength = 0.0;
            for (std::size_t idx = 1; idx < element->subnodeIds.size(); ++idx) {
                totalLength += (coordOf(model, element->subnodeIds[idx]) - coordOf(model, element->subnodeIds[idx - 1])).norm();
            }
            const double expectedForce = options.cablePrestress;
            const double actualForce = element->analysisType == 0
                                           ? element->forceValue
                                           : element->stiffness / element->restLength * (totalLength - element->restLength);
            require(std::abs(actualForce - expectedForce) <= 1.0e-3 * std::max(1.0, expectedForce),
                    label + QStringLiteral(": sliding cable %1 initial force %2 vs expected %3")
                                .arg(id).arg(actualForce).arg(expectedForce));
        } else {
            require(element->subnodeIds.size() == 2,
                    label + QStringLiteral(": segmented cable %1 has 2 nodes").arg(id));
            const Vector3 delta = coordOf(model, element->subnodeIds.back()) - coordOf(model, element->subnodeIds.front());
            const double length = delta.norm();
            const double horizontal = std::hypot(delta.x(), delta.y());
            const double expectedForce = options.cablePrestress * length / horizontal;
            const double actualForce = element->analysisType == 0
                                           ? element->forceValue
                                           : element->stiffness / element->restLength * (length - element->restLength);
            require(std::abs(actualForce - expectedForce) <= 1.0e-3 * std::max(1.0, expectedForce),
                    label + QStringLiteral(": cable %1 initial force %2 vs expected %3")
                                .arg(id).arg(actualForce).arg(expectedForce));
        }
    }

    for (int id : result.strutElementIds) {
        const Element* element = model.findElement(id);
        require(element != nullptr && isStrutRole(element->role) && element->analysisType == 1,
                label + QStringLiteral(": strut %1 is type1 strut").arg(id));
        const double length = (coordOf(model, element->subnodeIds.back()) - coordOf(model, element->subnodeIds.front())).norm();
        require(std::abs(element->restLength - length) < 1.0e-6,
                label + QStringLiteral(": strut %1 unstressed restLength matches length").arg(id));
    }
}

void checkStaticSolve(GuiModel model, const QString& label, QTextStream& out, double maxAllowedDisp = 0.25) {
    gt::analysis::FormFindingOptions solveOptions;
    solveOptions.considerSelfWeight = true;
    solveOptions.considerLoads = false;
    solveOptions.maxIterations = 120;
    solveOptions.solverAlgorithm = QStringLiteral("damped_newton");
    QElapsedTimer timer;
    timer.start();
    const auto solved = gt::analysis::FormFindingService::run(model, solveOptions);
    const qint64 elapsedMs = timer.elapsed();
    const double finalResidual = solved.output.history.empty() ? 1e30 : solved.output.history.back().residualNorm;
    require(solved.exitFlag > 0 || finalResidual < 1e-4,
            label + QStringLiteral(": static solve converges (exitFlag=%1, residual=%2)")
                        .arg(solved.exitFlag).arg(finalResidual));

    double maxDisp = 0.0;
    for (const auto& [subnodeId, coord] : solved.solvedSubnodeCoords) {
        maxDisp = std::max(maxDisp, (coord - coordOf(model, subnodeId)).norm());
    }
    out << label << ": " << elapsedMs << " ms, iters=" << solved.output.iterations
        << ", residual=" << finalResidual << ", maxDisp=" << maxDisp << " m" << Qt::endl;
    require(maxDisp < maxAllowedDisp,
            label + QStringLiteral(": displacement under prestress+self-weight is bounded (%1 m < %2 m)")
                        .arg(maxDisp).arg(maxAllowedDisp));
}

void runCase(const QString& sectionShape,
             const QString& cableLayout,
             int trussCount,
             const QString& roofBracingMode,
             int cableAnalysisType,
             bool runSolve,
             QTextStream& out) {
    const QString label = QStringLiteral("%1/%2/T%3/%4/type%5")
                              .arg(sectionShape, cableLayout)
                              .arg(trussCount)
                              .arg(roofBracingMode)
                              .arg(cableAnalysisType);
    StringTrussTemplateOptions options;
    options.sectionShape = sectionShape;
    options.cableLayout = cableLayout;
    options.trussCount = trussCount;
    options.roofBracingMode = roofBracingMode;
    options.cableAnalysisType = cableAnalysisType;

    GuiModel model;
    const StringTrussTemplateResult result = createStringTruss(model, options);
    require(result.ok, label + QStringLiteral(": create ok - ") + result.message);
    checkTopology(model, label);
    checkCableAndStrutProperties(model, options, result, label);

    const std::size_t expectedBeams = result.upperChordBeamElementIds.size()
                                      + result.lowerChordBeamElementIds.size()
                                      + result.frameBeamElementIds.size()
                                      + result.webBeamElementIds.size()
                                      + result.longitudinalTieBeamElementIds.size()
                                      + result.roofBracingBeamElementIds.size();
    require(model.beamElements().size() == expectedBeams, label + QStringLiteral(": beam count bookkeeping"));
    require(model.elements().size() == result.cableElementIds.size() + result.strutElementIds.size(),
            label + QStringLiteral(": line element count bookkeeping"));

    out << label << ": nodes=" << result.nodeIds.size()
        << " beams=" << expectedBeams
        << " cables=" << result.cableElementIds.size()
        << " struts=" << result.strutElementIds.size()
        << " supports=" << result.supportConstraintIds.size() << Qt::endl;

    if (runSolve) {
        checkStaticSolve(model, label, out);
    }
}

void checkVariantsAndJson(QTextStream& out) {
    // 1. 变截面高度 + 平直上弦 + 水平下弦拉索
    {
        StringTrussTemplateOptions variableDepth;
        variableDepth.sectionShape = QStringLiteral("inverted_triangle");
        variableDepth.trussDepth = 3.0;
        variableDepth.endTrussDepth = 1.4;
        variableDepth.archRise = 0.0;
        variableDepth.cableSag = 4.5;
        GuiModel model;
        const auto result = createStringTruss(model, variableDepth);
        require(result.ok, QStringLiteral("flat variable-depth string truss ok"));
        checkTopology(model, QStringLiteral("flat_variable_depth"));
        checkStaticSolve(model, QStringLiteral("flat_variable_depth"), out);
    }
    {
        StringTrussTemplateOptions tiedArch;
        tiedArch.sectionShape = QStringLiteral("rectangle");
        tiedArch.cableLayout = QStringLiteral("double");
        tiedArch.archRise = 4.5;
        tiedArch.cableSag = 0.0;
        GuiModel model;
        const auto result = createStringTruss(model, tiedArch);
        require(result.ok, QStringLiteral("tied-arch horizontal-cable string truss ok"));
        checkTopology(model, QStringLiteral("tied_arch_horizontal_cable"));
        checkStaticSolve(model, QStringLiteral("tied_arch_horizontal_cable"), out);
    }

    // 2. V 字型斜撑 + 滑动连续索组合（含 W 形连续 V、独立 V、单节间 V、双索、多榀）
    auto runVAndSliding = [&](const QString& label,
                              const StringTrussTemplateOptions& opts,
                              bool runSolve,
                              double maxAllowedDisp = 0.25) {
        GuiModel model;
        const auto result = createStringTruss(model, opts);
        require(result.ok, label + QStringLiteral(": ok - ") + result.message);
        checkTopology(model, label);
        checkCableAndStrutProperties(model, opts, result, label);
        const int expectedCableCount = opts.continuousSlidingCable
                                           ? opts.trussCount * ((opts.cableLayout == QStringLiteral("double")
                                                                 && opts.sectionShape != QStringLiteral("inverted_triangle"))
                                                                    ? 2
                                                                    : 1)
                                           : result.data.value(QStringLiteral("cableSegmentCount")).toInt();
        require(static_cast<int>(result.cableElementIds.size()) == expectedCableCount,
                label + QStringLiteral(": expected cable element count %1 vs got %2")
                            .arg(expectedCableCount).arg(result.cableElementIds.size()));
        out << label << ": nodes=" << result.nodeIds.size()
            << " cableElems=" << result.cableElementIds.size()
            << " cableSegs=" << result.data.value(QStringLiteral("cableSegmentCount")).toInt()
            << " struts=" << result.strutElementIds.size() << Qt::endl;
        if (runSolve) {
            checkStaticSolve(model, label, out, maxAllowedDisp);
        }
    };
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("inverted_triangle");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 2;
        o.vStrutSpanPanels = 2; // 连续 W 形 V 撑
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("inv_tri/v_W/sliding/type1"), o, true);

        o.cableAnalysisType = 0;
        runVAndSliding(QStringLiteral("inv_tri/v_W/sliding/type0"), o, false);
    }
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("inverted_triangle");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 3;
        o.vStrutSpanPanels = 2; // 独立 V 撑
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("inv_tri/v_spaced/sliding/type1"), o, true);
    }
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("inverted_triangle");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 2;
        o.vStrutSpanPanels = 1; // 单节间中点下垂 V 撑
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("inv_tri/v_1panel/sliding/type1"), o, true);
    }
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("rectangle");
        o.cableLayout = QStringLiteral("double");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 2;
        o.vStrutSpanPanels = 2;
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("rect/double/v_W/sliding/type1"), o, true);
    }
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("rectangle");
        o.cableLayout = QStringLiteral("single");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 3;
        o.vStrutSpanPanels = 2;
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("rect/single/v_pyramid/sliding/type1"), o, true);
    }
    {
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("upright_triangle");
        o.cableLayout = QStringLiteral("double");
        o.strutStyle = QStringLiteral("v_shape");
        o.strutInterval = 2;
        o.vStrutSpanPanels = 2;
        o.trussCount = 3;
        o.roofBracingMode = QStringLiteral("end_bays");
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("upright/double/v_W/T3/sliding/type1"), o, true);
    }
    {
        // 竖向铰接直撑杆 + 无摩擦滑动连续索：直撑杆会物理摆动至拉索夹角平分线位置，验证其仍稳定收敛。
        StringTrussTemplateOptions o;
        o.sectionShape = QStringLiteral("inverted_triangle");
        o.strutStyle = QStringLiteral("vertical");
        o.continuousSlidingCable = true;
        runVAndSliding(QStringLiteral("inv_tri/vertical/sliding/type1"), o, true, 3.0);
    }

    // 3. JSON 参数解析（含中文别名）
    QJsonObject json;
    json.insert(QStringLiteral("name"), QStringLiteral("体育馆屋盖"));
    json.insert(QStringLiteral("sectionShape"), QStringLiteral("矩形空间桁架"));
    json.insert(QStringLiteral("cableLayout"), QStringLiteral("双索"));
    json.insert(QStringLiteral("strutStyle"), QStringLiteral("V形斜撑"));
    json.insert(QStringLiteral("vStrutSpanPanels"), 2);
    json.insert(QStringLiteral("continuousSlidingCable"), true);
    json.insert(QStringLiteral("span"), 72.0);
    json.insert(QStringLiteral("divisions"), 16);
    json.insert(QStringLiteral("archRise"), 3.6);
    json.insert(QStringLiteral("cableSag"), 4.8);
    json.insert(QStringLiteral("strutInterval"), 2);
    json.insert(QStringLiteral("trussCount"), 4);
    json.insert(QStringLiteral("trussSpacing"), 10.0);
    json.insert(QStringLiteral("roofBracingMode"), QStringLiteral("全开间"));
    json.insert(QStringLiteral("supportMode"), QStringLiteral("两端固定铰"));
    json.insert(QStringLiteral("cablePrestress"), 800000.0);
    const auto parsed = stringTrussTemplateOptionsFromJson(json);
    require(parsed.sectionShape == QStringLiteral("rectangle")
                && parsed.cableLayout == QStringLiteral("double")
                && parsed.strutStyle == QStringLiteral("v_shape")
                && parsed.vStrutSpanPanels == 2
                && parsed.continuousSlidingCable
                && parsed.span == 72.0
                && parsed.divisions == 16
                && parsed.trussCount == 4
                && parsed.roofBracingMode == QStringLiteral("all_bays")
                && parsed.supportMode == QStringLiteral("pinned")
                && parsed.cablePrestress == 800000.0,
            QStringLiteral("JSON option parsing with Chinese aliases"));

    // 3. 异常参数拦截
    {
        StringTrussTemplateOptions badSag;
        badSag.archRise = 0.0;
        badSag.cableSag = 0.0;
        GuiModel model;
        require(!createStringTruss(model, badSag).ok, QStringLiteral("reject zero archRise + cableSag"));
    }
    {
        StringTrussTemplateOptions badSpacing;
        badSpacing.trussCount = 2;
        badSpacing.trussWidth = 3.0;
        badSpacing.trussSpacing = 2.5;
        GuiModel model;
        require(!createStringTruss(model, badSpacing).ok, QStringLiteral("reject trussSpacing <= trussWidth"));
    }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    try {
        // 单榀：全部 3 种截面 + 单/双索 + 静力求解验证
        runCase(QStringLiteral("inverted_triangle"), QStringLiteral("single"), 1, QStringLiteral("none"), 1, true, out);
        runCase(QStringLiteral("rectangle"), QStringLiteral("single"), 1, QStringLiteral("none"), 1, true, out);
        runCase(QStringLiteral("rectangle"), QStringLiteral("double"), 1, QStringLiteral("none"), 1, true, out);
        runCase(QStringLiteral("upright_triangle"), QStringLiteral("single"), 1, QStringLiteral("none"), 1, true, out);
        runCase(QStringLiteral("upright_triangle"), QStringLiteral("double"), 1, QStringLiteral("none"), 1, true, out);

        // type0 初始力索验证
        runCase(QStringLiteral("inverted_triangle"), QStringLiteral("single"), 1, QStringLiteral("none"), 0, false, out);

        // 多榀并列屋盖（含纵向系杆与屋面水平支撑）+ 静力求解验证
        runCase(QStringLiteral("inverted_triangle"), QStringLiteral("single"), 3, QStringLiteral("end_bays"), 1, true, out);
        runCase(QStringLiteral("rectangle"), QStringLiteral("double"), 3, QStringLiteral("all_bays"), 1, true, out);
        runCase(QStringLiteral("upright_triangle"), QStringLiteral("single"), 2, QStringLiteral("end_bays"), 1, true, out);

        // 变体、JSON 解析与错误拦截
        checkVariantsAndJson(out);
    } catch (const std::exception& ex) {
        QTextStream(stderr) << "FAILED: " << ex.what() << Qt::endl;
        return 1;
    }
    out << "string truss template tests passed (" << checks << " checks)" << Qt::endl;
    return 0;
}
