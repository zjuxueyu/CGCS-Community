#include "analysis/FormFindingService.h"
#include "templates/TransmissionTowerTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QTextStream>

#include <algorithm>
#include <cmath>
#include <functional>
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
            const auto key = std::make_tuple(std::llround(p.x() * 1e4), std::llround(p.y() * 1e4), std::llround(p.z() * 1e4));
            require(byCoord.emplace(key, subnode.id).second, label + QStringLiteral(": coincident nodes near subnode %1").arg(subnode.id));
        }
    }

    std::set<std::pair<int, int>> edges;
    std::map<int, std::vector<Vector3>> directions;
    auto addEdge = [&](int a, int b, const QString& what) {
        require(a != b, label + QStringLiteral(": %1 with identical ends").arg(what));
        require(edges.insert(std::minmax(a, b)).second, label + QStringLiteral(": duplicate %1 %2-%3").arg(what).arg(a).arg(b));
        const Vector3 d = coordOf(model, b) - coordOf(model, a);
        require(d.norm() > 1e-4, label + QStringLiteral(": zero-length %1").arg(what));
        directions[a].push_back(d.normalized());
        directions[b].push_back(-d.normalized());
    };
    for (const auto& beam : model.beamElements()) {
        addEdge(beam.startSubnodeId, beam.endSubnodeId, QStringLiteral("beam"));
    }
    for (const auto& element : model.elements()) {
        require(element.subnodeIds.size() == 2, label + QStringLiteral(": line element has two nodes"));
        addEdge(element.subnodeIds[0], element.subnodeIds[1], QStringLiteral("line element"));
    }
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            const auto it = directions.find(subnode.id);
            require(it != directions.end() && !it->second.empty(), label + QStringLiteral(": dangling subnode %1").arg(subnode.id));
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

TransmissionTowerTemplateOptions baseOptions(const QString& type, const QString& bracing, int cableType) {
    TransmissionTowerTemplateOptions options = transmissionTowerTypeDefaults(type);
    options.towerCount = 3;
    options.bracing = bracing;
    options.cableAnalysisType = cableType;
    return options;
}

void checkCounts(const TransmissionTowerTemplateOptions& options, const TransmissionTowerTemplateResult& result,
                 const GuiModel& model, const QString& label) {
    const int phases = options.towerType == QStringLiteral("drum") ? 6 : 3;
    const int spans = options.towerCount - 1;
    require(result.ok, label + QStringLiteral(": ok - ") + result.message);
    require(result.data.value(QStringLiteral("phaseCount")).toInt() == phases, label + QStringLiteral(": phase count"));
    require(result.data.value(QStringLiteral("groundWireCount")).toInt() == 2, label + QStringLiteral(": ground wire count"));
    require(static_cast<int>(result.supportConstraintIds.size()) == 4 * options.towerCount, label + QStringLiteral(": supports"));
    const int minimumPerSpan = static_cast<int>(std::floor((options.spanLength - 20.0) / options.cableSegmentLength));
    require(static_cast<int>(result.conductorElementIds.size()) >= phases * spans * minimumPerSpan,
            label + QStringLiteral(": conductor segments follow target length"));
    require(static_cast<int>(result.groundWireElementIds.size()) >= 2 * spans * minimumPerSpan,
            label + QStringLiteral(": ground wire segments follow target length"));
    for (const std::vector<int>* ids : {&result.conductorElementIds, &result.groundWireElementIds}) {
        for (int id : *ids) {
            const Element* element = model.findElement(id);
            const double length = (coordOf(model, element->subnodeIds.back()) - coordOf(model, element->subnodeIds.front())).norm();
            require(length <= 1.02 * options.cableSegmentLength,
                    label + QStringLiteral(": cable element %1 is %2 m, longer than target").arg(id).arg(length));
        }
    }
    require(static_cast<int>(result.insulatorElementIds.size()) == phases * (2 + 2 * (options.towerCount - 2)),
            label + QStringLiteral(": insulators (V strings + dead-end strings)"));
    require(model.beamElements().size() == result.legBeamElementIds.size() + result.braceBeamElementIds.size(),
            label + QStringLiteral(": beam bookkeeping"));
    for (int id : result.conductorElementIds) {
        const Element* element = model.findElement(id);
        require(element != nullptr && isCableRole(element->role) && element->analysisType == options.cableAnalysisType,
                label + QStringLiteral(": conductor is cable of requested type"));
    }
    for (int id : result.insulatorElementIds) {
        const Element* element = model.findElement(id);
        require(element != nullptr && isStrutRole(element->role) && element->analysisType == 1,
                label + QStringLiteral(": insulator is type1 strut"));
    }
    int towerGroups = 0;
    for (const auto& group : model.elementGroups()) {
        if (group.objectType == QStringLiteral("beam") && group.name.startsWith(QStringLiteral("铁塔"))) {
            ++towerGroups;
        }
    }
    require(towerGroups == options.towerCount, label + QStringLiteral(": one beam group per tower"));
}

// 自重静力：结构须可解（无机构），塔顶位移和导线形状变化都应很小（初始形状已接近自重平衡）。
// 塔（梁）与长档距索刚度相差悬殊：type1 用界面“快速”(damped_newton)/“稳定”(lm_unit_damping)
// 数步收敛；type0 恒力索需用“索膜找形”(lm_membrane)。默认 improved_lm 在此类模型上收敛极慢。
void checkSelfWeightSolve(GuiModel model, const TransmissionTowerTemplateResult& result, const QString& algorithm,
                          const QString& label, QTextStream& out) {
    gt::analysis::FormFindingOptions options;
    options.considerSelfWeight = true;
    options.considerLoads = false;
    options.maxIterations = 200;
    options.solverAlgorithm = algorithm;
    QElapsedTimer timer;
    timer.start();
    const auto solved = gt::analysis::FormFindingService::run(model, options);
    const qint64 elapsedMs = timer.elapsed();
    const double finalResidual = solved.output.history.empty() ? 1e30 : solved.output.history.back().residualNorm;
    require(solved.exitFlag > 0 || finalResidual < 1e-4,
            label + QStringLiteral(": self-weight solve converges with %1 (exitFlag %2, residual %3)")
                        .arg(algorithm).arg(solved.exitFlag).arg(finalResidual));
    double towerMax = 0.0;
    double cableMax = 0.0;
    std::set<int> cableNodes;
    for (const std::vector<int>* ids : {&result.conductorElementIds, &result.groundWireElementIds}) {
        for (int id : *ids) {
            for (int subnodeId : model.findElement(id)->subnodeIds) {
                cableNodes.insert(subnodeId);
            }
        }
    }
    for (const auto& [subnodeId, coord] : solved.solvedSubnodeCoords) {
        const double moved = (coord - coordOf(model, subnodeId)).norm();
        double& slot = cableNodes.count(subnodeId) ? cableMax : towerMax;
        slot = std::max(slot, moved);
    }
    out << label << " " << algorithm << ": " << elapsedMs << " ms, iterations=" << solved.output.iterations
        << " residual=" << finalResidual
        << " towerMaxDisp=" << towerMax << " conductorMaxDisp=" << cableMax << Qt::endl;
    // type0 恒力索沿索方向零刚度，节点可沿索滑移，位移无意义，只检查收敛。
    if (model.findElement(result.conductorElementIds.front())->analysisType == 1) {
        // 首末塔承受全部不平衡线张力而内倾约 0.1 m，长档弧垂对弦长极敏感（Δf ≈ 3L/(16f)·Δ），弧垂随之增大约 1 m。
        require(towerMax < 0.3, label + QStringLiteral(": tower displacement under self weight is small (%1 m)").arg(towerMax));
        require(cableMax < 2.0, label + QStringLiteral(": cable shape close to equilibrium (%1 m)").arg(cableMax));
    }
}

// 初始悬链线：不连梁单元的节点（索内节点、绝缘子串挂点）在初始几何下就应受力平衡——
// 单元内力（type1 按原长、type0 取给定力）+ 模型自动生成的自重荷载，合力≈0。
double checkInitialCableEquilibrium(const GuiModel& model, const QString& label) {
    std::map<int, Vector3> net;
    // Eigen 默认构造不清零，先显式置零。
    auto at = [&net](int subnodeId) -> Vector3& { return net.try_emplace(subnodeId, Vector3::Zero()).first->second; };
    std::set<int> beamNodes;
    for (const auto& beam : model.beamElements()) {
        beamNodes.insert(beam.startSubnodeId);
        beamNodes.insert(beam.endSubnodeId);
    }
    for (const auto& element : model.elements()) {
        const int a = element.subnodeIds.front();
        const int b = element.subnodeIds.back();
        const Vector3 delta = coordOf(model, b) - coordOf(model, a);
        const double length = delta.norm();
        const double force = element.analysisType == 0
                                 ? element.forceValue
                                 : element.stiffness / element.restLength * (length - element.restLength);
        at(a) += force * delta / length;
        at(b) -= force * delta / length;
    }
    for (const auto& load : model.loads()) {
        at(load.targetSubnodeId) += load.preciseForce;
    }
    double worst = 0.0;
    int worstNode = 0;
    for (const auto& [subnodeId, force] : net) {
        if (!beamNodes.count(subnodeId) && force.norm() > worst) {
            worst = force.norm();
            worstNode = subnodeId;
        }
    }
    QString detail;
    if (worst >= 0.05) {
        const auto* owner = model.findGeneralizedNode(model.ownerNodeIdForSubnode(worstNode));
        const Vector3 p = coordOf(model, worstNode);
        const Vector3 f = at(worstNode);
        detail = QStringLiteral(" at %1 (%2,%3,%4) net=(%5,%6,%7);")
                     .arg(owner ? owner->name : QString()).arg(p.x()).arg(p.y()).arg(p.z()).arg(f.x()).arg(f.y()).arg(f.z());
        for (const auto& element : model.elements()) {
            if (element.subnodeIds.front() == worstNode || element.subnodeIds.back() == worstNode) {
                const double length = (coordOf(model, element.subnodeIds.back()) - coordOf(model, element.subnodeIds.front())).norm();
                detail += QStringLiteral(" [%1 type%2 L=%3 L0=%4 F=%5]").arg(element.name).arg(element.analysisType)
                              .arg(length, 0, 'g', 10).arg(element.restLength, 0, 'g', 10).arg(element.forceValue);
            }
        }
    }
    require(worst < 0.05, label + QStringLiteral(": catenary start is in equilibrium (max imbalance %1 N)").arg(worst) + detail);
    return worst;
}

// TT_DUMP_DIR 设定时把杆件端点写成 CSV（kind,x1,y1,z1,x2,y2,z2），供离线绘图检查塔形。
void dumpSegments(const GuiModel& model, const QString& label) {
    const QString dir = qEnvironmentVariable("TT_DUMP_DIR");
    if (dir.isEmpty()) {
        return;
    }
    QFile file(dir + QStringLiteral("/") + QString(label).replace(QLatin1Char('/'), QLatin1Char('_')) + QStringLiteral(".csv"));
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return;
    }
    QTextStream csv(&file);
    auto write = [&](const QString& kind, int a, int b) {
        const Vector3 p = coordOf(model, a);
        const Vector3 q = coordOf(model, b);
        csv << kind << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << '\n';
    };
    for (const auto& beam : model.beamElements()) {
        write(beam.name.contains(QStringLiteral(" Leg ")) ? QStringLiteral("leg") : QStringLiteral("brace"),
              beam.startSubnodeId, beam.endSubnodeId);
    }
    for (const auto& element : model.elements()) {
        write(isStrutRole(element.role) ? QStringLiteral("insulator")
              : element.name.contains(QStringLiteral("Ground")) ? QStringLiteral("ground") : QStringLiteral("conductor"),
              element.subnodeIds.front(), element.subnodeIds.back());
    }
}

void runCase(const QString& type, const QString& bracing, int cableType, const QString& algorithm, QTextStream& out) {
    const QString label = QStringLiteral("%1/%2/type%3").arg(type, bracing).arg(cableType);
    GuiModel model;
    const TransmissionTowerTemplateOptions options = baseOptions(type, bracing, cableType);
    const TransmissionTowerTemplateResult result = createTransmissionLine(model, options);
    dumpSegments(model, label);
    checkCounts(options, result, model, label);
    checkTopology(model, label);
    const double imbalance = checkInitialCableEquilibrium(model, label);
    out << label << ": nodes=" << result.nodeIds.size() << " beams=" << model.beamElements().size()
        << " lines=" << model.elements().size() << " cableImbalance=" << imbalance << "N"
        << " H=" << result.data.value("conductorHorizontalTension").toDouble()
        << " towerHeight=" << result.data.value("towerHeight").toDouble() << Qt::endl;
    if (!algorithm.isEmpty()) {
        checkSelfWeightSolve(model, result, algorithm, label, out);
    }
}

void singleTowerAndJson() {
    GuiModel model;
    TransmissionTowerTemplateOptions options = transmissionTowerTypeDefaults(QStringLiteral("cup"));
    options.towerCount = 1;
    const auto result = createTransmissionLine(model, options);
    require(result.ok && result.conductorElementIds.empty() && result.insulatorElementIds.empty(),
            QStringLiteral("single tower has no cables"));
    checkTopology(model, QStringLiteral("single"));

    QJsonObject json;
    json.insert(QStringLiteral("towerType"), QStringLiteral("双回路鼓型"));
    json.insert(QStringLiteral("towerCount"), 4);
    json.insert(QStringLiteral("spanLength"), 250);
    json.insert(QStringLiteral("elevationStep"), 8.0);
    json.insert(QStringLiteral("cableSegmentLength"), 4.0);
    const auto parsed = transmissionTowerTemplateOptionsFromJson(json);
    require(parsed.towerType == QStringLiteral("drum") && parsed.towerCount == 4 && parsed.spanLength == 250.0
                && parsed.cableSegmentLength == 4.0 && parsed.cableSegments == 0,
            QStringLiteral("json parsing"));

    GuiModel fixedCount;
    TransmissionTowerTemplateOptions forced = transmissionTowerTypeDefaults(QStringLiteral("cup"));
    forced.cableSegments = 10;
    const auto forcedResult = createTransmissionLine(fixedCount, forced);
    require(forcedResult.ok && forcedResult.conductorElementIds.size() == 3u * 2u * 10u
                && forcedResult.groundWireElementIds.size() == 2u * 2u * 10u,
            QStringLiteral("explicit cableSegments overrides target length"));
    GuiModel hilly;
    const auto hillyResult = createTransmissionLine(hilly, parsed);
    require(hillyResult.ok, QStringLiteral("hilly line created"));
    checkTopology(hilly, QStringLiteral("hilly"));

    // 同名重复创建：分组名自动避让，仍然成功。
    const auto again = createTransmissionLine(hilly, parsed);
    require(again.ok, QStringLiteral("second line with same name"));
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    int failures = 0;
    const QString only = qEnvironmentVariable("TT_ONLY");
    auto run = [&](const QString& name, const std::function<void()>& test) {
        if (!only.isEmpty() && !name.contains(only)) {
            return;
        }
        try {
            test();
        } catch (const std::exception& error) {
            ++failures;
            out << "FAIL " << name << ": " << error.what() << Qt::endl;
        }
    };
    for (const QString& type : {QStringLiteral("cup"), QStringLiteral("cat_head"), QStringLiteral("drum")}) {
        for (const QString& bracing : {QStringLiteral("x"), QStringLiteral("single")}) {
            run(type + "/" + bracing, [&] { runCase(type, bracing, 1, QString(), out); });
        }
        run(type + "/newton", [&] { runCase(type, QStringLiteral("x"), 1, QStringLiteral("damped_newton"), out); });
    }
    run(QStringLiteral("cup/unit damping"), [&] { runCase(QStringLiteral("cup"), QStringLiteral("x"), 1, QStringLiteral("lm_unit_damping"), out); });
    run(QStringLiteral("cup/type0 form finding"), [&] { runCase(QStringLiteral("cup"), QStringLiteral("x"), 0, QStringLiteral("lm_membrane"), out); });
    run(QStringLiteral("single tower and json"), singleTowerAndJson);
    out << (failures ? "FAIL " : "PASS ") << checks << " transmission tower checks, " << failures << " failed cases" << Qt::endl;
    return failures ? 1 : 0;
}
