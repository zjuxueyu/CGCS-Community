#include <QCoreApplication>
#include "construction/ConstructionSimulationService.h"
#include "construction/ConstructionStageLoads.h"
#include "model/LineElementLength.h"

#include <QJsonArray>
#include <QSet>
#include <QStringList>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <unordered_set>

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingService.h"

namespace gt::construction {
namespace {
using namespace gt::analysis;
using namespace gt::model;
using gt::math::Vector;
using gt::math::Vector3;
using gt::math::Matrix3;

[[noreturn]] void fail(const QString& message) {
    throw std::runtime_error(message.toUtf8().constData());
}

struct MemberKey {
    bool beam = false;
    int id = 0;
};

MemberKey memberKey(const QString& text, const GuiModel& model) {
    const QStringList parts = text.split(QLatin1Char(':'));
    bool ok = false;
    const int id = parts.size() == 2 ? parts[1].toInt(&ok) : 0;
    if (!ok || id <= 0 || (parts[0] != QStringLiteral("element") && parts[0] != QStringLiteral("beam"))) {
        fail(QCoreApplication::translate("CGCS", "施工构件标识无效：%1").arg(text));
    }
    const bool beam = parts[0] == QStringLiteral("beam");
    if ((beam && !model.findBeamElement(id)) || (!beam && !model.findElement(id))) {
        fail(QCoreApplication::translate("CGCS", "施工构件不存在：%1").arg(text));
    }
    return {beam, id};
}

double finiteValue(const QJsonObject& value, const QString& key, double fallback = 0.0) {
    if (!value.contains(key)) return fallback;
    if (!value.value(key).isDouble() || !std::isfinite(value.value(key).toDouble())) {
        fail(QCoreApplication::translate("CGCS", "施工参数 %1 必须为有限数值。").arg(key));
    }
    return value.value(key).toDouble();
}

QJsonArray arrayValue(const QJsonObject& value, const QString& key) {
    if (!value.contains(key)) return {};
    if (!value.value(key).isArray()) fail(QCoreApplication::translate("CGCS", "施工参数 %1 必须为列表。").arg(key));
    return value.value(key).toArray();
}

struct BodyState {
    Matrix3 rotation = Matrix3::Identity();
    Vector3 translation = Vector3::Zero();
    // Retain the angle branch because beam energy uses these actual DOFs.
    Vector3 angles = Vector3::Zero();
};

Vector3 mean(const std::vector<Vector3>& points) {
    Vector3 answer = Vector3::Zero();
    for (const auto& point : points) answer += point;
    if (!points.empty()) answer /= static_cast<double>(points.size());
    return answer;
}

Vector3 axis(const std::vector<Vector3>& points) {
    if (points.size() > 1) {
        const Vector3 delta = points.back() - points.front();
        if (delta.squaredNorm() > 1.0e-12) return delta.normalized();
    }
    return Vector3(1.0, 0.0, 0.0);
}

Matrix3 rotationFromQ(const Vector& q, int base) {
    return (Eigen::AngleAxisd(q(base + 3), Eigen::Vector3d::UnitX())
            * Eigen::AngleAxisd(q(base + 4), Eigen::Vector3d::UnitY())
            * Eigen::AngleAxisd(q(base + 5), Eigen::Vector3d::UnitZ())).toRotationMatrix();
}

Vector3 nearestAngles(const Matrix3& rotation, const Vector3& reference) {
    constexpr double pi = 3.14159265358979323846;
    Vector3 first = rotation.eulerAngles(0, 1, 2);
    Vector3 second(first.x() + pi, pi - first.y(), first.z() + pi);
    for (int dof = 0; dof < 3; ++dof) {
        first(dof) += 2.0 * pi * std::round((reference(dof) - first(dof)) / (2.0 * pi));
        second(dof) += 2.0 * pi * std::round((reference(dof) - second(dof)) / (2.0 * pi));
    }
    return (first - reference).squaredNorm() <= (second - reference).squaredNorm() ? first : second;
}

void rememberBodies(const FormFindingResult& result, std::unordered_map<int, BodyState>& states) {
    for (const auto& body : result.tables.bodyRecords) {
        const int count = body.solverType == 2 ? 5 : (body.solverType == 3 || body.solverType == 6 ? 6 : 3);
        if (body.baseIndex < 0 || body.solverType == 0 || body.solverNodeIds.empty()
            || body.baseIndex + count > result.dofNumber) continue;
        auto& state = states[body.nodeId];
        const Vector3 center = body.solverType == 4 || body.solverType == 6
                                   ? body.initialActiveCoords.front() : mean(body.initialActiveCoords);
        if (body.solverType == 3 || body.solverType == 6) {
            state.rotation = rotationFromQ(result.solution, body.baseIndex);
            state.angles = result.solution.segment<3>(body.baseIndex + 3);
        } else if (body.solverType == 2) {
            const double theta = result.solution(body.baseIndex + 3);
            const double phi = result.solution(body.baseIndex + 4);
            const Vector3 direction(std::sin(phi), -std::cos(phi) * std::sin(theta), std::cos(phi) * std::cos(theta));
            // Retain the previous twist when a body temporarily has only its
            // collinear (five DOF) representation.
            const Vector3 previousDirection = state.rotation * axis(body.initialActiveCoords);
            state.rotation = Eigen::Quaterniond::FromTwoVectors(previousDirection, direction).toRotationMatrix() * state.rotation;
            state.angles = nearestAngles(state.rotation, state.angles);
        }
        state.translation = result.solution.segment<3>(body.baseIndex) - state.rotation * center;
    }
}

int multiplierCount(int type) {
    switch (type) {
    case 1: case 6: case 7: return 1;
    case 2: return 6;
    case 3: return 3;
    case 4: return 5;
    case 5: return 7;
    default: return 0;
    }
}

QString constraintKey(const SolverTables& tables, int row) {
    const auto& matrix = tables.constraintTable;
    const int type = static_cast<int>(std::llround(matrix(row, 1)));
    QString key = QString::number(type);
    auto appendNode = [&](int col) {
        const int solverId = static_cast<int>(std::llround(matrix(row, col)));
        if (solverId <= 0 || solverId > static_cast<int>(tables.solverNodeToSubnodeId.size()))
            fail(QStringLiteral("施工状态继承遇到无效约束节点。"));
        key += QLatin1Char(':') + QString::number(tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverId - 1)]);
    };
    appendNode(2);
    if (type == 1) {
        key += QStringLiteral(":dof%1").arg(static_cast<int>(std::llround(matrix(row, 3))));
    } else {
        appendNode(3);
        if (type != 3) { appendNode(4); appendNode(5); }
        if (type == 4 || type == 5) key += QStringLiteral(":ratio%1").arg(matrix(row, 6), 0, 'g', 17);
        if (type == 5) { appendNode(7); appendNode(8); appendNode(9); }
    }
    // Prescribed coordinates and row numbers intentionally are not identity:
    // moving a support changes its target, not its multiplier's meaning.
    return key;
}

Vector inheritedGuess(const SolverTables& tables,
                      const FormFindingResult* previous,
                      const std::unordered_map<int, BodyState>& states) {
    const auto system = CasadiEquilibriumSystemBuilder::build(tables);
    Vector guess = system.initialGuess;
    for (const auto& body : tables.bodyRecords) {
        const auto found = states.find(body.nodeId);
        if (found == states.end() || body.baseIndex < 0 || body.solverNodeIds.empty() || body.solverType == 0) continue;
        const auto& state = found->second;
        const Vector3 center = body.solverType == 4 || body.solverType == 6
                                   ? body.initialActiveCoords.front() : mean(body.initialActiveCoords);
        guess.segment<3>(body.baseIndex) = state.rotation * center + state.translation;
        if (body.solverType == 3 || body.solverType == 6) {
            guess.segment<3>(body.baseIndex + 3) = state.angles;
        } else if (body.solverType == 2) {
            const Vector3 direction = state.rotation * axis(body.initialActiveCoords);
            guess(body.baseIndex + 4) = std::asin(std::clamp(direction.x(), -1.0, 1.0));
            guess(body.baseIndex + 3) = std::atan2(-direction.y(), direction.z());
        }
    }
    if (!previous) return guess;
    std::map<QString, std::vector<Vector>> oldMultipliers;
    int offset = 0;
    for (int row = 0; row < previous->tables.constraintTable.rows(); ++row) {
        const int count = multiplierCount(static_cast<int>(std::llround(previous->tables.constraintTable(row, 1))));
        if (previous->dofNumber + offset + count <= previous->solution.size()) {
            oldMultipliers[constraintKey(previous->tables, row)].push_back(previous->solution.segment(previous->dofNumber + offset, count));
        }
        offset += count;
    }
    std::map<QString, std::size_t> occurrences;
    offset = 0;
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int count = multiplierCount(static_cast<int>(std::llround(tables.constraintTable(row, 1))));
        const QString key = constraintKey(tables, row);
        const std::size_t occurrence = occurrences[key]++;
        const auto found = oldMultipliers.find(key);
        if (found != oldMultipliers.end() && occurrence < found->second.size()
            && found->second[occurrence].size() == count && system.dofNumber + offset + count <= guess.size()) {
            guess.segment(system.dofNumber + offset, count) = found->second[occurrence];
        }
        offset += count;
    }
    return guess;
}

Vector3 currentCoord(const GuiModel& model, int id, const std::unordered_map<int, BodyState>& states) {
    const Subnode* subnode = model.findSubnode(id);
    if (!subnode) fail(QCoreApplication::translate("CGCS", "施工构件引用不存在的节点 %1。").arg(id));
    const auto found = states.find(model.ownerNodeIdForSubnode(id));
    return found == states.end() ? subnode->preciseLocalCoord
                               : Vector3(found->second.rotation * subnode->preciseLocalCoord + found->second.translation);
}

double currentLength(const GuiModel& model, const Element& element, const std::unordered_map<int, BodyState>& states) {
    const auto pulley = gt::model::linePulleySettings(model, element);
    if (!pulley.isEmpty())
        return gt::model::routedCableLength(element, pulley, [&](int id) { return currentCoord(model, id, states); });
    double length = 0.0;
    for (std::size_t index = 1; index < element.subnodeIds.size(); ++index)
        length += (currentCoord(model, element.subnodeIds[index], states) - currentCoord(model, element.subnodeIds[index - 1], states)).norm();
    if (!(length > 1.0e-12) || !std::isfinite(length)) fail(QCoreApplication::translate("CGCS", "构件 %1 当前长度无效。").arg(element.id));
    return length;
}

GuiModel workingModel(const GuiModel& baseline,
                      const std::vector<Element>& elements,
                      const std::vector<BeamElement>& beams,
                      const QSet<QString>& inactive,
                      bool validateSelectedLoads = true,
                      const GuiModel* presenceReference = nullptr) {
    std::vector<Element> activeElements;
    std::vector<BeamElement> activeBeams;
    std::unordered_set<int> activeElementIds, activeBeamIds;
    for (const auto& element : elements) {
        if (!inactive.contains(QStringLiteral("element:%1").arg(element.id))) {
            activeElements.push_back(element);
            activeElementIds.insert(element.id);
        }
    }
    for (auto beam : beams) {
        if (!inactive.contains(QStringLiteral("beam:%1").arg(beam.id))) {
            beam.enabled = true;
            activeBeams.push_back(beam);
            activeBeamIds.insert(beam.id);
        }
    }
    // Stored frames retain the body membership that was actually solved,
    // including archives created before automatic rigid activation existed.
    QSet<int> presentBodies = ConstructionSimulationService::connectedRigidNodeIds(baseline, inactive);
    if (presenceReference) {
        presentBodies.clear();
        for (const auto& node : presenceReference->generalizedNodes()) presentBodies.insert(node.id);
    }
    auto nodes = baseline.generalizedNodes();
    std::erase_if(nodes, [&](const GeneralizedNode& node) {
        return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0
            && !presentBodies.contains(node.id);
    });
    QSet<int> presentSubnodes;
    for (const auto& node : nodes)
        for (const auto& subnode : node.subnodes) presentSubnodes.insert(subnode.id);
    auto allPresent = [&](const std::vector<int>& ids) {
        return std::all_of(ids.begin(), ids.end(), [&](int id) { return presentSubnodes.contains(id); });
    };
    auto constraints = baseline.constraints();
    std::erase_if(constraints, [&](const Constraint& constraint) { return !allPresent(constraint.subnodeIds); });
    auto pointLoads = baseline.loads();
    std::erase_if(pointLoads, [&](const PointLoad& load) { return !presentSubnodes.contains(load.targetSubnodeId); });
    auto superElements = baseline.superElements();
    std::erase_if(superElements, [&](const SuperElement& element) { return !allPresent(element.subnodeIds); });
    auto lineLoads = baseline.lineLoads();
    std::erase_if(lineLoads, [&](const LineLoad& load) {
        return load.targetKind == LineLoadTargetKind::BeamElement ? !activeBeamIds.contains(load.targetElementId)
                                                                 : !activeElementIds.contains(load.targetElementId);
    });
    auto temperatures = baseline.temperatureLoads();
    for (auto& load : temperatures) {
        std::erase_if(load.targets, [&](const TemperatureLoadTarget& target) {
            return target.kind == TemperatureLoadTargetKind::BeamElement ? !activeBeamIds.contains(target.elementId)
                                                                          : !activeElementIds.contains(target.elementId);
        });
    }
    std::erase_if(temperatures, [](const TemperatureLoad& load) { return load.targets.empty(); });
    if (validateSelectedLoads) {
        std::map<int, double> totalLineThermalStrain;
        for (const auto& load : temperatures) {
            const double strain = load.deltaTemperature * load.thermalExpansionCoefficient;
            if (!std::isfinite(strain)) fail(QCoreApplication::translate("CGCS", "温度荷载 %1 的热应变无效。").arg(load.id));
            for (const auto& target : load.targets)
                if (target.kind == TemperatureLoadTargetKind::LineElement) totalLineThermalStrain[target.elementId] += strain;
        }
        for (const auto& [id, strain] : totalLineThermalStrain)
            if (!std::isfinite(strain) || 1.0 + strain <= 1.0e-12)
                fail(QCoreApplication::translate("CGCS", "索杆 %1 的总热应变导致非正原长，请调整温度荷载或系数。").arg(id));
    }
    auto inflation = baseline.inflationLoads();
    // A cavity pressure is installed only once the entire associated skin is
    // installed; an incomplete cavity must never be silently capped/rebuilt.
    std::erase_if(inflation, [&](const InflationLoad& load) {
        return std::any_of(load.targetMembraneElementIds.begin(), load.targetMembraneElementIds.end(),
                           [&](int id) { return !activeElementIds.contains(id); });
    });
    auto surfaces = baseline.surfaceLoads();
    std::erase_if(surfaces, [&](const SurfaceLoad& load) {
        if (!allPresent(load.targetSubnodeIds)) {
            const bool hasPresent = std::any_of(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end(),
                [&](int id) { return presentSubnodes.contains(id); });
            if (hasPresent && !load.preciseLoad.isZero(0.0) && validateSelectedLoads)
                fail(QCoreApplication::translate("CGCS", "面荷载 %1（%2）跨越已出现和未出现的刚体，不能自动分摊；请按施工批次拆分面荷载。").arg(load.id).arg(load.name));
            return true;
        }
        if (load.preciseLoad.isZero(0.0)) return false;
        const QSet<int> target(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
        struct Association { QString key; bool active; std::vector<int> nodes; };
        std::vector<Association> candidates;
        auto touchesTarget = [&](const std::vector<int>& nodes) {
            return std::any_of(nodes.begin(), nodes.end(), [&](int id) { return target.contains(id); });
        };
        // The native surface load distributes its entire reference area over
        // target nodes. It contains no per-face ownership/tributary areas.
        // Prefer skin faces to supporting boundary beams when both exist.
        for (const auto& element : elements) {
            if (isMembraneElement(element) && touchesTarget(element.subnodeIds))
                candidates.push_back({QStringLiteral("element:%1").arg(element.id), activeElementIds.contains(element.id), element.subnodeIds});
        }
        if (candidates.empty()) {
            for (const auto& element : elements) {
                if (isLineElement(element) && touchesTarget(element.subnodeIds))
                    candidates.push_back({QStringLiteral("element:%1").arg(element.id), activeElementIds.contains(element.id), element.subnodeIds});
            }
            for (const auto& beam : beams) {
                const std::vector<int> nodes{beam.startSubnodeId, beam.endSubnodeId};
                if (touchesTarget(nodes)) candidates.push_back({QStringLiteral("beam:%1").arg(beam.id), activeBeamIds.contains(beam.id), nodes});
            }
        }
        // Ignore adjacent faces outside a completely identified region. If
        // only boundary samples were selected, retain the touching candidates
        // and reject mixed installation: their area allocation is ambiguous.
        std::vector<Association> contained;
        QSet<int> covered;
        for (const auto& candidate : candidates) {
            if (std::all_of(candidate.nodes.begin(), candidate.nodes.end(), [&](int id) { return target.contains(id); })) {
                contained.push_back(candidate);
                for (int id : candidate.nodes) covered.insert(id);
            }
        }
        if (!contained.empty() && covered == target) candidates = std::move(contained);
        QStringList activeKeys, inactiveKeys;
        for (const auto& candidate : candidates) {
            if (candidate.active) activeKeys.push_back(candidate.key);
            else inactiveKeys.push_back(candidate.key);
        }
        if (!activeKeys.empty() && !inactiveKeys.empty()) {
            if (!validateSelectedLoads) return false;
            fail(QCoreApplication::translate("CGCS", "面荷载 %1（%2）覆盖区域处于部分安装状态：已安装 %3；未安装 %4。原面荷载没有分构件面积，不能安全分摊。请按各安装批次拆分为独立面荷载，或使覆盖构件同时安装/拆除。")
                     .arg(load.id).arg(load.name).arg(activeKeys.join(QStringLiteral(", "))).arg(inactiveKeys.join(QStringLiteral(", "))));
        }
        return !inactiveKeys.empty();
    });
    GuiModel model;
    model.replaceData(nodes, activeElements, baseline.loadGroups(), pointLoads,
                      lineLoads, surfaces, constraints, superElements, baseline.nodeGroups(),
                      baseline.elementGroups(), activeBeams, temperatures, inflation);
    // Rotations belong to physical nodes, not to the current beam vector.
    // Keep their meaning through removal and later reinstallation of a beam.
    for (const auto& beam : beams) {
        for (int subnodeId : {beam.startSubnodeId, beam.endSubnodeId}) {
            auto* owner = model.findGeneralizedNodeMutable(model.ownerNodeIdForSubnode(subnodeId));
            if (owner && owner->subnodes.size() == 1
                && owner->kind.compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0) owner->rotationalDofsEnabled = true;
        }
    }
    model.clearSolutionGuess();
    return model;
}

GuiModel selectedLoadSource(const GuiModel& baseline,
                            const std::vector<Element>& elements,
                            const std::vector<BeamElement>& beams,
                            const QJsonObject& loadState) {
    auto sourceBeams = beams;
    // Installation is filtered by workingModel, after load construction.
    // Disabled baseline beams may have been explicitly installed in this APP.
    for (auto& beam : sourceBeams) beam.enabled = true;
    GuiModel source;
    source.replaceData(baseline.generalizedNodes(), elements, baseline.loadGroups(), baseline.loads(),
                       baseline.lineLoads(), baseline.surfaceLoads(), baseline.constraints(), baseline.superElements(),
                       baseline.nodeGroups(), baseline.elementGroups(), sourceBeams, baseline.temperatureLoads(), baseline.inflationLoads());
    return ConstructionStageLoads::modelWithLoads(source, loadState);
}

void installStressFree(const GuiModel& baseline, const MemberKey& key,
                       std::vector<Element>& elements, std::vector<BeamElement>& beams,
                       const std::unordered_map<int, BodyState>& states) {
    for (const auto& load : baseline.temperatureLoads()) {
        if (load.deltaTemperature * load.thermalExpansionCoefficient == 0.0) continue;
        for (const auto& target : load.targets) {
            if (target.elementId == key.id && (target.kind == TemperatureLoadTargetKind::BeamElement) == key.beam)
                fail(QCoreApplication::translate("CGCS", "构件 %1 带非零温度荷载，暂不支持无应力安装；请使用保留参考构形安装。").arg(key.id));
        }
    }
    if (key.beam) {
        auto found = std::find_if(beams.begin(), beams.end(), [&](const BeamElement& beam) { return beam.id == key.id; });
        for (int id : {found->startSubnodeId, found->endSubnodeId}) {
            const auto state = states.find(baseline.ownerNodeIdForSubnode(id));
            if (state != states.end() && ((state->second.rotation - Matrix3::Identity()).norm() > 1.0e-9
                                        || state->second.angles.norm() > 1.0e-9))
                fail(QCoreApplication::translate("CGCS", "梁 %1 的安装节点已有非零转角；当前梁模型尚无安装转角参考字段，暂不支持该状态下无应力安装。请选择保留参考构形。").arg(key.id));
        }
        found->referenceStart = currentCoord(baseline, found->startSubnodeId, states);
        found->referenceEnd = currentCoord(baseline, found->endSubnodeId, states);
        if ((found->referenceEnd - found->referenceStart).norm() <= 1.0e-12) fail(QCoreApplication::translate("CGCS", "梁 %1 安装长度为零。").arg(key.id));
        return;
    }
    auto found = std::find_if(elements.begin(), elements.end(), [&](const Element& element) { return element.id == key.id; });
    if (found->analysisType != 1) fail(QCoreApplication::translate("CGCS", "构件 %1 不是弹性单元，不能无应力安装。").arg(key.id));
    if (isLineElement(*found)) {
        found->restLength = currentLength(baseline, *found, states);
    } else if (isMembraneElement(*found) && found->subnodeIds.size() == 3) {
        const Vector3 a = currentCoord(baseline, found->subnodeIds[0], states);
        const Vector3 u = currentCoord(baseline, found->subnodeIds[1], states) - a;
        const Vector3 v = currentCoord(baseline, found->subnodeIds[2], states) - a;
        if (u.cross(v).norm() <= 1.0e-12) fail(QCoreApplication::translate("CGCS", "膜 %1 安装几何退化。").arg(key.id));
        found->referenceMetric = {u.dot(u), u.dot(v), v.dot(v)};
    } else fail(QCoreApplication::translate("CGCS", "构件 %1 不支持无应力安装。").arg(key.id));
}

} // namespace

QSet<int> ConstructionSimulationService::connectedRigidNodeIds(const GuiModel& baseline,
                                                               const QSet<QString>& inactive) {
    QSet<int> connected;
    auto touch = [&](int id) {
        const int ownerId = baseline.ownerNodeIdForSubnode(id);
        const auto* owner = baseline.findGeneralizedNode(ownerId);
        if (owner && owner->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0)
            connected.insert(ownerId);
    };
    for (const auto& element : baseline.elements())
        if (!inactive.contains(QStringLiteral("element:%1").arg(element.id)))
            for (int id : element.subnodeIds) touch(id);
    for (const auto& beam : baseline.beamElements())
        if (!inactive.contains(QStringLiteral("beam:%1").arg(beam.id))) {
            touch(beam.startSubnodeId); touch(beam.endSubnodeId);
        }
    for (const auto& element : baseline.superElements())
        if (element.enabled) for (int id : element.subnodeIds) touch(id);
    return connected;
}

GuiModel ConstructionSimulationService::schematic(const GuiModel& baseline, const QSet<QString>& inactive) {
    const auto installed = workingModel(baseline, baseline.elements(), baseline.beamElements(), inactive, false);
    GuiModel model;
    model.replaceData(baseline.generalizedNodes(), baseline.elements(), installed.loadGroups(), installed.loads(),
                      installed.lineLoads(), installed.surfaceLoads(), installed.constraints(), baseline.superElements(),
                      baseline.nodeGroups(), baseline.elementGroups(), baseline.beamElements(),
                      installed.temperatureLoads(), installed.inflationLoads());
    // replaceData regenerates weight from the full picking geometry. Restore
    // the installed structure's weight after that regeneration; these IDs are
    // display-only and are never saved into construction load definitions.
    std::vector<int> generated;
    for (const auto& load : model.loads()) {
        const auto* group = model.findLoadGroup(load.groupId);
        if (group && group->autoGenerated) generated.push_back(load.id);
    }
    for (int id : generated) model.removeLoad(id);
    for (const auto& load : installed.loads()) {
        const auto* group = installed.findLoadGroup(load.groupId);
        if (group && group->autoGenerated) model.addPointLoad(load.name, load.targetSubnodeId, load.groupId, load.force);
    }
    return model;
}

int ConstructionSimulationService::stageSubstepCount(const QJsonObject& stage) {
    return stage.value(QStringLiteral("lineChanges")).toArray().isEmpty()
        && stage.value(QStringLiteral("supportChanges")).toArray().isEmpty()
        ? 1 : stage.value(QStringLiteral("substeps")).toInt(1);
}

ConstructionRunResult ConstructionSimulationService::run(
    const GuiModel& baseline, const QJsonObject& settings,
    const ConstructionProgressCallback& progress, const ConstructionFrameCallback& onFrame) {
    ConstructionRunResult run;
    ConstructionProgress status;
    try {
        if (baseline.generalizedNodes().empty()) fail(QStringLiteral("施工模拟需要包含节点的基准模型。"));
        if (baseline.groundContactOptions().enabled) fail(QStringLiteral("施工模拟暂不支持地面接触历史继承，请先关闭接触。"));
        for (const auto& element : baseline.elements()) {
            if (isContactElement(element) || element.frictionEnabled)
                fail(QCoreApplication::translate("CGCS", "施工模拟暂不支持接触单元或连续索摩擦历史继承（构件 %1）。").arg(element.id));
        }
        const QJsonArray stages = arrayValue(settings, QStringLiteral("stages"));
        if (stages.size() > 1000) fail(QStringLiteral("施工阶段数量超过 1000。"));
        status.totalSteps = 1;
        for (const auto& value : stages) {
            if (!value.isObject()) fail(QStringLiteral("施工阶段必须为对象。"));
            const double steps = finiteValue(value.toObject(), QStringLiteral("substeps"), 1);
            if (steps < 1 || steps > 10000 || steps != std::floor(steps)) fail(QStringLiteral("每阶段子步数必须为 1–10000 的整数。"));
            status.totalSteps += stageSubstepCount(value.toObject());
            if (status.totalSteps > 100000) fail(QStringLiteral("施工总子步数超过 100000。"));
        }
        std::vector<Element> elements = baseline.elements();
        std::vector<BeamElement> beams = baseline.beamElements();
        for (auto& element : elements) {
            if (isLineElement(element) && element.analysisType == 1 && !(element.restLength > 0.0))
                element.restLength = baseline.lineElementLengthPrecise(element);
        }
        QSet<QString> inactive;
        // An explicit list is the APP's complete initial installation state;
        // only legacy/missing settings inherit disabled baseline beams.
        if (!settings.contains(QStringLiteral("initialInactive"))) {
            for (const auto& beam : beams)
                if (!beam.enabled) inactive.insert(QStringLiteral("beam:%1").arg(beam.id));
        }
        for (const auto& value : arrayValue(settings, QStringLiteral("initialInactive"))) {
            if (!value.isString()) fail(QStringLiteral("初始未安装构件必须使用字符串标识。"));
            memberKey(value.toString(), baseline);
            inactive.insert(value.toString());
        }
        FormFindingOptions options;
        options.considerLoads = true;
        QJsonObject currentLoadState = ConstructionStageLoads::initialState(baseline, settings);
        auto loadReferenceModel = std::make_shared<const GuiModel>(baseline);
        const QJsonObject solver = settings.value(QStringLiteral("solver")).toObject();
        const double maxIterations = finiteValue(solver, QStringLiteral("maxIterations"), 1000);
        if (maxIterations < 1 || maxIterations > 1000000 || maxIterations != std::floor(maxIterations)) fail(QStringLiteral("最大迭代数必须为 1–1000000 的整数。"));
        options.maxIterations = static_cast<int>(maxIterations);
        options.autoResidualTolerance = solver.value(QStringLiteral("autoResidualTolerance")).toBool(true);
        options.residualTolerance = finiteValue(solver, QStringLiteral("residualTolerance"), 1.0e-6);
        if (!(options.residualTolerance > 0.0)) fail(QStringLiteral("残差容差必须大于零。"));
        std::unordered_map<int, BodyState> bodyStates;
        std::map<std::pair<int, int>, double> supportTargets;

        auto publishStep = [&](GuiModel& model, const std::shared_ptr<const GuiModel>& stageInput,
                               const QJsonObject& loadState) {
            status.iteration = 0;
            status.residualNorm = 0.0;
            status.message = status.substepCount > 1
                ? QCoreApplication::translate("CGCS", "%1 · 子步 %2/%3").arg(status.stageName).arg(status.substepIndex).arg(status.substepCount)
                : QCoreApplication::translate("CGCS", "%1 · 求解平衡").arg(status.stageName);
            if (progress && progress(status)) { run.cancelled = true; return false; }
            options.considerSelfWeight = loadState.value(QStringLiteral("considerSelfWeight")).toBool();
            options.activeLoadGroupIds.clear();
            // model contains only selected ordinary/custom loads, already
            // multiplied by the actual substep factors. Never scale twice.
            for (const auto& group : model.loadGroups()) {
                if (!group.autoGenerated
                    && group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) != 0)
                    options.activeLoadGroupIds.push_back(group.id);
            }
            options.transientSupportDriveConstraints.clear();
            for (const auto& [target, coordinate] : supportTargets)
                if (model.findConstraint(target.first))
                    options.transientSupportDriveConstraints.push_back({target.first, target.second, coordinate});
            // Keep the full anchor geometry of each present body, without
            // reintroducing anchors belonging to a body absent from this step.
            options.additionalReferencedSubnodeIds.clear();
            for (const auto& node : model.generalizedNodes())
                for (const auto& subnode : node.subnodes) options.additionalReferencedSubnodeIds.push_back(subnode.id);
            const auto tables = FormFindingModelBuilder::build(model, options);
            const FormFindingResult* previous = run.frames.empty() ? nullptr : &run.frames.back().result;
            options.initialGuess = inheritedGuess(tables, previous, bodyStates);
            bool stopped = false;
            options.iterationCallback = [&](const FormFindingIteration& iteration) {
                status.iteration = iteration.iteration;
                status.residualNorm = iteration.residualNorm;
                stopped = progress && progress(status);
                return stopped;
            };
            FormFindingResult result = FormFindingService::run(model, options);
            if (stopped || result.exitFlag == -2) { run.cancelled = true; return false; }
            const double residual = residualRmsNorm(result.residual);
            // 显示用：与进度里的迭代残差、容差同一口径（行缩放后）。
            const double reportedResidual = convergenceResidualRmsNorm(result);
            const auto effectiveOptions = FormFindingService::withAdaptiveResidualTolerance(options, result.tables);
            // Convergence belongs to the existing solver, which evaluates
            // scaled force/moment/constraint rows. The stored residual is
            // unscaled and must not be tested against that scaled tolerance.
            if (result.exitFlag <= 0 || !result.solution.allFinite() || !result.residual.allFinite()
                || !std::isfinite(residual)) {
                run.message = QCoreApplication::translate("CGCS", "%1 未收敛（退出码 %2，残差 %3，容差 %4）；已停止后续阶段，保留此前成功帧。")
                                  .arg(status.message).arg(result.exitFlag).arg(reportedResidual, 0, 'g', 8).arg(effectiveOptions.residualTolerance, 0, 'g', 8);
                return false;
            }
            rememberBodies(result, bodyStates);
            ConstructionFrame frame;
            frame.stageIndex = status.stageIndex;
            frame.stageName = status.stageName;
            frame.substepIndex = status.substepIndex;
            frame.substepCount = status.substepCount;
            frame.residualNorm = reportedResidual;
            frame.inputModel = stageInput;
            frame.loadReferenceModel = loadReferenceModel;
            frame.loadState = loadState;
            for (const auto& element : model.elements())
                if (isLineElement(element)) frame.lineRestLengths[element.id] = element.restLength;
            frame.supportTargets = options.transientSupportDriveConstraints;
            // Iteration traces can dominate construction archives; the final
            // state, statistics and most recent iteration are sufficient here.
            if (result.output.history.size() > 1) result.output.history = {result.output.history.back()};
            frame.result = std::move(result);
            run.frames.push_back(std::move(frame));
            ++status.completedSteps;
            if (onFrame) onFrame(run.frames.back());
            return true;
        };

        GuiModel loadSource = selectedLoadSource(baseline, elements, beams, currentLoadState);
        GuiModel model = workingModel(loadSource, elements, beams, inactive);
        status.stageName = QStringLiteral("初始平衡");
        auto stageInput = std::make_shared<const GuiModel>(model);
        if (!publishStep(model, stageInput, currentLoadState)) {
            if (run.cancelled) run.message = QStringLiteral("施工模拟已取消；保留此前成功帧。");
            return run;
        }
        for (int stageIndex = 0; stageIndex < stages.size(); ++stageIndex) {
            const QJsonObject stage = stages[stageIndex].toObject();
            status.stageIndex = stageIndex;
            status.stageName = stage.value(QStringLiteral("name")).toString(QCoreApplication::translate("CGCS", "阶段 %1").arg(stageIndex + 1));
            status.substepCount = stageSubstepCount(stage);
            QJsonObject targetLoadState = currentLoadState;
            if (stage.contains(QStringLiteral("loads"))) {
                if (!stage.value(QStringLiteral("loads")).isObject()) fail(QStringLiteral("阶段 loads 必须为完整荷载状态对象。"));
                targetLoadState = ConstructionStageLoads::normalizedState(baseline, stage.value(QStringLiteral("loads")).toObject());
            }
            const auto installationLoadState = ConstructionStageLoads::interpolate(currentLoadState, targetLoadState, 0.0);
            loadSource = selectedLoadSource(baseline, elements, beams, installationLoadState);
            QSet<QString> changedMembers;
            for (const auto& value : arrayValue(stage, QStringLiteral("activation"))) {
                if (!value.isObject()) fail(QStringLiteral("构件安装操作必须为对象。"));
                const auto change = value.toObject();
                const QString keyString = change.value(QStringLiteral("key")).toString();
                const auto key = memberKey(keyString, baseline);
                if (changedMembers.contains(keyString)) fail(QCoreApplication::translate("CGCS", "同一阶段重复设置构件 %1。").arg(keyString));
                changedMembers.insert(keyString);
                if (!change.value(QStringLiteral("active")).isBool()) fail(QStringLiteral("构件安装状态必须为布尔值。"));
                const bool active = change.value(QStringLiteral("active")).toBool();
                if (active == !inactive.contains(keyString))
                    fail(active ? QCoreApplication::translate("CGCS", "构件 %1 已安装，本阶段不能重复安装；请删除重复操作，或使用张拉设置调整原长。").arg(keyString)
                                : QCoreApplication::translate("CGCS", "构件 %1 尚未安装或已拆除，本阶段不能重复拆除；请删除重复操作。").arg(keyString));
                const QString installation = change.value(QStringLiteral("installation")).toString(QStringLiteral("preserve"));
                const bool customLength = installation == QStringLiteral("custom_length");
                if (installation != QStringLiteral("preserve") && installation != QStringLiteral("stress_free") && !customLength)
                    fail(QCoreApplication::translate("CGCS", "无效的构件安装方式：%1").arg(installation));
                if (active && customLength) {
                    const auto* element = key.beam ? nullptr : baseline.findElement(key.id);
                    if (!element || !isLineElement(*element) || element->analysisType != 1)
                        fail(QCoreApplication::translate("CGCS", "构件 %1 的自定义安装长度仅支持弹性索杆。").arg(key.id));
                }
                if (active && inactive.contains(keyString) && (installation == QStringLiteral("stress_free") || customLength)) {
                    const double delta = customLength ? finiteValue(change, QStringLiteral("installationLengthDelta")) : 0.0;
                    installStressFree(loadSource, key, elements, beams, bodyStates);
                    if (customLength) {
                        auto found = std::find_if(elements.begin(), elements.end(), [&](const Element& element) { return element.id == key.id; });
                        const double target = found->restLength + delta;
                        if (!(target > 1.0e-12) || !std::isfinite(target))
                            fail(QCoreApplication::translate("CGCS", "构件 %1 的安装长度加增量后必须大于零，请调整长度增量。").arg(key.id));
                        found->restLength = target;
                    }
                }
                if (active) inactive.remove(keyString); else inactive.insert(keyString);
            }
            loadSource = selectedLoadSource(baseline, elements, beams, installationLoadState);
            // This shared template holds installation parameters, not a solved
            // load step. Validate loads against topology at actual substeps.
            model = workingModel(loadSource, elements, beams, inactive, false);
            stageInput = std::make_shared<const GuiModel>(model);
            struct LengthChange { int id; double start; double target; };
            std::vector<LengthChange> lengths;
            QSet<int> changedLines;
            for (const auto& value : arrayValue(stage, QStringLiteral("lineChanges"))) {
                if (!value.isObject()) fail(QStringLiteral("原长调整必须为对象。"));
                const auto change = value.toObject();
                const int id = change.value(QStringLiteral("elementId")).toInt();
                const auto* element = model.findElement(id);
                if (!element || !isLineElement(*element) || element->analysisType != 1)
                    fail(QCoreApplication::translate("CGCS", "原长调整仅支持本阶段已安装的弹性索杆（构件 %1）。").arg(id));
                if (changedLines.contains(id)) fail(QCoreApplication::translate("CGCS", "同一阶段重复调整索杆 %1。").arg(id));
                changedLines.insert(id);
                const double start = element->restLength;
                const double amount = finiteValue(change, QStringLiteral("value"));
                const QString mode = change.value(QStringLiteral("mode")).toString();
                double target = 0.0;
                if (mode == QStringLiteral("rest_length")) target = amount;
                else if (mode == QStringLiteral("length_delta")) target = start + amount;
                else if (mode == QStringLiteral("initial_strain")) {
                    if (amount <= -1.0) fail(QStringLiteral("初应变必须大于 -1。"));
                    target = currentLength(baseline, *element, bodyStates) / (1.0 + amount);
                } else fail(QCoreApplication::translate("CGCS", "无效的索杆调整方式：%1").arg(mode));
                if (!(start > 0.0) || !(target > 1.0e-12) || !std::isfinite(target)) fail(QCoreApplication::translate("CGCS", "索杆 %1 的目标原长必须大于零。").arg(id));
                lengths.push_back({id, start, target});
            }
            struct SupportChange { int id; int dof; double start; double increment; };
            std::vector<SupportChange> supports;
            QSet<int> changedSupports;
            for (const auto& value : arrayValue(stage, QStringLiteral("supportChanges"))) {
                if (!value.isObject()) fail(QStringLiteral("支座位移必须为对象。"));
                const auto change = value.toObject();
                const int id = change.value(QStringLiteral("constraintId")).toInt();
                const auto* constraint = baseline.findConstraint(id);
                if (!constraint || constraint->type.compare(QStringLiteral("support"), Qt::CaseInsensitive) != 0)
                    fail(QCoreApplication::translate("CGCS", "支座 %1 不存在。").arg(id));
                if (changedSupports.contains(id)) fail(QCoreApplication::translate("CGCS", "同一阶段重复调整支座 %1。").arg(id));
                changedSupports.insert(id);
                const QString keys[] = {QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")};
                for (int dof = 0; dof < 3; ++dof) {
                    const double increment = finiteValue(change, keys[dof]);
                    if (!constraint->fixedTranslations[static_cast<std::size_t>(dof)]) {
                        if (increment != 0.0) fail(QCoreApplication::translate("CGCS", "支座 %1 的 %2 方向未约束，不能施加支座位移。").arg(id).arg(keys[dof]));
                        continue;
                    }
                    const auto existing = supportTargets.find({id, dof});
                    const double start = existing == supportTargets.end() ? constraint->precisePrescribedTranslation(dof) : existing->second;
                    supports.push_back({id, dof, start, increment});
                }
            }
            for (int substep = 1; substep <= status.substepCount; ++substep) {
                status.substepIndex = substep;
                const double fraction = static_cast<double>(substep) / status.substepCount;
                for (const auto& length : lengths) {
                    auto found = std::find_if(elements.begin(), elements.end(), [&](const Element& element) { return element.id == length.id; });
                    found->restLength = length.start + fraction * (length.target - length.start);
                }
                const auto stepLoadState = ConstructionStageLoads::interpolate(currentLoadState, targetLoadState, fraction);
                loadSource = selectedLoadSource(baseline, elements, beams, stepLoadState);
                // Rebuilding the independent working model also refreshes
                // L0-dependent self-weight and filters only selected loads.
                model = workingModel(loadSource, elements, beams, inactive);
                for (const auto& support : supports) supportTargets[{support.id, support.dof}] = support.start + fraction * support.increment;
                if (!publishStep(model, stageInput, stepLoadState)) {
                    if (run.cancelled) run.message = QStringLiteral("施工模拟已取消；保留此前成功帧。");
                    return run;
                }
            }
            for (const auto& length : lengths) {
                auto found = std::find_if(elements.begin(), elements.end(), [&](const Element& element) { return element.id == length.id; });
                found->restLength = length.target;
            }
            currentLoadState = targetLoadState;
        }
        run.success = true;
        run.message = QCoreApplication::translate("CGCS", "施工模拟完成：%1 个阶段，%2 个平衡帧。").arg(stages.size()).arg(run.frames.size());
    } catch (const std::exception& error) {
        run.message = QCoreApplication::translate("CGCS", "施工模拟停止：%1").arg(QString::fromUtf8(error.what()));
    }
    return run;
}

GuiModel ConstructionSimulationService::preview(const ConstructionFrame& frame) {
    if (!frame.inputModel) return {};
    GuiModel model = *frame.inputModel;
    if (frame.loadReferenceModel && !frame.loadState.isEmpty()) {
        auto elements = frame.loadReferenceModel->elements();
        auto beams = frame.loadReferenceModel->beamElements();
        QSet<QString> inactive;
        for (auto& element : elements) {
            if (const auto* installed = frame.inputModel->findElement(element.id)) element = *installed;
            else inactive.insert(QStringLiteral("element:%1").arg(element.id));
            const auto length = frame.lineRestLengths.find(element.id);
            if (length != frame.lineRestLengths.end()) element.restLength = length->second;
        }
        for (auto& beam : beams) {
            if (const auto* installed = frame.inputModel->findBeamElement(beam.id)) beam = *installed;
            else inactive.insert(QStringLiteral("beam:%1").arg(beam.id));
        }
        const auto source = selectedLoadSource(*frame.loadReferenceModel, elements, beams, frame.loadState);
        model = workingModel(source, elements, beams, inactive, true, frame.inputModel.get());
    }
    std::vector<Element> updatedElements;
    for (const auto& [id, length] : frame.lineRestLengths) {
        const auto* found = model.findElement(id);
        if (!found) continue;
        Element updated = *found;
        updated.restLength = length;
        updatedElements.push_back(std::move(updated));
    }
    model.applyDesignBaselineUpdates(updatedElements);
    model.applySolvedSubnodeCoords(frame.result.solvedSubnodeCoords, false);
    model.applyElementForceValues(frame.result.tables.modelElementIds, frame.result.elementForces);
    std::map<int, Vector3> targets;
    for (const auto& target : frame.supportTargets) {
        const auto* constraint = model.findConstraint(target.constraintId);
        if (!constraint || target.dof < 0 || target.dof > 2) continue;
        if (!targets.contains(target.constraintId)) targets.emplace(target.constraintId, constraint->precisePrescribedTranslation);
        targets[target.constraintId](target.dof) = target.targetCoordinate;
    }
    for (const auto& [id, target] : targets) {
        const auto* constraint = model.findConstraint(id);
        if (!constraint || constraint->subnodeIds.empty()) continue;
        const Constraint saved = *constraint;
        model.updateSupportConstraint(id, saved.subnodeIds.front(), saved.fixedTranslations, target, saved.fixedRotations, saved.precisePrescribedRotation);
    }
    if (frame.result.solution.size() > 0) {
        const auto& solution = frame.result.solution;
        model.setSolutionGuess(std::vector<double>(solution.data(), solution.data() + solution.size()),
                               frame.result.dofNumber, frame.result.constraintNumber, frame.result.unknownNumber,
                               QStringLiteral("construction_frame"));
    }
    return model;
}

} // namespace gt::construction
