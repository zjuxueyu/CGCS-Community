#include "analysis/SectionOptimizationService.h"

#include "util/ExceptionText.h"
#include <QHash>
#include <QJsonArray>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>
#include <unordered_set>


#include "analysis/DesignCodeCheck.h"
#include "analysis/FormFindingService.h"
#include "model/GuiModel.h"
#include "model/SectionGeometry.h"
#include "model/SectionLibraryService.h"

namespace gt::analysis {
namespace {

constexpr double kEpsilon = 1.0e-12;
// 细分梁单元合并为一根构件（求计算长度）时允许的最大折角。
constexpr double kMemberChainMaxKinkDegrees = 15.0;
// 索拉力低于破断力的该比例视为松弛（JGJ 257：索在荷载组合下不得松弛）。
constexpr double kCableSlackFraction = 1.0e-4;
// 索截面不在库内时估算破断力用的默认破断应力（Pa，1860 级钢绞线）。
constexpr double kDefaultCableBreakingStress = 1.86e9;

using gt::math::Vector3;
using MemberDesignCheck = SectionOptimizationService::MemberDesignCheck;

double finiteOrZero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

QJsonObject actionToJson(const SectionOptimizationService::ApplyAction& action) {
    QJsonObject object;
    object.insert(QStringLiteral("targetKind"), action.targetKind);
    object.insert(QStringLiteral("targetId"), action.targetId);
    object.insert(QStringLiteral("sectionLibraryKind"), action.sectionLibraryKind);
    object.insert(QStringLiteral("sectionName"), action.sectionName);
    object.insert(QStringLiteral("section"), action.section);
    object.insert(QStringLiteral("demandForce"), action.demandForce);
    object.insert(QStringLiteral("demandMoment"), action.demandMoment);
    object.insert(QStringLiteral("utilization"), action.utilization);
    object.insert(QStringLiteral("changed"), action.changed);
    object.insert(QStringLiteral("sectionAreaChange"), action.sectionAreaChange);
    if (action.capacityExceeded) {
        object.insert(QStringLiteral("capacityExceeded"), true);
    }
    if (!action.skippedUpdateReason.trimmed().isEmpty()) {
        object.insert(QStringLiteral("skippedUpdateReason"), action.skippedUpdateReason);
    }
    return object;
}

QJsonObject designCheckToJson(const MemberDesignCheck& check) {
    QJsonObject object;
    object.insert(QStringLiteral("targetKind"), check.targetKind);
    object.insert(QStringLiteral("targetId"), check.targetId);
    object.insert(QStringLiteral("memberType"), check.memberType);
    object.insert(QStringLiteral("sectionName"), check.sectionName);
    object.insert(QStringLiteral("length"), check.length);
    object.insert(QStringLiteral("governingLoadCase"), check.governingLoadCase);
    object.insert(QStringLiteral("axialForce"), check.axialForce);
    object.insert(QStringLiteral("bendingMoment"), check.bendingMoment);
    object.insert(QStringLiteral("governing"), check.governing);
    object.insert(QStringLiteral("utilization"), check.utilization);
    object.insert(QStringLiteral("passed"), check.passed);
    if (check.memberType == QStringLiteral("cable")) {
        object.insert(QStringLiteral("breakingForce"), check.breakingForce);
    } else {
        object.insert(QStringLiteral("effectiveLengthFactor"), check.effectiveLengthFactor);
        object.insert(QStringLiteral("slenderness"), check.slenderness);
        object.insert(QStringLiteral("slendernessLimit"), check.slendernessLimit);
        object.insert(QStringLiteral("phi"), check.phi);
        object.insert(QStringLiteral("diameterThicknessRatio"), check.diameterThicknessRatio);
        object.insert(QStringLiteral("diameterThicknessLimit"), check.diameterThicknessLimit);
        object.insert(QStringLiteral("designStrength"), check.designStrength);
        object.insert(QStringLiteral("gammaM"), check.gammaM);
    }
    if (check.capacityExceeded) {
        object.insert(QStringLiteral("capacityExceeded"), true);
    }
    if (check.slack) {
        object.insert(QStringLiteral("slack"), true);
        object.insert(QStringLiteral("slackLoadCase"), check.slackLoadCase);
    }
    return object;
}

QString sectionStateSignature(
    const std::vector<SectionOptimizationService::ApplyAction>& actions) {
    QStringList parts;
    parts.reserve(static_cast<qsizetype>(actions.size()));
    for (const SectionOptimizationService::ApplyAction& action : actions) {
        if (action.targetId <= 0) {
            continue;
        }
        const QString sectionName = action.sectionName.trimmed();
        parts.push_back(QStringLiteral("%1:%2=%3")
                            .arg(action.targetKind)
                            .arg(action.targetId)
                            .arg(sectionName.isEmpty() ? QStringLiteral("(none)") : sectionName));
    }
    std::sort(parts.begin(), parts.end());
    return parts.join(QLatin1Char('|'));
}

QJsonObject circularTubeParametersFromSection(const QJsonObject& section) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    double outerDiameter = section.value(QStringLiteral("outerDiameter_m")).toDouble(0.0);
    if (!(outerDiameter > 0.0)) {
        outerDiameter = section.value(QStringLiteral("outerDiameterMm")).toDouble(0.0) * 1.0e-3;
    }
    double thickness = section.value(QStringLiteral("thickness_m")).toDouble(0.0);
    if (!(thickness > 0.0)) {
        thickness = section.value(QStringLiteral("thicknessMm")).toDouble(0.0) * 1.0e-3;
    }
    double innerDiameter = section.value(QStringLiteral("innerDiameter_m")).toDouble(-1.0);
    if (!(innerDiameter >= 0.0)) {
        innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    }
    parameters.insert(QStringLiteral("outerDiameter"), std::max(0.0, outerDiameter));
    parameters.insert(QStringLiteral("innerDiameter"), std::clamp(innerDiameter, 0.0, std::max(0.0, outerDiameter)));
    return parameters;
}

QJsonObject circularSolidParametersFromArea(double area) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    const double diameter = area > kEpsilon ? std::sqrt(4.0 * area / 3.14159265358979323846) : 0.0;
    parameters.insert(QStringLiteral("outerDiameter"), diameter);
    parameters.insert(QStringLiteral("innerDiameter"), 0.0);
    return parameters;
}

double beamLength(const gt::model::GuiModel& model, const gt::model::BeamElement& beam) {
    const gt::model::Subnode* a = model.findSubnode(beam.startSubnodeId);
    const gt::model::Subnode* b = model.findSubnode(beam.endSubnodeId);
    if (a == nullptr || b == nullptr) {
        return 0.0;
    }
    return (b->preciseLocalCoord - a->preciseLocalCoord).norm();
}

double sectionOptimizationMassKg(const gt::model::GuiModel& model,
                                 const std::vector<int>& beamIds,
                                 const std::vector<int>& lineIds) {
    double mass = 0.0;
    for (int beamId : beamIds) {
        const gt::model::BeamElement* beam = model.findBeamElement(beamId);
        if (beam == nullptr || !beam->enabled || !(beam->area > kEpsilon)) {
            continue;
        }
        const double density = beam->density > 0.0 ? beam->density : 7850.0;
        mass += beam->area * beamLength(model, *beam) * density;
    }
    for (int elementId : lineIds) {
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element) || !(element->area > kEpsilon)) {
            continue;
        }
        const double density = element->density > 0.0 ? element->density : 7850.0;
        mass += element->area * model.sequenceLengthPrecise(element->subnodeIds) * density;
    }
    return mass;
}

// 单个荷载工况下一根构件的内力。
struct CaseDemand {
    double axial = 0.0;     // 轴力，拉正压负（分段索取幅值最大的一段）
    double minAxial = 0.0;  // 最小段轴力（分段索判断松弛用；普通单元同 axial）
    double moment = 0.0;    // 两端中较大的合成弯矩 √(My²+Mz²)
};

// 各构件按工况顺序排列的内力表；规范校核逐工况取最不利，不把不同工况的 N、M 拼在一起。
struct DemandTable {
    std::unordered_map<int, std::vector<CaseDemand>> beams;
    std::unordered_map<int, std::vector<CaseDemand>> lines;
    void clear() {
        beams.clear();
        lines.clear();
    }
};

const std::vector<CaseDemand>& demandsFor(const std::unordered_map<int, std::vector<CaseDemand>>& map, int id) {
    static const std::vector<CaseDemand> kEmpty;
    const auto it = map.find(id);
    return it != map.end() ? it->second : kEmpty;
}

double maxAbsAxial(const std::vector<CaseDemand>& cases) {
    double value = 0.0;
    for (const CaseDemand& demand : cases) {
        value = std::max(value, std::abs(demand.axial));
    }
    return value;
}

double maxMoment(const std::vector<CaseDemand>& cases) {
    double value = 0.0;
    for (const CaseDemand& demand : cases) {
        value = std::max(value, demand.moment);
    }
    return value;
}

void appendCaseDemands(const FormFindingResult& result,
                       const std::vector<int>& beamIds,
                       const std::vector<int>& lineIds,
                       bool includeBeamBending,
                       DemandTable* table) {
    std::unordered_map<int, double> beamAxial;
    const std::size_t beamCount =
        std::min(result.tables.beamElementRecords.size(), result.beamElementForces.size());
    beamAxial.reserve(beamCount);
    for (std::size_t idx = 0; idx < beamCount; ++idx) {
        beamAxial.emplace(result.tables.beamElementRecords[idx].id, finiteOrZero(result.beamElementForces[idx]));
    }
    std::unordered_map<int, double> beamMoment;
    if (includeBeamBending) {
        beamMoment.reserve(result.beamEndMoments.size());
        for (const BeamEndMomentRecord& record : result.beamEndMoments) {
            // 圆管双向受弯按同一端的合成弯矩校核（GB 50017 式 8.1.1-2、8.2.4），而非分量最大值。
            const double resultant = std::max(std::hypot(record.startMy, record.startMz),
                                              std::hypot(record.endMy, record.endMz));
            double& slot = beamMoment[record.id];
            slot = std::max(slot, finiteOrZero(resultant));
        }
    }
    for (int beamId : beamIds) {
        CaseDemand demand;
        const auto axialIt = beamAxial.find(beamId);
        demand.axial = axialIt != beamAxial.end() ? axialIt->second : 0.0;
        demand.minAxial = demand.axial;
        const auto momentIt = beamMoment.find(beamId);
        demand.moment = momentIt != beamMoment.end() ? momentIt->second : 0.0;
        table->beams[beamId].push_back(demand);
    }

    std::unordered_map<int, double> lineAxial;
    const std::size_t lineCount = std::min(result.tables.modelElementIds.size(), result.elementForces.size());
    lineAxial.reserve(lineCount);
    for (std::size_t idx = 0; idx < lineCount; ++idx) {
        lineAxial.emplace(result.tables.modelElementIds[idx], finiteOrZero(result.elementForces[idx]));
    }
    for (int elementId : lineIds) {
        CaseDemand demand;
        const auto axialIt = lineAxial.find(elementId);
        if (axialIt != lineAxial.end()) {
            demand.axial = axialIt->second;
            demand.minAxial = demand.axial;
        } else {
            const auto segmentedIt = result.elementSegmentForces.find(elementId);
            if (segmentedIt != result.elementSegmentForces.end() && !segmentedIt->second.empty()) {
                demand.minAxial = std::numeric_limits<double>::infinity();
                for (double force : segmentedIt->second) {
                    const double value = finiteOrZero(force);
                    if (std::abs(value) > std::abs(demand.axial)) {
                        demand.axial = value;
                    }
                    demand.minAxial = std::min(demand.minAxial, value);
                }
            }
        }
        table->lines[elementId].push_back(demand);
    }
}

double resultResidualRms(const FormFindingResult& result) {
    if (!result.output.history.empty()) {
        return finiteOrZero(result.output.history.back().residualNorm);
    }
    return result.residual.size() > 0 ? residualRmsNorm(result.residual) : 0.0;
}

void emitMonitorSnapshot(const SectionOptimizationService::MonitorCallback& callback,
                         SectionOptimizationService::MonitorSnapshot snapshot);

bool sectionOptimizationStopRequested(
    const SectionOptimizationService::StopRequestedCallback& callback);

bool runOneLoadCase(const gt::model::GuiModel& model,
                    const SectionOptimizationService::LoadCase& loadCase,
                    const FormFindingOptions& baseOptions,
                    int optimizationIteration,
                    const SectionOptimizationService::MonitorCallback& monitorCallback,
                    const SectionOptimizationService::StopRequestedCallback& stopRequestedCallback,
                    FormFindingResult* result,
                    QString* errorMessage) {
    if (result == nullptr) {
        return false;
    }
    gt::model::GuiModel workingModel = model;
    for (const SectionOptimizationService::LoadCase::LoadFactor& loadFactor : loadCase.loadFactors) {
        if (loadFactor.loadGroupId > 0
            && std::isfinite(loadFactor.factor)
            && std::abs(loadFactor.factor - 1.0) > kEpsilon) {
            workingModel.scaleLoadGroupForPreview(loadFactor.loadGroupId, loadFactor.factor);
        }
    }
    std::vector<int> activeLoadGroupIds;
    activeLoadGroupIds.reserve(loadCase.loadFactors.size());
    for (const SectionOptimizationService::LoadCase::LoadFactor& loadFactor : loadCase.loadFactors) {
        if (loadFactor.loadGroupId <= 0) {
            continue;
        }
        if (std::find(activeLoadGroupIds.begin(), activeLoadGroupIds.end(), loadFactor.loadGroupId)
            == activeLoadGroupIds.end()) {
            activeLoadGroupIds.push_back(loadFactor.loadGroupId);
        }
    }

    FormFindingOptions options = baseOptions;
    options.considerLoads = !activeLoadGroupIds.empty();
    options.activeLoadGroupIds = std::move(activeLoadGroupIds);
    std::vector<FormFindingIteration> convergenceHistory;
    options.iterationCallback =
        [optimizationIteration,
         loadCaseName = loadCase.name,
         monitorCallback,
         stopRequestedCallback,
         &convergenceHistory](
            const FormFindingIteration& iteration) {
            convergenceHistory.push_back(iteration);
            SectionOptimizationService::MonitorSnapshot snapshot;
            snapshot.phase = QStringLiteral("analysis_iteration");
            snapshot.iteration = optimizationIteration;
            snapshot.loadCaseName = loadCaseName;
            snapshot.message = QStringLiteral("Static analysis convergence.");
            snapshot.convergenceHistory = convergenceHistory;
            emitMonitorSnapshot(monitorCallback, std::move(snapshot));
            return sectionOptimizationStopRequested(stopRequestedCallback);
        };
    options.stageCallback = {};
    options.lmxWeakTrialCallback = {};
    // Optimization compares evaluations on one fixed discretization.
    options.remeshMembranesBetweenHomotopyStages = false;

    try {
        *result = FormFindingService::run(workingModel, options);
    } catch (const std::exception& ex) {
        if (errorMessage != nullptr) {
            *errorMessage = gt::util::decodeExceptionText(ex.what());
        }
        return false;
    } catch (...) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Unknown section optimization analysis failure.");
        }
        return false;
    }

    if (result->exitFlag <= 0) {
        if (errorMessage != nullptr) {
            if (result->exitFlag == -2
                || sectionOptimizationStopRequested(stopRequestedCallback)) {
                *errorMessage = QStringLiteral("Section optimization stopped by user.");
            } else {
                *errorMessage = QStringLiteral("Load case %1 did not converge. Exit flag %2 | RMS residual %3 | solver iterations %4/%5 | algorithm %6.")
                                    .arg(loadCase.name.isEmpty() ? QStringLiteral("(unnamed)") : loadCase.name)
                                    .arg(result->exitFlag)
                                    .arg(resultResidualRms(*result), 0, 'e', 3)
                                    .arg(result->output.iterations)
                                    .arg(options.maxIterations)
                                    .arg(options.solverAlgorithm);
            }
        }
        return false;
    }
    SectionOptimizationService::MonitorSnapshot snapshot;
    snapshot.phase = QStringLiteral("analysis_complete");
    snapshot.iteration = optimizationIteration;
    snapshot.loadCaseName = loadCase.name;
    snapshot.message = QStringLiteral("Static analysis completed.");
    snapshot.convergenceHistory = result->output.history.empty()
                                      ? convergenceHistory
                                      : result->output.history;
    emitMonitorSnapshot(monitorCallback, std::move(snapshot));
    return true;
}

void applyBeamSection(gt::model::GuiModel& model,
                      int beamId,
                      const QJsonObject& section) {
    gt::model::BeamElementBatchUpdate update;
    update.overwriteElasticModulus = true;
    update.elasticModulus = section.value(QStringLiteral("elasticModulus_Pa")).toDouble(2.06e11);
    update.overwriteArea = true;
    update.area = section.value(QStringLiteral("area_m2")).toDouble();
    update.overwriteInertiaY = true;
    update.inertiaY = section.value(QStringLiteral("Iy_m4")).toDouble();
    update.overwriteInertiaZ = true;
    update.inertiaZ = section.value(QStringLiteral("Iz_m4")).toDouble();
    update.overwriteTorsionConstant = true;
    update.torsionConstant = section.value(QStringLiteral("J_m4")).toDouble();
    update.overwriteDensity = true;
    update.density = 7850.0;
    update.overwriteSection = true;
    update.sectionLibraryKind = QStringLiteral("circular");
    update.sectionName = section.value(QStringLiteral("name")).toString();
    update.sectionParameters = circularTubeParametersFromSection(section);
    int failed = 0;
    model.updateBeamElementsBatch({beamId}, update, &failed);
}

bool applyLineSectionPreservingCurrentType1Strain(gt::model::GuiModel& model,
                                                  int elementId,
                                                  const QJsonObject& section,
                                                  bool cableSection,
                                                  QString* errorMessage = nullptr) {
    const gt::model::Element* element = model.findElement(elementId);
    if (element == nullptr || !gt::model::isLineElement(*element)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Line element %1 does not exist.").arg(elementId);
        }
        return false;
    }

    gt::model::LineElementBatchUpdate update;
    update.overwriteElasticModulus = true;
    update.elasticModulus = cableSection
                                ? section.value(QStringLiteral("elasticModulus_Pa")).toDouble(1.95e11)
                                : section.value(QStringLiteral("elasticModulus_Pa")).toDouble(2.06e11);
    update.overwriteArea = true;
    update.area = section.value(QStringLiteral("area_m2")).toDouble(element->area);
    update.overwriteDensity = true;
    update.density = cableSection
                         ? section.value(QStringLiteral("density_kg_per_m3")).toDouble(7850.0)
                         : section.value(QStringLiteral("density_kg_per_m3")).toDouble(7850.0);
    update.overwriteSection = true;
    update.sectionLibraryKind = QStringLiteral("circular");
    update.sectionName = section.value(QStringLiteral("name")).toString();
    update.sectionParameters = cableSection
                                   ? circularSolidParametersFromArea(update.area)
                                   : circularTubeParametersFromSection(section);
    if (element->analysisType == 1) {
        const double currentLength = model.sequenceLengthPrecise(element->subnodeIds);
        const double currentInitialStrain =
            gt::model::initialStrainFromRestLength(currentLength, element->restLength);
        if (!std::isfinite(currentInitialStrain) || currentInitialStrain <= -1.0) {
            if (errorMessage != nullptr) {
                *errorMessage =
                    QStringLiteral("Line %1: current initial strain is invalid during symmetry normalization.")
                        .arg(elementId);
            }
            return false;
        }
        update.overwriteInitialStrain = true;
        update.initialStrain = currentInitialStrain;
    }

    int failed = 0;
    const int updated = model.updateLineElementsBatch({elementId}, update, &failed);
    if (updated <= 0 || failed > 0) {
        if (errorMessage != nullptr) {
            *errorMessage =
                QStringLiteral("Failed to update line element %1 during symmetry normalization.")
                    .arg(elementId);
        }
        return false;
    }
    return true;
}

QJsonObject currentBeamSectionObject(const gt::model::BeamElement& beam) {
    QJsonObject section;
    QString unusedError;
    if (!beam.sectionName.trimmed().isEmpty()
        && gt::sections::findCircularTubeSection(beam.sectionName, &section, &unusedError)) {
        return section;
    }
    section.insert(QStringLiteral("name"), beam.sectionName.trimmed());
    section.insert(QStringLiteral("elasticModulus_Pa"), beam.elasticModulus);
    section.insert(QStringLiteral("area_m2"), beam.area);
    section.insert(QStringLiteral("Iy_m4"), beam.inertiaY);
    section.insert(QStringLiteral("Iz_m4"), beam.inertiaZ);
    section.insert(QStringLiteral("J_m4"), beam.torsionConstant);
    return section;
}

QJsonObject currentLineSectionObject(const gt::model::Element& element, bool cableSection) {
    QJsonObject section;
    QString unusedError;
    if (!element.sectionName.trimmed().isEmpty()) {
        if (cableSection && gt::sections::findCableSection(element.sectionName, &section, &unusedError)) {
            return section;
        }
        if (!cableSection && gt::sections::findCircularTubeSection(element.sectionName, &section, &unusedError)) {
            return section;
        }
    }
    section.insert(QStringLiteral("name"), element.sectionName.trimmed());
    section.insert(QStringLiteral("elasticModulus_Pa"), element.elasticModulus);
    section.insert(QStringLiteral("area_m2"), element.area);
    section.insert(QStringLiteral("density_kg_per_m3"), element.density);
    return section;
}

bool isCableLike(const gt::model::Element& element) {
    return gt::model::isCableRole(element.role);
}

int sectionAreaChangeDirection(double oldArea, double newArea) {
    if (!std::isfinite(oldArea) || !std::isfinite(newArea) || oldArea <= 0.0 || newArea <= 0.0) {
        return 0;
    }
    const double tolerance = std::max(1.0e-12, std::abs(oldArea) * 1.0e-9);
    if (newArea > oldArea + tolerance) {
        return 1;
    }
    if (newArea < oldArea - tolerance) {
        return -1;
    }
    return 0;
}

double sectionArea(const QJsonObject& section, double fallbackArea) {
    const double area = section.value(QStringLiteral("area_m2")).toDouble(fallbackArea);
    return std::isfinite(area) && area > 0.0 ? area : fallbackArea;
}

struct SectionSymmetryGroups {
    std::vector<std::vector<int>> beamGroups;
    std::vector<std::vector<int>> lineGroups;
    double tolerance = 0.0;
    bool mirrorX = false;
    bool mirrorY = false;
};

QString pointKey(const Vector3& point, double tolerance) {
    const double scale = tolerance > 0.0 ? tolerance : 1.0e-8;
    return QStringLiteral("%1:%2:%3")
        .arg(std::llround(point.x() / scale))
        .arg(std::llround(point.y() / scale))
        .arg(std::llround(point.z() / scale));
}

QString edgeKey(const Vector3& a, const Vector3& b, double tolerance) {
    const QString first = pointKey(a, tolerance);
    const QString second = pointKey(b, tolerance);
    return first <= second
               ? QStringLiteral("%1|%2").arg(first, second)
               : QStringLiteral("%1|%2").arg(second, first);
}

std::vector<std::vector<int>> connectedComponents(
    const std::vector<int>& ids,
    const std::vector<std::pair<int, int>>& links) {
    std::unordered_map<int, int> indexOf;
    indexOf.reserve(ids.size());
    for (int index = 0; index < static_cast<int>(ids.size()); ++index) {
        indexOf[ids[static_cast<std::size_t>(index)]] = index;
    }
    std::vector<int> parent(ids.size());
    for (int index = 0; index < static_cast<int>(parent.size()); ++index) {
        parent[static_cast<std::size_t>(index)] = index;
    }
    auto findRoot = [&](int value) {
        int root = value;
        while (parent[static_cast<std::size_t>(root)] != root) {
            root = parent[static_cast<std::size_t>(root)];
        }
        while (parent[static_cast<std::size_t>(value)] != value) {
            const int next = parent[static_cast<std::size_t>(value)];
            parent[static_cast<std::size_t>(value)] = root;
            value = next;
        }
        return root;
    };
    auto unite = [&](int a, int b) {
        const auto aIt = indexOf.find(a);
        const auto bIt = indexOf.find(b);
        if (aIt == indexOf.end() || bIt == indexOf.end()) {
            return;
        }
        const int rootA = findRoot(aIt->second);
        const int rootB = findRoot(bIt->second);
        if (rootA != rootB) {
            parent[static_cast<std::size_t>(rootB)] = rootA;
        }
    };
    for (const auto& link : links) {
        unite(link.first, link.second);
    }
    std::map<int, std::vector<int>> byRoot;
    for (int id : ids) {
        const int root = findRoot(indexOf[id]);
        byRoot[root].push_back(id);
    }
    std::vector<std::vector<int>> groups;
    for (auto& entry : byRoot) {
        if (entry.second.size() > 1) {
            std::sort(entry.second.begin(), entry.second.end());
            groups.push_back(std::move(entry.second));
        }
    }
    std::sort(groups.begin(), groups.end(), [](const std::vector<int>& a, const std::vector<int>& b) {
        return !a.empty() && !b.empty() ? a.front() < b.front() : a.size() < b.size();
    });
    return groups;
}

SectionSymmetryGroups detectSectionSymmetryGroups(const gt::model::GuiModel& model,
                                                  const std::vector<int>& beamIds,
                                                  const std::vector<int>& lineIds,
                                                  double requestedTolerance) {
    SectionSymmetryGroups result;
    bool hasPoint = false;
    Vector3 minPoint = Vector3::Zero();
    Vector3 maxPoint = Vector3::Zero();
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (!subnode.active) {
                continue;
            }
            const Vector3 point = subnode.preciseLocalCoord;
            if (!hasPoint) {
                minPoint = point;
                maxPoint = point;
                hasPoint = true;
            } else {
                minPoint = minPoint.cwiseMin(point);
                maxPoint = maxPoint.cwiseMax(point);
            }
        }
    }
    if (!hasPoint) {
        return result;
    }
    const double diagonal = (maxPoint - minPoint).norm();
    result.tolerance = requestedTolerance > 0.0
                           ? requestedTolerance
                           : std::max(1.0e-8, diagonal * 1.0e-6);
    const double centerX = 0.5 * (minPoint.x() + maxPoint.x());
    const double centerY = 0.5 * (minPoint.y() + maxPoint.y());

    auto beamPointPair = [&](const gt::model::BeamElement& beam, Vector3* a, Vector3* b) {
        const gt::model::Subnode* start = model.findSubnode(beam.startSubnodeId);
        const gt::model::Subnode* end = model.findSubnode(beam.endSubnodeId);
        if (start == nullptr || end == nullptr) {
            return false;
        }
        *a = start->preciseLocalCoord;
        *b = end->preciseLocalCoord;
        return true;
    };
    auto linePointPair = [&](const gt::model::Element& element, Vector3* a, Vector3* b) {
        if (element.subnodeIds.size() != 2) {
            return false;
        }
        const gt::model::Subnode* start = model.findSubnode(element.subnodeIds.front());
        const gt::model::Subnode* end = model.findSubnode(element.subnodeIds.back());
        if (start == nullptr || end == nullptr) {
            return false;
        }
        *a = start->preciseLocalCoord;
        *b = end->preciseLocalCoord;
        return true;
    };
    auto reflectX = [&](Vector3 point) {
        point.x() = 2.0 * centerX - point.x();
        return point;
    };
    auto reflectY = [&](Vector3 point) {
        point.y() = 2.0 * centerY - point.y();
        return point;
    };

    std::vector<int> validBeamIds;
    std::map<QString, int> beamByEdge;
    for (int beamId : beamIds) {
        const gt::model::BeamElement* beam = model.findBeamElement(beamId);
        Vector3 a;
        Vector3 b;
        if (beam == nullptr || !beam->enabled || !beamPointPair(*beam, &a, &b)) {
            continue;
        }
        validBeamIds.push_back(beamId);
        beamByEdge[edgeKey(a, b, result.tolerance)] = beamId;
    }
    std::vector<int> validLineIds;
    std::map<QString, int> cableLineByEdge;
    std::map<QString, int> tubeLineByEdge;
    for (int elementId : lineIds) {
        const gt::model::Element* element = model.findElement(elementId);
        Vector3 a;
        Vector3 b;
        if (element == nullptr || !gt::model::isLineElement(*element) || !linePointPair(*element, &a, &b)) {
            continue;
        }
        validLineIds.push_back(elementId);
        auto& map = isCableLike(*element) ? cableLineByEdge : tubeLineByEdge;
        map[edgeKey(a, b, result.tolerance)] = elementId;
    }

    auto collectLinks = [&](const auto& ids,
                            const auto& findPair,
                            const auto& byEdge,
                            bool useX,
                            bool* matchedAxis) {
        std::vector<std::pair<int, int>> links;
        int matched = 0;
        for (int id : ids) {
            Vector3 a;
            Vector3 b;
            if (!findPair(id, &a, &b)) {
                continue;
            }
            const QString mirroredKey = useX
                                            ? edgeKey(reflectX(a), reflectX(b), result.tolerance)
                                            : edgeKey(reflectY(a), reflectY(b), result.tolerance);
            const auto it = byEdge.find(mirroredKey);
            if (it == byEdge.end()) {
                continue;
            }
            const int mirrorId = it->second;
            if (mirrorId != id) {
                links.push_back({id, mirrorId});
                ++matched;
            }
        }
        if (matchedAxis != nullptr) {
            *matchedAxis = matched > 0;
        }
        return links;
    };

    auto findBeamPair = [&](int id, Vector3* a, Vector3* b) {
        const gt::model::BeamElement* beam = model.findBeamElement(id);
        return beam != nullptr && beamPointPair(*beam, a, b);
    };
    bool beamMirrorX = false;
    bool beamMirrorY = false;
    std::vector<std::pair<int, int>> beamLinks =
        collectLinks(validBeamIds, findBeamPair, beamByEdge, true, &beamMirrorX);
    std::vector<std::pair<int, int>> beamLinksY =
        collectLinks(validBeamIds, findBeamPair, beamByEdge, false, &beamMirrorY);
    beamLinks.insert(beamLinks.end(), beamLinksY.begin(), beamLinksY.end());
    result.beamGroups = connectedComponents(validBeamIds, beamLinks);

    std::vector<std::pair<int, int>> lineLinks;
    bool lineMirrorX = false;
    bool lineMirrorY = false;
    auto collectLineLinksFor = [&](const std::map<QString, int>& byEdge,
                                   bool useX,
                                   bool* matchedAxis) {
        std::vector<int> scopedIds;
        scopedIds.reserve(byEdge.size());
        for (const auto& entry : byEdge) {
            scopedIds.push_back(entry.second);
        }
        auto findLinePair = [&](int id, Vector3* a, Vector3* b) {
            const gt::model::Element* element = model.findElement(id);
            return element != nullptr && linePointPair(*element, a, b);
        };
        return collectLinks(scopedIds, findLinePair, byEdge, useX, matchedAxis);
    };
    bool cableMirrorX = false;
    bool cableMirrorY = false;
    bool tubeMirrorX = false;
    bool tubeMirrorY = false;
    std::vector<std::pair<int, int>> cableLinksX = collectLineLinksFor(cableLineByEdge, true, &cableMirrorX);
    std::vector<std::pair<int, int>> cableLinksY = collectLineLinksFor(cableLineByEdge, false, &cableMirrorY);
    std::vector<std::pair<int, int>> tubeLinksX = collectLineLinksFor(tubeLineByEdge, true, &tubeMirrorX);
    std::vector<std::pair<int, int>> tubeLinksY = collectLineLinksFor(tubeLineByEdge, false, &tubeMirrorY);
    lineMirrorX = cableMirrorX || tubeMirrorX;
    lineMirrorY = cableMirrorY || tubeMirrorY;
    lineLinks.insert(lineLinks.end(), cableLinksX.begin(), cableLinksX.end());
    lineLinks.insert(lineLinks.end(), cableLinksY.begin(), cableLinksY.end());
    lineLinks.insert(lineLinks.end(), tubeLinksX.begin(), tubeLinksX.end());
    lineLinks.insert(lineLinks.end(), tubeLinksY.begin(), tubeLinksY.end());
    result.lineGroups = connectedComponents(validLineIds, lineLinks);
    result.mirrorX = beamMirrorX || lineMirrorX;
    result.mirrorY = beamMirrorY || lineMirrorY;
    return result;
}

bool normalizeCurrentSectionsBySymmetry(gt::model::GuiModel& model,
                                        const SectionSymmetryGroups& groups,
                                        QString* errorMessage = nullptr) {
    for (const std::vector<int>& group : groups.beamGroups) {
        const gt::model::BeamElement* selected = nullptr;
        QJsonObject selectedSection;
        double selectedArea = -std::numeric_limits<double>::infinity();
        for (int beamId : group) {
            const gt::model::BeamElement* beam = model.findBeamElement(beamId);
            if (beam == nullptr || !beam->enabled) {
                continue;
            }
            const QJsonObject section = currentBeamSectionObject(*beam);
            const double area = sectionArea(section, beam->area);
            if (area > selectedArea) {
                selectedArea = area;
                selected = beam;
                selectedSection = section;
            }
        }
        if (selected == nullptr || selectedSection.isEmpty()) {
            continue;
        }
        for (int beamId : group) {
            const gt::model::BeamElement* beam = model.findBeamElement(beamId);
            if (beam == nullptr || !beam->enabled) {
                continue;
            }
            const bool alreadyMatched =
                std::abs(beam->area - sectionArea(selectedSection, beam->area)) <= 1.0e-12
                && std::abs(beam->inertiaY - selectedSection.value(QStringLiteral("Iy_m4")).toDouble(beam->inertiaY)) <= 1.0e-16
                && std::abs(beam->inertiaZ - selectedSection.value(QStringLiteral("Iz_m4")).toDouble(beam->inertiaZ)) <= 1.0e-16;
            if (!alreadyMatched) {
                applyBeamSection(model, beamId, selectedSection);
            }
        }
    }

    for (const std::vector<int>& group : groups.lineGroups) {
        const gt::model::Element* selected = nullptr;
        QJsonObject selectedSection;
        bool selectedCableSection = false;
        double selectedArea = -std::numeric_limits<double>::infinity();
        for (int elementId : group) {
            const gt::model::Element* element = model.findElement(elementId);
            if (element == nullptr || !gt::model::isLineElement(*element)) {
                continue;
            }
            const bool cableSection = isCableLike(*element);
            const QJsonObject section = currentLineSectionObject(*element, cableSection);
            const double area = sectionArea(section, element->area);
            if (area > selectedArea) {
                selectedArea = area;
                selected = element;
                selectedSection = section;
                selectedCableSection = cableSection;
            }
        }
        if (selected == nullptr || selectedSection.isEmpty()) {
            continue;
        }
        for (int elementId : group) {
            const gt::model::Element* element = model.findElement(elementId);
            if (element == nullptr || !gt::model::isLineElement(*element)) {
                continue;
            }
            const bool cableSection = isCableLike(*element);
            if (cableSection != selectedCableSection) {
                continue;
            }
            const bool alreadyMatched =
                std::abs(element->area - sectionArea(selectedSection, element->area)) <= 1.0e-12;
            if (!alreadyMatched) {
                if (!applyLineSectionPreservingCurrentType1Strain(model,
                                                                  elementId,
                                                                  selectedSection,
                                                                  cableSection,
                                                                  errorMessage)) {
                    return false;
                }
            }
        }
    }
    return true;
}

QString currentBeamSectionName(const gt::model::BeamElement& beam) {
    return beam.sectionName.trimmed();
}

QString currentLineSectionName(const gt::model::Element& element) {
    return element.sectionName.trimmed();
}


SectionOptimizationService::MonitorElementStress monitorElementFromAction(
    const SectionOptimizationService::ApplyAction& action) {
    SectionOptimizationService::MonitorElementStress item;
    item.targetKind = action.targetKind;
    item.targetId = action.targetId;
    item.sectionName = action.sectionName;
    item.demandForce = action.demandForce;
    item.demandMoment = action.demandMoment;
    item.utilization = action.utilization;
    item.changed = action.changed;
    item.sectionAreaChange = action.sectionAreaChange;
    return item;
}

SectionOptimizationService::MonitorIterationStats monitorStatsFromElements(
    int iterationIndex,
    const std::vector<SectionOptimizationService::MonitorElementStress>& elements) {
    SectionOptimizationService::MonitorIterationStats stats;
    stats.iteration = iterationIndex;
    stats.totalCount = static_cast<int>(elements.size());
    double utilizationSum = 0.0;
    int finiteUtilizationCount = 0;
    for (const SectionOptimizationService::MonitorElementStress& item : elements) {
        if (item.targetKind == QStringLiteral("beam")) {
            ++stats.beamCount;
            if (item.changed) {
                ++stats.beamChangedCount;
            }
        } else if (item.targetKind == QStringLiteral("line")) {
            ++stats.lineCount;
            if (item.changed) {
                ++stats.lineChangedCount;
            }
        }
        if (item.changed) {
            ++stats.changedCount;
        }
        if (item.sectionAreaChange > 0) {
            ++stats.increasedSectionCount;
        } else if (item.sectionAreaChange < 0) {
            ++stats.decreasedSectionCount;
        }
        if (std::isfinite(item.utilization)) {
            stats.maxUtilization = std::max(stats.maxUtilization, item.utilization);
            utilizationSum += item.utilization;
            ++finiteUtilizationCount;
        }
    }
    stats.unchangedCount = stats.totalCount - stats.changedCount;
    stats.meanUtilization = finiteUtilizationCount > 0
                                ? utilizationSum / static_cast<double>(finiteUtilizationCount)
                                : 0.0;
    return stats;
}

void emitMonitorSnapshot(const SectionOptimizationService::MonitorCallback& callback,
                         SectionOptimizationService::MonitorSnapshot snapshot) {
    if (callback) {
        callback(snapshot);
    }
}

bool sectionOptimizationStopRequested(
    const SectionOptimizationService::StopRequestedCallback& callback) {
    return callback && callback();
}

// —— 截面属性 ——
// 钢管/杆/梁截面的校核属性。库截面带 json（写回模型用），非库截面 json 为空。
struct SteelSection {
    QString name;
    QJsonObject json;
    double area = 0.0;
    double sectionModulus = 0.0;
    double gyrationRadius = 0.0;
    double outerDiameter = 0.0;
    double wallThickness = 0.0;
    double elasticModulus = 2.06e11;
    double massPerLength = 0.0;
};

struct CableSection {
    QString name;
    QJsonObject json;
    double area = 0.0;
    double breakingForce = 0.0;
    double massPerLength = 0.0;
};

SteelSection steelSectionFromLibraryItem(const QJsonObject& item) {
    SteelSection section;
    section.name = item.value(QStringLiteral("name")).toString().trimmed();
    section.json = item;
    section.area = item.value(QStringLiteral("area_m2")).toDouble();
    section.sectionModulus = item.value(QStringLiteral("sectionModulus_m3")).toDouble();
    section.gyrationRadius = item.value(QStringLiteral("radiusOfGyration_m")).toDouble();
    section.outerDiameter = item.value(QStringLiteral("outerDiameter_m"))
                                .toDouble(item.value(QStringLiteral("outerDiameterMm")).toDouble() * 1.0e-3);
    section.wallThickness = item.value(QStringLiteral("thickness_m"))
                                .toDouble(item.value(QStringLiteral("thicknessMm")).toDouble() * 1.0e-3);
    section.elasticModulus = item.value(QStringLiteral("elasticModulus_Pa")).toDouble(2.06e11);
    section.massPerLength =
        item.value(QStringLiteral("massPerLength_kg_per_m")).toDouble(7850.0 * section.area);
    return section;
}

CableSection cableSectionFromLibraryItem(const QJsonObject& item) {
    CableSection section;
    section.name = item.value(QStringLiteral("name")).toString().trimmed();
    section.json = item;
    section.area = item.value(QStringLiteral("area_m2")).toDouble();
    section.breakingForce = item.value(QStringLiteral("breakingForce_N")).toDouble();
    section.massPerLength = item.value(QStringLiteral("massPerLength_kg_per_m")).toDouble(7850.0 * section.area);
    return section;
}

// 非库截面：A、I 取模型值（与分析一致），极限纤维距离及圆管 D、t 取截面参数几何。
// 旧实现用 W = I/i，对圆管偏大约 41%（I/i = √2·W），属于不安全的近似。
SteelSection steelSectionFromProperties(const QString& name,
                                        double area,
                                        double inertiaY,
                                        double inertiaZ,
                                        double elasticModulus,
                                        const QJsonObject& sectionParameters) {
    SteelSection section;
    section.name = name.trimmed();
    section.elasticModulus = elasticModulus > kEpsilon ? elasticModulus : 2.06e11;
    gt::sections::SectionGeometry geometry;
    if (!sectionParameters.isEmpty()) {
        geometry = gt::sections::computeSectionGeometry(sectionParameters);
    }
    section.area = area > kEpsilon ? area : (geometry.valid ? geometry.area : 0.0);
    double iy = std::abs(inertiaY);
    double iz = std::abs(inertiaZ);
    if (!(iy > kEpsilon) && !(iz > kEpsilon) && geometry.valid) {
        iy = geometry.inertiaY;
        iz = geometry.inertiaZ;
    }
    const double minInertia = (iy > kEpsilon && iz > kEpsilon) ? std::min(iy, iz) : std::max(iy, iz);
    if (section.area > kEpsilon && minInertia > kEpsilon) {
        section.gyrationRadius = std::sqrt(minInertia / section.area);
    }
    if (geometry.valid && geometry.extremeY > kEpsilon && geometry.extremeZ > kEpsilon) {
        // 合成弯矩按两主轴中较小的截面模量校核（圆管两者相等）。
        double modulus = std::numeric_limits<double>::infinity();
        if (iy > kEpsilon) {
            modulus = std::min(modulus, iy / geometry.extremeZ);
        }
        if (iz > kEpsilon) {
            modulus = std::min(modulus, iz / geometry.extremeY);
        }
        section.sectionModulus = std::isfinite(modulus) ? modulus : 0.0;
        if (geometry.round && geometry.innerDiameter > kEpsilon
            && geometry.outerDiameter > geometry.innerDiameter) {
            section.outerDiameter = geometry.outerDiameter;
            section.wallThickness = 0.5 * (geometry.outerDiameter - geometry.innerDiameter);
        }
    } else if (section.gyrationRadius > kEpsilon) {
        // 无截面几何：按实心圆 c = 2i 估算 W = I/(2i)，比薄壁圆管真实值小约 30%，偏安全。
        section.sectionModulus = minInertia / (2.0 * section.gyrationRadius);
    }
    section.massPerLength = 7850.0 * section.area;
    return section;
}

double jsonNumber(const QJsonObject& object, const QString& key, double fallback) {
    const QJsonValue value = object.value(key);
    if (value.isDouble()) {
        return value.toDouble(fallback);
    }
    if (value.isString()) {
        bool ok = false;
        const double parsed = value.toString().toDouble(&ok);
        if (ok) {
            return parsed;
        }
    }
    return fallback;
}

bool itemMatchesKeyword(const QJsonObject& item, const QString& keyword) {
    const QString needle = keyword.trimmed();
    if (needle.isEmpty()) {
        return true;
    }
    QStringList parts{item.value(QStringLiteral("name")).toString()};
    for (const QJsonValue& tag : item.value(QStringLiteral("tags")).toArray()) {
        parts.push_back(tag.toString());
    }
    return parts.join(QLatin1Char(' ')).contains(needle, Qt::CaseInsensitive);
}

// 一次运行内复用的截面库：候选按单位长度质量升序（选型取第一个满足者即最轻），
// 名称表覆盖全库用于识别模型当前截面。旧实现每根构件每次选型都重新读库文件。
struct SectionLibraryCache {
    std::vector<SteelSection> tubeCandidates;
    std::vector<CableSection> cableCandidates;
    QHash<QString, SteelSection> tubeByName;
    QHash<QString, CableSection> cableByName;
    std::vector<std::pair<double, double>> cableBreakingStressByArea; // (A, Ftk/A)，A 升序
    double maxSlenderness = 0.0; // tubeFilters.maxSlenderness：用户指定的硬性长细比上限
};

SectionLibraryCache buildSectionLibraryCache(const SectionOptimizationService::Options& options) {
    SectionLibraryCache cache;
    const QJsonObject& tubeFilters = options.tubeFilters;
    const QString tubeKeyword = tubeFilters.value(QStringLiteral("keyword")).toString(options.beamLibraryKeyword);
    const double minOuterDiameter = jsonNumber(tubeFilters, QStringLiteral("minOuterDiameter"), 0.0);
    const double maxOuterDiameter =
        jsonNumber(tubeFilters, QStringLiteral("maxOuterDiameter"), std::numeric_limits<double>::infinity());
    const double minThickness = jsonNumber(tubeFilters, QStringLiteral("minThickness"), 0.0);
    const double maxThickness =
        jsonNumber(tubeFilters, QStringLiteral("maxThickness"), std::numeric_limits<double>::infinity());
    const double minTubeArea = jsonNumber(tubeFilters, QStringLiteral("minArea"), 0.0);
    const double minSectionModulus = jsonNumber(tubeFilters, QStringLiteral("minSectionModulus"), 0.0);
    cache.maxSlenderness = jsonNumber(tubeFilters, QStringLiteral("maxSlenderness"), 0.0);
    for (const QJsonValue& value : gt::sections::circularTubeLibraryItems()) {
        const QJsonObject item = value.toObject();
        const SteelSection section = steelSectionFromLibraryItem(item);
        if (section.name.isEmpty() || !(section.area > kEpsilon)) {
            continue;
        }
        cache.tubeByName.insert(section.name.toLower(), section);
        const double outerDiameterMm = item.value(QStringLiteral("outerDiameterMm")).toDouble();
        const double thicknessMm = item.value(QStringLiteral("thicknessMm")).toDouble();
        if (!itemMatchesKeyword(item, tubeKeyword)
            || outerDiameterMm < minOuterDiameter || outerDiameterMm > maxOuterDiameter
            || thicknessMm < minThickness || thicknessMm > maxThickness
            || section.area < minTubeArea || section.sectionModulus < minSectionModulus) {
            continue;
        }
        cache.tubeCandidates.push_back(section);
    }
    std::stable_sort(cache.tubeCandidates.begin(), cache.tubeCandidates.end(),
                     [](const SteelSection& a, const SteelSection& b) {
                         if (std::abs(a.massPerLength - b.massPerLength) > 1.0e-9) {
                             return a.massPerLength < b.massPerLength;
                         }
                         return a.outerDiameter < b.outerDiameter;
                     });

    const QJsonObject& cableFilters = options.cableFilters;
    const QString cableKeyword = cableFilters.value(QStringLiteral("keyword")).toString(options.lineLibraryKeyword);
    const double minDiameter = jsonNumber(cableFilters, QStringLiteral("minDiameter"), 0.0);
    const double maxDiameter =
        jsonNumber(cableFilters, QStringLiteral("maxDiameter"), std::numeric_limits<double>::infinity());
    const double minCableArea = jsonNumber(cableFilters, QStringLiteral("minArea"), 0.0);
    const double minBreakingForce = jsonNumber(cableFilters, QStringLiteral("minBreakingForce"), 0.0);
    for (const QJsonValue& value : gt::sections::cableLibraryItems()) {
        const QJsonObject item = value.toObject();
        const CableSection section = cableSectionFromLibraryItem(item);
        if (section.name.isEmpty() || !(section.area > kEpsilon)) {
            continue;
        }
        cache.cableByName.insert(section.name.toLower(), section);
        if (section.breakingForce > kEpsilon) {
            cache.cableBreakingStressByArea.emplace_back(section.area, section.breakingForce / section.area);
        }
        const double diameterMm = item.value(QStringLiteral("nominalDiameterMm")).toDouble();
        if (!itemMatchesKeyword(item, cableKeyword)
            || diameterMm < minDiameter || diameterMm > maxDiameter
            || section.area < minCableArea || section.breakingForce < minBreakingForce) {
            continue;
        }
        cache.cableCandidates.push_back(section);
    }
    std::stable_sort(cache.cableCandidates.begin(), cache.cableCandidates.end(),
                     [](const CableSection& a, const CableSection& b) {
                         if (std::abs(a.massPerLength - b.massPerLength) > 1.0e-9) {
                             return a.massPerLength < b.massPerLength;
                         }
                         return a.breakingForce < b.breakingForce;
                     });
    std::sort(cache.cableBreakingStressByArea.begin(), cache.cableBreakingStressByArea.end());
    return cache;
}

SteelSection currentBeamSteelSection(const gt::model::BeamElement& beam, const SectionLibraryCache& library) {
    const QString name = beam.sectionName.trimmed();
    if (!name.isEmpty()) {
        const auto it = library.tubeByName.constFind(name.toLower());
        if (it != library.tubeByName.constEnd()) {
            return it.value();
        }
    }
    return steelSectionFromProperties(name, beam.area, beam.inertiaY, beam.inertiaZ,
                                      beam.elasticModulus, beam.sectionParameters);
}

SteelSection currentStrutSteelSection(const gt::model::Element& element, const SectionLibraryCache& library) {
    const QString name = element.sectionName.trimmed();
    if (!name.isEmpty()) {
        const auto it = library.tubeByName.constFind(name.toLower());
        if (it != library.tubeByName.constEnd()) {
            return it.value();
        }
    }
    return steelSectionFromProperties(name, element.area, 0.0, 0.0,
                                      element.elasticModulus, element.sectionParameters);
}

// 库外索按面积最接近的库内索的破断应力估算 Ftk；旧实现退回 N/(A·[σ]) 与库内索的
// 破断力判据不一致，导致首轮方向判断（增大/减小）出错。
CableSection currentCableSection(const gt::model::Element& element, const SectionLibraryCache& library) {
    const QString name = element.sectionName.trimmed();
    if (!name.isEmpty()) {
        const auto it = library.cableByName.constFind(name.toLower());
        if (it != library.cableByName.constEnd()) {
            return it.value();
        }
    }
    CableSection section;
    section.name = name;
    section.area = element.area > kEpsilon ? element.area : 0.0;
    double breakingStress = kDefaultCableBreakingStress;
    double bestDistance = std::numeric_limits<double>::infinity();
    for (const auto& entry : library.cableBreakingStressByArea) {
        const double distance = std::abs(std::log(std::max(entry.first, kEpsilon) / std::max(section.area, kEpsilon)));
        if (distance < bestDistance) {
            bestDistance = distance;
            breakingStress = entry.second;
        }
    }
    section.breakingForce = section.area * breakingStress;
    section.massPerLength = (element.density > 0.0 ? element.density : 7850.0) * section.area;
    return section;
}

// —— 构件计算长度 ——
// 梁被细分成多段单元时（如膜加密拆分边梁），长细比必须按节点间整根构件计算，
// 否则 λ 被低估为 1/n。中间节点满足：只连两根梁、无其它单元/约束、不是多子节点的真实节点、
// 折角 ≤ kMemberChainMaxKinkDegrees，则视为无侧向支撑，沿链合并长度。
std::unordered_map<int, double> beamMemberLengths(const gt::model::GuiModel& model,
                                                  const std::vector<int>& beamIds) {
    std::unordered_map<int, std::vector<int>> beamsAtSubnode;
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (!beam.enabled) {
            continue;
        }
        beamsAtSubnode[beam.startSubnodeId].push_back(beam.id);
        beamsAtSubnode[beam.endSubnodeId].push_back(beam.id);
    }
    std::unordered_set<int> bracedSubnodes;
    for (const gt::model::Element& element : model.elements()) {
        bracedSubnodes.insert(element.subnodeIds.begin(), element.subnodeIds.end());
    }
    for (const gt::model::Constraint& constraint : model.constraints()) {
        bracedSubnodes.insert(constraint.subnodeIds.begin(), constraint.subnodeIds.end());
    }
    auto passThroughNeighbor = [&](int subnodeId, int fromBeamId) -> int {
        if (bracedSubnodes.count(subnodeId) > 0) {
            return 0;
        }
        const auto it = beamsAtSubnode.find(subnodeId);
        if (it == beamsAtSubnode.end() || it->second.size() != 2) {
            return 0;
        }
        const gt::model::GeneralizedNode* owner =
            model.findGeneralizedNode(model.ownerNodeIdForSubnode(subnodeId));
        if (owner == nullptr || owner->subnodes.size() > 1) {
            return 0;
        }
        return it->second[0] == fromBeamId ? it->second[1] : it->second[0];
    };
    auto endpoints = [&](const gt::model::BeamElement& beam, Vector3* a, Vector3* b) {
        const gt::model::Subnode* start = model.findSubnode(beam.startSubnodeId);
        const gt::model::Subnode* end = model.findSubnode(beam.endSubnodeId);
        if (start == nullptr || end == nullptr) {
            return false;
        }
        *a = start->preciseLocalCoord;
        *b = end->preciseLocalCoord;
        return true;
    };
    const double minCos = std::cos(kMemberChainMaxKinkDegrees * 3.14159265358979323846 / 180.0);

    std::unordered_map<int, double> lengths;
    lengths.reserve(beamIds.size());
    for (int beamId : beamIds) {
        const gt::model::BeamElement* beam = model.findBeamElement(beamId);
        Vector3 a;
        Vector3 b;
        if (beam == nullptr || !endpoints(*beam, &a, &b)) {
            continue;
        }
        double total = (b - a).norm();
        std::unordered_set<int> visited{beamId};
        for (int side = 0; side < 2; ++side) {
            int currentBeamId = beamId;
            int nodeId = side == 0 ? beam->startSubnodeId : beam->endSubnodeId;
            // 沿行进方向的单位向量（离开当前梁、穿过 nodeId）。
            Vector3 direction = side == 0 ? (a - b) : (b - a);
            if (direction.norm() <= kEpsilon) {
                continue;
            }
            direction.normalize();
            while (true) {
                const int nextBeamId = passThroughNeighbor(nodeId, currentBeamId);
                if (nextBeamId <= 0 || visited.count(nextBeamId) > 0) {
                    break;
                }
                const gt::model::BeamElement* next = model.findBeamElement(nextBeamId);
                Vector3 nextA;
                Vector3 nextB;
                if (next == nullptr || !endpoints(*next, &nextA, &nextB)) {
                    break;
                }
                const bool startsHere = next->startSubnodeId == nodeId;
                Vector3 nextDirection = startsHere ? (nextB - nextA) : (nextA - nextB);
                const double nextLength = nextDirection.norm();
                if (nextLength <= kEpsilon) {
                    break;
                }
                nextDirection /= nextLength;
                if (direction.dot(nextDirection) < minCos) {
                    break;
                }
                total += nextLength;
                visited.insert(nextBeamId);
                currentBeamId = nextBeamId;
                nodeId = startsHere ? next->endSubnodeId : next->startSubnodeId;
                direction = nextDirection;
            }
        }
        lengths.emplace(beamId, total);
    }
    return lengths;
}

// —— 构件校核 ——
struct MemberEvaluation {
    double utilization = 0.0;
    int governingCase = -1;
    DesignCheckDetail detail;
};

struct SteelMemberContext {
    double length = 0.0;
    double effectiveLengthFactor = 1.0;
    double designStrength = 0.0;
    double maxSlenderness = 0.0; // 用户指定的硬性上限（tubeFilters.maxSlenderness），<=0 忽略
};

DesignMemberCheck makeMemberCheck(const SteelSection& section,
                                  const SteelMemberContext& context,
                                  double axial,
                                  double moment,
                                  double demandScale) {
    DesignMemberCheck check;
    if (axial >= 0.0) {
        check.axialTension = axial * demandScale;
    } else {
        check.axialCompression = -axial * demandScale;
    }
    check.bendingMoment = std::abs(moment) * demandScale;
    check.area = section.area;
    check.sectionModulus = section.sectionModulus;
    check.gyrationRadius = section.gyrationRadius;
    check.length = context.length;
    check.effectiveLengthFactor = context.effectiveLengthFactor;
    check.designStrength = context.designStrength;
    check.elasticModulus = section.elasticModulus;
    check.outerDiameter = section.outerDiameter;
    check.wallThickness = section.wallThickness;
    return check;
}

// 名义应力比（none）沿用历史包络：各工况最大 |N| 与最大 M 叠加；
// 规范校核逐工况计算，取利用率最大的工况为控制工况。
MemberEvaluation evaluateSteelMember(const SteelSection& section,
                                     const std::vector<CaseDemand>& cases,
                                     const SteelMemberContext& context,
                                     const DesignCodeParameters& code,
                                     double demandScale) {
    MemberEvaluation evaluation;
    if (!designCodeActive(code)) {
        double axial = 0.0;
        for (int index = 0; index < static_cast<int>(cases.size()); ++index) {
            const double magnitude = std::abs(cases[static_cast<std::size_t>(index)].axial);
            if (evaluation.governingCase < 0 || magnitude > axial) {
                axial = magnitude;
                evaluation.governingCase = index;
            }
        }
        evaluation.detail = evaluateDesignMember(
            code, makeMemberCheck(section, context, axial, maxMoment(cases), demandScale));
        evaluation.utilization = evaluation.detail.utilization;
    } else {
        for (int index = 0; index < static_cast<int>(cases.size()); ++index) {
            const CaseDemand& demand = cases[static_cast<std::size_t>(index)];
            const DesignCheckDetail detail = evaluateDesignMember(
                code, makeMemberCheck(section, context, demand.axial, demand.moment, demandScale));
            if (evaluation.governingCase < 0 || detail.utilization > evaluation.utilization) {
                evaluation.detail = detail;
                evaluation.utilization = detail.utilization;
                evaluation.governingCase = index;
            }
        }
    }
    if (context.maxSlenderness > kEpsilon && section.gyrationRadius > kEpsilon) {
        const double slenderness = context.effectiveLengthFactor * context.length / section.gyrationRadius;
        const double ratio = slenderness / context.maxSlenderness;
        if (ratio > 1.0 && ratio > evaluation.utilization) {
            evaluation.utilization = ratio;
            evaluation.detail.utilization = ratio;
            evaluation.detail.governing = QStringLiteral("slenderness");
            evaluation.detail.slenderness = slenderness;
            evaluation.detail.slendernessLimit = context.maxSlenderness;
        }
    }
    return evaluation;
}

// 索：JGJ 257 γR·N/Ftk（γR 即 cableSafetyFactor），只计拉力。
MemberEvaluation evaluateCableMember(double breakingForce,
                                     const std::vector<CaseDemand>& cases,
                                     double resistanceFactor,
                                     double demandScale) {
    MemberEvaluation evaluation;
    evaluation.detail.governing = QStringLiteral("cable_breaking");
    for (int index = 0; index < static_cast<int>(cases.size()); ++index) {
        const double tension = std::max(0.0, cases[static_cast<std::size_t>(index)].axial) * demandScale;
        const double utilization =
            breakingForce > kEpsilon ? tension * resistanceFactor / breakingForce : 0.0;
        if (evaluation.governingCase < 0 || utilization > evaluation.utilization) {
            evaluation.utilization = utilization;
            evaluation.governingCase = index;
        }
    }
    evaluation.detail.utilization = evaluation.utilization;
    evaluation.detail.strengthRatio = evaluation.utilization;
    return evaluation;
}

// 候选按质量升序逐一做完整规范校核，返回第一个满足 util ≤ target 的（最轻）；
// 无满足者时返回利用率最小的（最强）候选并标记 feasible=false。
// 旧实现按名义应力比排序再放大需求定点迭代 3 次：受压构件常低选或过选，
// 减小截面时被 φ 拦截后会一直锁死在大截面上。
struct SectionChoice {
    int index = -1;
    bool feasible = false;
    MemberEvaluation evaluation;
};

SectionChoice chooseSteelSection(const std::vector<SteelSection>& candidates,
                                 const std::vector<CaseDemand>& cases,
                                 const SteelMemberContext& context,
                                 const DesignCodeParameters& code,
                                 double demandScale,
                                 double targetUtilization) {
    SectionChoice strongest;
    for (int index = 0; index < static_cast<int>(candidates.size()); ++index) {
        const MemberEvaluation evaluation = evaluateSteelMember(
            candidates[static_cast<std::size_t>(index)], cases, context, code, demandScale);
        if (!std::isfinite(evaluation.utilization)) {
            continue;
        }
        if (evaluation.utilization <= targetUtilization + 1.0e-9) {
            return {index, true, evaluation};
        }
        if (strongest.index < 0 || evaluation.utilization < strongest.evaluation.utilization) {
            strongest = {index, false, evaluation};
        }
    }
    return strongest;
}

SectionChoice chooseCableSection(const std::vector<CableSection>& candidates,
                                 const std::vector<CaseDemand>& cases,
                                 double resistanceFactor,
                                 double demandScale,
                                 double targetUtilization) {
    SectionChoice strongest;
    for (int index = 0; index < static_cast<int>(candidates.size()); ++index) {
        const MemberEvaluation evaluation = evaluateCableMember(
            candidates[static_cast<std::size_t>(index)].breakingForce, cases, resistanceFactor, demandScale);
        if (!std::isfinite(evaluation.utilization)) {
            continue;
        }
        if (evaluation.utilization <= targetUtilization + 1.0e-9) {
            return {index, true, evaluation};
        }
        if (strongest.index < 0 || evaluation.utilization < strongest.evaluation.utilization) {
            strongest = {index, false, evaluation};
        }
    }
    return strongest;
}

void fillCheckFromEvaluation(MemberDesignCheck* check,
                             const MemberEvaluation& evaluation,
                             const std::vector<CaseDemand>& cases,
                             const std::vector<QString>& caseNames) {
    check->utilization = evaluation.utilization;
    check->governing = evaluation.detail.governing;
    check->slenderness = evaluation.detail.slenderness;
    check->slendernessLimit = evaluation.detail.slendernessLimit;
    check->phi = evaluation.detail.phi;
    check->diameterThicknessRatio = evaluation.detail.diameterThicknessRatio;
    check->diameterThicknessLimit = evaluation.detail.diameterThicknessLimit;
    check->designStrength = evaluation.detail.designStrength;
    check->gammaM = evaluation.detail.gammaM;
    if (evaluation.governingCase >= 0 && evaluation.governingCase < static_cast<int>(cases.size())) {
        const CaseDemand& demand = cases[static_cast<std::size_t>(evaluation.governingCase)];
        check->axialForce = demand.axial;
        check->bendingMoment = demand.moment;
        if (evaluation.governingCase < static_cast<int>(caseNames.size())) {
            check->governingLoadCase = caseNames[static_cast<std::size_t>(evaluation.governingCase)];
        }
    }
    check->passed = std::isfinite(check->utilization) && check->utilization <= 1.0 + 1.0e-9;
}

} // namespace

QJsonObject SectionOptimizationService::Result::toJson() const {
    QJsonObject object;
    object.insert(QStringLiteral("ok"), ok);
    object.insert(QStringLiteral("stopReason"), stopReason);
    object.insert(QStringLiteral("oscillationDetected"), oscillationDetected);
    object.insert(QStringLiteral("oscillationDetectedAtIteration"), oscillationDetectedAtIteration);
    object.insert(QStringLiteral("oscillationRepeatedIteration"), oscillationRepeatedIteration);
    object.insert(QStringLiteral("oscillationDetectionWindow"), oscillationDetectionWindow);
    object.insert(QStringLiteral("alternateIncreaseDecreaseUpdates"), alternateIncreaseDecreaseUpdates);
    object.insert(QStringLiteral("increaseTargetUtilization"), increaseTargetUtilization);
    object.insert(QStringLiteral("decreaseTargetUtilization"), decreaseTargetUtilization);
    object.insert(QStringLiteral("message"), message);
    QJsonArray iterationArray;
    for (const Iteration& iteration : iterations) {
        QJsonObject item;
        item.insert(QStringLiteral("index"), iteration.index);
        item.insert(QStringLiteral("analysisOk"), iteration.analysisOk);
        item.insert(QStringLiteral("message"), iteration.message);
        QJsonArray actionArray;
        for (const ApplyAction& action : iteration.actions) {
            actionArray.push_back(actionToJson(action));
        }
        item.insert(QStringLiteral("actions"), actionArray);
        iterationArray.push_back(item);
    }
    object.insert(QStringLiteral("iterations"), iterationArray);
    QJsonArray finalArray;
    for (const ApplyAction& action : finalActions) {
        finalArray.push_back(actionToJson(action));
    }
    object.insert(QStringLiteral("finalActions"), finalArray);

    // 验算结论：不通过的构件全部列出，其余按利用率从高到低补足到 kMaxListed 条。
    constexpr int kMaxListed = 100;
    QJsonObject design;
    design.insert(QStringLiteral("designSatisfied"), designSatisfied);
    design.insert(QStringLiteral("finalVerificationAnalyzed"), finalVerificationAnalyzed);
    design.insert(QStringLiteral("memberCount"), static_cast<int>(designChecks.size()));
    design.insert(QStringLiteral("failedMemberCount"), failedMemberCount);
    design.insert(QStringLiteral("capacityExceededCount"), capacityExceededCount);
    design.insert(QStringLiteral("slackCableCount"), slackCableCount);
    design.insert(QStringLiteral("maxUtilization"), maxDesignUtilization);
    std::vector<const MemberDesignCheck*> ordered;
    ordered.reserve(designChecks.size());
    for (const MemberDesignCheck& check : designChecks) {
        ordered.push_back(&check);
    }
    std::stable_sort(ordered.begin(), ordered.end(), [](const MemberDesignCheck* a, const MemberDesignCheck* b) {
        if (a->passed != b->passed) {
            return !a->passed;
        }
        return a->utilization > b->utilization;
    });
    QJsonArray checkArray;
    for (const MemberDesignCheck* check : ordered) {
        if (check->passed && checkArray.size() >= kMaxListed) {
            break;
        }
        checkArray.push_back(designCheckToJson(*check));
    }
    design.insert(QStringLiteral("checks"), checkArray);
    design.insert(QStringLiteral("checksTruncated"), checkArray.size() < static_cast<int>(designChecks.size()));
    object.insert(QStringLiteral("designCheck"), design);
    return object;
}

SectionOptimizationService::Result SectionOptimizationService::run(
    const gt::model::GuiModel& baselineModel,
    const Options& options,
    gt::model::GuiModel* optimizedModel) {
    Result result;
    gt::model::GuiModel workingModel = baselineModel;
    const int maxIterations = std::clamp(options.maxIterations, 1, 20);
    const bool detectOscillation = options.detectSectionOscillation;
    const int oscillationWindow = std::clamp(options.oscillationDetectionWindow, 2, 20);
    const bool alternateIncreaseDecreaseUpdates = false;
    result.oscillationDetectionWindow = oscillationWindow;
    result.alternateIncreaseDecreaseUpdates = alternateIncreaseDecreaseUpdates;
    const double conservatism = std::clamp(options.conservatism, 0.5, 3.0);
    const double targetUtilization = std::clamp(options.targetUtilization, 0.2, 1.5);
    const double decreaseTargetUtilization =
        std::clamp(targetUtilization - std::clamp(options.decreaseTargetUtilizationOffset, 0.0, 0.6),
                   0.2,
                   targetUtilization);
    result.increaseTargetUtilization = targetUtilization;
    result.decreaseTargetUtilization = decreaseTargetUtilization;
    const double beamAllowableStress = options.beamAllowableStress > 0.0 ? options.beamAllowableStress : 160.0e6;
    const double lineAllowableStress = options.lineAllowableStress > 0.0 ? options.lineAllowableStress : 160.0e6;
    const double cableSafetyFactor = options.cableSafetyFactor > 0.0 ? options.cableSafetyFactor : 2.0;
    DesignCodeParameters designCode;
    designCode.codeKey = options.designCode;
    designCode.effectiveLengthFactor =
        options.effectiveLengthFactor > 0.0 ? options.effectiveLengthFactor : 1.0;
    designCode.stabilityCurve =
        options.stabilityCurve.trimmed().isEmpty() ? QStringLiteral("b") : options.stabilityCurve;
    designCode.steelYieldStrength = options.steelYieldStrength;
    designCode.steelGrade = options.steelGrade.trimmed();
    designCode.compressionSlendernessLimit = options.compressionSlendernessLimit;
    designCode.tensionSlendernessLimit = options.tensionSlendernessLimit;
    designCode.checkLocalBuckling = options.checkLocalBuckling;
    const bool codeActive = designCodeActive(designCode);
    const double strutLengthFactor = designCode.effectiveLengthFactor;
    const double beamLengthFactor =
        options.beamEffectiveLengthFactor > 0.0 ? options.beamEffectiveLengthFactor : strutLengthFactor;

    std::vector<LoadCase> loadCases = options.loadCases;
    if (loadCases.empty()) {
        for (const gt::model::LoadGroup& group : baselineModel.loadGroups()) {
            LoadCase loadCase;
            loadCase.name = group.name.trimmed().isEmpty()
                                ? QStringLiteral("Load group %1").arg(group.id)
                                : group.name;
            loadCase.loadFactors.push_back({group.id, 1.0});
            loadCases.push_back(std::move(loadCase));
        }
    }
    std::vector<QString> caseNames;
    caseNames.reserve(loadCases.size());
    for (std::size_t index = 0; index < loadCases.size(); ++index) {
        const QString name = loadCases[index].name.trimmed();
        caseNames.push_back(name.isEmpty() ? QStringLiteral("工况 %1").arg(index + 1) : name);
    }

    const QString lineLibraryKind = options.lineLibraryKind.trimmed().toLower();
    auto lineUsesCableSection = [&lineLibraryKind](const gt::model::Element& element) {
        return lineLibraryKind == QStringLiteral("cable")
               || (lineLibraryKind != QStringLiteral("tube") && isCableLike(element));
    };

    std::vector<int> beamIds = options.beamElementIds;
    if (beamIds.empty() && options.optimizeBeams) {
        for (const gt::model::BeamElement& beam : baselineModel.beamElements()) {
            if (beam.enabled) {
                beamIds.push_back(beam.id);
            }
        }
    }
    std::vector<int> lineIds = options.lineElementIds;
    if (lineIds.empty() && options.optimizeLineElements) {
        // 自动收集时按库类型筛选，避免 "cable" 把杆配成索、"tube" 把索配成钢管。
        for (const gt::model::Element& element : baselineModel.elements()) {
            if (!gt::model::isLineElement(element)) {
                continue;
            }
            if ((lineLibraryKind == QStringLiteral("cable") && !isCableLike(element))
                || (lineLibraryKind == QStringLiteral("tube") && isCableLike(element))) {
                continue;
            }
            lineIds.push_back(element.id);
        }
    }

    if ((beamIds.empty() || !options.optimizeBeams) && (lineIds.empty() || !options.optimizeLineElements)) {
        result.message = QStringLiteral("No target beam or line elements for section optimization.");
        return result;
    }

    SectionSymmetryGroups symmetryGroups;
    if (options.enforceSymmetricSections) {
        std::vector<int> allBeamIds;
        allBeamIds.reserve(workingModel.beamElements().size());
        for (const gt::model::BeamElement& beam : workingModel.beamElements()) {
            if (beam.enabled) {
                allBeamIds.push_back(beam.id);
            }
        }
        std::vector<int> allLineIds;
        allLineIds.reserve(workingModel.elements().size());
        for (const gt::model::Element& element : workingModel.elements()) {
            if (gt::model::isLineElement(element)) {
                allLineIds.push_back(element.id);
            }
        }
        symmetryGroups =
            detectSectionSymmetryGroups(workingModel, allBeamIds, allLineIds, options.symmetryTolerance);
        QString symmetryError;
        if (!normalizeCurrentSectionsBySymmetry(workingModel, symmetryGroups, &symmetryError)) {
            result.message = symmetryError.trimmed().isEmpty()
                                 ? QStringLiteral("Failed to normalize symmetric sections before optimization.")
                                 : symmetryError;
            if (optimizedModel != nullptr) {
                *optimizedModel = workingModel;
            }
            return result;
        }
    }

    const SectionLibraryCache library = buildSectionLibraryCache(options);
    // 构件拓扑在选配过程中不变，计算长度只需求一次。
    const std::unordered_map<int, double> memberLengths =
        options.optimizeBeams ? beamMemberLengths(workingModel, beamIds) : std::unordered_map<int, double>();
    auto beamContext = [&](const gt::model::BeamElement& beam) {
        SteelMemberContext context;
        const auto it = memberLengths.find(beam.id);
        context.length = it != memberLengths.end() ? it->second : beamLength(workingModel, beam);
        context.effectiveLengthFactor = codeActive ? beamLengthFactor : 1.0;
        context.designStrength = beamAllowableStress;
        context.maxSlenderness = library.maxSlenderness;
        return context;
    };
    auto strutContext = [&](const gt::model::Element& element) {
        SteelMemberContext context;
        context.length = workingModel.sequenceLengthPrecise(element.subnodeIds);
        context.effectiveLengthFactor = codeActive ? strutLengthFactor : 1.0;
        context.designStrength = lineAllowableStress;
        context.maxSlenderness = library.maxSlenderness;
        return context;
    };

    struct BeamPlan {
        int beamId = 0;
        QJsonObject section;
        QString sectionName;
        double axial = 0.0;
        double length = 0.0;
        double moment = 0.0;
        double currentArea = 0.0;
        double currentUtilization = 0.0;
        bool changed = false;
        bool capacityExceeded = false;
        QString skippedUpdateReason;
        int sectionAreaChange = 0;
    };

    struct LinePlan {
        int elementId = 0;
        QJsonObject section;
        QString sectionName;
        double axial = 0.0;
        double length = 0.0;
        bool cableSection = false;
        double currentArea = 0.0;
        double currentUtilization = 0.0;
        gt::model::LineElementBatchUpdate update;
        bool changed = false;
        bool capacityExceeded = false;
        QString skippedUpdateReason;
        int sectionAreaChange = 0;
    };

    auto stopRequested = [&options]() {
        return sectionOptimizationStopRequested(options.stopRequestedCallback);
    };
    auto finishStopped = [&](int iterationIndex) {
        SectionOptimizationService::MonitorSnapshot stoppedSnapshot;
        stoppedSnapshot.phase = QStringLiteral("failed");
        stoppedSnapshot.iteration = iterationIndex;
        stoppedSnapshot.message = QStringLiteral("Section optimization stopped by user.");
        emitMonitorSnapshot(options.monitorCallback, std::move(stoppedSnapshot));
        result.ok = false;
        result.message = QStringLiteral("Section optimization stopped by user.");
        if (optimizedModel != nullptr) {
            *optimizedModel = workingModel;
        }
    };

    enum class AnalysisStatus { Ok, Failed, Stopped };
    // 逐工况分析当前模型并收集内力表。
    auto analyzeAllCases = [&](int iterationIndex, DemandTable* demands, QString* errorMessage) {
        demands->clear();
        for (const LoadCase& loadCase : loadCases) {
            FormFindingResult caseResult;
            QString error;
            if (!runOneLoadCase(workingModel,
                                loadCase,
                                options.solverOptions,
                                iterationIndex,
                                options.monitorCallback,
                                options.stopRequestedCallback,
                                &caseResult,
                                &error)) {
                if (errorMessage != nullptr) {
                    *errorMessage = error;
                }
                return AnalysisStatus::Failed;
            }
            if (stopRequested()) {
                return AnalysisStatus::Stopped;
            }
            appendCaseDemands(caseResult,
                              options.optimizeBeams ? beamIds : std::vector<int>(),
                              options.optimizeLineElements ? lineIds : std::vector<int>(),
                              options.includeBeamBending,
                              demands);
        }
        return AnalysisStatus::Ok;
    };

    // 最终截面验算（设计报告）。利用率按规范限值 1.0 判定，与目标利用率无关。
    auto buildDesignChecks = [&](const DemandTable& demands) {
        result.designChecks.clear();
        result.failedMemberCount = 0;
        result.capacityExceededCount = 0;
        result.slackCableCount = 0;
        result.maxDesignUtilization = 0.0;
        auto record = [&result](MemberDesignCheck check) {
            if (!check.passed) {
                ++result.failedMemberCount;
            }
            if (check.capacityExceeded) {
                ++result.capacityExceededCount;
            }
            if (check.slack) {
                ++result.slackCableCount;
            }
            if (std::isfinite(check.utilization)) {
                result.maxDesignUtilization = std::max(result.maxDesignUtilization, check.utilization);
            }
            result.designChecks.push_back(std::move(check));
        };
        if (options.optimizeBeams) {
            for (int beamId : beamIds) {
                const gt::model::BeamElement* beam = workingModel.findBeamElement(beamId);
                if (beam == nullptr || !beam->enabled) {
                    continue;
                }
                const std::vector<CaseDemand>& cases = demandsFor(demands.beams, beamId);
                const SteelMemberContext context = beamContext(*beam);
                const SteelSection current = currentBeamSteelSection(*beam, library);
                MemberDesignCheck check;
                check.targetKind = QStringLiteral("beam");
                check.targetId = beamId;
                check.memberType = QStringLiteral("beam");
                check.sectionName = current.name;
                check.length = context.length;
                check.effectiveLengthFactor = codeActive ? context.effectiveLengthFactor : 0.0;
                fillCheckFromEvaluation(&check,
                                        evaluateSteelMember(current, cases, context, designCode, 1.0),
                                        cases,
                                        caseNames);
                if (!check.passed && !library.tubeCandidates.empty()) {
                    check.capacityExceeded =
                        !chooseSteelSection(library.tubeCandidates, cases, context, designCode, 1.0, 1.0).feasible;
                }
                record(std::move(check));
            }
        }
        if (options.optimizeLineElements) {
            for (int elementId : lineIds) {
                const gt::model::Element* element = workingModel.findElement(elementId);
                if (element == nullptr || !gt::model::isLineElement(*element)) {
                    continue;
                }
                const std::vector<CaseDemand>& cases = demandsFor(demands.lines, elementId);
                MemberDesignCheck check;
                check.targetKind = QStringLiteral("line");
                check.targetId = elementId;
                if (lineUsesCableSection(*element)) {
                    const CableSection current = currentCableSection(*element, library);
                    check.memberType = QStringLiteral("cable");
                    check.sectionName = current.name;
                    check.length = workingModel.sequenceLengthPrecise(element->subnodeIds);
                    check.breakingForce = current.breakingForce;
                    fillCheckFromEvaluation(&check,
                                            evaluateCableMember(current.breakingForce, cases, cableSafetyFactor, 1.0),
                                            cases,
                                            caseNames);
                    const double slackThreshold = kCableSlackFraction * current.breakingForce;
                    for (std::size_t index = 0; index < cases.size(); ++index) {
                        if (std::min(cases[index].axial, cases[index].minAxial) <= slackThreshold) {
                            check.slack = true;
                            check.slackLoadCase = index < caseNames.size() ? caseNames[index] : QString();
                            check.passed = false;
                            break;
                        }
                    }
                    if (check.utilization > 1.0 + 1.0e-9 && !library.cableCandidates.empty()) {
                        check.capacityExceeded =
                            !chooseCableSection(library.cableCandidates, cases, cableSafetyFactor, 1.0, 1.0).feasible;
                    }
                } else {
                    const SteelMemberContext context = strutContext(*element);
                    const SteelSection current = currentStrutSteelSection(*element, library);
                    check.memberType = QStringLiteral("strut");
                    check.sectionName = current.name;
                    check.length = context.length;
                    check.effectiveLengthFactor = codeActive ? context.effectiveLengthFactor : 0.0;
                    fillCheckFromEvaluation(&check,
                                            evaluateSteelMember(current, cases, context, designCode, 1.0),
                                            cases,
                                            caseNames);
                    if (!check.passed && !library.tubeCandidates.empty()) {
                        check.capacityExceeded =
                            !chooseSteelSection(library.tubeCandidates, cases, context, designCode, 1.0, 1.0).feasible;
                    }
                }
                record(std::move(check));
            }
        }
        result.designSatisfied = result.failedMemberCount == 0;
    };

    auto designSummaryText = [&result]() -> QString {
        if (result.designSatisfied) {
            return QStringLiteral(" Design check: all %1 member(s) pass (max utilization %2).")
                .arg(static_cast<int>(result.designChecks.size()))
                .arg(result.maxDesignUtilization, 0, 'f', 3);
        }
        QString text = QStringLiteral(" Design check: %1 of %2 member(s) FAIL (max utilization %3")
                           .arg(result.failedMemberCount)
                           .arg(static_cast<int>(result.designChecks.size()))
                           .arg(result.maxDesignUtilization, 0, 'f', 3);
        if (result.capacityExceededCount > 0) {
            text += QStringLiteral("; %1 exceed the strongest library section").arg(result.capacityExceededCount);
        }
        if (result.slackCableCount > 0) {
            text += QStringLiteral("; %1 cable(s) go slack").arg(result.slackCableCount);
        }
        return text + QStringLiteral(").");
    };

    // 最终验算后的监控快照：直方图显示复核后的利用率。
    auto emitFinishedSnapshot = [&](int iterationIndex, const std::vector<MonitorMassPoint>& massPoints) {
        std::vector<MonitorElementStress> verified;
        verified.reserve(result.designChecks.size());
        for (const MemberDesignCheck& check : result.designChecks) {
            MonitorElementStress item;
            item.targetKind = check.targetKind;
            item.targetId = check.targetId;
            item.sectionName = check.sectionName;
            item.demandForce = std::abs(check.axialForce);
            item.demandMoment = check.bendingMoment;
            item.utilization = check.utilization;
            verified.push_back(std::move(item));
        }
        SectionOptimizationService::MonitorSnapshot doneSnapshot;
        doneSnapshot.phase = QStringLiteral("finished");
        doneSnapshot.iteration = iterationIndex;
        doneSnapshot.message = result.message;
        doneSnapshot.elementStresses = std::move(verified);
        doneSnapshot.massPoints = massPoints;
        emitMonitorSnapshot(options.monitorCallback, std::move(doneSnapshot));
    };

    // 未收敛停止时最后一轮已经替换了截面，内力已过期：用最终截面重新分析一次再验算。
    auto verifyFinalSections = [&](int iterationIndex, const DemandTable& lastDemands) {
        SectionOptimizationService::MonitorSnapshot verifySnapshot;
        verifySnapshot.phase = QStringLiteral("verification");
        verifySnapshot.iteration = iterationIndex;
        verifySnapshot.message = QStringLiteral("Verifying final sections with a fresh analysis.");
        emitMonitorSnapshot(options.monitorCallback, std::move(verifySnapshot));
        DemandTable finalDemands;
        QString error;
        const AnalysisStatus status = analyzeAllCases(iterationIndex, &finalDemands, &error);
        if (status == AnalysisStatus::Stopped) {
            return false;
        }
        result.finalVerificationAnalyzed = status == AnalysisStatus::Ok;
        buildDesignChecks(result.finalVerificationAnalyzed ? finalDemands : lastDemands);
        if (!result.finalVerificationAnalyzed) {
            result.message += QStringLiteral(" Final verification analysis failed (%1); design check uses the last iteration's forces.")
                                  .arg(error.trimmed());
        }
        return true;
    };

    auto configureLinePlanUpdate = [&](LinePlan& plan,
                                       const gt::model::Element& element,
                                       const QJsonObject& section,
                                       const QString& sectionName,
                                       QString* errorMessage = nullptr) {
        plan.update = gt::model::LineElementBatchUpdate();
        plan.update.overwriteElasticModulus = true;
        plan.update.elasticModulus =
            plan.cableSection
                ? section.value(QStringLiteral("elasticModulus_Pa")).toDouble(1.95e11)
                : section.value(QStringLiteral("elasticModulus_Pa")).toDouble(2.06e11);
        plan.update.overwriteArea = true;
        plan.update.area = section.value(QStringLiteral("area_m2")).toDouble();
        plan.update.overwriteDensity = true;
        plan.update.density =
            plan.cableSection
                ? section.value(QStringLiteral("density_kg_per_m3")).toDouble(7850.0)
                : 7850.0;
        plan.update.overwriteSection = true;
        plan.update.sectionLibraryKind = QStringLiteral("circular");
        plan.update.sectionName = sectionName;
        plan.update.sectionParameters =
            plan.cableSection
                ? circularSolidParametersFromArea(plan.update.area)
                : circularTubeParametersFromSection(section);
        if (element.analysisType == 1) {
            const double currentLength = workingModel.sequenceLengthPrecise(element.subnodeIds);
            const double currentInitialStrain =
                gt::model::initialStrainFromRestLength(currentLength, element.restLength);
            const double oldElasticModulus =
                (std::isfinite(element.elasticModulus) && element.elasticModulus > 0.0)
                    ? element.elasticModulus
                    : 0.0;
            const double oldArea =
                (std::isfinite(element.area) && element.area > 0.0)
                    ? element.area
                    : 0.0;
            const double oldAxialRigidity =
                (oldElasticModulus > 0.0 && oldArea > 0.0)
                    ? oldElasticModulus * oldArea
                    : ((std::isfinite(element.stiffness) && element.stiffness > 0.0)
                           ? element.stiffness
                           : 0.0);
            const double newAxialRigidity = plan.update.elasticModulus * plan.update.area;
            if (!std::isfinite(currentInitialStrain)
                || !std::isfinite(oldAxialRigidity)
                || !std::isfinite(newAxialRigidity)
                || oldAxialRigidity <= 0.0
                || newAxialRigidity <= 0.0) {
                if (errorMessage != nullptr) {
                    *errorMessage =
                        QStringLiteral("Line %1: failed to preserve type1 initial strain after section replacement.")
                            .arg(element.id);
                }
                return false;
            }
            const double preservedValue = oldAxialRigidity * currentInitialStrain;
            const double newInitialStrain = preservedValue / newAxialRigidity;
            if (!std::isfinite(newInitialStrain) || newInitialStrain <= -1.0) {
                if (errorMessage != nullptr) {
                    *errorMessage =
                        QStringLiteral("Line %1: new initial strain is invalid after section replacement.")
                            .arg(element.id);
                }
                return false;
            }
            plan.update.overwriteInitialStrain = true;
            plan.update.initialStrain = newInitialStrain;
        }
        return true;
    };

    auto enforceSymmetryOnPlans = [&](std::vector<BeamPlan>& beamPlans,
                                      std::vector<LinePlan>& linePlans,
                                      QString* errorMessage) {
        if (!options.enforceSymmetricSections) {
            return true;
        }
        std::unordered_map<int, BeamPlan*> beamPlanById;
        for (BeamPlan& plan : beamPlans) {
            beamPlanById[plan.beamId] = &plan;
        }
        for (const std::vector<int>& group : symmetryGroups.beamGroups) {
            BeamPlan* selected = nullptr;
            double selectedArea = -std::numeric_limits<double>::infinity();
            for (int id : group) {
                auto it = beamPlanById.find(id);
                if (it == beamPlanById.end()) {
                    continue;
                }
                BeamPlan* plan = it->second;
                const double area = plan->changed
                                        ? sectionArea(plan->section, plan->currentArea)
                                        : plan->currentArea;
                if (area > selectedArea) {
                    selectedArea = area;
                    selected = plan;
                }
            }
            if (selected == nullptr || selected->sectionName.trimmed().isEmpty()) {
                continue;
            }
            for (int id : group) {
                auto it = beamPlanById.find(id);
                if (it == beamPlanById.end() || it->second == selected) {
                    continue;
                }
                BeamPlan& plan = *it->second;
                const gt::model::BeamElement* beam = workingModel.findBeamElement(plan.beamId);
                if (beam == nullptr || !beam->enabled) {
                    continue;
                }
                plan.section = selected->section;
                plan.sectionName = selected->sectionName;
                plan.changed =
                    !plan.section.isEmpty()
                    && (std::abs(beam->area - sectionArea(plan.section, beam->area)) > 1.0e-12
                        || std::abs(beam->inertiaY - plan.section.value(QStringLiteral("Iy_m4")).toDouble(beam->inertiaY)) > 1.0e-16
                        || std::abs(beam->inertiaZ - plan.section.value(QStringLiteral("Iz_m4")).toDouble(beam->inertiaZ)) > 1.0e-16);
                plan.sectionAreaChange =
                    plan.changed ? sectionAreaChangeDirection(beam->area, sectionArea(plan.section, beam->area)) : 0;
                plan.skippedUpdateReason =
                    plan.changed ? QStringLiteral("symmetric_section_group") : QStringLiteral("symmetric_section_already_matched");
            }
        }

        std::unordered_map<int, LinePlan*> linePlanById;
        for (LinePlan& plan : linePlans) {
            linePlanById[plan.elementId] = &plan;
        }
        for (const std::vector<int>& group : symmetryGroups.lineGroups) {
            LinePlan* selected = nullptr;
            double selectedArea = -std::numeric_limits<double>::infinity();
            for (int id : group) {
                auto it = linePlanById.find(id);
                if (it == linePlanById.end()) {
                    continue;
                }
                LinePlan* plan = it->second;
                const double area = plan->changed
                                        ? sectionArea(plan->section, plan->currentArea)
                                        : plan->currentArea;
                if (area > selectedArea) {
                    selectedArea = area;
                    selected = plan;
                }
            }
            if (selected == nullptr || selected->sectionName.trimmed().isEmpty()) {
                continue;
            }
            for (int id : group) {
                auto it = linePlanById.find(id);
                if (it == linePlanById.end() || it->second == selected) {
                    continue;
                }
                LinePlan& plan = *it->second;
                const gt::model::Element* element = workingModel.findElement(plan.elementId);
                if (element == nullptr || !gt::model::isLineElement(*element)) {
                    continue;
                }
                plan.section = selected->section;
                plan.sectionName = selected->sectionName;
                plan.changed =
                    !plan.section.isEmpty()
                    && std::abs(element->area - sectionArea(plan.section, element->area)) > 1.0e-12;
                plan.sectionAreaChange =
                    plan.changed ? sectionAreaChangeDirection(element->area, sectionArea(plan.section, element->area)) : 0;
                plan.skippedUpdateReason =
                    plan.changed ? QStringLiteral("symmetric_section_group") : QStringLiteral("symmetric_section_already_matched");
                if (plan.changed) {
                    if (!configureLinePlanUpdate(plan, *element, plan.section, plan.sectionName, errorMessage)) {
                        return false;
                    }
                } else {
                    plan.update = gt::model::LineElementBatchUpdate();
                }
            }
        }
        return true;
    };

    std::vector<std::pair<int, QString>> recentSectionStates;

    DemandTable demands;
    for (int iterationIndex = 1; iterationIndex <= maxIterations; ++iterationIndex) {
        Iteration iteration;
        iteration.index = iterationIndex;
        SectionOptimizationService::MonitorSnapshot iterationStart;
        iterationStart.phase = QStringLiteral("iteration_start");
        iterationStart.iteration = iterationIndex;
        iterationStart.message = QStringLiteral("Starting section optimization iteration.");
        if (iterationIndex == 1) {
            SectionOptimizationService::MonitorMassPoint initialMassPoint;
            initialMassPoint.label = QStringLiteral("初始");
            initialMassPoint.iteration = 0;
            initialMassPoint.massKg = sectionOptimizationMassKg(workingModel, beamIds, lineIds);
            iterationStart.massPoints.push_back(std::move(initialMassPoint));
        }
        emitMonitorSnapshot(options.monitorCallback, std::move(iterationStart));
        if (stopRequested()) {
            finishStopped(iterationIndex);
            return result;
        }

        QString analysisError;
        const AnalysisStatus analysisStatus = analyzeAllCases(iterationIndex, &demands, &analysisError);
        if (analysisStatus == AnalysisStatus::Stopped) {
            finishStopped(iterationIndex);
            return result;
        }
        iteration.analysisOk = analysisStatus == AnalysisStatus::Ok;
        if (!iteration.analysisOk) {
            iteration.message = analysisError;
            SectionOptimizationService::MonitorSnapshot failureSnapshot;
            failureSnapshot.phase = QStringLiteral("failed");
            failureSnapshot.iteration = iterationIndex;
            failureSnapshot.message = iteration.message;
            emitMonitorSnapshot(options.monitorCallback, std::move(failureSnapshot));
            result.message = iteration.message;
            result.iterations.push_back(std::move(iteration));
            if (optimizedModel != nullptr) {
                *optimizedModel = workingModel;
            }
            return result;
        }

        auto failSelection = [&](const QString& message) {
            iteration.message = message;
            result.message = iteration.message;
            result.iterations.push_back(std::move(iteration));
            if (optimizedModel != nullptr) {
                *optimizedModel = workingModel;
            }
            return result;
        };
        auto desiredDirectionFor = [&](double utilization) {
            return utilization > targetUtilization + 1.0e-9
                       ? 1
                       : (utilization < decreaseTargetUtilization - 1.0e-9 ? -1 : 0);
        };

        bool anyChanged = false;
        std::vector<BeamPlan> beamPlans;
        std::vector<LinePlan> linePlans;
        if (options.optimizeBeams) {
            for (int beamId : beamIds) {
                if (stopRequested()) {
                    finishStopped(iterationIndex);
                    return result;
                }
                const gt::model::BeamElement* beam = workingModel.findBeamElement(beamId);
                if (beam == nullptr || !beam->enabled) {
                    continue;
                }
                const std::vector<CaseDemand>& cases = demandsFor(demands.beams, beamId);
                const SteelMemberContext context = beamContext(*beam);
                BeamPlan plan;
                plan.beamId = beamId;
                plan.axial = maxAbsAxial(cases);
                plan.length = context.length;
                plan.moment = maxMoment(cases);
                plan.currentArea = beam->area;
                plan.sectionName = currentBeamSectionName(*beam);
                plan.currentUtilization =
                    evaluateSteelMember(currentBeamSteelSection(*beam, library), cases, context, designCode, 1.0)
                        .utilization;
                if (!std::isfinite(plan.currentUtilization)) {
                    plan.skippedUpdateReason = QStringLiteral("current_utilization_invalid");
                    beamPlans.push_back(std::move(plan));
                    continue;
                }
                const int desiredDirection = desiredDirectionFor(plan.currentUtilization);
                if (desiredDirection == 0) {
                    plan.skippedUpdateReason = QStringLiteral("utilization_within_buffer");
                    beamPlans.push_back(std::move(plan));
                    continue;
                }
                const SectionChoice choice = chooseSteelSection(
                    library.tubeCandidates, cases, context, designCode, conservatism,
                    desiredDirection > 0 ? targetUtilization : decreaseTargetUtilization);
                if (choice.index < 0) {
                    return failSelection(QStringLiteral("Beam %1: No tube section satisfied the requested filters.")
                                             .arg(beamId));
                }
                const SteelSection& chosen = library.tubeCandidates[static_cast<std::size_t>(choice.index)];
                plan.capacityExceeded = !choice.feasible && desiredDirection > 0;
                const double chosenUtilization =
                    evaluateSteelMember(chosen, cases, context, designCode, 1.0).utilization;
                plan.section = chosen.json;
                plan.sectionName = chosen.name;
                plan.changed =
                    std::abs(beam->area - chosen.area) > 1.0e-12
                    || std::abs(beam->inertiaY - chosen.json.value(QStringLiteral("Iy_m4")).toDouble()) > 1.0e-16
                    || std::abs(beam->inertiaZ - chosen.json.value(QStringLiteral("Iz_m4")).toDouble()) > 1.0e-16;
                plan.sectionAreaChange = sectionAreaChangeDirection(beam->area, chosen.area);
                QString rejectReason;
                if (!plan.changed) {
                    rejectReason = desiredDirection > 0
                                       ? (plan.capacityExceeded ? QStringLiteral("capacity_exceeded")
                                                                : QStringLiteral("no_larger_section_selected"))
                                       : QStringLiteral("no_smaller_section_selected");
                } else if (desiredDirection < 0 && (!choice.feasible || plan.sectionAreaChange >= 0)) {
                    rejectReason = QStringLiteral("no_smaller_section_selected");
                } else if (desiredDirection < 0 && chosenUtilization > targetUtilization + 1.0e-9) {
                    rejectReason = QStringLiteral("decrease_guarded_by_target_utilization");
                } else if (desiredDirection > 0 && !choice.feasible
                           && chosenUtilization >= plan.currentUtilization - 1.0e-9) {
                    // 库内最强截面也不比当前截面强（如当前为库外大截面），保持不变。
                    rejectReason = QStringLiteral("capacity_exceeded");
                }
                // 增大方向只要求新截面满足目标利用率：当前截面因径厚比/长细比不满足时，
                // 更轻但更厚实的截面也是合法的“增强”。
                if (!rejectReason.isEmpty()) {
                    plan.changed = false;
                    plan.sectionAreaChange = 0;
                    plan.section = QJsonObject();
                    plan.sectionName = currentBeamSectionName(*beam);
                    plan.skippedUpdateReason = rejectReason;
                } else if (plan.capacityExceeded) {
                    plan.skippedUpdateReason = QStringLiteral("capacity_exceeded");
                }
                beamPlans.push_back(std::move(plan));
            }
        }

        if (options.optimizeLineElements) {
            for (int elementId : lineIds) {
                if (stopRequested()) {
                    finishStopped(iterationIndex);
                    return result;
                }
                const gt::model::Element* element = workingModel.findElement(elementId);
                if (element == nullptr || !gt::model::isLineElement(*element)) {
                    continue;
                }
                const std::vector<CaseDemand>& cases = demandsFor(demands.lines, elementId);
                LinePlan plan;
                plan.elementId = elementId;
                plan.axial = maxAbsAxial(cases);
                plan.length = workingModel.sequenceLengthPrecise(element->subnodeIds);
                plan.cableSection = lineUsesCableSection(*element);
                plan.currentArea = element->area;
                plan.sectionName = currentLineSectionName(*element);
                const SteelMemberContext context = strutContext(*element);
                plan.currentUtilization =
                    plan.cableSection
                        ? evaluateCableMember(currentCableSection(*element, library).breakingForce,
                                              cases, cableSafetyFactor, 1.0).utilization
                        : evaluateSteelMember(currentStrutSteelSection(*element, library),
                                              cases, context, designCode, 1.0).utilization;
                if (!std::isfinite(plan.currentUtilization)) {
                    plan.skippedUpdateReason = QStringLiteral("current_utilization_invalid");
                    linePlans.push_back(std::move(plan));
                    continue;
                }
                const int desiredDirection = desiredDirectionFor(plan.currentUtilization);
                if (desiredDirection == 0) {
                    plan.skippedUpdateReason = QStringLiteral("utilization_within_buffer");
                    linePlans.push_back(std::move(plan));
                    continue;
                }
                const double selectionTarget =
                    desiredDirection > 0 ? targetUtilization : decreaseTargetUtilization;
                // 索只按破断力/γR 选型；旧实现把“索/杆允许应力”也作为索的面积约束
                // （A ≥ N·γR/[σ]，即 σ ≤ 80 MPa），索一旦需要加大就被放大一个数量级。
                const SectionChoice choice =
                    plan.cableSection
                        ? chooseCableSection(library.cableCandidates, cases, cableSafetyFactor,
                                             conservatism, selectionTarget)
                        : chooseSteelSection(library.tubeCandidates, cases, context, designCode,
                                             conservatism, selectionTarget);
                if (choice.index < 0) {
                    return failSelection(QStringLiteral("Line %1: %2")
                                             .arg(elementId)
                                             .arg(plan.cableSection
                                                      ? QStringLiteral("No cable section satisfied the requested filters.")
                                                      : QStringLiteral("No tube section satisfied the requested filters.")));
                }
                double chosenArea = 0.0;
                double chosenUtilization = 0.0;
                if (plan.cableSection) {
                    const CableSection& chosen = library.cableCandidates[static_cast<std::size_t>(choice.index)];
                    plan.section = chosen.json;
                    plan.sectionName = chosen.name;
                    chosenArea = chosen.area;
                    chosenUtilization =
                        evaluateCableMember(chosen.breakingForce, cases, cableSafetyFactor, 1.0).utilization;
                } else {
                    const SteelSection& chosen = library.tubeCandidates[static_cast<std::size_t>(choice.index)];
                    plan.section = chosen.json;
                    plan.sectionName = chosen.name;
                    chosenArea = chosen.area;
                    chosenUtilization = evaluateSteelMember(chosen, cases, context, designCode, 1.0).utilization;
                }
                plan.capacityExceeded = !choice.feasible && desiredDirection > 0;
                plan.changed = std::abs(element->area - chosenArea) > 1.0e-12
                               || plan.sectionName.compare(currentLineSectionName(*element), Qt::CaseInsensitive) != 0;
                plan.sectionAreaChange = sectionAreaChangeDirection(element->area, chosenArea);
                QString rejectReason;
                if (!plan.changed) {
                    rejectReason = desiredDirection > 0
                                       ? (plan.capacityExceeded ? QStringLiteral("capacity_exceeded")
                                                                : QStringLiteral("no_larger_section_selected"))
                                       : QStringLiteral("no_smaller_section_selected");
                } else if (desiredDirection < 0 && (!choice.feasible || plan.sectionAreaChange >= 0)) {
                    rejectReason = QStringLiteral("no_smaller_section_selected");
                } else if (desiredDirection < 0 && chosenUtilization > targetUtilization + 1.0e-9) {
                    rejectReason = QStringLiteral("decrease_guarded_by_target_utilization");
                } else if (desiredDirection > 0 && !choice.feasible
                           && chosenUtilization >= plan.currentUtilization - 1.0e-9) {
                    rejectReason = QStringLiteral("capacity_exceeded");
                }
                if (!rejectReason.isEmpty()) {
                    plan.changed = false;
                    plan.sectionAreaChange = 0;
                    plan.section = QJsonObject();
                    plan.sectionName = currentLineSectionName(*element);
                    plan.skippedUpdateReason = rejectReason;
                } else if (plan.capacityExceeded) {
                    plan.skippedUpdateReason = QStringLiteral("capacity_exceeded");
                }
                if (plan.changed) {
                    QString updateError;
                    if (!configureLinePlanUpdate(plan, *element, plan.section, plan.sectionName, &updateError)) {
                        return failSelection(updateError);
                    }
                }
                linePlans.push_back(std::move(plan));
            }
        }


        QString symmetryError;
        if (!enforceSymmetryOnPlans(beamPlans, linePlans, &symmetryError)) {
            return failSelection(symmetryError.trimmed().isEmpty()
                                     ? QStringLiteral("Failed to enforce symmetric section groups.")
                                     : symmetryError);
        }

        for (const BeamPlan& plan : beamPlans) {
            if (stopRequested()) {
                finishStopped(iterationIndex);
                return result;
            }
            ApplyAction action;
            action.targetKind = QStringLiteral("beam");
            action.targetId = plan.beamId;
            action.sectionLibraryKind = QStringLiteral("circular");
            action.sectionName = plan.sectionName;
            action.section = plan.section;
            action.demandForce = plan.axial;
            action.demandMoment = plan.moment;
            action.utilization = plan.currentUtilization;
            action.changed = plan.changed;
            action.sectionAreaChange = plan.sectionAreaChange;
            action.capacityExceeded = plan.capacityExceeded;
            if (!plan.skippedUpdateReason.trimmed().isEmpty()) {
                action.skippedUpdateReason = plan.skippedUpdateReason;
            }
            if (action.changed) {
                applyBeamSection(workingModel, plan.beamId, plan.section);
                anyChanged = true;
            }
            iteration.actions.push_back(action);
        }

        for (const LinePlan& plan : linePlans) {
            if (stopRequested()) {
                finishStopped(iterationIndex);
                return result;
            }
            const gt::model::Element* element = workingModel.findElement(plan.elementId);
            if (element == nullptr || !gt::model::isLineElement(*element)) {
                continue;
            }
            ApplyAction action;
            action.targetKind = QStringLiteral("line");
            action.targetId = plan.elementId;
            action.sectionLibraryKind = QStringLiteral("circular");
            action.sectionName = plan.sectionName;
            action.section = plan.section;
            action.demandForce = plan.axial;
            action.utilization = plan.currentUtilization;
            action.changed = plan.changed;
            action.sectionAreaChange = plan.sectionAreaChange;
            action.capacityExceeded = plan.capacityExceeded;
            if (!plan.skippedUpdateReason.trimmed().isEmpty()) {
                action.skippedUpdateReason = plan.skippedUpdateReason;
            }
            if (action.changed) {
                int failed = 0;
                const int updated = workingModel.updateLineElementsBatch({plan.elementId}, plan.update, &failed);
                if (updated <= 0 || failed > 0) {
                    return failSelection(QStringLiteral("Failed to update line element %1 during section optimization.")
                                             .arg(plan.elementId));
                }
                anyChanged = true;
            }
            iteration.actions.push_back(action);
        }


        iteration.message = anyChanged
                                ? QStringLiteral("Sections updated from per-load-case demands.")
                                : QStringLiteral("No section changes required.");
        std::vector<SectionOptimizationService::MonitorElementStress> monitorElements;
        monitorElements.reserve(iteration.actions.size());
        for (const ApplyAction& action : iteration.actions) {
            monitorElements.push_back(monitorElementFromAction(action));
        }
        SectionOptimizationService::MonitorSnapshot iterationSnapshot;
        iterationSnapshot.phase = QStringLiteral("iteration_complete");
        iterationSnapshot.iteration = iterationIndex;
        iterationSnapshot.message = iteration.message;
        iterationSnapshot.elementStresses = monitorElements;
        iterationSnapshot.stats = monitorStatsFromElements(iterationIndex, monitorElements);
        SectionOptimizationService::MonitorMassPoint iterationMassPoint;
        iterationMassPoint.label = QStringLiteral("截面替换");
        iterationMassPoint.iteration = iterationIndex;
        iterationMassPoint.massKg = sectionOptimizationMassKg(workingModel, beamIds, lineIds);
        iterationSnapshot.massPoints.push_back(iterationMassPoint);
        emitMonitorSnapshot(options.monitorCallback, std::move(iterationSnapshot));
        result.finalActions = iteration.actions;
        result.iterations.push_back(std::move(iteration));
        if (!anyChanged) {
            // 本轮未换截面，内力即最终截面的内力，可直接验算。
            result.ok = true;
            result.stopReason = QStringLiteral("converged");
            result.finalVerificationAnalyzed = true;
            buildDesignChecks(demands);
            result.message = QStringLiteral("Section optimization converged in %1 iteration(s).")
                                 .arg(iterationIndex)
                             + designSummaryText();
            emitFinishedSnapshot(iterationIndex, {iterationMassPoint});
            if (optimizedModel != nullptr) {
                *optimizedModel = workingModel;
            }
            return result;
        }
        if (detectOscillation) {
            const QString currentSignature = sectionStateSignature(result.finalActions);
            if (!currentSignature.isEmpty()) {
                const int firstHistoryIndex =
                    std::max(0, static_cast<int>(recentSectionStates.size()) - oscillationWindow + 1);
                for (int historyIndex = static_cast<int>(recentSectionStates.size()) - 1;
                     historyIndex >= firstHistoryIndex;
                     --historyIndex) {
                    if (recentSectionStates[static_cast<std::size_t>(historyIndex)].second == currentSignature) {
                        result.ok = true;
                        result.oscillationDetected = true;
                        result.oscillationDetectedAtIteration = iterationIndex;
                        result.oscillationRepeatedIteration =
                            recentSectionStates[static_cast<std::size_t>(historyIndex)].first;
                        result.stopReason = QStringLiteral("section_oscillation_detected");
                        result.message =
                            QStringLiteral("Section optimization stopped at iteration %1 because section choices repeated the state from iteration %2 within the oscillation detection window %3.")
                                .arg(iterationIndex)
                                .arg(result.oscillationRepeatedIteration)
                                .arg(oscillationWindow);
                        if (!verifyFinalSections(iterationIndex, demands)) {
                            finishStopped(iterationIndex);
                            return result;
                        }
                        result.message += designSummaryText();
                        emitFinishedSnapshot(iterationIndex, {});
                        if (optimizedModel != nullptr) {
                            *optimizedModel = workingModel;
                        }
                        return result;
                    }
                }
                recentSectionStates.push_back({iterationIndex, currentSignature});
                if (static_cast<int>(recentSectionStates.size()) > oscillationWindow) {
                    recentSectionStates.erase(recentSectionStates.begin());
                }
            }
        }
    }

    result.ok = true;
    result.stopReason = QStringLiteral("max_iterations_reached");
    result.message = QStringLiteral("Section optimization reached maximum iterations.");
    if (!verifyFinalSections(maxIterations, demands)) {
        finishStopped(maxIterations);
        return result;
    }
    result.message += designSummaryText();
    emitFinishedSnapshot(maxIterations, {});
    if (optimizedModel != nullptr) {
        *optimizedModel = workingModel;
    }
    return result;
}

} // namespace gt::analysis
