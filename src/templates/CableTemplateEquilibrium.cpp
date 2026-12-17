#include <QCoreApplication>
#include "templates/CableTemplateEquilibrium.h"

#include "analysis/FormFindingService.h"
#include "model/FormFindingResultApplier.h"
#include "util/ExceptionText.h"

#include <Eigen/Cholesky>

#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace gt::templates {
namespace {

using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::Element;
using gt::model::GuiModel;

// 找形失败时 LM 会跑满迭代（模板在界面线程上创建，8×8 角点支承索网 1000 步要 10 s）；
// 成功的模板算例都在 100 步以内收敛。
constexpr int kFormFindingMaxIterations = 300;
constexpr int kConfirmMaxIterations = 200;
constexpr int kMaxChainPasses = 8;
constexpr double kChainForceTolerance = 1.0e-6;
// 分组平衡矩阵的奇异值以 σmax 为尺度：float 坐标造成的对称误差使真自应力模态的 σ 约 1e-6，
// 默认几何下次小 σ 在 1e-1 量级。
constexpr double kSelfStressRelativeTolerance = 1.0e-5;
constexpr int kMaxSymmetryGroups = 4000;

QString modeLabel(CableEquilibriumMode mode) {
    return mode == CableEquilibriumMode::ForceFinding ? QStringLiteral("找力") : QStringLiteral("找形");
}

double restLengthForForce(double length, double axialRigidity, double force) {
    const double denominator = axialRigidity + force;
    if (!(length > 0.0) || !(axialRigidity > 0.0) || !(denominator > 0.0)
        || !std::isfinite(length) || !std::isfinite(axialRigidity) || !std::isfinite(force)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return axialRigidity * length / denominator;
}

double memberForce(const GuiModel& model, const Element& element) {
    if (element.analysisType == 0) {
        return element.forceValue;
    }
    if (!(element.restLength > 0.0)) {
        return 0.0;
    }
    const double length = model.sequenceLengthPrecise(element.subnodeIds);
    return element.stiffness / element.restLength * (length - element.restLength);
}

Vector3 subnodeCoord(const GuiModel& model, int subnodeId) {
    const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
    return subnode != nullptr ? subnode->preciseLocalCoord : Vector3::Zero();
}

struct Scratch {
    GuiModel model;
    std::vector<int> memberIds;
    std::vector<int> memberFamily;
    std::unordered_set<int> anchorIds;
};

// 只含模板杆件、节点和锚固支座的求解模型；单元与节点保持原 id，结果可直接写回。
bool buildScratch(const GuiModel& source,
                  const CableTemplateEquilibriumRequest& request,
                  Scratch* scratch,
                  QString* error) {
    std::vector<Element> elements;
    std::unordered_set<int> subnodeIds;
    for (std::size_t familyIndex = 0; familyIndex < request.families.size(); ++familyIndex) {
        for (int elementId : request.families[familyIndex].elementIds) {
            const Element* element = source.findElement(elementId);
            if (element == nullptr || !gt::model::isLineElement(*element) || element->subnodeIds.size() != 2
                || (element->analysisType != 0 && element->analysisType != 1)) {
                *error = QCoreApplication::translate("CGCS", "模板杆件 %1 无效。").arg(elementId);
                return false;
            }
            elements.push_back(*element);
            scratch->memberIds.push_back(elementId);
            scratch->memberFamily.push_back(static_cast<int>(familyIndex));
            subnodeIds.insert(element->subnodeIds.begin(), element->subnodeIds.end());
        }
    }
    if (elements.empty()) {
        *error = QStringLiteral("模板没有可求平衡的索。");
        return false;
    }

    std::vector<gt::model::GeneralizedNode> nodes;
    for (const gt::model::GeneralizedNode& node : source.generalizedNodes()) {
        const bool referenced = std::any_of(node.subnodes.begin(), node.subnodes.end(), [&](const auto& subnode) {
            return subnodeIds.contains(subnode.id);
        });
        if (!referenced) {
            continue;
        }
        gt::model::GeneralizedNode copy = node;
        // 接环梁的边界节点带转动自由度；求解模型里没有梁，留着会使切线矩阵奇异。
        copy.rotationalDofsEnabled = false;
        nodes.push_back(std::move(copy));
    }
    scratch->model.replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {});

    auto bulkMutation = scratch->model.beginBulkMutation();
    for (int subnodeId : request.anchorSubnodeIds) {
        if (!subnodeIds.contains(subnodeId) || !scratch->anchorIds.insert(subnodeId).second) {
            continue;
        }
        scratch->model.addSupportConstraint(QStringLiteral("Anchor %1").arg(subnodeId),
                                            subnodeId,
                                            {true, true, true},
                                            QVector3D(0.0f, 0.0f, 0.0f));
    }
    if (scratch->anchorIds.empty()) {
        *error = QStringLiteral("模板没有锚固节点，无法求平衡。");
        return false;
    }
    return true;
}

bool solveScratch(GuiModel& model,
                  const QString& algorithm,
                  int maxIterations,
                  CableTemplateEquilibriumResult* result) {
    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = algorithm;
    options.maxIterations = maxIterations;
    const gt::analysis::FormFindingResult solved = gt::analysis::FormFindingService::run(model, options);
    result->iterations += solved.output.iterations;
    result->residualNorm = gt::analysis::convergenceResidualRmsNorm(solved);
    return solved.exitFlag > 0 && gt::model::FormFindingResultApplier::apply(model, solved);
}

// 按当前几何把链上各段索力设为 H·L/Lh（H 由首段输入索力折算），返回索力的最大相对变化。
double applyHorizontalForceChains(GuiModel& model,
                                  const std::vector<std::vector<int>>& chains,
                                  const std::vector<double>& inputForces) {
    std::vector<int> ids;
    std::vector<double> forces;
    double maxChange = 0.0;
    for (std::size_t chainIndex = 0; chainIndex < chains.size(); ++chainIndex) {
        const std::vector<int>& chain = chains[chainIndex];
        const double inputForce = inputForces[chainIndex];
        auto segment = [&model](int elementId, double* length, double* horizontal) {
            const Element* element = model.findElement(elementId);
            const Vector3 delta = subnodeCoord(model, element->subnodeIds.back())
                                  - subnodeCoord(model, element->subnodeIds.front());
            *length = delta.norm();
            *horizontal = std::hypot(delta.x(), delta.y());
            return element;
        };
        double length = 0.0;
        double horizontal = 0.0;
        segment(chain.front(), &length, &horizontal);
        if (!(horizontal > 1.0e-9 * length)) {
            continue;
        }
        const double horizontalForce = inputForce * horizontal / length;
        for (int elementId : chain) {
            const Element* element = segment(elementId, &length, &horizontal);
            if (!(horizontal > 1.0e-9 * length)) {
                continue;
            }
            const double force = horizontalForce * length / horizontal;
            maxChange = std::max(maxChange, std::abs(force - element->forceValue) / inputForce);
            ids.push_back(elementId);
            forces.push_back(force);
        }
    }
    model.applyElementForceValues(ids, forces);
    return maxChange;
}

bool runFormFinding(Scratch& scratch,
                    const CableTemplateEquilibriumRequest& request,
                    CableTemplateEquilibriumResult* result,
                    QString* error) {
    std::vector<std::vector<int>> chains;
    std::vector<double> inputForces;
    for (const std::vector<int>& chain : request.horizontalForceChains) {
        const bool usable = !chain.empty() && std::all_of(chain.begin(), chain.end(), [&](int elementId) {
            const Element* element = scratch.model.findElement(elementId);
            return element != nullptr && element->analysisType == 0;
        });
        const Element* first = usable ? scratch.model.findElement(chain.front()) : nullptr;
        if (first != nullptr && first->forceValue > 0.0) {
            chains.push_back(chain);
            inputForces.push_back(first->forceValue);
        }
    }

    for (int pass = 0;; ++pass) {
        const double change = chains.empty() ? 0.0 : applyHorizontalForceChains(scratch.model, chains, inputForces);
        if (pass >= kMaxChainPasses || (pass > 0 && change <= kChainForceTolerance)) {
            break;
        }
        if (!solveScratch(scratch.model, QStringLiteral("lm_membrane"), kFormFindingMaxIterations, result)) {
            *error = QCoreApplication::translate("CGCS", "找形未收敛（残差 %1）：给定索力下找不到平衡形状，可调整索力或改用找力。")
                         .arg(result->residualNorm, 0, 'e', 2);
            return false;
        }
        if (chains.empty()) {
            break;
        }
    }

    std::vector<Element> converted;
    converted.reserve(scratch.memberIds.size());
    for (int elementId : scratch.memberIds) {
        Element element = *scratch.model.findElement(elementId);
        const double force = memberForce(scratch.model, element);
        if (element.analysisType == 0) {
            const double restLength =
                restLengthForForce(scratch.model.sequenceLengthPrecise(element.subnodeIds), element.stiffness, force);
            if (!std::isfinite(restLength)) {
                *error = QCoreApplication::translate("CGCS", "单元 %1 无法按平衡索力反算初始长度。").arg(element.name);
                return false;
            }
            element.analysisType = 1;
            element.restLength = restLength;
        }
        element.forceValue = force;
        converted.push_back(std::move(element));
    }
    return scratch.model.applyDesignBaselineUpdates(converted);
}

using OrbitKey = std::tuple<int, long long, long long, long long, long long>;

std::vector<std::vector<int>> symmetryOrbits(const Scratch& scratch, CableTemplateSymmetry symmetry) {
    double extent = 0.0;
    for (int elementId : scratch.memberIds) {
        for (int subnodeId : scratch.model.findElement(elementId)->subnodeIds) {
            extent = std::max(extent, subnodeCoord(scratch.model, subnodeId).cwiseAbs().maxCoeff());
        }
    }
    // float 坐标误差约 1e-7·extent，杆件中点间距远大于 1e-5·extent。
    const double quantum = std::max(1.0e-9, 1.0e-5 * extent);
    auto quantize = [quantum](double value) {
        return static_cast<long long>(std::llround(value / quantum));
    };

    std::map<OrbitKey, std::vector<int>> orbits;
    for (std::size_t memberIndex = 0; memberIndex < scratch.memberIds.size(); ++memberIndex) {
        const Element* element = scratch.model.findElement(scratch.memberIds[memberIndex]);
        const Vector3 start = subnodeCoord(scratch.model, element->subnodeIds.front());
        const Vector3 end = subnodeCoord(scratch.model, element->subnodeIds.back());
        const Vector3 mid = 0.5 * (start + end);
        const Vector3 delta = end - start;
        OrbitKey key;
        if (symmetry == CableTemplateSymmetry::Rotational) {
            const double radius = std::hypot(mid.x(), mid.y());
            const double radial = radius > quantum
                                      ? std::abs(delta.x() * mid.x() + delta.y() * mid.y()) / radius
                                      : std::hypot(delta.x(), delta.y());
            key = {scratch.memberFamily[memberIndex], quantize(radius), quantize(mid.z()), quantize(delta.norm()),
                   quantize(radial)};
        } else {
            key = {scratch.memberFamily[memberIndex], quantize(std::abs(mid.x())), quantize(std::abs(mid.y())),
                   quantize(mid.z()), quantize(delta.norm())};
        }
        orbits[key].push_back(static_cast<int>(memberIndex));
    }
    std::vector<std::vector<int>> groups;
    groups.reserve(orbits.size());
    for (auto& entry : orbits) {
        groups.push_back(std::move(entry.second));
    }
    return groups;
}

// 自应力：自由节点平衡 A·t = 0。同组杆件取相同内力，A 的列为组内杆件单位向量之和。
bool runForceFinding(Scratch& scratch,
                     const CableTemplateEquilibriumRequest& request,
                     CableTemplateEquilibriumResult* result,
                     QString* error) {
    if (!(request.maxCableForce > 0.0) || !std::isfinite(request.maxCableForce)) {
        *error = QStringLiteral("找力需要给定正的最大索力。");
        return false;
    }
    const std::vector<std::vector<int>> groups = symmetryOrbits(scratch, request.symmetry);
    const int groupCount = static_cast<int>(groups.size());
    if (groupCount > kMaxSymmetryGroups) {
        *error = QCoreApplication::translate("CGCS", "对称分组后仍有 %1 组杆件，找力规模过大，可减少分格或改用找形。").arg(groupCount);
        return false;
    }

    std::unordered_map<int, int> freeNodeIndex;
    std::vector<gt::math::Triplet> triplets;
    for (int group = 0; group < groupCount; ++group) {
        for (int memberIndex : groups[static_cast<std::size_t>(group)]) {
            const Element* element = scratch.model.findElement(scratch.memberIds[static_cast<std::size_t>(memberIndex)]);
            const int startId = element->subnodeIds.front();
            const int endId = element->subnodeIds.back();
            const Vector3 direction =
                (subnodeCoord(scratch.model, endId) - subnodeCoord(scratch.model, startId)).normalized();
            // 拉力使两端节点互相靠拢。
            for (const auto& [subnodeId, sign] : {std::pair{startId, 1.0}, std::pair{endId, -1.0}}) {
                if (scratch.anchorIds.contains(subnodeId)) {
                    continue;
                }
                const auto [it, inserted] =
                    freeNodeIndex.emplace(subnodeId, static_cast<int>(freeNodeIndex.size()));
                for (int axis = 0; axis < 3; ++axis) {
                    triplets.emplace_back(3 * it->second + axis, group, sign * direction(axis));
                }
            }
        }
    }
    gt::math::SparseMatrix equilibrium(3 * static_cast<int>(freeNodeIndex.size()), groupCount);
    equilibrium.setFromTriplets(triplets.begin(), triplets.end());
    const Matrix normal = Matrix(equilibrium.transpose() * equilibrium);
    const Eigen::SelfAdjointEigenSolver<Matrix> eigen(normal);
    if (eigen.info() != Eigen::Success) {
        *error = QStringLiteral("找力时平衡矩阵分解失败。");
        return false;
    }
    const Vector singular = eigen.eigenvalues().cwiseMax(0.0).cwiseSqrt();
    const double tolerance = kSelfStressRelativeTolerance * std::max(1.0, singular.maxCoeff());
    int nullity = 0;
    while (nullity < singular.size() && singular(nullity) <= tolerance) {
        ++nullity;
    }
    result->selfStressModeCount = nullity;
    if (nullity == 0) {
        *error = QStringLiteral("该形状不存在自应力模态，结构不能自平衡；可调整几何或改用找形。");
        return false;
    }

    // 多个模态时取索力最接近均匀的组合：对索按杆数加权最小二乘逼近 1。
    const Matrix modes = eigen.eigenvectors().leftCols(nullity);
    std::vector<bool> strutGroup(static_cast<std::size_t>(groupCount), false);
    Matrix weighted = Matrix::Zero(groupCount, nullity);
    Vector target = Vector::Zero(groupCount);
    for (int group = 0; group < groupCount; ++group) {
        const auto& members = groups[static_cast<std::size_t>(group)];
        const Element* element = scratch.model.findElement(scratch.memberIds[static_cast<std::size_t>(members.front())]);
        strutGroup[static_cast<std::size_t>(group)] = gt::model::isStrutRole(element->role);
        if (!strutGroup[static_cast<std::size_t>(group)]) {
            const double weight = std::sqrt(static_cast<double>(members.size()));
            weighted.row(group) = weight * modes.row(group);
            target(group) = weight;
        }
    }
    // 模态正交归一且通常只有一两个，法方程足够；本工程 Eigen 走 LAPACKE，QR 分解编译不过。
    const Vector alpha = (weighted.transpose() * weighted).ldlt().solve(weighted.transpose() * target);
    Vector groupForce = modes * alpha;
    double minCable = std::numeric_limits<double>::infinity();
    double maxCable = -std::numeric_limits<double>::infinity();
    for (int group = 0; group < groupCount; ++group) {
        if (!strutGroup[static_cast<std::size_t>(group)]) {
            minCable = std::min(minCable, groupForce(group));
            maxCable = std::max(maxCable, groupForce(group));
        }
    }
    if (!(maxCable > 0.0) || !(minCable > 1.0e-6 * maxCable)) {
        *error = QStringLiteral("自应力模态中有索受压或不受力，找不到索全部受拉的预应力分布。");
        return false;
    }
    groupForce *= request.maxCableForce / maxCable;

    std::vector<Element> converted;
    converted.reserve(scratch.memberIds.size());
    for (int group = 0; group < groupCount; ++group) {
        for (int memberIndex : groups[static_cast<std::size_t>(group)]) {
            Element element = *scratch.model.findElement(scratch.memberIds[static_cast<std::size_t>(memberIndex)]);
            const double force = groupForce(group);
            const double restLength =
                restLengthForForce(scratch.model.sequenceLengthPrecise(element.subnodeIds), element.stiffness, force);
            if (!std::isfinite(restLength)) {
                *error = QCoreApplication::translate("CGCS", "单元 %1 的轴压力超过其轴向刚度 EA，无法反算初始长度。").arg(element.name);
                return false;
            }
            element.analysisType = 1;
            element.restLength = restLength;
            element.forceValue = force;
            converted.push_back(std::move(element));
        }
    }
    return scratch.model.applyDesignBaselineUpdates(converted);
}

} // namespace

QString cableEquilibriumModeKey(CableEquilibriumMode mode) {
    switch (mode) {
    case CableEquilibriumMode::FormFinding:
        return QStringLiteral("form_finding");
    case CableEquilibriumMode::ForceFinding:
        return QStringLiteral("force_finding");
    case CableEquilibriumMode::None:
        break;
    }
    return QStringLiteral("none");
}

CableEquilibriumMode cableEquilibriumModeFromKey(const QString& key, CableEquilibriumMode fallback) {
    const QString value = key.trimmed().toLower();
    if (value == QStringLiteral("form_finding") || value == QStringLiteral("form") || value == QStringLiteral("找形")) {
        return CableEquilibriumMode::FormFinding;
    }
    if (value == QStringLiteral("force_finding") || value == QStringLiteral("force") || value == QStringLiteral("找力")) {
        return CableEquilibriumMode::ForceFinding;
    }
    if (value == QStringLiteral("none")) {
        return CableEquilibriumMode::None;
    }
    return fallback;
}

CableEquilibriumMode cableEquilibriumModeFromJson(const QJsonObject& parameters, CableEquilibriumMode fallback) {
    return cableEquilibriumModeFromKey(
        parameters.value(QStringLiteral("equilibriumMode")).toString(parameters.value(QStringLiteral("equilibrium")).toString()),
        fallback);
}

QJsonObject CableTemplateEquilibriumResult::toJson() const {
    QJsonObject object;
    object.insert(QStringLiteral("mode"), cableEquilibriumModeKey(mode));
    object.insert(QStringLiteral("ok"), ok);
    object.insert(QStringLiteral("message"), message);
    object.insert(QStringLiteral("iterations"), iterations);
    object.insert(QStringLiteral("selfStressModeCount"), selfStressModeCount);
    object.insert(QStringLiteral("residualNorm"), residualNorm);
    object.insert(QStringLiteral("maxNodeMove"), maxNodeMove);
    object.insert(QStringLiteral("convertedElementCount"), convertedElementCount);
    object.insert(QStringLiteral("minCableForce"), minCableForce);
    object.insert(QStringLiteral("maxCableForce"), maxCableForce);
    object.insert(QStringLiteral("minStrutForce"), minStrutForce);
    object.insert(QStringLiteral("maxStrutForce"), maxStrutForce);
    return object;
}

CableTemplateEquilibriumResult solveCableTemplateEquilibrium(GuiModel& model,
                                                              const CableTemplateEquilibriumRequest& request) {
    CableTemplateEquilibriumResult result;
    result.mode = request.mode;
    if (request.mode == CableEquilibriumMode::None) {
        return result;
    }

    QString error;
    Scratch scratch;
    try {
        bool solved = buildScratch(model, request, &scratch, &error);
        if (solved) {
            solved = request.mode == CableEquilibriumMode::FormFinding
                         ? runFormFinding(scratch, request, &result, &error)
                         : runForceFinding(scratch, request, &result, &error);
        }
        // 换成 type1 后再解一次：找形时消去索力链迭代的剩余偏差，找力时消去 float 几何的对称误差。
        if (solved && !solveScratch(scratch.model, QStringLiteral("improved_lm"), kConfirmMaxIterations, &result)) {
            error = QCoreApplication::translate("CGCS", "type1 平衡校核未收敛（残差 %1）。").arg(result.residualNorm, 0, 'e', 2);
            solved = false;
        }
        if (!solved) {
            result.message = QCoreApplication::translate("CGCS", "%1失败：%2模板中的索保持 type0。")
                                 .arg(modeLabel(request.mode), error.isEmpty() ? QString() : error);
            return result;
        }
    } catch (const std::exception& exception) {
        result.message = QCoreApplication::translate("CGCS", "%1失败：%2。模板中的索保持 type0。")
                             .arg(modeLabel(request.mode), gt::util::decodeExceptionText(exception.what()));
        return result;
    }

    std::unordered_map<int, Vector3> coords;
    for (const gt::model::GeneralizedNode& node : scratch.model.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (scratch.anchorIds.contains(subnode.id)) {
                continue;
            }
            result.maxNodeMove =
                std::max(result.maxNodeMove, (subnode.preciseLocalCoord - subnodeCoord(model, subnode.id)).norm());
            coords.emplace(subnode.id, subnode.preciseLocalCoord);
        }
    }

    result.minCableForce = std::numeric_limits<double>::infinity();
    result.maxCableForce = -std::numeric_limits<double>::infinity();
    result.minStrutForce = std::numeric_limits<double>::infinity();
    result.maxStrutForce = -std::numeric_limits<double>::infinity();
    std::vector<Element> updates;
    updates.reserve(scratch.memberIds.size());
    for (int elementId : scratch.memberIds) {
        const Element& solved = *scratch.model.findElement(elementId);
        const double force = memberForce(scratch.model, solved);
        if (gt::model::isStrutRole(solved.role)) {
            result.minStrutForce = std::min(result.minStrutForce, force);
            result.maxStrutForce = std::max(result.maxStrutForce, force);
        } else {
            result.minCableForce = std::min(result.minCableForce, force);
            result.maxCableForce = std::max(result.maxCableForce, force);
        }
        Element element = *model.findElement(elementId);
        element.analysisType = 1;
        element.restLength = solved.restLength;
        element.forceValue = force;
        updates.push_back(std::move(element));
    }
    if (!std::isfinite(result.minStrutForce)) {
        result.minStrutForce = 0.0;
        result.maxStrutForce = 0.0;
    }

    {
        auto bulkMutation = model.beginBulkMutation();
        if (!coords.empty()) {
            model.applySolvedSubnodeCoords(coords, true);
        }
        model.applyDesignBaselineUpdates(updates);
    }
    result.ok = true;
    result.convertedElementCount = static_cast<int>(updates.size());
    result.message =
        request.mode == CableEquilibriumMode::FormFinding
            ? QCoreApplication::translate("CGCS", "找形收敛（迭代 %1 次，节点最大位移 %2 m），%3 根杆件已按平衡索力转为 type1。")
                  .arg(result.iterations)
                  .arg(result.maxNodeMove, 0, 'g', 4)
                  .arg(result.convertedElementCount)
            : QCoreApplication::translate("CGCS", "找力完成（对称自应力模态 %1 个，索力 %2～%3 kN），%4 根杆件已转为 type1。")
                  .arg(result.selfStressModeCount)
                  .arg(result.minCableForce / 1000.0, 0, 'g', 4)
                  .arg(result.maxCableForce / 1000.0, 0, 'g', 4)
                  .arg(result.convertedElementCount);
    return result;
}

QString cableEquilibriumFallbackNotice(const CableTemplateEquilibriumResult& result) {
    if (!result.attempted() || result.ok) {
        return {};
    }
    return QCoreApplication::translate("CGCS", "给定条件下未能求得平衡，已按原参数建立模型，还需要%1。").arg(modeLabel(result.mode));
}

} // namespace gt::templates
