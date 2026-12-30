#include "analysis/MembraneCutBackAnalysis.h"

#include "analysis/FormFindingService.h"
#include "analysis/FrameReactions.h"
#include "analysis/MembraneMaterial.h"
#include "model/MembraneCuttingPatternService.h"
#include "util/ExceptionText.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

namespace gt::analysis {
namespace {
using gt::math::Vector3;
using gt::model::GuiModel;

bool resultants(const gt::model::Element& e, const FormFindingResult& state, Vector3& n) {
    const auto& xyz = state.solvedSubnodeCoords;
    const auto& a = xyz.at(e.subnodeIds[0]);
    const auto& b = xyz.at(e.subnodeIds[1]);
    const auto& c = xyz.at(e.subnodeIds[2]);
    const Vector3 u = b - a, v = c - a;
    const std::array<double, 3> metric{u.squaredNorm(), u.dot(v), v.squaredNorm()};
    if (!u.allFinite() || !v.allFinite() || !(u.cross(v).squaredNorm() > 1.e-24)) return false;
    auto reference = e.referenceMetric;
    const auto m = membraneParametersFromElement(e);
    if (e.analysisType == 0) {
        if (!m.orthotropic) {
            n = Vector3(e.forceValue, e.forceValue, 0.);
            return n.allFinite();
        }
        // Type 0 specifies spatial tension. Recover the equivalent material
        // stress in the same convention used by the elastic membrane.
        if (!computeOrthotropicReferenceMetricFromIsotropicTension(
                a, b, c, e.forceValue, m.E1, m.E2, m.G12, m.nu12, m.thickness, m.angle, &reference)) return false;
    }
    MembraneStressResult stress;
    bool ok = m.orthotropic
        ? computeOrthotropicMembraneStress(metric, reference, m.E1 * m.thickness, m.E2 * m.thickness,
                                          m.G12 * m.thickness, m.nu12, m.angle, &stress)
        : computeIsotropicMembraneStress(metric, reference, e.stiffness, e.poissonRatio, &stress);
    n = Vector3(stress.N1, stress.N2, stress.N12);
    return ok && n.allFinite();
}

std::map<int, Vector3> supportForces(const FormFindingResult& state) {
    std::map<int, Vector3> forces;
    for (const auto& f : frameReactions(state.tables, state.solution, state.dofNumber)) {
        if (f.kind == FrameForce::Kind::Support) forces.emplace(f.a, f.value);
    }
    return forces;
}

std::map<int, double> elementForces(const FormFindingResult& state) {
    std::map<int, double> forces;
    for (std::size_t i = 0; i < state.tables.modelElementIds.size(); ++i)
        forces.emplace(state.tables.modelElementIds[i], state.elementForces.at(i));
    return forces;
}
} // namespace

bool MembraneCutBackAnalysis::run(const GuiModel& design, const GuiModel& assembled,
                                 const gt::model::MembraneCuttingPatternResult& pattern,
                                 const CutBackSolveOptions& options, GuiModel* solved,
                                 MembraneCutBackComparison* comparison, QString* error) {
    if (error) error->clear();
    auto fail = [&](const QString& msg) { if (error) *error = msg; return false; };
    if (!solved || !comparison || pattern.panels.empty()) return fail(QStringLiteral("缺少回代模型或裁剪片。"));
    try {
        std::map<int, QString> panels;
        std::set<int> nodeIds;
        MembraneCutBackComparison out;
        int conflicts = 0;
        for (const auto& panel : pattern.panels) {
            if (panel.flippedTriangleCount || panel.boundarySelfIntersectionCount ||
                panel.qualityStatus == QStringLiteral("GEOMETRY_LIMITED") || panel.invalidStressTargetCount > 0)
                return fail(QStringLiteral("%1 几何或应力目标无效，请调整裁剪后重算。").arg(panel.name));
            if (panel.qualityStatus == QStringLiteral("STRESS_CONFLICT")) ++conflicts;
            for (const auto& t : panel.triangles) {
                const auto* a = design.findElement(t.sourceElementId);
                const auto* b = assembled.findElement(t.sourceElementId);
                if (!a || !b || !isMembraneElement(*a) || !isMembraneElement(*b) ||
                    b->analysisType != 1 || a->subnodeIds.size() != 3 || a->subnodeIds != b->subnodeIds ||
                    !panels.emplace(a->id, panel.name).second)
                    return fail(QStringLiteral("膜单元 %1 重复、缺失或未转换为弹性膜。").arg(t.sourceElementId));
                nodeIds.insert(a->subnodeIds.begin(), a->subnodeIds.end());
            }
        }
        if (panels.empty()) return fail(QStringLiteral("没有可校核的膜单元。"));
        for (int id : pattern.sourceMembraneElementIds)
            if (!panels.count(id)) return fail(QStringLiteral("回代缺少膜单元 %1。").arg(id));
        if (conflicts) out.warnings << QStringLiteral("%1 片展平应力冲突，须结合整体结果复核。").arg(conflicts);
        for (const auto& c : design.constraints()) {
            if (c.type.compare("Support", Qt::CaseInsensitive) != 0 || c.subnodeIds.empty()) continue;
            const auto* other = assembled.findConstraint(c.id);
            if (!other || other->subnodeIds != c.subnodeIds || c.fixedTranslations != other->fixedTranslations ||
                c.fixedRotations != other->fixedRotations)
                return fail(QStringLiteral("支座 %1 的约束发生变化。").arg(c.id));
            for (int k = 0; k < 3; ++k) {
                if ((c.fixedTranslations[k] && c.precisePrescribedTranslation[k] != other->precisePrescribedTranslation[k])
                    || (c.fixedRotations[k] && c.precisePrescribedRotation[k] != other->precisePrescribedRotation[k]))
                    return fail(QStringLiteral("支座 %1 的固定坐标或转角发生变化。").arg(c.id));
            }
        }
        FormFindingOptions opt;
        opt.maxIterations = std::max(1, options.maxIterations);
        opt.estimateInitialLagrangeMultipliers = true;
        opt.considerLoads = !options.loadGroups.empty();
        opt.activeLoadGroupIds = options.loadGroups;
        opt.considerSelfWeight = options.selfWeight;
        opt.considerGroundContact = design.groundContactOptions().enabled;
        const std::set<int> selected(options.loadGroups.begin(), options.loadGroups.end());
        for (int group : selected) {
            if (!design.findLoadGroup(group) || !assembled.findLoadGroup(group))
                return fail(QStringLiteral("荷载组 %1 缺失，无法按同一工况校核。").arg(group));
        }
        auto solve = [&](const GuiModel& model, bool after, FormFindingResult& state,
                         MembraneCutBackComparison::State& summary) {
            const QString stage = after ? QStringLiteral("回代模型") : QStringLiteral("原设计模型");
            const auto cancelled = [&](int i, double residual) {
                return options.stopRequested && options.stopRequested(after, i, residual);
            };
            if (cancelled(0, 0.)) return fail(QStringLiteral("已取消整体平衡校核。"));
            opt.iterationCallback = [&](const FormFindingIteration& it) {
                return cancelled(it.iteration, it.residualNorm);
            };
            state = FormFindingService::run(model, opt);
            summary = {state.output.iterations, convergenceResidualRmsNorm(state), state.output.convergedAtPrecisionLimit};
            if (state.exitFlag == -2 || cancelled(summary.iterations, summary.residual))
                return fail(QStringLiteral("已取消整体平衡校核。"));
            // The table builder skips ineligible pressure faces. A partial or missing
            // load in either run would invalidate the same-load comparison.
            for (const auto& load : design.inflationLoads()) {
                if (!selected.count(load.groupId)) continue;
                const auto& records = state.tables.inflationLoadRecords;
                const auto it = std::find_if(records.begin(), records.end(),
                    [&](const auto& record) { return record.id == load.id; });
                if (it == records.end() || it->membraneTriangles.size() != load.targetMembraneElementIds.size())
                    return fail(QStringLiteral("%1未能完整计入充气荷载 %2，请检查弹性膜类型、目标单元和封口边界。")
                        .arg(stage).arg(load.id));
            }
            if (state.exitFlag <= 0 || state.solution.size() == 0 || state.residual.size() == 0 ||
                !std::isfinite(summary.residual) || !state.solution.allFinite() || !state.residual.allFinite())
                return fail(QStringLiteral("%1平衡未收敛，退出码 %2，迭代 %3 次，残差 RMS %4。请检查支承、荷载和材料。")
                            .arg(stage).arg(state.exitFlag).arg(summary.iterations).arg(summary.residual, 0, 'g', 5));
            if (summary.precisionLimited) out.warnings << stage + QStringLiteral("达到数值精度极限，请复核残差。");
            for (const auto& [id, p] : state.solvedSubnodeCoords)
                if (!p.allFinite()) return fail(QStringLiteral("子节点 %1 坐标无效。").arg(id));
            // Keep prescribed coordinates exact on write-back. Only snap solver
            // roundoff and never constrain a sliding direction.
            for (const auto& c : model.constraints()) {
                if (c.type.trimmed().compare("Support", Qt::CaseInsensitive) || c.subnodeIds.empty()) continue;
                auto node = state.solvedSubnodeCoords.find(c.subnodeIds.front());
                for (int k = 0; k < 3; ++k) {
                    if (!c.fixedTranslations[k]) continue;
                    const double target = c.precisePrescribedTranslation[k];
                    if (node == state.solvedSubnodeCoords.end() || !std::isfinite(target) ||
                        std::abs(node->second[k] - target) > 1.e-8 + 1.e-12 * std::abs(target))
                        return fail(QStringLiteral("%1支座 %2 的固定方向坐标超出数值容差。").arg(stage).arg(c.id));
                    node->second[k] = target;
                }
            }
            return true;
        };
        FormFindingResult before, after;
        if (!solve(design, false, before, out.baseline) || !solve(assembled, true, after, out.solved)) return false;
        for (int id : nodeIds) {
            const auto* sn = design.findSubnode(id);
            if (!sn || !before.solvedSubnodeCoords.count(id) || !after.solvedSubnodeCoords.count(id))
                return fail(QStringLiteral("缺少子节点 %1 的平衡坐标。").arg(id));
            const auto& p = before.solvedSubnodeCoords.at(id);
            const auto& q = after.solvedSubnodeCoords.at(id);
            out.nodes.push_back({id, sn->preciseLocalCoord, p, q});
            out.maxDeviation = std::max(out.maxDeviation, (q - sn->preciseLocalCoord).norm());
            out.rmsDeviation += (q - sn->preciseLocalCoord).squaredNorm();
            out.baselineDrift = std::max(out.baselineDrift, (p - sn->preciseLocalCoord).norm());
        }
        out.rmsDeviation = std::sqrt(out.rmsDeviation / out.nodes.size());
        for (const auto& [id, panel] : panels) {
            const auto& e = *design.findElement(id);
            Vector3 a, b;
            if (!resultants(e, before, a) || !resultants(*assembled.findElement(id), after, b))
                return fail(QStringLiteral("膜单元 %1 的求解几何退化或膜力无法计算。").arg(id));
            const double principal = .5 * (b.x() + b.y() - std::hypot(b.x() - b.y(), 2. * b.z()));
            const double tol = 1.e-8 * std::max(1., b.norm());
            if (principal < -tol) ++out.compressed;
            else if (principal <= tol) ++out.slack;
            out.maxMembraneChange = out.maxMembraneChange.cwiseMax((b - a).cwiseAbs());
            out.faces.push_back({id, panel, {e.subnodeIds[0], e.subnodeIds[1], e.subnodeIds[2]}, a, b, principal});
        }
        const auto fa = elementForces(before), fb = elementForces(after);
        for (const auto& e : design.elements()) {
            if (!isLineElement(e)) continue;
            if (!fa.count(e.id) || !fb.count(e.id) || !std::isfinite(fa.at(e.id)) || !std::isfinite(fb.at(e.id)))
                return fail(QStringLiteral("线单元 %1 缺少有效轴力。").arg(e.id));
            out.lines.push_back({e.id, fa.at(e.id), fb.at(e.id)});
            out.maxLineChange = std::max(out.maxLineChange, std::abs(fb.at(e.id) - fa.at(e.id)));
        }
        const auto ra = supportForces(before), rb = supportForces(after);
        for (const auto& c : design.constraints()) {
            if (c.type.compare("Support", Qt::CaseInsensitive) != 0 || c.subnodeIds.empty()
                || std::none_of(c.fixedTranslations.begin(), c.fixedTranslations.end(), [](bool b){return b;})) continue;
            const int id = c.subnodeIds.front();
            if (!ra.count(id) || !rb.count(id))
                return fail(QStringLiteral("支座 %1 无法提取反力，未应用回代结果。").arg(c.id));
        }
        for (const auto& [id, a] : ra) {
            if (!rb.count(id)) return fail(QStringLiteral("缺少子节点 %1 的支座反力。").arg(id));
            out.reactions.push_back({id, a, rb.at(id)});
            out.maxReactionChange = std::max(out.maxReactionChange, (rb.at(id) - a).norm());
        }
        if (out.compressed || out.slack)
            out.warnings << QStringLiteral("最小主膜力为负的单元 %1 个，接近零的单元 %2 个。").arg(out.compressed).arg(out.slack);
        GuiModel staged = assembled;
        // Keep the prescribed support values and the exact cut metrics. Updating
        // derived state here would replace support targets with numerical results.
        if (!staged.applySolvedSubnodeCoords(after.solvedSubnodeCoords, false))
            return fail(QStringLiteral("未能应用平衡坐标。"));
        staged.setSolutionGuess(std::vector<double>(after.solution.data(), after.solution.data() + after.solution.size()),
                                after.dofNumber, after.constraintNumber, after.unknownNumber, QStringLiteral("formfinding"));
        *solved = std::move(staged);
        *comparison = std::move(out);
        return true;
    } catch (const std::exception& ex) {
        return fail(QStringLiteral("回代平衡校核失败。%1").arg(gt::util::decodeExceptionText(ex.what())));
    } catch (...) {
        return fail(QStringLiteral("回代平衡校核发生未知异常。"));
    }
}
} // namespace gt::analysis
