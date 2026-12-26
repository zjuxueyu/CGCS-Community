#pragma once

#include <array>
#include <unordered_set>
#include <functional>

#include "analysis/FormFindingTypes.h"

namespace gt::analysis {

struct CasadiEquilibriumSystem {
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    gt::math::Vector initialGuess;
    QString derivativeBackend = QStringLiteral("casadi_global");
    QString derivativeBackendReason;
    std::function<gt::math::Matrix(const gt::math::Vector&)> coordinateFunction;
    std::function<gt::math::Vector(const gt::math::Vector&)> residualFunction;
    std::function<gt::math::Matrix(const gt::math::Vector&)> jacobianFunction;
    std::function<gt::math::SparseMatrix(const gt::math::Vector&)> sparseJacobianFunction;
    // 原位热更新某根弹性索（elementTable type1 行）的原长参数，供驱动动力分析每步调用。
    // 命中元素 AD 覆盖的线单元时更新参数并返回 true（残差/雅可比立即生效，无需重建）；
    // 同时支持连接刚体的全局 AD 索。非参数化行返回 false。
    // 注意：调用后调用方须自行失效已缓存的雅可比。
    std::function<bool(int elementTableRow, double restLength)> setLineRestLength;
};

// Tangential force for ground and repulsive point contacts. The Newton trials
// share the last accepted elastic slip. Commit once per converged substep.
// params = [a0, a2, a3, a6, a7, mu, v0]（Newmark 系数 + 摩擦系数 + 正则化速度）。
// 全零 Newmark 系数（a0..a7=0）时 vNext 退化为 vPrev，可用当前速度直接求摩擦力
// （初始加速度/断索瞬间 a 重算用）。
struct CasadiGroundFrictionForce {
    std::function<void(const gt::math::Vector&, const gt::math::Vector&, const gt::math::Vector&,
                       const gt::math::Vector&, const std::array<double, 7>&)> commit;
    int dofNumber = 0;
    int contactCount = 0;
    // 输出：作用于结构的广义摩擦力 F（dof 维，残差中取 −F）与 dF/dx 的 dof×dof 稀疏块
    // （F 只依赖 q，调用方嵌入 unknown×unknown 时放左上角）。jacobian 可传 nullptr 跳过。
    std::function<void(const gt::math::Vector& x,
                       const gt::math::Vector& qPrev,
                       const gt::math::Vector& vPrev,
                       const gt::math::Vector& aPrev,
                       const std::array<double, 7>& params,
                       gt::math::Vector* force,
                       gt::math::SparseMatrix* jacobian)>
        evaluate;
};

// 动力法向接触阻尼。接触表保存阻尼比，运行期由接触间隙雅可比及质量/约束 KKT
// 投影（约束投影失败时退回完整质量矩阵，再失败才用质量对角近似）换算
// 等效质量与 c=2*zeta*sqrt(k*m_eff)。阻尼使用
// Newmark 步内速度并返回一致 dQd/dq；evaluate.force 仅是需从动力残差扣除的非保守修正
// Qd=(Ntotal-Ne)J^T，弹性 Ne 已在 equilibrium residual 内，不能重复叠加。
// gapJacobianFunction 同时供自动接触子步估算耦合特征周期。
// groundPenaltyStiffnessFunction 是地面罚能量对 q 的 Hessian（dof×dof），即平衡切线
// 刚度中的地面贡献；全局刚度比例阻尼据此剔除地面项，地面耗能只走单边法向阻尼。
// 点对点接触单元（含吸附）仍属结构刚度，不剔除。
struct CasadiNormalContactForce {
    int dofNumber = 0;
    int contactCount = 0;
    int groundContactCount = 0;
    std::vector<double> stiffnesses;
    std::vector<double> dampingRatios;
    std::vector<double> modeSigns;
    std::function<gt::math::SparseMatrix(const gt::math::Vector& x)> gapJacobianFunction;
    std::function<gt::math::SparseMatrix(const gt::math::Vector& x)> groundPenaltyStiffnessFunction;
    std::function<void(const gt::math::Vector& x,
                       const gt::math::Vector& qPrev,
                       const gt::math::Vector& vPrev,
                       const gt::math::Vector& aPrev,
                       const std::array<double, 5>& newmarkParams,
                       const gt::math::Vector& dampingCoefficients,
                       gt::math::Vector* force,
                       gt::math::SparseMatrix* jacobian)>
        evaluate;
};

class CasadiEquilibriumSystemBuilder {
public:
    static CasadiEquilibriumSystem build(const SolverTables& tables,
        const std::unordered_set<int>& tensionOnlyIds = {});
    static CasadiGroundFrictionForce buildGroundFriction(const SolverTables& tables,
        const gt::math::Vector& damping = {}, bool stickSlip = false, double staticMu = 0.);
    static CasadiNormalContactForce buildNormalContact(const SolverTables& tables);
};

} // namespace gt::analysis
