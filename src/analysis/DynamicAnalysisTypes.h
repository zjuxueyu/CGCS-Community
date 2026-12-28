#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <unordered_map>
#include <vector>

#include <QString>

#include "analysis/FrictionalCasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenSimulationTypes.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

constexpr double kDefaultDynamicMaxOutputFramesPerSecond = 100.0;

// Default result decimation for interactive tasks: retain at most 100 regular output frames per
// physical second. The solver still records t=0 and always records the final step separately.
inline int defaultDynamicOutputEveryNSteps(double timeStep) noexcept {
    if (!(timeStep > 0.0) || !std::isfinite(timeStep)) {
        return 1;
    }
    const double required =
        1.0 / (kDefaultDynamicMaxOutputFramesPerSecond * timeStep);
    if (!std::isfinite(required)
        || required >= static_cast<double>(std::numeric_limits<int>::max())) {
        return std::numeric_limits<int>::max();
    }
    return std::max(1, static_cast<int>(std::ceil(required)));
}

// 时间积分格式。
//  - Newmark：经典 Newmark-β 族，γ/β 可调（默认平均加速度 γ=1/2, β=1/4，无条件稳定、无数值阻尼）。
//  - HHTAlpha：HHT-α，引入可控的高频数值阻尼，更适合索膜结构高频噪声。
enum class DynamicIntegrator {
    Newmark,
    HHTAlpha
};

// 动力荷载的时间函数类型。
enum class DynamicLoadTimeFunction {
    Constant,       // 常值（amplitude）
    Ramp,           // 从 0 线性升到 amplitude（startTime 起，duration 内）
    HalfSinePulse,  // 半正弦冲击脉冲：startTime 起，duration 内 amplitude*sin(pi*(t-t0)/T)
    Rectangular,    // 矩形脉冲：[startTime, startTime+duration] 内取 amplitude
    Table           // 分段线性时程表 timeAmplitudeTable: {t, scale}
};

// 一个动力荷载工况 = 空间荷载模式 × 时间函数。
// 既可表达“输入动力荷载时程”（Table/任意时间函数），也可表达“冲击”（HalfSinePulse/Rectangular）。
struct DynamicLoadCase {
    QString name;
    // 空间荷载模式：节点集中力 [subnodeId, Fx, Fy, Fz]，与静力 loadTable 同形。
    std::vector<std::array<double, 4>> nodalForces;
    // 空间荷载模式的来源静力荷载工况 id（冲击模拟用）。非空时由运行期在有模型的地方
    // 把这些工况里的点荷载解析并累加进 nodalForces（见 MainWindow 的解析逻辑），
    // 从而复用已建好的静力荷载工况作为冲击的空间分布。持久化只存 id，随模型变化自动更新。
    std::vector<int> sourceLoadGroupIds;
    DynamicLoadTimeFunction timeFunction = DynamicLoadTimeFunction::Constant;
    double amplitude = 1.0;
    double startTime = 0.0;
    double duration = 0.0;
    std::vector<std::array<double, 2>> timeAmplitudeTable;
};

// 地震地面运动（一致激励）。有效地震荷载 F_eff(t) = -M·ι·a_g(t)，ι 为激励方向的
// 影响向量（该方向全部平动自由度取 1）。可叠加多个方向（如双向地震）。
struct DynamicGroundMotion {
    QString name;
    int direction = 0;   // 0=X, 1=Y, 2=Z
    double scale = 1.0;  // 对 accelTable 数值的整体比例（如 PGA 调幅 / g→m/s² 换算后再缩放）
    // 加速度时程：{时间(s), a_g(m/s²)}。分段线性插值，保留端点，记录区间外取 0。
    std::vector<std::array<double, 2>> accelTable;
};

// 初始条件（均为相对平衡态的扰动）。
struct DynamicInitialCondition {
    // 节点初始速度 [subnodeId, vx, vy, vz]：用于冲击（初速度法，等价于冲量 m*Δv）/自由振动。
    std::vector<std::array<double, 4>> nodalVelocities;
    // 节点初始位移扰动 [subnodeId, dx, dy, dz]。
    std::vector<std::array<double, 4>> nodalDisplacements;
    // 直接给定的自由度向量（dof 维），便于程序化/自检（如用模态振型做初始位移）。
    // 若非空，会叠加到上面的逐节点设置之上。
    gt::math::Vector rawDisplacement;
    gt::math::Vector rawVelocity;
};

// 速度冲击的建模目标。Node 的 targetId 是广义节点 id（普通节点和刚体均属于广义节点）；
// Element 的 targetId 是普通模型单元 id；BeamElement 是梁单元 id。
// 运行期由有完整 GuiModel 的上游把目标展开为初始速度。
enum class DynamicVelocityTargetKind {
    Node = 0,
    Element = 1,
    BeamElement = 2
};

// 一个速度冲击定义：在 applicationTime 时刻给目标施加沿全局方向 direction、
// 大小为 speed (m/s) 的平动速度增量。direction 在运行期归一化；零向量或零速度
// 应由上游校验并忽略/报错。
struct DynamicVelocityImpact {
    DynamicVelocityTargetKind targetKind = DynamicVelocityTargetKind::Node;
    int targetId = 0;
    std::array<double, 3> direction = {0.0, 0.0, -1.0};
    double speed = 0.0;
    double applicationTime = 0.0;
};

// 速度冲击经 GuiModel 解析后的运行期节点事件。subnodeId 可指向普通节点或刚体的任一
// 所属子节点；求解器把 deltaVelocity 加到该节点/刚体的三个平动自由度上。
struct DynamicNodalVelocityImpulse {
    int subnodeId = 0;
    std::array<double, 3> deltaVelocity = {0.0, 0.0, 0.0};
    double applicationTime = 0.0;
};

// 断索事件：在绝对时刻 ruptureTime（秒）切断 GUI 单元 id 为 elementId 的索单元。
// 实现上把该单元在 elementTable 中所在行的轴向刚度（col2）与初力（col3）置零，使其
// 不再贡献力/刚度，但保留单元行与节点引用 → dof 布局与质量矩阵不变（自由质量由有效
// 雅可比中的 a0*M 项正则化，不会奇异）。断索前的状态在缩减后结构中不再平衡，由此产生
// 的不平衡力即为断索动力冲击来源。多根索按时刻先后累计切断。
struct CableRuptureEvent {
    int elementId = 0;
    double ruptureTime = 0.0;
};

// 驱动时程：随时间改变某根弹性索（elementTable type1）的原长（rest length），模拟
// 张拉/放松等主动驱动。原长变化量 ΔL(t)：
//  - 默认线性斜坡：t<startTime 取 0；[startTime, startTime+duration] 内线性升到
//    deltaLength；之后保持 deltaLength（驱动到位后锁定）。deltaLength<0 = 收缩（张拉）。
//  - timeDeltaTable 非空时优先：分段线性 {t, ΔL} 表，区间外按端点常值。
// 实现上每个时间步把该单元的原长参数改为 L0+ΔL(t)（L0 为建表时的原长）。元素 AD 覆盖
// 的线单元原位热更新参数（零开销）；未覆盖的线单元退化为整体重建 CasADi 系统（慢，
// 会告警）。仅 type1 弹性索可驱动（type0 力单元无原长语义）。
struct DrivenCableSchedule {
    int elementId = 0;
    double startTime = 0.0;
    double duration = 1.0;
    double deltaLength = 0.0;
    std::vector<std::array<double, 2>> timeDeltaTable;
};

// 驱动计划在时刻 t 的原长变化量 ΔL(t)。timeDeltaTable 非空按分段线性表（区间外端点
// 常值），否则线性斜坡 startTime→startTime+duration 升到 deltaLength、之后保持。
// 求解器与后处理建帧共用此函数，保证两边对"该时刻原长"的口径一致。
inline double drivenCableDeltaAt(const DrivenCableSchedule& schedule, double t) {
    const auto& tbl = schedule.timeDeltaTable;
    if (!tbl.empty()) {
        if (t <= tbl.front()[0]) {
            return tbl.front()[1];
        }
        if (t >= tbl.back()[0]) {
            return tbl.back()[1];
        }
        for (std::size_t i = 0; i + 1 < tbl.size(); ++i) {
            const double t0 = tbl[i][0];
            const double t1 = tbl[i + 1][0];
            if (t >= t0 && t <= t1 && t1 > t0) {
                const double w = (t - t0) / (t1 - t0);
                return tbl[i][1] * (1.0 - w) + tbl[i + 1][1] * w;
            }
        }
        return tbl.back()[1];
    }
    if (t <= schedule.startTime) {
        return 0.0;
    }
    if (!(schedule.duration > 0.0) || t >= schedule.startTime + schedule.duration) {
        return schedule.deltaLength;
    }
    return schedule.deltaLength * (t - schedule.startTime) / schedule.duration;
}

struct DynamicAnalysisProgress {
    QString stageKey;
    QString message;
    int step = 0;
    int totalSteps = 0;
    double time = 0.0;
    double progress = 0.0;
};

using DynamicProgressCallback = std::function<bool(const DynamicAnalysisProgress&)>;

struct DynamicAnalysisOptions {
    // 分析类型："seismic"（地震）/"cable_rupture"（断索）/"driven"（驱动）/
    // "impact"（冲击）。
    QString analysisType = QStringLiteral("seismic");
    bool useJointMotors = true; // only for driven time histories

    // 时间离散。
    double totalTime = 1.0;
    double timeStep = 1.0e-3;
    // 接触时间步控制：按最硬接触的特征周期 T_c 自动把用户时间步细分为整数个内部子步，
    // 使每个接触周期至少 contactStepsPerPeriod 步；关闭时只告警，不改时间步。
    bool autoContactTimeStep = true;
    int contactStepsPerPeriod = 40;
    int maxAutomaticContactSubsteps = 1000;

    // Friction is integrated at every accepted substep using current wrap angles.
    // Explicit segmented definitions are also accepted for prestressed legacy bases.
    bool considerCableFriction = false;
    std::vector<FrictionalCableDefinition> frictionalCables; // 运行期收集，不持久化
    double cableFrictionMu = 0.3;
    std::shared_ptr<SlidingCableLaw> slidingLaw; // runtime only
    std::shared_ptr<const gt::model::GuiModel> slidingModel;
    double cableFrictionSlipRelaxation = 1.0;

    // 静力平衡起步模式的初始状态来源：引用一个已求解的静力分析任务 id（0=未指定）。
    // 设计决策（2026-07-12 用户定案）：动力不再内部重解基准平衡（黑盒、配置不一致
    // 且无法调试），而是强制引用已完成静力任务的收敛解；静力荷载工况随之完全继承；
    // startFromCurrentState=true（当前状态起步）时忽略本字段。
    int baseStaticTaskId = 0;

    // 积分格式。
    DynamicIntegrator integrator = DynamicIntegrator::Newmark;
    double newmarkGamma = 0.5;
    double newmarkBeta = 0.25;
    double hhtAlpha = 0.0; // 仅 HHTAlpha 时生效，建议 [-1/3, 0]

    // 质量模型："consistent" 或 "lumped"。
    QString massModel = QStringLiteral("consistent");

    // Rayleigh 阻尼 C = rayleighAlphaM*M + rayleighBetaK*K0（K0 为平衡态切线刚度）。
    // 离散阻尼器单元为后续工作；此处默认 0，不影响无阻尼自由振动校验。
    double rayleighAlphaM = 0.0;
    double rayleighBetaK = 0.0;
    // 模态阻尼比 ζ（如钢结构 0.02）。>0 时运行期自动跑一次模态分析，按自振频率反算阻尼系数，
    // 覆盖上面的 αM/βK；==0 时按上面的 αM/βK 直接施加。用户只需直接填阻尼比，无需手算系数。
    double dampingRatio = 0.0;
    // 阻尼模型："rayleigh"（质量+刚度两项，按前两阶频率标定）/"stiffness"（纯刚度比例 βK=2ζ/ω1，
    // αM=0，对低频/刚体式运动几乎不阻尼，适合断索/倒塌——避免质量比例项过阻尼下落）。
    // 空字符串=自动：断索(cable_rupture)用 stiffness，其余用 rayleigh。
    QString dampingModel;

    // 每个时间步的非线性迭代：Newton-Raphson，线性求解模式由 linearSolver 控制：
    //  - "auto"（默认）：直接稀疏 LU；分解失败（典型原因：冗余约束/支座过约束使 KKT 奇异，
    //    或断索后瞬时机构化）时自动切换正则化 KKT（约束块对角 -ε，LM 式阻尼）并告警，
    //    切换后保持。约束相容（冗余支座彼此一致）时位移解不受影响。
    //  - "lu"：纯 LU，分解失败即中止（旧行为）。
    //  - "damped_lm"：从头使用正则化 KKT。已知模型过约束时可直接选此项，开销与 LU 同量级。
    QString linearSolver = QStringLiteral("auto");
    int maxNewtonIterations = 30;
    double residualTolerance = 1.0e-8;
    bool autoResidualTolerance = true;
    double stepTolerance = 1.0e-10;
    // 修正牛顿：时间步内复用首次分解，仅在收敛变慢时重新分解（提速）。
    bool modifiedNewton = false;

    // 荷载与初始条件。
    bool considerStaticLoads = false; // 是否把模型内静力荷载作为常值基线一并施加
    // 是否考虑地面接触（复用建模页配置的光滑罚函数法向接触，随 tables 进入动力残差/刚度）。
    // 典型用法：断索释放悬挂结构 → 自由下落 → 落地弹跳。注意配合纯刚度阻尼，
    // 质量比例阻尼会过阻尼自由下落。
    bool considerGroundContact = false;
    // Surface contact is opt-in. Old projects retain their nodal contact geometry.
    bool rigidBodyContact = false;
    bool rigidNodeContact = false;
    bool excludeJointContacts = true;
    double contactStiffness = 1.e5;
    double contactDampingRatio = 0.45;
    bool contactStickSlip = false;
    double staticFrictionMu = 0.0; // zero inherits frictionMu
    // Dynamic friction against the compressive normal reaction, including damping.
    double frictionMu = 0.0;
    // 摩擦正则化速度 v₀ (m/s)。越小越接近理想库仑，但切向等效阻尼 μN/v₀ 越大、矩阵越刚。
    double frictionRegularizationVelocity = 1.0e-3;
    // 起步状态：false（默认）= 先求基准平衡态再绕其做时程（旧行为，适合振动类工况）；
    // true = 跳过平衡求解，以当前存储几何直接起步，初始不平衡力（如悬空构型未被平衡的
    // 自重）即动力激励来源——适合自由下落/释放类工况，此时会解 a₀=M⁻¹(F−r) 作为初始加速度。
    bool startFromCurrentState = false;
    std::vector<DynamicLoadCase> loadCases;
    std::vector<DynamicGroundMotion> groundMotions; // 地震一致激励
    // 冲击模拟的持久化速度输入；可与 loadCases 荷载冲击叠加。
    std::vector<DynamicVelocityImpact> velocityImpacts;
    // 运行期字段：上游把 velocityImpacts 解析、去重为节点/刚体平动速度事件后写入；不持久化。
    std::vector<DynamicNodalVelocityImpulse> resolvedVelocityImpulses;
    DynamicInitialCondition initialCondition;

    // 断索事件（analysisType=="cable_rupture" 时使用；非空即生效）。各事件按绝对时刻
    // 在时程中切断指定索单元，详见 CableRuptureEvent。
    std::vector<CableRuptureEvent> cableRuptures;

    // 自动断索识别（应力触发）：analysisType=="cable_rupture" 且 autoRuptureByStress==true
    // 且 ruptureStressThreshold>0 时启用。每个时间步（含 t=0 的初始静力态）计算每根仍存活的
    // 索单元的轴向拉应力 σ=N/A（N=EA/L0·(L−L0)，A 取 SolverTables.lineElementAreas），超过
    // 阈值即在该时刻切断；断索后力重分配可能触发级联断索。启用后 cableRuptures 可为空（不再
    // 强制手动指定），手动事件与自动识别可并存。仅统计拉应力（压/松弛不触发）。
    bool autoRuptureByStress = false;
    double ruptureStressThreshold = 0.0; // Pa；<=0 视为未设置（不触发）

    // 驱动时程（analysisType=="driven" 时使用；非空即生效）。各计划按时间改变指定
    // 弹性索的原长，详见 DrivenCableSchedule。
    std::vector<DrivenCableSchedule> cableDrives;

    // Optional SI body mass properties and joint-space servo schedules.
    QJsonObject robotDynamics;

    // 输出控制：每隔 N 步保存一帧；是否保存变形节点坐标。
    int outputEveryNSteps = 1;
    bool storeDeformedNodeTables = false;

    DynamicProgressCallback progressCallback;
};

struct DynamicStepState {
    int index = 0;
    double time = 0.0;
    int newtonIterations = 0;
    double residualNorm = std::numeric_limits<double>::quiet_NaN();
    bool converged = false;
    double kineticEnergy = 0.0;
    double modalProjection = 0.0; // 可选：在某个参考振型上的投影（自检用）
    gt::math::Vector displacement; // q（dof 维），相对求解坐标
    gt::math::Vector velocity;
    gt::math::Vector acceleration;
    // 与 DynamicAnalysisResult::frictionSegmentElementIds 同下标的逐帧有效原长。
    std::vector<double> frictionSegmentRestLengths;
    std::vector<DrivenFrictionContactStepResult> frictionContacts;
    gt::math::Matrix nodeTable; // 仅 storeDeformedNodeTables 时填充
    std::vector<FrameForce> frameForces;
};

struct DynamicAnalysisResult {
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    QString massModelUsed = QStringLiteral("consistent");
    QString integratorUsed = QStringLiteral("newmark");
    double newmarkGamma = 0.5;
    double newmarkBeta = 0.25;
    bool completed = false;
    int totalSteps = 0;
    int completedSteps = 0;
    double requestedTimeStep = 0.0;
    double timeStepUsed = 0.0;
    double recommendedContactTimeStep = 0.0;
    int contactSubsteps = 1;
    std::vector<DynamicStepState> steps;
    std::vector<gt::model::MotorHistory> motorHistory;
    // 连续索摩擦段 id，只存一次；每帧仅保存同下标的有效原长，避免重复 id 的内存开销。
    std::vector<int> frictionSegmentElementIds;
    std::vector<QString> warnings;
    gt::math::Vector equilibriumState; // 时程的参考平衡态（dof+constraint）
    // 平动子节点 → dof 基址（3*(solverId-1)），供后处理把节点映射到位移/速度/加速度分量。
    std::unordered_map<int, int> subnodeToDofBase;
    // 实际发生的断索（手动 + 自动应力触发统一记录）：单元 id + 断裂时刻。后处理据此逐帧
    // 清零已断索内力并在最终态移除断索——自动模式下断索在运行期才确定，须用此列表而非 options。
    std::vector<CableRuptureEvent> triggeredRuptures;
};

inline QString dynamicIntegratorKey(DynamicIntegrator integrator) {
    return integrator == DynamicIntegrator::HHTAlpha ? QStringLiteral("hht_alpha")
                                                     : QStringLiteral("newmark");
}

} // namespace gt::analysis
