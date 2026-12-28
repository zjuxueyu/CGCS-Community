#pragma once

#include <QDateTime>
#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// Legacy constraint tables end at column 9. Spring columns are optional.
inline constexpr int kConstraintSlidingStiffnessColumn = 10;
inline constexpr int kConstraintRotationalStiffnessColumn = 11;
inline constexpr int kElasticConstraintColumnCount = 12;

struct BodyRecord {
    int nodeId = 0;
    QString kind;
    QString name;
    int solverType = 0;
    int baseIndex = -1;
    std::vector<int> ownedSubnodeIds;
    std::vector<int> activeSubnodeIds;
    std::vector<int> solverNodeIds;
    std::vector<gt::math::Vector3> initialOwnedCoords;
    std::vector<gt::math::Vector3> initialActiveCoords;
    double mass = 0.0;
};

struct SuperElementRecord {
    int id = 0;
    std::vector<int> solverNodeIds;
    std::vector<gt::math::Vector3> referenceCoords;
    gt::math::Matrix stiffnessMatrix;
};

struct NodePositionRegularizationRecord {
    int solverNodeId = 0;
    gt::math::Vector3 referenceCoord = gt::math::Vector3::Zero();
    double stiffness = 0.0;
};

struct BeamElementRecord {
    int id = 0;
    int startSolverNodeId = 0;
    int endSolverNodeId = 0;
    int startBaseIndex = -1;
    int endBaseIndex = -1;
    bool startUsesRigidBodyKinematics = false;
    bool endUsesRigidBodyKinematics = false;
    gt::math::Vector3 referenceStart = gt::math::Vector3::Zero();
    gt::math::Vector3 referenceEnd = gt::math::Vector3::Zero();
    gt::math::Vector3 referenceAxisY = gt::math::Vector3(0.0, 1.0, 0.0);
    gt::math::Vector3 referenceAxisZ = gt::math::Vector3(0.0, 0.0, 1.0);
    double referenceLength = 0.0;
    double elasticModulus = 0.0;
    double area = 0.0;
    double inertiaY = 0.0;
    double inertiaZ = 0.0;
    double density = 0.0;
    double poissonRatio = 0.3;
    double torsionConstant = 0.0;
    double axialRigidity = 0.0;
    double torsionalRigidity = 0.0;
    double thermalStrain = 0.0;
    double shearComplianceY = 0.0;
    double shearComplianceZ = 0.0;
    gt::math::Vector3 distributedLoadWeight = gt::math::Vector3::Zero();
};

struct BeamEndMomentRecord {
    int id = 0;
    double startMy = 0.0;
    double endMy = 0.0;
    double startMz = 0.0;
    double endMz = 0.0;
};

enum class InflationPressureMode {
    ConstantPressure,
    SealedGas
};

struct InflationLoadRecord {
    int id = 0;
    InflationPressureMode pressureMode = InflationPressureMode::ConstantPressure;
    double initialGaugePressure = 0.0;
    double externalPressure = 101325.0;
    double referenceVolume = 0.0;
    double gasTemperature = 293.15;
    double volumeRegularization = 0.0;
    double directionSign = 1.0;
    std::vector<std::array<int, 3>> membraneTriangles;
    std::vector<std::array<int, 3>> capTriangles;
};

struct ContactMesh {
    int nodeId = 0;
    std::vector<gt::math::Vector3> vertices; // offsets from mean of active subnodes
    std::vector<std::array<int, 3>> triangles;
    bool disabled = false;
    gt::math::Vector3 sphereCenter = gt::math::Vector3::Zero();
    double sphereRadius = 0.;
};

struct SolverTables {
    gt::math::Matrix nodeTable;
    gt::math::Matrix elementTable;
    gt::math::Matrix membraneTable;
    double membraneAreaSmoothing = 0.0;
    gt::math::Matrix loadTable;
    gt::math::Matrix momentLoadTable;
    gt::math::Matrix constraintTable;
    // 地面接触：每行 [solverId, subnodeId, groundZ, stiffness, activationDistance,
    // smoothWidth, dampingRatio]；旧 6 列表的阻尼比按 0 处理。
    gt::math::Matrix groundContactTable;
    // 点对点球面接触对：每行 [solverIdA(1基), solverIdB(1基), 模型elementId,
    // contactDistance, stiffness, activationDistance, smoothWidth, modeSign, dampingRatio]。
    // modeSign=+1 排斥（E=+½k·p²），=-1 吸附（E=−½k·p²，激活范围内越近吸得越狠）；
    // 旧表只有 7/8 列时按排斥/零阻尼处理。接触单元是一等公民：建模里存在即所有分析无条件考虑。
    gt::math::Matrix contactPairTable;
    std::unordered_map<int, int> subnodeIdToSolverId;
    std::vector<int> solverNodeToSubnodeId;
    std::vector<int> referencedSubnodeIds;
    std::vector<BodyRecord> bodyRecords;
    std::vector<ContactMesh> contactMeshes;
    QHash<int,QJsonObject> axialSprings; // index into lineElementIds, excluding body rows
    // Unmodified model overrides, needed when dynamics also has legacy task settings.
    QJsonObject modelContactOptions;
    QJsonArray surfaceContacts; // Surface pairs for the active equilibrium step.
    QJsonArray pulleys; // Optional finite-radius sheaves on three-site cable elements.
    std::vector<std::pair<int,int>> jointBodyPairs;
    std::vector<gt::model::MotorChannel> jointMotors;
    // Self weight already applied at the active-node centroid, including the load factor.
    // Used only for the additional moment of an explicit offset center of mass.
    double selfWeightAcceleration = 0.0;
    std::vector<int> modelElementIds;
    std::vector<int> lineElementIds;
    std::vector<int> membraneElementIds;
    std::vector<double> lineElementMasses;
    // 每根线单元（与 lineElementIds 同序）的横截面积 A（m²），用于按应力 σ=N/A 判据。
    // 优先取 element.area；未设时回退 EA/E（stiffness/elasticModulus）。<=0 表示不可用。
    std::vector<double> lineElementAreas;
    std::vector<double> membraneElementMasses;
    std::vector<SuperElementRecord> superElementRecords;
    std::vector<NodePositionRegularizationRecord> nodePositionRegularizations;
    std::vector<BeamElementRecord> beamElementRecords;
    std::vector<InflationLoadRecord> inflationLoadRecords;
};

struct TransientJointDriveConstraint {
    int constraintId = 0;
    QString jointType;
    QString coordinate;
    double targetValue = 0.0;
};

// 位移加载：驱动模拟逐步把某个支座平动自由度按给定坐标锁住。
// targetCoordinate 与支座 precisePrescribedTranslation 同语义——是绝对坐标而不是位移增量。
// 覆盖模型本身已固定的自由度时，建表要抑制原有那一行，否则同一自由度出现两条约束会让
// KKT 矩阵秩亏（参见支座冗余致奇异的历史问题）。未固定的自由度则由这里临时补一行。
struct TransientSupportDriveConstraint {
    int constraintId = 0;
    int dof = 0; // 0/1/2 = x/y/z
    double targetCoordinate = 0.0;
};

struct FormFindingIteration {
    int iteration = 0;
    // Solvers with watchdog steps (improved_lm, damped_newton) report the best residual so far,
    // i.e. that of the solution returned if the solve stopped here; trialResidualNorm is the
    // residual at the current iterate, higher than residualNorm during tolerated full steps.
    double residualNorm = 0.0;
    double trialResidualNorm = std::numeric_limits<double>::quiet_NaN();
    double lambda = 0.0;
    double lmxGradientShift = std::numeric_limits<double>::quiet_NaN();
    double stepNorm = 0.0;
    bool accepted = false;
    QDateTime timestamp = QDateTime::currentDateTimeUtc();
};

struct LmXWeakTrialDiagnostic {
    int iteration = 0;
    double lambda = 0.0;
    double gradientShift = 0.0;
    double alpha = 0.0;
    double residualNorm = 0.0;
    double trialResidualNorm = 0.0;
    double stepNorm = 0.0;
    gt::math::Vector x;
    gt::math::Vector delta;
    gt::math::Vector residual;
    gt::math::Vector trialResidual;
};

inline double residualRmsNorm(const gt::math::Vector& residual) {
    return residual.size() > 0
               ? residual.norm() / std::sqrt(static_cast<double>(residual.size()))
               : 0.0;
}

inline double defaultLmMinLambda() {
    return 1.0e-16;
}

inline double normalizedLmMinLambda(double value) {
    constexpr double kLegacyDefaultLmMinLambda = 1.0e-10;
    if (!std::isfinite(value) || value <= 0.0) {
        return defaultLmMinLambda();
    }
    if (std::abs(value - kLegacyDefaultLmMinLambda)
        <= kLegacyDefaultLmMinLambda * 1.0e-9) {
        return defaultLmMinLambda();
    }
    return value;
}

inline QString normalizedFormFindingAlgorithm(const QString& algorithmName) {
    const QString value = algorithmName.trimmed().toLower();
    if (value == QStringLiteral("lm")
        || value == QStringLiteral("improved_lm")
        || value == QStringLiteral("lm_unit_damping")
        || value == QStringLiteral("lm_x")
        || value == QStringLiteral("lm_qr")
        || value == QStringLiteral("lm_membrane")
        || value == QStringLiteral("damped_newton")
        || value == QStringLiteral("broyden")) {
        return value;
    }
    return QStringLiteral("improved_lm");
}

class SlidingCableLaw;
struct FormFindingOptions {
    std::shared_ptr<SlidingCableLaw> slidingLaw; // transient, only for a coupled history
    struct LoadGroupFactor {
        int loadGroupId = 0;
        double factor = 1.0;
    };

    QString solverAlgorithm = QStringLiteral("improved_lm");
    bool considerLoads = false;
    bool considerSelfWeight = false;
    // Only driven histories that request joint actuation need extra orientation DOFs.
    bool includeJointMotors = false;
    bool includeRigidContact = false;
    bool considerGroundContact = false;
    bool estimateInitialLagrangeMultipliers = false;
    std::vector<int> activeLoadGroupIds;
    std::vector<LoadGroupFactor> loadGroupFactors;
    // 仅供运行期建表：把没有被单元/荷载/约束引用、但仍需参与求解的子节点纳入自由度。
    // 例如速度冲击中的孤立刚体。项目文件无需持久化该临时字段。
    std::vector<int> additionalReferencedSubnodeIds;
    int maxIterations = 10000;
    bool autoResidualTolerance = true;
    double residualTolerance = 1.0e-6;
    double stepTolerance = 1.0e-7;
    double initialLambda = 1.0e-3;
    double lambdaFactor = 10.0;
    double maxLambda = 1.0e9;
    double minLambda = defaultLmMinLambda();
    double finiteDifferenceStep = 1.0e-8;
    std::vector<double> membraneHomotopyFactors;
    // Design equilibrium only: regenerate type0 membrane meshes between homotopy stages.
    // Fixed-topology analysis/optimization and construction callers leave this disabled.
    bool remeshMembranesBetweenHomotopyStages = false;
    // Number of equilibrium rows/coordinates; rows and unknowns after it are constraints and their
    // multipliers. The solver chooses the units of the two blocks separately.
    int dofCountHint = 0;
    gt::math::Vector initialGuess;
    std::vector<gt::model::InflationLoad> transientInflationLoads;
    std::vector<TransientJointDriveConstraint> transientJointDriveConstraints;
    std::vector<TransientSupportDriveConstraint> transientSupportDriveConstraints;
    QJsonObject contactOptions; // Task-local geometry, including the accepted slip reference.
    // A driven increment carries the merged settings plus its own slip state.
    bool resolvedContactOptions = false;
    std::function<bool(const FormFindingIteration&)> iterationCallback;
    std::function<void(const LmXWeakTrialDiagnostic&)> lmxWeakTrialCallback;
    std::function<void(const QString& stage, double elapsedMs)> stageCallback;
};

struct LevenbergMarquardtOutput {
    int iterations = 0;
    int functionEvaluations = 0;
    double lambda = 0.0;
    QString algorithm;
    QString linearSolveMethod;
    int linearSolveCholCount = 0;
    int linearSolveLdltCount = 0;
    int linearSolveSvdCount = 0;
    int linearSolveLltCount = 0;
    double residualEvalTimeMs = 0.0;
    double jacobianEvalTimeMs = 0.0;
    double normalEquationTimeMs = 0.0;
    double linearSolveTimeMs = 0.0;
    std::vector<FormFindingIteration> history;
    // exitFlag 1 although the residual is above the tolerance: what is left is rounding. The exact
    // Newton correction is below what the coordinates resolve and does not reduce the residual.
    bool convergedAtPrecisionLimit = false;
    double precisionLimitResidualRatio = 0.0;  // residual RMS / tolerance when converged that way
};

struct LevenbergMarquardtResult {
    gt::math::Vector x;
    gt::math::Vector residual;
    int exitFlag = 0;
    LevenbergMarquardtOutput output;
};

// Compact, accepted physical reactions. Components are world frame forces
// acting on body A (node id for contacts, subnode id for a support).
struct FrameForce {
    enum class Kind { Support=0, Surface=1, JointForce=2, JointTorque=3, SupportMoment=4, Pressure=5, Spring=6 };
    // Spring: a=element id, value=(viscous force, rate, cumulative dissipation), normal=total force.
    Kind kind = Kind::Support;
    int a = 0;
    int b = 0;        // Opposite body id (0 for ground), joint row or inflation load id.
    int pairIndex = -1; // Zero-based index within surfaceContacts, or -1.
    gt::math::Vector3 value = gt::math::Vector3::Zero();
    double normal = 0.; // Sum of compressive normal loads at surface patches.
};

struct FormFindingResult {
    std::shared_ptr<const gt::model::GuiModel> remeshedModel;
    int membraneRemeshingPasses = 0;
    // Retained regions, reset initial surfaces and other remeshing outcomes the
    // user should see in the task summary (runtime only, not persisted).
    QStringList membraneRemeshingNotes;
    SolverTables tables;
    gt::math::Vector solution;
    // 未缩放的物理残差（力/力矩/约束原始量纲），供反力、诊断等下游使用。
    gt::math::Vector residual;
    // 求解器收敛判据口径的 RMS 残差：LM 在行缩放（转动行、约束行）后的方程上迭代，
    // 监控曲线画的、与残差容差比较的都是它，和 residualRmsNorm(residual) 不是同一个量。
    // 仅用于显示；NaN 表示来源未记录（旧项目/未缩放路径），显示时回退到物理残差。
    double convergenceResidualNorm = std::numeric_limits<double>::quiet_NaN();
    gt::math::Matrix solvedNodeTable;
    std::unordered_map<int, gt::math::Vector3> solvedSubnodeCoords;
    std::vector<double> elementForces;
    std::unordered_map<int, std::vector<double>> elementSegmentForces;
    std::vector<double> beamElementForces;
    std::vector<BeamEndMomentRecord> beamEndMoments;
    std::vector<FrameForce> frameForces;
    int exitFlag = 0;
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    QString derivativeBackend = QStringLiteral("casadi_native");
    QString initialGuessSource = QStringLiteral("geometry_default");
    LevenbergMarquardtOutput output;
};

// 结果面板/任务树显示的 RMS 残差：与监控曲线、残差容差同一口径。
inline double convergenceResidualRmsNorm(const FormFindingResult& result) {
    return std::isfinite(result.convergenceResidualNorm) ? result.convergenceResidualNorm
                                                         : residualRmsNorm(result.residual);
}

} // namespace gt::analysis
