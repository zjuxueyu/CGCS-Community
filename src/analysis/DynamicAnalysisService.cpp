#include "analysis/SlidingCableLaw.h"
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/AugmentedContact.h"
#include "analysis/DynamicLoadScale.h"
#include "analysis/FrameReactions.h"
#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/PulleyCableTables.h"
#include <QJsonArray>
#include "analysis/DynamicAnalysisService.h"
#include "analysis/DriveEquilibrium.h"
#include "analysis/DynamicInflationDrives.h"
#include "analysis/SealedGas.h"
#include "analysis/LowRankSystem.h"
#include "analysis/PressureFrameForces.h"
#include "analysis/DriveTimePath.h"
#include "analysis/CableDriveSegments.h"
#include "analysis/SupportDrivePath.h"
#include "analysis/DrivenContact.h"
#include "analysis/ModelContactOptions.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <QStringList>
#include <Eigen/LU>
#include <Eigen/SparseQR>

#ifdef GT_HAS_MKL_PARDISO
#include <Eigen/PardisoSupport>
#endif

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingService.h"
#include "analysis/DampingModes.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/IdealJointSystem.h"
#include "model/AxialSpring.h"
#include "analysis/JointReactionGauge.h"

namespace gt::analysis {

namespace {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;

constexpr double kDynamicResidualToleranceScale = 10.0;
// 内部步 Newton 不收敛时自动二分重试的最大层数（最细 dt/2^8）。
constexpr int kMaxDynamicStepBisections = 8;
// 约束 KKT 投影的接触柔度低于未约束估计的该比例即视为法向被支座/约束固定。
constexpr double kConstrainedContactComplianceRatio = 1.0e-10;

// 自由度索引：平动求解节点的第 comp 个分量。与 ModalMassMatrixBuilder / 切线刚度的
// 子节点平动自由度索引。dof 排布按 BodyRecord.baseIndex 分配（前 3 个分量恒为平动，
// 见 CasadiEquilibriumSystemBuilder），6-dof 梁/刚体节点与 3-dof 平动节点的 baseIndex
// 不同，不能假设 3*(solverNodeId-1)。comp 取 0..2（平动）。
int dofIndexForSubnode(const SolverTables& tables, int subnodeId, int comp) {
    if (comp < 0 || comp > 2) {
        return -1;
    }
    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId == subnodeId) {
                return record.baseIndex + comp;
            }
        }
    }
    return -1;
}

// 把 dof×dof 稀疏块嵌入 unknown×unknown 稀疏矩阵的左上角（其余为 0）。
SparseMatrix embedDofBlock(const SparseMatrix& block, int unknownNumber) {
    std::vector<Triplet> triplets;
    triplets.reserve(static_cast<std::size_t>(block.nonZeros()));
    for (int outer = 0; outer < block.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(block, outer); it; ++it) {
            triplets.emplace_back(static_cast<int>(it.row()),
                                  static_cast<int>(it.col()),
                                  it.value());
        }
    }
    SparseMatrix embedded(unknownNumber, unknownNumber);
    embedded.setFromTriplets(triplets.begin(), triplets.end());
    embedded.makeCompressed();
    return embedded;
}


// 分段线性插值地面加速度；超出记录区间按 0（地震记录前后地面静止）。
double interpolateGroundAccel(const std::vector<std::array<double, 2>>& table, double t) {
    if (table.empty() || t < table.front()[0] || t > table.back()[0]) {
        return 0.0;
    }
    const auto right = std::lower_bound(table.begin(), table.end(), t,
        [](const auto& row, double time) { return row[0] < time; });
    if (right == table.begin() || (*right)[0] == t) {
        return (*right)[1];
    }
    const auto& left = *(right - 1);
    const double w = (t - left[0]) / ((*right)[0] - left[0]);
    return left[1] * (1.0 - w) + (*right)[1] * w;
}

Vector buildLoadPattern(const DynamicLoadCase& loadCase,
                        const SolverTables& tables,
                        int dofNumber,
                        std::vector<QString>* warnings) {
    Vector pattern = Vector::Zero(dofNumber);
    for (const auto& force : loadCase.nodalForces) {
        const int subnodeId = static_cast<int>(std::llround(force[0]));
        bool mapped = false;
        for (int comp = 0; comp < 3; ++comp) {
            const int dofIndex = dofIndexForSubnode(tables, subnodeId, comp);
            if (dofIndex >= 0 && dofIndex < dofNumber) {
                pattern(dofIndex) += force[1 + comp];
                mapped = true;
            }
        }
        if (!mapped && warnings != nullptr) {
            warnings->push_back(
                QStringLiteral("荷载工况 %1 的节点 %2 未能映射到平动自由度，已忽略。")
                    .arg(loadCase.name)
                    .arg(subnodeId));
        }
    }
    return pattern;
}

double kineticEnergy(const SparseMatrix& mass, const Vector& velocity) {
    if (velocity.size() != mass.rows()) {
        return 0.0;
    }
    return 0.5 * velocity.dot(mass * velocity);
}

double medianPositive(std::vector<double>* values) {
    if (values == nullptr || values->empty()) {
        return 0.0;
    }
    const std::size_t mid = values->size() / 2;
    std::nth_element(values->begin(), values->begin() + static_cast<std::ptrdiff_t>(mid), values->end());
    double median = (*values)[mid];
    if (values->size() % 2 == 0 && mid > 0) {
        std::nth_element(values->begin(),
                         values->begin() + static_cast<std::ptrdiff_t>(mid - 1),
                         values->begin() + static_cast<std::ptrdiff_t>(mid));
        median = 0.5 * (median + (*values)[mid - 1]);
    }
    return median;
}

// Gas stiffness in the frozen Rayleigh matrix need not be evaluated at the
// current trial state. Retain that basis separately, including across a
// reference-volume change or a substep retry with different Newmark a1.
struct GasDamping {
    Matrix basis;
    Vector signs;

    void freeze(const SealedGas& gas, const Vector& state, double betaK) {
        basis = std::sqrt(std::abs(betaK)) * gas.columns(state);
        signs = gas.signs(state);
        if (betaK < 0.) signs *= -1.;
    }

    void addForce(Vector& force, const Vector& velocity, double scale = 1.) const {
        if (!basis.cols()) return;
        const auto dofs = basis.topRows(velocity.size());
        const Vector modes = signs.cwiseProduct(dofs.transpose() * velocity);
        force.noalias() += scale * (dofs * modes);
    }

    // J_eff = J_sparse + left * right^T. The stiffness and viscous terms
    // have independent directions as soon as the chamber deforms.
    std::pair<Matrix, Matrix> correction(const SealedGas* gas, const Vector& state, double a1) const {
        Matrix right = gas ? gas->columns(state) : Matrix(state.size(), 0);
        Vector weights = gas ? gas->signs(state) : Vector();
        if (basis.cols()) {
            right.conservativeResize(Eigen::NoChange, right.cols() + basis.cols());
            right.rightCols(basis.cols()) = std::sqrt(std::abs(a1)) * basis;
            weights.conservativeResize(right.cols());
            weights.tail(signs.size()) = (a1 < 0. ? -1. : 1.) * signs;
        }
        Matrix left = right * weights.asDiagonal();
        return {std::move(left), std::move(right)};
    }
};

// 与找形一致的自动方程行缩放：按平动/转动/约束分组取中位行范数，把转动行、约束行
// 缩放到与平动（结构）行同量级。这里**从有效雅可比 J_eff=K_T+a0M+a1C 计算**，从而平衡
// 被 a0M 抬高的 dof 行与 O(1) 的约束行，缓解 KKT 鞍点矩阵随 Δt 减小而变病态的问题。
// 缩放为左乘对角阵，不改变解，只改善条件数（钳位区间与找形相同）。
Vector computeKktRowScale(const SparseMatrix& jeff0,
                          const SolverTables& tables,
                          int dofNumber,
                          int unknownNumber, const Vector& fullRowSq = {}) {
    Vector rowScale = Vector::Ones(std::max(0, unknownNumber));
    if (jeff0.rows() != unknownNumber || jeff0.cols() != unknownNumber || unknownNumber <= 0) {
        return rowScale;
    }
    Vector rowSq = fullRowSq;
    if (!rowSq.size()) {
        rowSq = Vector::Zero(unknownNumber);
        for (int k = 0; k < jeff0.outerSize(); ++k)
            for (SparseMatrix::InnerIterator it(jeff0, k); it; ++it)
                rowSq[it.row()] += it.value() * it.value();
    }
    const auto rowNorm = [&](int r) { return std::sqrt(rowSq[r]); };

    std::vector<int> translationRows;
    std::vector<int> rotationRows;
    const auto addRow = [&](int row, std::vector<int>* target) {
        if (target != nullptr && row >= 0 && row < dofNumber) {
            target->push_back(row);
        }
    };
    for (const BodyRecord& rec : tables.bodyRecords) {
        if (rec.baseIndex < 0) {
            continue;
        }
        if (rec.solverType == 3 || rec.solverType == 6) {
            addRow(rec.baseIndex + 0, &translationRows);
            addRow(rec.baseIndex + 1, &translationRows);
            addRow(rec.baseIndex + 2, &translationRows);
            addRow(rec.baseIndex + 3, &rotationRows);
            addRow(rec.baseIndex + 4, &rotationRows);
            addRow(rec.baseIndex + 5, &rotationRows);
        } else if (rec.solverType == 2) {
            addRow(rec.baseIndex + 0, &translationRows);
            addRow(rec.baseIndex + 1, &translationRows);
            addRow(rec.baseIndex + 2, &translationRows);
            addRow(rec.baseIndex + 3, &rotationRows);
            addRow(rec.baseIndex + 4, &rotationRows);
        } else if (rec.solverType == 4) {
            addRow(rec.baseIndex + 0, &translationRows);
            addRow(rec.baseIndex + 1, &translationRows);
            addRow(rec.baseIndex + 2, &translationRows);
        }
    }
    std::vector<int> constraintRows;
    for (int r = dofNumber; r < unknownNumber; ++r) {
        constraintRows.push_back(r);
    }

    const auto medianOver = [&](const std::vector<int>& rows) {
        std::vector<double> values;
        values.reserve(rows.size());
        for (int r : rows) {
            const double n = rowNorm(r);
            if (std::isfinite(n) && n > 0.0) {
                values.push_back(n);
            }
        }
        return medianPositive(&values);
    };
    std::vector<int> structuralRows;
    structuralRows.reserve(static_cast<std::size_t>(std::max(0, dofNumber)));
    for (int r = 0; r < dofNumber; ++r) {
        structuralRows.push_back(r);
    }
    const double translationMedian = medianOver(translationRows);
    const double rotationMedian = medianOver(rotationRows);
    const double structuralMedian = medianOver(structuralRows);
    const double constraintMedian = medianOver(constraintRows);

    if (translationMedian > 0.0 && rotationMedian > 0.0) {
        const double rotationScale = std::clamp(translationMedian / rotationMedian, 1.0e-3, 1.0e3);
        for (int r : rotationRows) {
            if (r >= 0 && r < rowScale.size()) {
                rowScale(r) = rotationScale;
            }
        }
    }
    if (structuralMedian > 0.0 && constraintMedian > 0.0) {
        const double constraintScale = std::clamp(structuralMedian / constraintMedian, 1.0, 1.0e12);
        for (int r : constraintRows) {
            if (r >= 0 && r < rowScale.size()) {
                rowScale(r) = constraintScale;
            }
        }
    }
    return rowScale;
}

// 与 LM 求解器同款开关：GT_LINEAR_SOLVER=eigen/original/legacy 时强制走 Eigen 求解器。
bool preferEigenLinearSolver() {
    const char* raw = std::getenv("GT_LINEAR_SOLVER");
    if (raw == nullptr) {
        return false;
    }
    const QString value = QString::fromLocal8Bit(raw).trimmed().toLower();
    return value == QStringLiteral("eigen")
           || value == QStringLiteral("original")
           || value == QStringLiteral("legacy");
}

void scaleSparseRows(SparseMatrix* matrix, const Vector& rowScale) {
    if (matrix == nullptr || rowScale.size() != matrix->rows()) {
        return;
    }
    for (int k = 0; k < matrix->outerSize(); ++k) {
        for (SparseMatrix::InnerIterator it(*matrix, k); it; ++it) {
            const int r = static_cast<int>(it.row());
            if (r >= 0 && r < rowScale.size()) {
                const double s = rowScale(r);
                if (s != 1.0) {
                    it.valueRef() *= s;
                }
            }
        }
    }
    matrix->makeCompressed();
}

// A task can replace an installed channel without changing the model, its
// motor definitions or the DOF layout used when forming its initial state.
void applyMotorOverrides(SolverTables& tables, const QJsonArray& overrides) {
    std::unordered_set<std::size_t> seen;
    for (const auto& value : overrides) {
        const auto spec = value.toObject();
        const int id = spec["jointId"].toInt(-1);
        const auto key = spec["axis"].toString();
        auto& channels = tables.jointMotors;
        const auto it = std::find_if(channels.begin(), channels.end(), [&](const auto& channel) {
            return channel.jointId == id && channel.motor.axis == key;
        });
        if (it == channels.end() || id <= 0)
            throw std::invalid_argument("Task override refers to a missing or disabled joint motor.");
        if (!seen.insert(static_cast<std::size_t>(it - channels.begin())).second)
            throw std::invalid_argument("Duplicate joint motor override in the same task.");
        // The installed channel already fixes the coordinate and its type.
        const auto type = key == "rotation" || key == "translation" ? "cylindrical" : "spherical";
        it->motor = gt::model::jointMotorsFromJson({spec}, type).at(0);
    }
    std::erase_if(tables.jointMotors, [](const auto& channel) { return !channel.motor.enabled; });
}



} // namespace

static DynamicAnalysisResult integrateTimeHistory(const SolverTables& inputTables,
        const Vector& equilibriumState, const DynamicAnalysisOptions& supplied,
        const std::unordered_set<int>* stressRuptureCableIds,
        const CableTrajectoryDerivative* requested, const DriveTimePath* path=nullptr,
        FrameCoordinates* frameCoordinates=nullptr) {
    DynamicAnalysisResult result;
    const auto& modelSettings=inputTables.modelContactOptions;
    const bool unified=modelSettings.value("unifiedContact").toBool();
    const bool unifiedGround=unified && inputTables.groundContactTable.rows()>0;
    const bool fromModel=modelSettings.contains("surfaceContacts");
    auto settings=mergeModelContactOptions(modelSettings,supplied.robotDynamics);
    if(path && !fromModel && !inputTables.surfaceContacts.isEmpty()) settings["surfaceContacts"]=inputTables.surfaceContacts;
    // The model owns geometry. The initial equilibrium owns its preload.
    auto initialPairs=settings.value("surfaceContacts").toArray();
    for(int i=0;i<initialPairs.size() && i<inputTables.surfaceContacts.size();++i) {
        const auto source=inputTables.surfaceContacts.at(i).toObject();
        if(!source.contains("_al")) continue;
        auto row=initialPairs.at(i).toObject();
        if(usesAugmentedContact(row) && row.value("masterBody")==source.value("masterBody")
           && row.value("slaveBody")==source.value("slaveBody")) {
            row["_al"]=source.value("_al");
            initialPairs[i]=row;
            settings["surfaceContacts"]=initialPairs;
        }
    }
    settings.remove("rigidBodyContact"); // stored on DynamicAnalysisOptions, not a mass override
    // Task-only pulleys must not discard other elements' default sheaves.
    if (!modelSettings.contains("pulleys") && settings.contains("pulleys") && !inputTables.pulleys.isEmpty()) {
        if (!settings.value("pulleys").isArray())
            throw std::invalid_argument("robotDynamics.pulleys must be an array.");
        settings.insert("pulleys",mergedPulleyRows(settings.value("pulleys").toArray(),inputTables.pulleys));
    }
    const bool automatic=supplied.rigidBodyContact || modelSettings.value("rigidBodyContact").toBool();
    std::optional<DynamicAnalysisOptions> effective;
    if (automatic!=supplied.rigidBodyContact || settings!=supplied.robotDynamics) {
        effective.emplace(supplied);
        effective->rigidBodyContact=automatic;
        effective->robotDynamics=std::move(settings);
    }
    const auto& options=effective ? *effective : supplied;
    const auto patches=options.robotDynamics.value("surfaceContacts");
    if (!patches.isUndefined() && !patches.isArray())
        throw std::invalid_argument("robotDynamics.surfaceContacts must be an array.");
    // The unified path consumes all faces as spatial witnesses. Legacy integrated plane pairs
    // use the same incremental contact operator as displacement loading.
    QJsonArray incremental;
    std::vector<int> pairIndices;
    bool hasDynamicPairs=false;
    if (fromModel || automatic || !patches.toArray().empty()) {
        int index=0;
        for (const auto& patch:patches.toArray()) {
            if (!unified && patch.toObject().contains("facePair") && !usesAugmentedContact(patch.toObject())) {
                incremental.append(patch);
                pairIndices.push_back(index);
            } else hasDynamicPairs=true;
            ++index;
        }
    }
    if (!std::isfinite(options.timeStep) || !(options.timeStep > 0.0)
        || !std::isfinite(options.totalTime) || options.totalTime < options.timeStep
        || options.maxNewtonIterations < 1 || options.outputEveryNSteps < 1) {
        throw std::runtime_error("动力分析需要正步长、至少一个完整时间步，迭代次数和输出间隔必须为正。");
    }
    if (!std::isfinite(options.frictionMu) || options.frictionMu<0. ||
        !std::isfinite(options.staticFrictionMu) || options.staticFrictionMu<0. ||
        (options.contactStickSlip && options.staticFrictionMu>0. && options.staticFrictionMu<options.frictionMu) ||
        !std::isfinite(options.frictionRegularizationVelocity) || options.frictionRegularizationVelocity<=0. ||
        ((automatic || unifiedGround || hasDynamicPairs) && (!std::isfinite(options.contactStiffness) || options.contactStiffness<=0.
         || !std::isfinite(options.contactDampingRatio) || options.contactDampingRatio<0. || options.contactDampingRatio>5.)))
        throw std::invalid_argument("接触参数无效，请检查刚度、阻尼比、摩擦系数及摩擦正则化速度。");
    if (requested && (automatic || unifiedGround || hasDynamicPairs || !incremental.isEmpty() || (options.contactStickSlip && (options.frictionMu>0. || options.staticFrictionMu>0.))))
        throw std::invalid_argument("索长轨迹梯度暂不包含碰撞特征切换和切向历史，请使用正则摩擦与节点接触。");
    std::optional<SolverTables> preparedTables;
    std::unique_ptr<DynamicSurfaceContact> surfaces;
    const auto pulleyOptions = options.robotDynamics.value("pulleys");
    if (automatic || unifiedGround || hasDynamicPairs || incremental!=inputTables.surfaceContacts ||
        (!pulleyOptions.isUndefined() && pulleyOptions!=inputTables.pulleys)) {
        preparedTables.emplace(inputTables);
        preparedTables->surfaceContacts=incremental;
        applyPulleyOptions(*preparedTables, options.robotDynamics);
        if (automatic || unifiedGround || hasDynamicPairs)
            surfaces=std::make_unique<DynamicSurfaceContact>(*preparedTables,options,result.warnings);
    }
    const DynamicInflationDrives inflation(inputTables, options.analysisType == "driven"
        ? options.robotDynamics.value("inflationDrives") : QJsonValue(QJsonValue::Undefined));
    if (!inflation.empty()) {
        if (requested)
            throw std::invalid_argument("Cable trajectory derivatives with inflation drives are unavailable.");
        if (!preparedTables) preparedTables.emplace(inputTables);
        // Include the first target in the initial acceleration and damping.
        inflation.apply(*preparedTables, 0.);
    }
    const SolverTables& tables=preparedTables ? *preparedTables : inputTables;
    const auto pulleys = pulleyCableRows(tables);

    for (const auto& motion : options.groundMotions) {
        if (motion.direction < 0 || motion.direction > 2 || !std::isfinite(motion.scale)
            || motion.accelTable.size() < 2) {
            throw std::runtime_error("地震方向或比例无效，或加速度记录不足两个点。");
        }
        double previous = -std::numeric_limits<double>::infinity();
        for (const auto& row : motion.accelTable) {
            if (!std::isfinite(row[0]) || !(row[0] > previous) || !std::isfinite(row[1])
                || !std::isfinite(row[1] * motion.scale)) {
                throw std::runtime_error("地震记录的时间必须严格递增，时间和加速度必须为有限数值。");
            }
            previous = row[0];
        }
    }

    // 1) 构建能量法平衡系统（残差 r、切线刚度 K_T）。断索时会重建为缩减系统，故非 const。
    // Slip is solved locally from the last accepted material coordinates.
    // The structural KKT size and the impact projection stay unchanged.
    auto sliding=options.slidingLaw;
    if(!sliding && options.considerCableFriction){
        sliding=std::make_shared<SlidingCableLaw>(tables,options.slidingModel.get(),
                                                 options.cableFrictionMu,options.frictionalCables);
        if(sliding->empty())throw std::invalid_argument("当前模型没有可滑移的连续索。");
        sliding->restore(options.robotDynamics.value("_slidingBase").toArray());
    }
    const bool useCableFriction=bool(sliding);
    std::unordered_set<int> tensionOnly;
    for (const auto& value : options.robotDynamics.value("tensionOnly").toArray()) {
        if (value.toInt()<=0) throw std::invalid_argument("Invalid tension-only id.");
        tensionOnly.insert(value.toInt());
    }
    if (useCableFriction && !tensionOnly.empty())
        throw std::invalid_argument("Tension-only override cannot be combined with sliding friction.");
    // Keep the same order as ModalMassSystem::springResponse. Passive
    // springs retain their constitutive law when unrelated cables rupture.
    auto springRows = tables.axialSprings.keys();
    std::sort(springRows.begin(), springRows.end());
    std::vector<QJsonObject> springs;
    bool hasDashpots = false;
    for (int idx : springRows) {
        const int row = static_cast<int>(tables.elementTable.rows()) -
                        static_cast<int>(tables.lineElementIds.size()) + idx;
        if (idx < 0 || idx >= static_cast<int>(tables.lineElementIds.size()) ||
            row < 0 || tables.elementTable.cols() < 5)
            throw std::invalid_argument("Invalid axial spring table row.");
        const int id = tables.lineElementIds[idx];
        const auto targetsSpring = [id](const auto& item) { return item.elementId == id; };
        if (tensionOnly.count(id) ||
            std::any_of(options.cableRuptures.begin(), options.cableRuptures.end(), targetsSpring) ||
            std::any_of(options.cableDrives.begin(), options.cableDrives.end(), targetsSpring) ||
            (path && std::find(path->restLengthRows.begin(), path->restLengthRows.end(), row)
                         != path->restLengthRows.end()))
            throw std::invalid_argument("Cable rupture, tensionOnly and cable drives cannot target a spring.");
        if (useCableFriction)
            for (const auto& cable : options.frictionalCables)
                if (cable.originalElementId == id ||
                    std::find(cable.segmentElementIds.begin(), cable.segmentElementIds.end(), id)
                        != cable.segmentElementIds.end())
                    throw std::invalid_argument("A spring cannot be part of a sliding cable.");
        auto spec = tables.axialSprings.value(idx);
        spec["freeLength"] = tables.elementTable(row, 4);
        hasDashpots |= spec["damping"].toDouble() > 0;
        springs.push_back(std::move(spec));
    }
    detail::LengthPartials partials;
    if (requested && (requested->directions.empty() || !requested->sample ||
            useCableFriction || options.autoRuptureByStress || !options.cableRuptures.empty() ||
            !options.resolvedVelocityImpulses.empty())) {
        throw std::invalid_argument("Drive derivatives require smooth schedules without rupture or slip events.");
    }
    // Resolve task overrides before counting position constraints. A mode
    // change alters the multiplier block, never the mechanical DOF layout.
    ModalMassOptions massOptions;
    massOptions.enableJointMotors = options.useJointMotors && options.analysisType.trimmed().toLower() == "driven";
    massOptions.robotDynamics = options.robotDynamics;
    massOptions.robotDynamics.remove("pulleys");
    massOptions.robotDynamics.remove("surfaceContacts");
    massOptions.robotDynamics.remove("_slidingBase"); // restored by SlidingCableLaw above
    massOptions.robotDynamics.remove("inflationDrives");
    massOptions.robotDynamics.remove("quasiStatic");
    // Drive definitions and editor metadata are not inertia overrides.
    for (const auto key : {"supportDrives", "driveStepCount", "driveDynamicDt", "driveDynamicStride",
                           "cableDriveGroups", "cableDriveGroupIds", "segmentDriveGroups", "cableDriveSegments",
                           "preserveDriveOrder", "extraChambers"})
        massOptions.robotDynamics.remove(key);
    const auto jointSettings = massOptions.robotDynamics.take("jointDrives");
    const auto overrides = massOptions.robotDynamics.take("motorOverrides");
    std::optional<SolverTables> taskTables;
    // The model builder resolves attachment geometry once. During a trajectory
    // search the same tables are reused with different axis commands.
    if (massOptions.enableJointMotors && !jointSettings.isUndefined()) {
        if (!jointSettings.isArray())
            throw std::invalid_argument("jointDrives must be an array of joint settings.");
        QJsonArray enabled;
        for (const auto& drive : jointSettings.toArray())
            if (drive.toObject().value("enabled").toBool(true)) enabled.append(drive);
        if (static_cast<size_t>(enabled.size()) != tables.jointMotors.size())
            throw std::invalid_argument("Joint drive axes changed. Rebuild the dynamic model.");
        if (!enabled.isEmpty()) {
            taskTables.emplace(tables);
            applyMotorOverrides(*taskTables, enabled);
        }
    }
    if (massOptions.enableJointMotors && !overrides.isUndefined()) {
        if (!overrides.isArray())
            throw std::invalid_argument("motorOverrides must be an array of joint motor settings.");
        if (!overrides.toArray().isEmpty()) {
            if (!taskTables) taskTables.emplace(tables);
            applyMotorOverrides(*taskTables, overrides.toArray());
        }
    }
    const auto& activeTables = taskTables ? *taskTables : tables;
    std::vector<gt::model::JointMotor> ideal;
    if (massOptions.enableJointMotors)
        for (const auto &channel : activeTables.jointMotors)
            if (channel.motor.mode == "ideal")
                ideal.push_back(channel.motor);
    const int idealCount = static_cast<int>(ideal.size());
    if (idealCount && requested)
        throw std::invalid_argument("Cable trajectory derivatives are unavailable with prescribed joint motion.");
    // Modal calibration, implicit contact metrics and sensitivities consume
    // an explicit full tangent. Those paths keep their original AD system.
    const bool splitAllowed = !requested && !(unified && surfaces) && !(options.dampingRatio > 0.);
    std::shared_ptr<SealedGas> gas;
    const auto buildEquilibriumSystem = [&](const SolverTables& sourceTables) {
        if (splitAllowed) gas = SealedGas::prepare(sourceTables);
        std::optional<SolverTables> elastic;
        if (sliding || gas) {
            elastic.emplace(sourceTables);
            if (sliding) sliding->strip(*elastic);
            if (gas) SealedGas::strip(*elastic);
        }
        auto base=detail::buildParametric(elastic?*elastic:sourceTables,tensionOnly,requested?&partials:nullptr);
        if(sliding)sliding->attach(base,sourceTables);
        if (idealCount)
            detail::addIdealJointConstraints(base, activeTables, 0);
        if (gas) gas->attach(base);
        return base;
    };
    CasadiEquilibriumSystem system = buildEquilibriumSystem(tables);
    if (frameCoordinates) *frameCoordinates = system.coordinateFunction;
    const SupportDrivePath supports(tables, options.analysisType == "driven"
        ? options.robotDynamics.value("supportDrives") : QJsonValue(QJsonValue::Undefined), true);
    DriveTimePath withSupports;
    if (!supports.empty()) {
        if (requested)
            throw std::invalid_argument("Cable trajectory derivatives are unavailable with moving supports.");
        if (path) withSupports = *path;
        withSupports.constraintOffset = [&supports, count = system.constraintNumber, idealCount,
                                         previous = withSupports.constraintOffset](double t, int derivative) {
            Vector delta = supports.offset(t, derivative, count, idealCount);
            if (previous) delta += previous(t, derivative);
            return delta;
        };
        path = &withSupports;
    }
    const bool timedConstraints=path && bool(path->constraintOffset);
    const bool timedPairs=!tables.surfaceContacts.isEmpty();
    std::optional<SolverTables> scheduled;
    std::optional<CasadiEquilibriumSystem> plain;
    if((path && path->updatePotential) || timedPairs) scheduled.emplace(tables);
    const auto bindProfiles=[&]() {
        if (!timedPairs) return;
        plain=system;
        addDrivenContact(system,*scheduled);
    };
    bindProfiles();
    const int dofNumber = system.dofNumber;
    const int constraintNumber = system.constraintNumber;
    const int unknownNumber = system.unknownNumber;
    result.dofNumber = dofNumber;
    result.constraintNumber = constraintNumber;
    result.unknownNumber = unknownNumber;

    if (dofNumber <= 0 || unknownNumber <= 0) {
        throw std::runtime_error("DynamicAnalysisService: empty equilibrium system.");
    }
    if (!system.residualFunction || !system.jacobianFunction) {
        throw std::runtime_error("DynamicAnalysisService: equilibrium system lacks residual/jacobian.");
    }

    const int idealOffset=unknownNumber-idealCount;
    if(sliding){
        for(const auto& cable:options.frictionalCables)
            for(int id:cable.segmentElementIds)result.frictionSegmentElementIds.push_back(id);
        result.warnings.push_back(QStringLiteral("连续索按当前包角和分段张力计算黏滑，逐收敛子步更新滑移与耗能。"));
        for(const auto& rupture:options.cableRuptures)
            if(sliding->contains(rupture.elementId) ||
               std::find(result.frictionSegmentElementIds.begin(),result.frictionSegmentElementIds.end(),
                         rupture.elementId)!=result.frictionSegmentElementIds.end())
                throw std::invalid_argument("无法对同一根摩擦滑索同时指定断索事件。");
    }
    Vector x0 = equilibriumState;
    if (x0.size() != unknownNumber) {
        x0 = system.initialGuess;
        if (idealCount && equilibriumState.size() == idealOffset)
            x0.head(idealOffset) = equilibriumState;
    }
    if (x0.size() != unknownNumber) {
        throw std::runtime_error("DynamicAnalysisService: equilibrium state size mismatch.");
    }
    result.equilibriumState = x0;
    // Check restart coordinates and accepted Newmark states. Newton trial steps
    // may temporarily leave the guide plane before constraints are satisfied.
    const auto checkPulleys = [&](const Vector& q) {
        const auto coords = system.coordinateFunction(q);
        for (const auto& [row, pulley] : pulleys) pulley.lengthAt(coords);
    };
    if (!pulleys.empty()) checkPulleys(x0.head(dofNumber));

    // 2) Initial mass for contact projection and damping. Moving bodies use
    // the trial configuration during Newton iterations.
    // Legacy structural histories froze M at q0. Do not silently change them
    // when loading a model with inactive motor definitions. Native motors,
    // explicit robot settings and driven cable histories opt into M(q), h(q,v).
    // The nominal trajectory and sensitivity runs must make the same choice.
    massOptions.buildDynamics = path || !inflation.empty() || surfaces || timedPairs || !springs.empty() ||
        (massOptions.enableJointMotors && !activeTables.jointMotors.empty()) ||
        !massOptions.robotDynamics.value("motors").toArray().isEmpty() ||
        !massOptions.robotDynamics.value("bodies").toArray().isEmpty() || !tensionOnly.empty() || !pulleys.empty() ||
        (options.analysisType.trimmed().toLower() == "driven" && !options.cableDrives.empty());
    if (massOptions.enableJointMotors && !activeTables.jointMotors.empty()) {
        for (const auto& channel : activeTables.jointMotors) {
            const auto& m = channel.motor;
            const bool prescribed = m.mode == "ideal";
            result.motorHistory.push_back({channel.jointId, channel.name, m.axis, {}, m.mode,
                                           prescribed ? 0. : m.limit, prescribed ? 0. : m.power,
                                           prescribed ? 0. : m.speed});
        }
        if (options.startFromCurrentState && constraintNumber > 0) {
            const Vector g = system.residualFunction(x0).segment(dofNumber, constraintNumber);
            if (!g.allFinite() || g.lpNorm<Eigen::Infinity>() > 1.e-6)
                throw std::invalid_argument("Motor drive starts from incompatible constraints. Align the axes, "
                                            "guide points and supports or select a static equilibrium state.");
        }
    }
    massOptions.massModel = options.massModel.trimmed().toLower() == QStringLiteral("lumped")
                                ? QStringLiteral("lumped")
                                : QStringLiteral("consistent");
    result.massModelUsed = massOptions.massModel;
    const ModalMassSystem massSystem = ModalMassMatrixBuilder::build(activeTables, massOptions);
    if (!idealCount)
        taskTables.reset();
    if (massSystem.dofNumber != dofNumber) {
        throw std::runtime_error("DynamicAnalysisService: mass matrix DOF mismatch with equilibrium system.");
    }
    const Vector q0 = x0.head(dofNumber);
    SparseMatrix mass;
    if (massSystem.sparseMassMatrixFunction) {
        mass = massSystem.sparseMassMatrixFunction(q0);
    } else if (massSystem.massMatrixFunction) {
        mass = massSystem.massMatrixFunction(q0).sparseView();
    } else {
        throw std::runtime_error("DynamicAnalysisService: mass system has no mass matrix function.");
    }
    mass = 0.5 * (SparseMatrix(mass.transpose()) + mass); // 对称化
    mass.makeCompressed();

    const bool movingMass = static_cast<bool>(massSystem.velocityBias);
    const bool motorKinematics = timedConstraints || bool(massSystem.motorResponse) ||
                                 !massOptions.robotDynamics.value("motors").toArray().isEmpty();
    // Passive guides have the same dependent reaction rows as actuated guides.
    // Project the initial acceleration with the same gauge as the step tangent.
    // An unconstrained predictor can rotate the nominally parallel guide axes,
    // change the numerical rank of G and invalidate planar cable paths.
    // Use the same bilateral row space for inertia, Newton and contact.
    // Do not include unilateral witnesses or history variables here.
    const auto fixReactionGauge = [&](SparseMatrix& matrix) {
        return fixConstraintReactionGauge(matrix, dofNumber, constraintNumber);
    };
    const auto constrainedMassMatrix = [&](const SparseMatrix& jacobian, int count,
                                           const SparseMatrix& inertia) {
        const SparseMatrix g = jacobian.block(dofNumber, 0, count, dofNumber);
        std::vector<Triplet> terms;
        terms.reserve(static_cast<std::size_t>(inertia.nonZeros() + 2 * g.nonZeros()));
        for (int col = 0; col < inertia.outerSize(); ++col) {
            for (SparseMatrix::InnerIterator it(inertia, col); it; ++it)
                terms.emplace_back(it.row(), it.col(), it.value());
        }
        for (int col = 0; col < g.outerSize(); ++col) {
            for (SparseMatrix::InnerIterator it(g, col); it; ++it) {
                terms.emplace_back(dofNumber + it.row(), it.col(), it.value());
                terms.emplace_back(it.col(), dofNumber + it.row(), it.value());
            }
        }
        SparseMatrix kkt(dofNumber + count, dofNumber + count);
        kkt.setFromTriplets(terms.begin(), terms.end());
        kkt.makeCompressed();
        return kkt;
    };

    // 2.4) 法向接触运动学、等效质量与接触特征周期。优先用质量/约束 KKT 投影计算
    // 1/m_eff = J_g M_constrained^-1 J_g^T，并对耦合接触刚度与阻尼做广义幂迭代。
    // 约束投影失败时退回完整质量矩阵，再失败才用质量对角近似，并明确告警。
    CasadiNormalContactForce normalContact =
        CasadiEquilibriumSystemBuilder::buildNormalContact(tables);
    // 全局刚度比例阻尼（瑞雷 βK、切线刚度阻尼）须剔除地面罚刚度：否则冻结 K0 会让初始
    // 着地的节点离地后仍拖着"锚在地面的阻尼器"，切线 K_T 又会在回弹时产生双边吸附力，
    // 绕过单边法向阻尼的"总法向力不为拉"截断。地面耗能只由地面接触阻尼比提供。
    const bool excludeGroundFromStiffnessDamping =
        normalContact.groundContactCount > 0 && normalContact.dofNumber == dofNumber
        && static_cast<bool>(normalContact.groundPenaltyStiffnessFunction);
    const auto groundPenaltyStiffness = [&](const Vector& evalState) {
        SparseMatrix stiffness = normalContact.groundPenaltyStiffnessFunction(evalState);
        if (stiffness.rows() != dofNumber || stiffness.cols() != dofNumber) {
            throw std::runtime_error(
                "DynamicAnalysisService: ground penalty stiffness DOF mismatch.");
        }
        return stiffness;
    };
    Vector normalContactDamping = Vector::Zero(std::max(0, normalContact.contactCount));
    bool useNormalContactDamping = false;
    double recommendedContactTimeStep = 0.0;
    if (normalContact.contactCount > 0
        && normalContact.dofNumber == dofNumber
        && normalContact.gapJacobianFunction) {
        const SparseMatrix gapJacobian = normalContact.gapJacobianFunction(x0);
        std::vector<double> inverseEffectiveMass(
            static_cast<std::size_t>(normalContact.contactCount), 0.0);
        std::vector<std::vector<std::pair<int, double>>> gapRows(
            static_cast<std::size_t>(normalContact.contactCount));
        if (gapJacobian.rows() == normalContact.contactCount
            && gapJacobian.cols() == dofNumber) {
            for (int outer = 0; outer < gapJacobian.outerSize(); ++outer) {
                for (SparseMatrix::InnerIterator it(gapJacobian, outer); it; ++it) {
                    const int contactIndex = static_cast<int>(it.row());
                    if (contactIndex >= 0 && contactIndex < normalContact.contactCount) {
                        gapRows[static_cast<std::size_t>(contactIndex)].push_back(
                            {outer, it.value()});
                    }
                }
            }
        }

        // 优先把平衡系统的运动学约束 G 投影进接触有效质量：
        // [M G^T; G 0] [u;lambda] = [J^T;0]。这对“一端固定”的点接触尤其重要；
        // 若约束 KKT 因冗余约束奇异，才退回未约束的完整 M，再失败才用质量对角近似。
        SparseMatrix contactProjectionMatrix = mass;
        int contactProjectionSize = dofNumber;
        bool constrainedMassProjection = false;
        bool constrainedMassProjectionFailed = false;
        const int projectionRows = constraintNumber;
        if (projectionRows > 0) {
            SparseMatrix equilibriumJacobian =
                system.sparseJacobianFunction
                    ? system.sparseJacobianFunction(x0)
                    : SparseMatrix(system.jacobianFunction(x0).sparseView());
            if (equilibriumJacobian.rows() == unknownNumber
                && equilibriumJacobian.cols() == unknownNumber) {
                contactProjectionMatrix = constrainedMassMatrix(equilibriumJacobian, projectionRows, mass);
                fixReactionGauge(contactProjectionMatrix);
                contactProjectionSize = dofNumber + projectionRows;
                constrainedMassProjection = true;
            } else {
                constrainedMassProjectionFailed = true;
            }
        }

        // 未约束的质量对角估计 Σ J²/M_ii 作为接触柔度的相对尺度：约束 KKT 投影的柔度比它小
        // kConstrainedContactComplianceRatio 倍以上，即法向被支座/约束固定（如支座节点上的
        // 地面接触），该接触不可能运动——不进时间步控制、不配阻尼，也不算有效质量退化。
        // 绝对阈值会把投影的舍入残差当成"极重的有效质量"，换算出无意义的巨大阻尼系数。
        const Vector massDiagonal = Vector(mass.diagonal());
        const auto diagonalInverseMass = [&](int contactIndex) {
            double inverseMass = 0.0;
            for (const auto& entry : gapRows[static_cast<std::size_t>(contactIndex)]) {
                const double diagonalMass =
                    entry.first < massDiagonal.size() ? std::abs(massDiagonal(entry.first)) : 0.0;
                if (diagonalMass > 1.0e-18) {
                    inverseMass += entry.second * entry.second / diagonalMass;
                }
            }
            return inverseMass;
        };
        std::vector<double> referenceInverseMass(
            static_cast<std::size_t>(normalContact.contactCount), 0.0);
        for (int contactIndex = 0; contactIndex < normalContact.contactCount; ++contactIndex) {
            referenceInverseMass[static_cast<std::size_t>(contactIndex)] =
                diagonalInverseMass(contactIndex);
        }
        std::vector<char> constrainedContact(
            static_cast<std::size_t>(normalContact.contactCount), 0);

        gt::math::SparseLUSolver contactMassSolver;
        constexpr int kDenseContactComplianceLimit = 256;
        const bool storeDenseContactCompliance =
            normalContact.contactCount <= kDenseContactComplianceLimit;
        Matrix contactCompliance = storeDenseContactCompliance
                                       ? Matrix::Zero(normalContact.contactCount,
                                                      normalContact.contactCount)
                                       : Matrix();
        Vector stiffnessRowSumUnscaled = Vector::Zero(normalContact.contactCount);
        Vector dampingRowSumUnscaled = Vector::Zero(normalContact.contactCount);
        double coupledStiffnessGershgorinBound = 0.0;
        double coupledDampingGershgorinBound = 0.0;
        const auto factorContactProjection = [&]() {
            contactMassSolver.analyzePattern(contactProjectionMatrix);
            contactMassSolver.factorize(contactProjectionMatrix);
            return contactMassSolver.info() == Eigen::Success;
        };
        const auto solveEffectiveMassProjection = [&]() {
            std::fill(inverseEffectiveMass.begin(), inverseEffectiveMass.end(), 0.0);
            std::fill(constrainedContact.begin(), constrainedContact.end(), 0);
            normalContactDamping.setZero();
            stiffnessRowSumUnscaled.setZero();
            dampingRowSumUnscaled.setZero();
            coupledStiffnessGershgorinBound = 0.0;
            coupledDampingGershgorinBound = 0.0;
            if (storeDenseContactCompliance) {
                contactCompliance.setZero();
            }
            constexpr int kContactMassBatch = 32;
            for (int begin = 0; begin < normalContact.contactCount; begin += kContactMassBatch) {
                const int batch = std::min(kContactMassBatch, normalContact.contactCount - begin);
                Matrix rhs = Matrix::Zero(contactProjectionSize, batch);
                for (int local = 0; local < batch; ++local) {
                    for (const auto& entry : gapRows[static_cast<std::size_t>(begin + local)]) {
                        rhs(entry.first, local) = entry.second;
                    }
                }
                const Matrix solved = contactMassSolver.solve(rhs);
                if (contactMassSolver.info() != Eigen::Success || !solved.allFinite()) {
                    return false;
                }
                for (int local = 0; local < batch; ++local) {
                    const int contactIndex = begin + local;
                    double inverseMass = 0.0;
                    for (const auto& entry : gapRows[static_cast<std::size_t>(contactIndex)]) {
                        inverseMass += entry.second * solved(entry.first, local);
                    }
                    const std::size_t index = static_cast<std::size_t>(contactIndex);
                    const double reference = referenceInverseMass[index];
                    const bool constrained =
                        reference > 0.0
                        && inverseMass <= kConstrainedContactComplianceRatio * reference;
                    constrainedContact[index] = constrained ? 1 : 0;
                    inverseEffectiveMass[index] =
                        !constrained && inverseMass > 1.0e-18 ? inverseMass : 0.0;
                    const double stiffness = index < normalContact.stiffnesses.size()
                                                 ? normalContact.stiffnesses[index]
                                                 : 0.0;
                    const double ratio = index < normalContact.dampingRatios.size()
                                             ? normalContact.dampingRatios[index]
                                             : 0.0;
                    const double modeSign = index < normalContact.modeSigns.size()
                                                ? normalContact.modeSigns[index]
                                                : 1.0;
                    if (inverseEffectiveMass[index] > 0.0 && stiffness > 0.0 && ratio > 0.0
                        && modeSign > 0.0) {
                        normalContactDamping(contactIndex) =
                            2.0 * ratio * std::sqrt(stiffness / inverseEffectiveMass[index]);
                    }
                }
                const Matrix complianceBlock =
                    gapJacobian * solved.topRows(dofNumber);
                if (storeDenseContactCompliance) {
                    contactCompliance.middleCols(begin, batch) = complianceBlock;
                }
                for (int local = 0; local < batch; ++local) {
                    const int contactIndex = begin + local;
                    const double stiffnessRoot =
                        static_cast<std::size_t>(contactIndex)
                                    < normalContact.stiffnesses.size()
                                && !constrainedContact[static_cast<std::size_t>(contactIndex)]
                            ? std::sqrt(std::abs(normalContact.stiffnesses[
                                  static_cast<std::size_t>(contactIndex)]))
                            : 0.0;
                    const double dampingRoot =
                        std::sqrt(std::max(0.0, normalContactDamping(contactIndex)));
                    for (int row = 0; row < normalContact.contactCount; ++row) {
                        const double compliance = std::abs(complianceBlock(row, local));
                        stiffnessRowSumUnscaled(row) += compliance * stiffnessRoot;
                        dampingRowSumUnscaled(row) += compliance * dampingRoot;
                    }
                }
            }
            if (storeDenseContactCompliance) {
                contactCompliance =
                    (0.5 * (contactCompliance + contactCompliance.transpose())).eval();
            }
            for (int row = 0; row < normalContact.contactCount; ++row) {
                const double stiffnessRoot =
                    static_cast<std::size_t>(row) < normalContact.stiffnesses.size()
                            && !constrainedContact[static_cast<std::size_t>(row)]
                        ? std::sqrt(std::abs(
                              normalContact.stiffnesses[static_cast<std::size_t>(row)]))
                        : 0.0;
                const double dampingRoot =
                    std::sqrt(std::max(0.0, normalContactDamping(row)));
                coupledStiffnessGershgorinBound =
                    std::max(coupledStiffnessGershgorinBound,
                             stiffnessRoot * stiffnessRowSumUnscaled(row));
                coupledDampingGershgorinBound =
                    std::max(coupledDampingGershgorinBound,
                             dampingRoot * dampingRowSumUnscaled(row));
            }
            return true;
        };

        bool exactMassProjection =
            factorContactProjection() && solveEffectiveMassProjection();
        if (!exactMassProjection && constrainedMassProjection) {
            constrainedMassProjection = false;
            constrainedMassProjectionFailed = true;
            contactProjectionSize = dofNumber;
            contactProjectionMatrix = mass;
            exactMassProjection =
                factorContactProjection() && solveEffectiveMassProjection();
        }
        if (constrainedMassProjectionFailed) {
            result.warnings.push_back(
                QStringLiteral("接触有效质量的约束 KKT 投影失败，已退回未约束完整质量矩阵；"
                               "自动时间步仍偏保守，但固定/驱动方向的阻尼比为名义值。"));
        }
        if (!exactMassProjection) {
            constrainedMassProjection = false;
            std::fill(constrainedContact.begin(), constrainedContact.end(), 0);
            inverseEffectiveMass = referenceInverseMass;
            result.warnings.push_back(
                QStringLiteral("接触有效质量的完整质量矩阵投影失败，已退回质量对角近似；"
                               "自动接触时间步和阻尼比为近似值。"));
        }

        const int stepsPerPeriod = std::clamp(options.contactStepsPerPeriod, 10, 1000);
        normalContactDamping.setZero();
        double maxContactOmega = 0.0;
        int dampingMassUnavailable = 0;
        int timeStepMassUnavailable = 0;
        int adhesiveDampingIgnored = 0;
        for (int contactIndex = 0; contactIndex < normalContact.contactCount; ++contactIndex) {
            const std::size_t index = static_cast<std::size_t>(contactIndex);
            const double inverseMass = inverseEffectiveMass[index];
            const double stiffness = index < normalContact.stiffnesses.size()
                                         ? normalContact.stiffnesses[index]
                                         : 0.0;
            const double ratio = index < normalContact.dampingRatios.size()
                                     ? normalContact.dampingRatios[index]
                                     : 0.0;
            const double modeSign = index < normalContact.modeSigns.size()
                                        ? normalContact.modeSigns[index]
                                        : 1.0;
            if (constrainedContact[index]) {
                continue; // 法向被支座/约束固定：不会运动，无需时间步控制与阻尼
            }
            if (!(inverseMass > 0.0) || !(stiffness > 0.0)) {
                if (stiffness > 0.0) {
                    ++timeStepMassUnavailable;
                }
                if (ratio > 0.0 && modeSign > 0.0) {
                    ++dampingMassUnavailable;
                }
                continue;
            }
            const double effectiveMass = 1.0 / inverseMass;
            const double omega = std::sqrt(stiffness / effectiveMass);
            if (std::isfinite(omega) && omega > maxContactOmega) {
                maxContactOmega = omega;
            }
            if (ratio > 1.0 && modeSign > 0.0 && std::isfinite(omega)) {
                maxContactOmega = std::max(
                    maxContactOmega,
                    omega * (ratio + std::sqrt(ratio * ratio - 1.0)));
            }
            if (ratio > 0.0 && modeSign > 0.0) {
                normalContactDamping(contactIndex) =
                    2.0 * ratio * std::sqrt(stiffness * effectiveMass);
                useNormalContactDamping = true;
            } else if (ratio > 0.0 && modeSign < 0.0) {
                ++adhesiveDampingIgnored;
            }
        }

        // 多接触并联/耦合尺度：A_k=D_k^(1/2) S D_k^(1/2) 给 omega^2，
        // A_c=D_c^(1/2) S D_c^(1/2) 给最快黏性衰减率。小集合显式求最大特征值；
        // 大集合用严格 Gershgorin 行和上界，避免迭代漏掉主模态而低估时间步要求。
        // 法向被约束固定的接触不参与耦合（刚度置零即从稠密/行和两条路径中剔除）。
        Vector contactStiffness = Vector::Zero(normalContact.contactCount);
        for (int idx = 0; idx < normalContact.contactCount; ++idx) {
            contactStiffness(idx) =
                static_cast<std::size_t>(idx) < normalContact.stiffnesses.size()
                        && !constrainedContact[static_cast<std::size_t>(idx)]
                    ? std::abs(normalContact.stiffnesses[static_cast<std::size_t>(idx)])
                    : 0.0;
        }

        if (!exactMassProjection) {
            // 质量对角近似下，按每个 DOF 列累加 |J_i J_j|/m 的行和上界；这会保留
            // 多接触共享同一自由度时的 sqrt(N) 刚度与 N 倍阻尼尺度，而不是退化成单点 max。
            const Vector massDiagonalAbs = massDiagonal.cwiseAbs();
            Vector stiffnessRowBound = Vector::Zero(normalContact.contactCount);
            Vector dampingRowBound = Vector::Zero(normalContact.contactCount);
            for (int outer = 0; outer < gapJacobian.outerSize(); ++outer) {
                const int dofIndex = outer;
                if (dofIndex < 0 || dofIndex >= massDiagonalAbs.size()
                    || massDiagonalAbs(dofIndex) <= 1.0e-18) {
                    continue;
                }
                double stiffnessColumnSum = 0.0;
                double dampingColumnSum = 0.0;
                for (SparseMatrix::InnerIterator it(gapJacobian, outer); it; ++it) {
                    const int row = static_cast<int>(it.row());
                    stiffnessColumnSum +=
                        std::abs(it.value()) * std::sqrt(std::max(0.0, contactStiffness(row)));
                    dampingColumnSum +=
                        std::abs(it.value())
                        * std::sqrt(std::max(0.0, normalContactDamping(row)));
                }
                const double inverseMass = 1.0 / massDiagonalAbs(dofIndex);
                for (SparseMatrix::InnerIterator it(gapJacobian, outer); it; ++it) {
                    const int row = static_cast<int>(it.row());
                    const double factor = std::abs(it.value()) * inverseMass;
                    stiffnessRowBound(row) +=
                        std::sqrt(std::max(0.0, contactStiffness(row)))
                        * factor * stiffnessColumnSum;
                    dampingRowBound(row) +=
                        std::sqrt(std::max(0.0, normalContactDamping(row)))
                        * factor * dampingColumnSum;
                }
            }
            coupledStiffnessGershgorinBound =
                stiffnessRowBound.size() > 0 ? stiffnessRowBound.maxCoeff() : 0.0;
            coupledDampingGershgorinBound =
                dampingRowBound.size() > 0 ? dampingRowBound.maxCoeff() : 0.0;
        }

        double coupledStiffnessLambda = coupledStiffnessGershgorinBound;
        double coupledDampingRate = coupledDampingGershgorinBound;
        if (exactMassProjection && storeDenseContactCompliance) {
            const auto denseCoupledEigenvalue = [&](const Vector& coefficients) {
                Matrix weighted = contactCompliance;
                Vector coefficientRoot = coefficients.cwiseMax(0.0).cwiseSqrt();
                for (int row = 0; row < weighted.rows(); ++row) {
                    for (int col = 0; col < weighted.cols(); ++col) {
                        weighted(row, col) *= coefficientRoot(row) * coefficientRoot(col);
                    }
                }
                Vector eigenvalues;
                if (!gt::math::denseSelfAdjointEigenSolve(weighted, &eigenvalues)
                    || eigenvalues.size() == 0 || !eigenvalues.allFinite()) {
                    return -1.0;
                }
                return std::max(0.0, eigenvalues.maxCoeff());
            };
            const double exactStiffness = denseCoupledEigenvalue(contactStiffness);
            const double exactDamping = denseCoupledEigenvalue(normalContactDamping.cwiseAbs());
            if (exactStiffness >= 0.0 && exactDamping >= 0.0) {
                coupledStiffnessLambda = exactStiffness;
                coupledDampingRate = exactDamping;
            } else {
                result.warnings.push_back(
                    QStringLiteral("耦合接触特征值分解失败，已改用 Gershgorin 行和上界；"
                                   "时间步偏保守。"));
            }
        } else if (exactMassProjection && !storeDenseContactCompliance) {
            result.warnings.push_back(
                QStringLiteral("接触数超过 %1，耦合时间尺度采用 Gershgorin 行和上界；"
                               "不会低估并联接触，内部子步数可能偏保守。")
                    .arg(kDenseContactComplianceLimit));
        }
        if (coupledStiffnessLambda > 0.0) {
            maxContactOmega =
                std::max(maxContactOmega, std::sqrt(coupledStiffnessLambda));
        }
        if (coupledDampingRate > 0.0) {
            maxContactOmega = std::max(maxContactOmega, coupledDampingRate);
        }
        if (maxContactOmega > 0.0) {
            recommendedContactTimeStep =
                (2.0 * M_PI / maxContactOmega) / static_cast<double>(stepsPerPeriod);
        }
        if (dampingMassUnavailable > 0) {
            result.warnings.push_back(
                QStringLiteral("%1 个接触点无法从质量矩阵估算有效质量，已跳过其法向接触阻尼。")
                    .arg(dampingMassUnavailable));
        }
        if (timeStepMassUnavailable > 0) {
            result.warnings.push_back(
                QStringLiteral("%1 个接触的间隙雅可比或有效质量退化，无法纳入自动时间步控制；"
                               "请检查节点是否零质量或点接触两端是否完全重合。")
                    .arg(timeStepMassUnavailable));
        }
        if (adhesiveDampingIgnored > 0) {
            result.warnings.push_back(
                QStringLiteral("%1 个吸附接触设置了阻尼比；单边法向阻尼仅用于排斥接触，已忽略。")
                    .arg(adhesiveDampingIgnored));
        }
        if (useNormalContactDamping) {
            const QString massProjectionDescription =
                constraintNumber <= 0
                    ? QStringLiteral("初始接触有效质量")
                    : (constrainedMassProjection
                           ? QStringLiteral("含运动约束的初始接触有效质量")
                           : QStringLiteral("未计运动约束的初始接触有效质量"));
            result.warnings.push_back(
                QStringLiteral("法向接触阻尼：按%1换算 c=2ζ√(k·m_eff)，共 %2 个接触点启用。")
                    .arg(massProjectionDescription)
                    .arg(static_cast<int>((normalContactDamping.array() > 0.0).count())));
        }
    }

    if (surfaces) {
        const int rows=constraintNumber;
        SparseMatrix projection=mass;
        if (rows>0) {
            const SparseMatrix jac=system.sparseJacobianFunction ? system.sparseJacobianFunction(x0)
                : SparseMatrix(system.jacobianFunction(x0).sparseView());
            projection=constrainedMassMatrix(jac,rows,mass);
            fixReactionGauge(projection);
        }
        const double candidate=surfaces->initialize(mass,projection,result.warnings);
        if (candidate>0. && (!(recommendedContactTimeStep>0.) || candidate<recommendedContactTimeStep))
            recommendedContactTimeStep=candidate;
    }
    // Ground and explicit repulsive pairs use the same positive reaction as the normal law.
    CasadiGroundFrictionForce groundFriction;
    const double frictionMu=options.frictionMu;
    const double frictionV0=std::max(1.e-9,options.frictionRegularizationVelocity);
    if (frictionMu>0. || (options.contactStickSlip && options.staticFrictionMu>0.))
        groundFriction=CasadiEquilibriumSystemBuilder::buildGroundFriction(tables,
            normalContactDamping,options.contactStickSlip,options.staticFrictionMu);
    const bool useGroundFriction=groundFriction.contactCount>0 && groundFriction.dofNumber==dofNumber;
    if ((useGroundFriction || (surfaces && !unified)) && (frictionMu>0. || options.staticFrictionMu>0.)) {
        result.warnings.push_back(options.contactStickSlip
            ? QStringLiteral("接触摩擦：切向弹性粘滑，μ静=%1、μ动=%2，按含阻尼的实际支撑力限幅。")
                .arg(options.staticFrictionMu>0. ? options.staticFrictionMu : frictionMu).arg(frictionMu)
            : QStringLiteral("接触摩擦：正则库仑 μ=%1、v₀=%2 m/s，法向支撑力为零时无摩擦。")
                .arg(frictionMu).arg(frictionV0));
    }
    // 前 5 个 Newmark 系数全零 → vNext=vPrev，用当前速度直接求摩擦力（a₀/断索瞬间用）。
    const std::array<double, 7> frictionNowParams{
        0.0, 0.0, 0.0, 0.0, 0.0, frictionMu, frictionV0};
    const Vector frictionZeroDof = Vector::Zero(std::max(0, dofNumber));

    // 3) Rayleigh 阻尼 C = aM*M + aK*K0（K0 为平衡态 dof 切线刚度块，已剔除地面罚刚度）。
    //    若给了模态阻尼比 ζ（如钢结构 0.02），运行期跑一次模态分析，取前两阶非刚体自振
    //    频率 ω1、ω2 反算 αM、βK（覆盖直接给定的系数），用户只需直接填阻尼比。
    double effAlphaM = options.rayleighAlphaM;
    double effBetaK = options.rayleighBetaK;
    // 刚度阻尼用"切线刚度"：每步用当前 K_T 重算 C，使断索后松弛(机构化)的索段阻尼随刚度掉下来，
    // 不被冻结的初始(绷紧)刚度过阻尼。瑞雷阻尼仍用冻结的平衡态 K0。
    bool dampingUsesTangent = false;
    if (options.dampingRatio > 0.0) {
        constexpr double kTwoPi = 6.283185307179586;
        const double zeta = options.dampingRatio;
        ModalAnalysisOptions modalOpts;
        modalOpts.massModel = massOptions.massModel;
        // 结构压在地面罚弹簧上时，低阶模态常是整体在罚弹簧上弹跳/摇摆（频率由人为接触
        // 刚度决定）。多取几阶，按地面应变能占比剔除这类模态后仍能拿到结构模态。
        modalOpts.modeCount =
            excludeGroundFromStiffnessDamping
                ? 8 + std::min(normalContact.groundContactCount, 16)
                : 8;
        modalOpts.progressCallback = {};
        std::vector<double> omegas;
        int contactDominatedModes = 0;
        try {
            // Damping is calibrated against the elastic model. In particular,
            // the condensed sliding tangent must never replace that stiffness.
            const bool sameStiffness = !sliding && tensionOnly.empty() && !idealCount &&
                                       !path && !timedPairs && !requested;
            const bool sameMass = !massOptions.buildDynamics && !massOptions.enableJointMotors &&
                                  massOptions.robotDynamics.isEmpty();
            const ModalAnalysisResult modal = detail::dampingModes(
                tables, x0, modalOpts, sameStiffness ? &system : nullptr, sameMass ? &mass : nullptr);
            const bool classifyContactModes =
                excludeGroundFromStiffnessDamping && modal.modeVectors.rows() == dofNumber
                && modal.massMatrix.rows() == dofNumber && modal.massMatrix.cols() == dofNumber;
            const SparseMatrix modalContactStiffness =
                classifyContactModes ? groundPenaltyStiffness(x0) : SparseMatrix();
            for (int i = 0; i < modal.omegaRadPerSec.size(); ++i) {
                const bool nonRigid = i < modal.frequencyHz.size() && modal.frequencyHz(i) > 1.0e-4;
                if (!nonRigid || !std::isfinite(modal.omegaRadPerSec(i))
                    || !(modal.omegaRadPerSec(i) > 0.0)) {
                    continue;
                }
                if (classifyContactModes && i < modal.modeVectors.cols()
                    && i < modal.omegaSquared.size()) {
                    // 模态应变能 φᵀKφ = ω²·φᵀMφ；地面罚弹簧承担过半即视为地面接触模态。
                    const Vector phi = modal.modeVectors.col(i);
                    const double strainEnergy =
                        modal.omegaSquared(i) * phi.dot(modal.massMatrix * phi);
                    const double contactEnergy = phi.dot(modalContactStiffness * phi);
                    if (strainEnergy > 0.0 && contactEnergy > 0.5 * strainEnergy) {
                        ++contactDominatedModes;
                        continue;
                    }
                }
                omegas.push_back(modal.omegaRadPerSec(i));
            }
        } catch (const std::exception& ex) {
            result.warnings.push_back(
                QStringLiteral("阻尼比：模态分析失败(%1)，本次不施加阻尼。")
                    .arg(QString::fromUtf8(ex.what())));
        }
        // 阻尼模型：空=自动（断索用纯刚度比例，其余用瑞雷）。
        QString dampingModel = options.dampingModel.trimmed().toLower();
        if (dampingModel.isEmpty()) {
            dampingModel = options.analysisType == QStringLiteral("cable_rupture")
                               ? QStringLiteral("stiffness")
                               : QStringLiteral("rayleigh");
        }
        if (contactDominatedModes > 0) {
            result.warnings.push_back(
                QStringLiteral("阻尼比标定：已跳过 %1 阶以地面接触罚弹簧变形为主的模态（地面"
                               "应变能占比超过一半），只按结构自振频率标定。")
                    .arg(contactDominatedModes));
        }
        if (omegas.empty()) {
            result.warnings.push_back(
                contactDominatedModes > 0
                    ? QStringLiteral("阻尼比 ζ=%1：除地面接触罚弹簧模态外未取到结构自振频率，"
                                     "本次不施加全局阻尼；落地耗能请设置地面接触阻尼比。")
                          .arg(zeta)
                    : QStringLiteral("阻尼比 ζ=%1：未取到非刚体自振频率，本次不施加阻尼。")
                          .arg(zeta));
        } else if (dampingModel == QStringLiteral("stiffness")) {
            // 纯刚度比例：βK=2ζ/ω1，αM=0。ζ(ω)=βK·ω/2 ∝ ω，低频（断索后下落/摆动）几乎不
            // 阻尼，高频（结构振动/冲击噪声）按 ζ 阻尼，避免质量比例项过阻尼低频大位移。
            const double w1 = omegas[0];
            effAlphaM = 0.0;
            effBetaK = 2.0 * zeta / w1;
            dampingUsesTangent = true; // 切线刚度比例：每步用当前 K_T
            result.warnings.push_back(
                QStringLiteral("阻尼比 ζ=%1（切线刚度阻尼）：按基频 f1=%2Hz 取 βK=%3、αM=0，"
                               "每步用当前刚度，松弛索段不被过阻尼。")
                    .arg(zeta).arg(w1 / kTwoPi).arg(effBetaK));
        } else if (omegas.size() >= 2) {
            // 瑞雷：质量+刚度两项，按前两阶频率标定，ζ 在 f1、f2 处精确。
            const double w1 = omegas[0];
            const double w2 = omegas[1];
            effAlphaM = 2.0 * zeta * w1 * w2 / (w1 + w2);
            effBetaK = 2.0 * zeta / (w1 + w2);
            result.warnings.push_back(
                QStringLiteral("阻尼比 ζ=%1（瑞雷阻尼）：取前两阶频率 f1=%2Hz、f2=%3Hz 反算 "
                               "αM=%4、βK=%5。")
                    .arg(zeta).arg(w1 / kTwoPi).arg(w2 / kTwoPi).arg(effAlphaM).arg(effBetaK));
        } else {
            // 瑞雷但只取到一阶：单频平衡式。
            const double w1 = omegas[0];
            effAlphaM = zeta * w1;
            effBetaK = zeta / w1;
            result.warnings.push_back(
                QStringLiteral("阻尼比 ζ=%1（瑞雷阻尼）：仅取到一阶频率 f1=%2Hz，按单频平衡式反算 "
                               "αM=%3、βK=%4。")
                    .arg(zeta).arg(w1 / kTwoPi).arg(effAlphaM).arg(effBetaK));
        }
    }
    const bool useDamping = effAlphaM != 0.0 || effBetaK != 0.0;
    if (effBetaK != 0.0 && excludeGroundFromStiffnessDamping) {
        result.warnings.push_back(
            QStringLiteral("全局刚度比例阻尼已剔除地面接触罚刚度：着地节点不受锚在地面的虚假阻尼，"
                           "回弹时也不产生吸附力；落地耗能请设置地面接触阻尼比。"));
    }
    if (useNormalContactDamping && useDamping) {
        result.warnings.push_back(
            QStringLiteral("局部接触阻尼与全局结构阻尼同时启用；实际恢复系数会叠加全局阻尼影响"
                           "（质量比例项、接触单元的刚度比例项），冲击标定时建议将全局阻尼设为 0。"));
    }
    // 阻尼矩阵 C = αM·M + βK·K0。断索会改变结构刚度，故 K0 须用"当前(断索后)系统"重算，
    // 否则被断索的刚度残留在阻尼里 = 断索仍对结构施加速度比例约束力。在下方时间积分系数
    // 算好后用 rebuildDampingMatrices 构建（初值在 x0），断索时再以当时状态重算。
    SparseMatrix damping(dofNumber, dofNumber);
    GasDamping gasDamping;

    // 4) 时间积分系数。HHT-α 时按 β=(1-α)²/4, γ=1/2-α 推荐取值。
    const bool useHht = options.integrator == DynamicIntegrator::HHTAlpha;
    const double alpha = useHht ? std::clamp(options.hhtAlpha, -1.0 / 3.0, 0.0) : 0.0;
    double gamma = options.newmarkGamma;
    double beta = options.newmarkBeta;
    if (useHht) {
        gamma = 0.5 - alpha;
        beta = 0.25 * (1.0 - alpha) * (1.0 - alpha);
    }
    if (useNormalContactDamping && useHht && alpha < 0.0) {
        result.warnings.push_back(
            QStringLiteral("局部接触阻尼与 HHT-α 数值耗散同时启用；实际恢复系数会低于仅按接触阻尼比的标定值。"));
    }
    const double requestedDt = options.timeStep;
    if (!(requestedDt > 0.0) || !(beta > 0.0)) {
        throw std::runtime_error("DynamicAnalysisService: invalid time step or Newmark beta.");
    }
    int contactSubsteps = 1;
    if (recommendedContactTimeStep > 0.0 && requestedDt > recommendedContactTimeStep) {
        const double required = std::ceil(requestedDt / recommendedContactTimeStep);
        const int maxSubsteps = std::clamp(options.maxAutomaticContactSubsteps, 1, 100000);
        if (options.autoContactTimeStep) {
            contactSubsteps = static_cast<int>(
                std::clamp(required, 1.0, static_cast<double>(maxSubsteps)));
            if (required > static_cast<double>(maxSubsteps)) {
                result.warnings.push_back(
                    QStringLiteral("接触时间步需要约 %1 个子步，但自动上限为 %2；请降低接触刚度、"
                                   "增大质量或手动减小时间步。")
                        .arg(required, 0, 'g', 6)
                        .arg(maxSubsteps));
            }
        } else {
            result.warnings.push_back(
                QStringLiteral("当前时间步 %1 s 大于接触精度建议 %2 s；自动接触子步已关闭，"
                               "冲击能量/峰值力可能失真。")
                    .arg(requestedDt, 0, 'g', 6)
                    .arg(recommendedContactTimeStep, 0, 'g', 6));
        }
    }
    const double dt = requestedDt / static_cast<double>(contactSubsteps);
    result.requestedTimeStep = requestedDt;
    result.timeStepUsed = dt;
    result.recommendedContactTimeStep = recommendedContactTimeStep;
    result.contactSubsteps = contactSubsteps;
    if (contactSubsteps > 1) {
        result.warnings.push_back(
            QStringLiteral("接触时间步控制：用户步长 %1 s 自动细分为 %2 个子步，内部步长 %3 s。")
                .arg(requestedDt, 0, 'g', 6)
                .arg(contactSubsteps)
                .arg(dt, 0, 'g', 6));
    }
    result.integratorUsed = useHht ? QStringLiteral("hht_alpha") : QStringLiteral("newmark");
    result.newmarkGamma = gamma;
    result.newmarkBeta = beta;

    // Newmark 系数随当前积分步长 h 变化：常规为内部步长 dt，不收敛二分重试时取 dt/2^k
    // （由 setNewmarkStepSize 统一更新，下方各 lambda 按引用读取）。
    double stepSize = dt;
    double a0 = 0.0;
    double a1 = 0.0;
    double a2 = 0.0;
    const double a3 = 1.0 / (2.0 * beta) - 1.0;
    double a6 = 0.0;
    double a7 = 0.0;
    // 摩擦的 Newmark 步内参数：vNext(q) = vPrev + a6·aPrev + a7·(a0(q−qPrev)−a2·vPrev−a3·aPrev)。
    std::array<double, 7> frictionStepParams{};
    const std::array<double, 5> normalContactNowParams{0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<double, 5> normalContactStepParams{};
    const auto setNewmarkCoefficients = [&](double h) {
        stepSize = h;
        a0 = 1.0 / (beta * h * h);
        a1 = gamma / (beta * h);
        a2 = 1.0 / (beta * h);
        a6 = h * (1.0 - gamma);
        a7 = h * gamma;
        frictionStepParams = {a0, a2, a3, a6, a7, frictionMu, frictionV0};
        normalContactStepParams = {a0, a2, a3, a6, a7};
    };
    setNewmarkCoefficients(dt);

    // 有效雅可比中的常量质量/阻尼贡献：dof 块上 a0*M + a1*C（HHT 时阻尼/刚度按 (1+α) 加权，
    // 这里仅对默认 α=0 做严格一致处理；α≠0 时该常量项仍是良好近似，Newton 会修正残差）。
    // a0*M 与断索无关（质量保留）；a1*C 含 K0，断索后需随缩减系统重算。
    // Jacobian evaluation is expensive; share the value used for K_T damping with
    // the first Newton linearization when both are evaluated at the same state.
    SparseMatrix cachedJacobian;
    Vector cachedJacobianState;
    bool hasCachedJacobian = false;
    const auto invalidateJacobianCache = [&]() {
        hasCachedJacobian = false;
        cachedJacobian.resize(0, 0);
        cachedJacobianState.resize(0);
    };
    const auto stateMatchesCachedJacobian = [&](const Vector& evalState) {
        return hasCachedJacobian
               && cachedJacobianState.size() == evalState.size()
               && cachedJacobianState.isApprox(evalState, 0.0);
    };
    const auto currentJacobian = [&](const Vector& evalState) -> const SparseMatrix& {
        if (!stateMatchesCachedJacobian(evalState)) {
            cachedJacobian = system.sparseJacobianFunction
                                 ? system.sparseJacobianFunction(evalState)
                                 : SparseMatrix(system.jacobianFunction(evalState).sparseView());
            cachedJacobian.makeCompressed();
            cachedJacobianState = evalState;
            hasCachedJacobian = true;
        }
        return cachedJacobian;
    };

    SparseMatrix effMassDamp;
    const auto rebuildEffectiveMassDamping = [&]() {
        SparseMatrix dofBlock(dofNumber,dofNumber);
        if (!movingMass) dofBlock = a0 * mass;
        if (useDamping) {
            dofBlock = dofBlock + a1 * damping;
        }
        dofBlock.makeCompressed();
        effMassDamp = embedDofBlock(dofBlock, unknownNumber);
    };
    const auto rebuildDampingMatrices = [&](const Vector& evalState) {
        if (useDamping) {
            SparseMatrix dampSum(dofNumber, dofNumber);
            if (effAlphaM != 0.0) {
                dampSum = effAlphaM * mass;
            }
            if (effBetaK != 0.0) {
                if (gas) gasDamping.freeze(*gas, evalState, effBetaK);
                else gasDamping = {};
                const SparseMatrix& jacobian = currentJacobian(evalState);
                SparseMatrix k0 = SparseMatrix(jacobian.block(0, 0, dofNumber, dofNumber));
                if (excludeGroundFromStiffnessDamping) {
                    k0 = k0 - groundPenaltyStiffness(evalState);
                }
                k0 = 0.5 * (SparseMatrix(k0.transpose()) + k0);
                dampSum = dampSum + effBetaK * k0;
            }
            damping = dampSum;
            damping.makeCompressed();
        }
        rebuildEffectiveMassDamping();
    };
    // 切换积分步长：更新 Newmark 系数与有效雅可比常量项 a0*M + a1*C（阻尼矩阵本身不变）。
    const auto setNewmarkStepSize = [&](double h) {
        if (h == stepSize) {
            return;
        }
        setNewmarkCoefficients(h);
        rebuildEffectiveMassDamping();
    };
    rebuildDampingMatrices(x0);

    // 与找形一致的 KKT 行缩放，从平衡态有效雅可比计算（见 computeKktRowScale）。
    SparseMatrix jeff0 = currentJacobian(x0) + effMassDamp;
    if (movingMass)
        jeff0 += embedDofBlock(SparseMatrix(a0 * mass), unknownNumber);
    jeff0.makeCompressed();
    const int initialRedundancy = ConstraintReactionGauge(jeff0, dofNumber, constraintNumber).nullity();
    const bool jointProjection = motorKinematics || surfaces || initialRedundancy > 0 ||
        (tables.constraintTable.cols() > 1 && (tables.constraintTable.col(1).array() >= 2.).any());
    if (initialRedundancy > 0) {
        result.warnings.push_back(QStringLiteral(
            "初始运动约束 %1 行，独立 %2 行，冗余 %3 行。保留全部约束，按最小范数确定冗余反力增量。")
            .arg(constraintNumber).arg(constraintNumber - initialRedundancy).arg(initialRedundancy));
    }
    const Vector rowScale = [&] {
        if (!gas) return computeKktRowScale(jeff0, tables, dofNumber, unknownNumber);
        const auto [left, right] = gasDamping.correction(gas.get(), x0, a1);
        return computeKktRowScale(jeff0, tables, dofNumber, unknownNumber,
                                  lowRankRowSquaredNorms(jeff0, left, right));
    }();

    // 5) 外荷载模式（每个工况一个 dof 维空间向量）。
    std::vector<Vector> loadPatterns;
    loadPatterns.reserve(options.loadCases.size());
    for (const DynamicLoadCase& loadCase : options.loadCases) {
        loadPatterns.push_back(buildLoadPattern(loadCase, tables, dofNumber, &result.warnings));
    }
    // 地震有效荷载预备：每个地面运动算 M·ι（ι 为该方向全部平动自由度取 1）。
    std::vector<Vector> seismicInfluenceMass; // M·ι（dof 维）
    seismicInfluenceMass.reserve(options.groundMotions.size());
    for (const DynamicGroundMotion& gm : options.groundMotions) {
        Vector influence = Vector::Zero(dofNumber);
        const int dir = std::clamp(gm.direction, 0, 2);
        for (const BodyRecord& record : tables.bodyRecords) {
            if (record.baseIndex < 0 || record.baseIndex + dir >= dofNumber) {
                continue;
            }
            influence(record.baseIndex + dir) = 1.0;
        }
        if (movingMass) seismicInfluenceMass.push_back(influence);
        else seismicInfluenceMass.push_back(mass * influence);
    }

    // With moving inertia include base acceleration inside M(q) so that
    // its derivative participates in the same Newton linearization.
    const auto groundInput = [&](double t) {
        Vector f = Vector::Zero(dofNumber);
        for (std::size_t i=0;i<options.groundMotions.size();++i) {
            const auto& gm=options.groundMotions[i];
            f += gm.scale*interpolateGroundAccel(gm.accelTable,t)*seismicInfluenceMass[i];
        }
        return f;
    };
    const auto externalForce = [&](double t) {
        Vector f = Vector::Zero(dofNumber);
        for (std::size_t idx = 0; idx < options.loadCases.size(); ++idx) {
            const double scale = dynamicLoadScale(options.loadCases[idx], t);
            if (scale != 0.0) {
                f += scale * loadPatterns[idx];
            }
        }
        if (!movingMass && !options.groundMotions.empty()) f -= groundInput(t);
        return f;
    };

    // 5.5) 节点速度事件。上游已把持久化目标解析为 subnodeId；这里仅做求解自由度
    // 映射与数值/时域校验。事件保持各自的绝对时刻，不能用时间容差提前触发。
    struct MappedVelocityImpulse {
        double time = 0.0;
        std::array<int, 3> dofIndices = {-1, -1, -1};
        std::array<double, 3> deltaVelocity = {0.0, 0.0, 0.0};
    };
    // 每个事件仅保留 3 个自由度，避免按事件数 × 全模型自由度数分配稠密向量。
    std::vector<MappedVelocityImpulse> mappedEvents;
    {
        mappedEvents.reserve(options.resolvedVelocityImpulses.size());
        for (std::size_t eventIndex = 0;
             eventIndex < options.resolvedVelocityImpulses.size();
             ++eventIndex) {
            const DynamicNodalVelocityImpulse& impulse =
                options.resolvedVelocityImpulses[eventIndex];
            if (!std::isfinite(impulse.applicationTime)) {
                result.warnings.push_back(
                    QStringLiteral("速度冲击：第 %1 个节点速度事件的作用时刻不是有限值，已跳过。")
                        .arg(eventIndex + 1));
                continue;
            }
            const bool finiteVelocity =
                std::all_of(impulse.deltaVelocity.begin(),
                            impulse.deltaVelocity.end(),
                            [](double value) { return std::isfinite(value); });
            if (!finiteVelocity) {
                result.warnings.push_back(
                    QStringLiteral("速度冲击：节点 %1 的速度增量包含非有限值，已跳过。")
                        .arg(impulse.subnodeId));
                continue;
            }
            if (impulse.applicationTime < 0.0
                || impulse.applicationTime > options.totalTime) {
                result.warnings.push_back(
                    QStringLiteral("速度冲击：节点 %1 的作用时刻 %2s 超出分析时域 [0, %3]s，已跳过。")
                        .arg(impulse.subnodeId)
                        .arg(impulse.applicationTime)
                        .arg(options.totalTime));
                continue;
            }
            if (impulse.subnodeId <= 0) {
                result.warnings.push_back(
                    QStringLiteral("速度冲击：无效的子节点 id=%1，已跳过。")
                        .arg(impulse.subnodeId));
                continue;
            }
            MappedVelocityImpulse mapped;
            mapped.time = impulse.applicationTime;
            mapped.deltaVelocity = impulse.deltaVelocity;
            bool validMapping = true;
            bool hasEffectiveMass = true;
            for (int comp = 0; comp < 3; ++comp) {
                mapped.dofIndices[static_cast<std::size_t>(comp)] =
                    dofIndexForSubnode(tables, impulse.subnodeId, comp);
                const int dofIndex = mapped.dofIndices[static_cast<std::size_t>(comp)];
                validMapping = validMapping && dofIndex >= 0 && dofIndex < dofNumber;
                if (dofIndex >= 0 && dofIndex < dofNumber) {
                    hasEffectiveMass =
                        hasEffectiveMass && std::abs(mass.coeff(dofIndex, dofIndex)) > 1.0e-18;
                }
            }
            if (!validMapping) {
                result.warnings.push_back(
                    QStringLiteral("速度冲击：子节点 %1 未能映射到节点/刚体平动自由度，已跳过。")
                        .arg(impulse.subnodeId));
                continue;
            }
            if (!hasEffectiveMass) {
                throw std::runtime_error(
                    QStringLiteral("速度冲击：节点/刚体 %1 的平动自由度没有有效质量；"
                                   "请先设置节点/刚体质量，或确保它通过有质量的单元参与模型。")
                        .arg(impulse.subnodeId)
                        .toUtf8()
                        .constData());
            }
            const bool nonzero =
                std::any_of(mapped.deltaVelocity.begin(),
                            mapped.deltaVelocity.end(),
                            [](double value) { return value != 0.0; });
            if (nonzero) {
                mappedEvents.push_back(mapped);
            }
        }
        std::stable_sort(mappedEvents.begin(), mappedEvents.end(),
                         [](const MappedVelocityImpulse& lhs,
                            const MappedVelocityImpulse& rhs) {
                             return lhs.time < rhs.time;
                         });
    }
    std::size_t nextImpulse = 0;
    const auto addImpulsesThrough = [&](double time, Vector& jump) {
        while (nextImpulse < mappedEvents.size() && mappedEvents[nextImpulse].time <= time) {
            const auto& event = mappedEvents[nextImpulse++];
            for (int k = 0; k < 3; ++k) jump(event.dofIndices[k]) += event.deltaVelocity[k];
        }
    };

    // 6) 初始条件（相对平衡态的扰动）。
    Vector x = x0;
    Vector velocity = Vector::Zero(dofNumber);
    Vector accel = Vector::Zero(dofNumber);
    const DynamicInitialCondition& ic = options.initialCondition;
    for (const auto& disp : ic.nodalDisplacements) {
        const int subnodeId = static_cast<int>(std::llround(disp[0]));
        for (int comp = 0; comp < 3; ++comp) {
            const int dofIndex = dofIndexForSubnode(tables, subnodeId, comp);
            if (dofIndex >= 0 && dofIndex < dofNumber) {
                x(dofIndex) += disp[1 + comp];
            }
        }
    }
    for (const auto& vel : ic.nodalVelocities) {
        const int subnodeId = static_cast<int>(std::llround(vel[0]));
        for (int comp = 0; comp < 3; ++comp) {
            const int dofIndex = dofIndexForSubnode(tables, subnodeId, comp);
            if (dofIndex >= 0 && dofIndex < dofNumber) {
                velocity(dofIndex) += vel[1 + comp];
            }
        }
    }
    if (ic.rawDisplacement.size() == dofNumber) {
        x.head(dofNumber) += ic.rawDisplacement;
    }
    if (ic.rawVelocity.size() == dofNumber) {
        velocity += ic.rawVelocity;
    }
    // t=0 速度事件与显式 initialCondition 共同组成初始速度，再据此计算初始加速度。
    Vector initialVelocityJump = Vector::Zero(dofNumber);
    addImpulsesThrough(0.0, initialVelocityJump);
    velocity += initialVelocityJump;
    const int kinematicRows = constraintNumber;
    const auto idealError = [&](int i, double actual, double target) {
        const double error = actual - target;
        return ideal[i].axis == "translation" ? error : std::remainder(error, 2. * std::acos(-1.));
    };
    if (idealCount) {
        const auto &jac = currentJacobian(x);
        const auto rank = [&](int count) {
            if (count == 0)
                return 0;
            SparseMatrix g = jac.block(dofNumber, 0, count, dofNumber).transpose();
            g.makeCompressed();
            Eigen::SparseQR<SparseMatrix, Eigen::COLAMDOrdering<int>> qr;
            qr.setPivotThreshold(1.e-10);
            qr.compute(g);
            if (qr.info() != Eigen::Success)
                throw std::invalid_argument("Cannot determine the rank of the ideal joint constraints.");
            return static_cast<int>(qr.rank());
        };
        if (rank(kinematicRows) != rank(kinematicRows - idealCount) + idealCount)
            throw std::invalid_argument("Ideal joint drive is overconstrained. Check locked joints, "
                                        "duplicate axes, supports and closed loops.");
    }
    if (idealCount || !supports.empty()) {
        const Vector initial = system.residualFunction(x).segment(dofNumber, kinematicRows);
        if (!initial.allFinite() || initial.lpNorm<Eigen::Infinity>() > 1.e-8)
            throw std::invalid_argument("Joint and support drives require compatible initial geometry and zero initial position.");
    }
    // Constrain velocity on the tangent space of *all* supports and joints.
    // The mass metric leaves the free momentum components unchanged.
    // Passive joints also accumulate normal velocity drift. Contact impulses
    // use the constrained inverse mass and cannot correct this component.
    const bool projectContactVelocity = (unified && surfaces && kinematicRows > 0) || initialRedundancy > 0;
    const auto projectVelocity = [&](double time) {
        if (!idealCount && !timedConstraints && !projectContactVelocity)
            return;
        const auto &jac = currentJacobian(x);
        Vector correction = -(jac.block(dofNumber, 0, kinematicRows, dofNumber) * velocity);
        for (int i = 0; i < idealCount; ++i)
            correction[kinematicRows - idealCount + i] += idealJointStateAt(ideal[i], time).velocity;
        if(timedConstraints) correction+=path->constraintOffset(time,1);
        if (correction.lpNorm<Eigen::Infinity>() < 1.e-12)
            return;
        const SparseMatrix kkt = constrainedMassMatrix(jac, kinematicRows,
            movingMass ? massSystem.sparseMassMatrixFunction(x.head(dofNumber)) : mass);
        Vector load = Vector::Zero(kkt.rows());
        load.tail(kinematicRows) = correction;
        SparseMatrix gauged = kkt;
        fixReactionGauge(gauged);
        gt::math::SparseLUSolver solver;
        solver.compute(gauged);
        const auto accept = [&](const Vector &delta) {
            if (!delta.allFinite() || (kkt * delta - load).lpNorm<Eigen::Infinity>() > 1.e-8)
                return false;
            velocity += delta.head(dofNumber);
            return true;
        };
        if (solver.info() == Eigen::Success && accept(solver.solve(load)))
            return;
        Eigen::SparseQR<SparseMatrix, Eigen::COLAMDOrdering<int>> qr;
        qr.compute(kkt);
        if (qr.info() != Eigen::Success || !accept(qr.solve(load)))
            throw std::runtime_error("Joint or support velocities are incompatible with the constrained mechanism.");
    };
    projectVelocity(0.);
    const bool hasNonzeroInitialVelocity = velocity.norm() > 1.0e-12;

    // 初始加速度：a₀ = M⁻¹(F_ext(0) − r(x₀) − C·v₀)。从平衡态、零外载出发时 ≈0（跳过求解，
    // 与旧行为一致）；非平衡起步（"以当前状态直接起步"、模态初位移自由振动等）时初始
    // 不平衡力即动力激励来源，须解出真实 a₀，否则头几步响应失真。
    gt::math::SparseLUSolver massSolver;
    bool massFactorized = false;
    SparseMatrix eventMass;
    const auto& currentMass = movingMass ? eventMass : mass;
    const auto eventBias = [&](double t) -> Vector {
        if (!movingMass) return Vector::Zero(dofNumber);
        const Vector pos=x.head(dofNumber);
        eventMass=massSystem.sparseMassMatrixFunction(pos);
        massFactorized=false;
        Vector h=massSystem.velocityBias(pos,velocity,Vector::Zero(dofNumber),t,0.0,nullptr);
        if (!options.groundMotions.empty()) h+=eventMass*groundInput(t);
        return h;
    };
    // Differentiating the moving constraints twice gives G a = target'' - Gdot v.
    const auto projectAcceleration = [&](const Vector& rhs, double time) {
        if (kinematicRows <= 0 || (!massOptions.buildDynamics && !velocity.isZero(1.e-12)))
            return false;
        const SparseMatrix kkt = constrainedMassMatrix(currentJacobian(x), kinematicRows, currentMass);
        Vector load = Vector::Zero(kkt.rows());
        load.head(dofNumber) = rhs;
        if (!velocity.isZero(1.e-12)) {
            const double dtProbe = 6.e-6 / std::max(1.0, velocity.lpNorm<Eigen::Infinity>());
            Vector shifted = x;
            shifted.head(dofNumber) += dtProbe * velocity;
            Vector speed = currentJacobian(shifted).block(dofNumber, 0, kinematicRows, dofNumber) * velocity;
            shifted.head(dofNumber) -= 2 * dtProbe * velocity;
            speed -= currentJacobian(shifted).block(dofNumber, 0, kinematicRows, dofNumber) * velocity;
            load.tail(kinematicRows) = -speed / (2 * dtProbe);
        }
        for (int i = 0; i < idealCount; ++i)
            load[idealOffset + i] += idealJointStateAt(ideal[i], time).acceleration;
        if(timedConstraints) load.tail(kinematicRows)+=path->constraintOffset(time,2);
        const auto accept = [&](const Vector& solution) {
            if (!solution.allFinite())
                return false;
            const Vector residual = kkt * solution - load;
            if (residual.head(dofNumber).norm() > 1.e-8 * (1. + rhs.norm()) ||
                residual.tail(kinematicRows).norm() > 1.e-8 * (1. + load.tail(kinematicRows).norm()))
                return false;
            accel = solution.head(dofNumber);
            x.segment(dofNumber, kinematicRows) += solution.tail(kinematicRows);
            return true;
        };
        gt::math::SparseLUSolver solver;
        if (jointProjection) {
            SparseMatrix gauged = kkt;
            fixReactionGauge(gauged);
            solver.compute(gauged);
        } else {
            solver.compute(kkt);
        }
        if (solver.info() == Eigen::Success) {
            const Vector solution = solver.solve(load);
            if (solver.info() == Eigen::Success && accept(solution))
                return true;
        }
        // Two coincident axis points impose six scalar equations on a five-constraint
        // hinge. Reactions can be nonunique while acceleration remains unique.
        // Keep all rows and verify both force balance and acceleration compatibility.
        if (jointProjection) {
            Eigen::SparseQR<SparseMatrix, Eigen::COLAMDOrdering<int>> qr;
            qr.compute(kkt);
            if (qr.info() == Eigen::Success) {
                const Vector solution = qr.solve(load);
                if (qr.info() == Eigen::Success && accept(solution))
                    return true;
            }
            throw std::runtime_error("Initial acceleration is incompatible with the joint constraints. "
                                     "Check joint axes, initial velocity, masses and inertia.");
        }
        result.warnings.push_back(QStringLiteral("约束质量矩阵求解失败，加速度回退到未投影的质量矩阵近似，请检查冗余约束。"));
        return false;
    };
    {
        const Vector r0 = system.residualFunction(x).head(dofNumber);
        const Vector f0 = externalForce(0.0);
        Vector friction0 = Vector::Zero(dofNumber);
        if (useGroundFriction) {
            groundFriction.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                    frictionNowParams, &friction0, nullptr);
        }
        Vector normalContact0 = Vector::Zero(dofNumber);
        if (useNormalContactDamping && normalContact.evaluate) {
            normalContact.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                   normalContactNowParams, normalContactDamping,
                                   &normalContact0, nullptr);
        }
        if (surfaces && !unified) normalContact0 += surfaces->force(x,velocity,0.,0.);
        Vector imbalanceVector = r0 - f0 - friction0 - normalContact0 + eventBias(0.0);
        if (useDamping) {
            imbalanceVector += damping * velocity;
            gasDamping.addForce(imbalanceVector, velocity);
        }
        const double imbalance = imbalanceVector.norm();
        const double scale = std::max(1.0, f0.norm());
        // A small chamber can apply less than 1 mN even at a nonzero first
        // command. Its initial acceleration must agree with the frame force.
        const bool solveInitial = imbalance > (movingMass || !inflation.empty() ? 1.e-12 : 1.e-3) * scale;
        // A velocity ramp may prescribe acceleration at rest with zero external load.
        const bool startRamp = std::any_of(ideal.begin(), ideal.end(), [](const auto& motor) {
            return motor.idealVelocity && idealJointStateAt(motor, 0.).acceleration != 0.;
        });
        if ((solveInitial || startRamp || (massOptions.buildDynamics && hasNonzeroInitialVelocity)) &&
            projectAcceleration(-imbalanceVector, 0.)) {
            result.warnings.push_back(
                QStringLiteral("起步不平衡力范数 %1，已计入运动学约束求解初始加速度与反力。").arg(imbalance));
        } else if (solveInitial) {
            massSolver.analyzePattern(currentMass);
            massSolver.factorize(currentMass);
            massFactorized = massSolver.info() == Eigen::Success;
            if (massFactorized) {
                Vector rhs = -imbalanceVector;
                accel = massSolver.solve(rhs);
                if (massSolver.info() != Eigen::Success || !accel.allFinite())
                    throw std::runtime_error("动力初始加速度求解失败，请检查节点质量和约束。");
                result.warnings.push_back(
                    QStringLiteral("初始时刻力不平衡范数 %1，已按 a₀=M⁻¹(F−r−Cv) 求解初始加速度起步。")
                        .arg(imbalance));
            } else {
                result.warnings.push_back(
                    QStringLiteral("初始时刻力不平衡范数 %1，质量矩阵分解失败，初始加速度按 0 近似。")
                        .arg(imbalance));
            }
        }
    }
    // 收敛判据用残差 RMS（物理量纲），容差按力规模自适应（与找形一致），避免绝对阈值
    // 落到机器精度以下而永不收敛。
    double convTol =
        options.autoResidualTolerance
            ? FormFindingService::adaptiveResidualToleranceForTables(tables)
            : options.residualTolerance;
    const double baseConvTol = convTol;
    double noiseFloorAtDt = 0.0; // 内部步长 dt 下的噪声地板；二分步长 h 时按 (dt/h)² 放大
    {
        // 小 dt 收敛保护：Newmark 加速度 a = (q−qPrev)/(β·dt²)+…，坐标的浮点舍入 ε·|q|
        // 经对角质量 M/(β·dt²) 放大后构成动力残差不可消除的数值噪声地板，且随 dt 减小按
        // 1/dt² 增长；一旦地板高于静力尺度的容差，残差判据永不满足（症状 = 时间步长设得
        // 越小越不收敛）。此处把容差垫到噪声地板之上：RMS 归一与收敛判据一致，系数 16
        // 覆盖装配运算的误差累积。收敛后的位移精度由 Δx 量级决定（~ε·|q|），不受影响。
        const Vector massDiagonal = Vector(mass.diagonal());
        const Vector qInitial = x.head(dofNumber);
        double noiseSq = 0.0;
        for (int idx = 0; idx < dofNumber && idx < massDiagonal.size(); ++idx) {
            const double noise = std::abs(massDiagonal(idx)) * a0
                                 * std::numeric_limits<double>::epsilon()
                                 * std::abs(qInitial(idx));
            noiseSq += noise * noise;
        }
        const int residualLength =
            static_cast<int>(system.residualFunction(x).size());
        const double noiseFloor =
            16.0 * std::sqrt(noiseSq / std::max(1, residualLength));
        noiseFloorAtDt = std::isfinite(noiseFloor) ? noiseFloor : 0.0;
        if (std::isfinite(noiseFloor) && noiseFloor > convTol) {
            result.warnings.push_back(
                QStringLiteral("时间步长 dt=%1 较小：动力残差的数值噪声地板 %2 高于收敛容差 %3，"
                               "已先将基准容差抬升到噪声地板，最终动力收敛容差再统一放宽 %4 倍"
                               "（收敛后的位移精度不受影响）。")
                    .arg(dt)
                    .arg(noiseFloor)
                    .arg(convTol)
                    .arg(kDynamicResidualToleranceScale));
            convTol = noiseFloor;
        }
    }
    // 断索“释放力≈0”只是结果诊断，保持放宽前的既有阈值，避免求解容差调整改变告警语义。
    const double ruptureReleaseNearZeroTolerance = 100.0 * convTol;
    // 动力时程的时间离散误差通常远高于静力找形级别的残差尾差；在自动力尺度和
    // 小时间步浮点噪声保护均生效后，统一把每步残差容差放宽一个数量级。放在这里
    // 可确保自动/手动容差以及噪声地板三条路径采用同一倍率。
    convTol *= kDynamicResidualToleranceScale;
    // 当前积分步长下的收敛容差：二分重试时 a0 按 (dt/h)² 增大，噪声地板同比抬升。
    const auto convergenceToleranceFor = [&](double h) {
        if (h == dt) {
            return convTol;
        }
        const double ratio = dt / h;
        return std::max(baseConvTol, noiseFloorAtDt * ratio * ratio)
               * kDynamicResidualToleranceScale;
    };

    // 6.5) 断索调度（按绝对时刻切断索单元）。切断瞬间：位移/速度连续、加速度跳变，
    // 把残差/切线刚度重建为缩减系统（目标单元 EA/初力置零，质量与 dof 布局不变），并按
    // 新系统重算 a⁺ = M⁻¹(F_ext - r_new - C·v)。多根索按时刻先后累计切断。
    struct RuptureStage {
        double time = 0.0;
        std::vector<int> rowsToZero; // 本阶段新增切断的 elementTable 行
    };
    // elementTable 行布局：刚体/超单元行在前、线单元(索)行在后（见 FormFindingModelBuilder
    // 的 stackPadded(...lineRows)）。lineElementIds[i] 对应的是线单元区的第 i 行，故真实
    // elementTable 行号 = 线单元区起始偏移 + i。断索/驱动只置零不改行数，此偏移全程恒定。
    const int lineRowOffset = std::max(
        0, static_cast<int>(tables.elementTable.rows())
               - static_cast<int>(tables.lineElementIds.size()));
    // 线单元 elementTable 行 → GUI 单元 id（越界返回 0），供断索事件回报。
    const auto lineRowToElementId = [&](int row) -> int {
        const int idx = row - lineRowOffset;
        return (idx >= 0 && idx < static_cast<int>(tables.lineElementIds.size()))
                   ? tables.lineElementIds[static_cast<std::size_t>(idx)]
                   : 0;
    };
    std::vector<RuptureStage> ruptureStages;
    {
        std::vector<std::pair<double, int>> events; // (time, elementTable 行)
        for (const CableRuptureEvent& ev : options.cableRuptures) {
            int row = -1;
            for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
                if (tables.lineElementIds[i] == ev.elementId) {
                    row = lineRowOffset + static_cast<int>(i);
                    break;
                }
            }
            if (row < 0 || row >= tables.elementTable.rows()) {
                result.warnings.push_back(
                    QStringLiteral("断索：未找到索单元 id=%1（非线单元或不在模型中），已跳过。")
                        .arg(ev.elementId));
                continue;
            }
            if (ev.ruptureTime > options.totalTime + 0.5 * dt) {
                result.warnings.push_back(
                    QStringLiteral("断索：单元 id=%1 的断裂时刻 %2s 超出总时长 %3s，已跳过。")
                        .arg(ev.elementId)
                        .arg(ev.ruptureTime)
                        .arg(options.totalTime));
                continue;
            }
            events.emplace_back(std::max(0.0, ev.ruptureTime), row);
        }
        std::sort(events.begin(), events.end(),
                  [](const std::pair<double, int>& a, const std::pair<double, int>& b) {
                      return a.first < b.first;
                  });
        for (const auto& ev : events) {
            if (!ruptureStages.empty() && std::abs(ruptureStages.back().time - ev.first) <= 0.5 * dt) {
                ruptureStages.back().rowsToZero.push_back(ev.second);
            } else {
                RuptureStage stage;
                stage.time = ev.first;
                stage.rowsToZero.push_back(ev.second);
                ruptureStages.push_back(std::move(stage));
            }
        }
    }

    // 6.6) 驱动调度（随时间改变弹性索原长）。解析 cableDrives → {elementTable 行,
    // 基准原长 L0, ΔL(t)}。仅 type1 弹性索（EA>0、L0>0）可驱动。
    struct DriveState {
        DrivenCableSchedule schedule;
        int segment = 0;
        int row = -1;               // elementTable 行；-1 = 已禁用（解析失败或该索已断）
        double baseRestLength = 0.0;
        double lastApplied = std::numeric_limits<double>::quiet_NaN();
        bool clampWarned = false;
    };
    std::vector<DriveState> drives;
    {
        const auto segments=cableDriveSegments(options,sliding.get(),tables);
        int index=0;
        for (const DrivenCableSchedule& schedule : options.cableDrives) {
            const auto segment=segments[index++];
            if (segment>0) {
                DriveState state;
                state.schedule=schedule;
                state.segment=segment;
                drives.push_back(std::move(state));
                continue;
            }
            int row = -1;
            for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
                if (tables.lineElementIds[i] == schedule.elementId) {
                    row = lineRowOffset + static_cast<int>(i);
                    break;
                }
            }
            if (row < 0 || row >= tables.elementTable.rows()) {
                result.warnings.push_back(
                    QStringLiteral("驱动：未找到索单元 id=%1（非线单元或不在模型中），已跳过。")
                        .arg(schedule.elementId));
                continue;
            }
            const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
            const double axialRigidity = tables.elementTable(row, 2);
            const double restLength = tables.elementTable(row, 4);
            if (elemType != 1 || !(axialRigidity > 0.0) || !(restLength > 0.0)) {
                result.warnings.push_back(
                    QStringLiteral("驱动：索单元 id=%1 不是可驱动的弹性索（type1 且 EA>0、原长>0），"
                                   "已跳过。")
                        .arg(schedule.elementId));
                continue;
            }
            DriveState state;
            state.schedule = schedule;
            state.row = row;
            state.baseRestLength = restLength;
            drives.push_back(std::move(state));
        }
    }
    const bool hasRuptures = !ruptureStages.empty();
    const bool hasDrives = !drives.empty() || !inflation.empty();
    const int pCount=requested ? static_cast<int>(requested->directions.size()) : 0;
    Matrix dq=Matrix::Zero(dofNumber,pCount), dv=dq, da=dq;
    Matrix dLength=Matrix::Zero(partials.columnByRow.size(),pCount);
    std::unordered_map<int,int> driveColumns;
    if (requested) {
        if (dampingUsesTangent || !partials.evaluate)
            throw std::invalid_argument("Drive sensitivities need frozen or zero Rayleigh damping and elastic lines.");
        for (const auto& drive : drives) {
            if (partials.columnByRow.contains(drive.row) &&
                !driveColumns.emplace(drive.schedule.elementId, partials.columnByRow.at(drive.row)).second)
                throw std::invalid_argument("Duplicate cable schedules cannot be differentiated.");
        }
        for (const auto& group:requested->directions)
            for (const auto& d:group)
                if (!driveColumns.contains(d.elementId) || drivenCableDeltaAt(d,0.0)!=0.0)
                    throw std::invalid_argument("Invalid drive derivative id or nonzero initial perturbation.");
    }
    // 自动应力断索：仅断索分析、开启开关且阈值 >0 时启用。启用后即便没有手动断索事件也需要
    // 可变副本 workTables（运行期把触发的索置零）。
    const bool autoRuptureByStress =
        options.analysisType == QStringLiteral("cable_rupture")
        && options.autoRuptureByStress && options.ruptureStressThreshold > 0.0;
    SolverTables workTables; // 断索置零/驱动改原长共用的可变副本（重建系统的数据源）
    if (hasRuptures || hasDrives || autoRuptureByStress) {
        workTables = tables;
    }
    std::size_t nextRuptureStage = 0;

    // 施加一个断索阶段：返回切断在自由自由度（dof 块）上释放的力范数 = 残差变化范数。
    // 两端均为约束/支座（或索力为零）的索，切断不改变自由 dof 残差 → 返回≈0 → 无位移响应。
    // 同时把本阶段实际切断的索登记到 result.triggeredRuptures（供后处理逐帧清零已断索内力）。
    // effectiveTime = 缩减系统真正开始生效的时刻（即当前状态 x 所在的时刻），后处理据此
    // 决定从哪一帧起把该索内力清零，必须用它而不是用户设定的名义时刻。
    std::unordered_set<int> brokenIds;
    const auto applyRupture = [&](const RuptureStage& stage, double effectiveTime) -> double {
        const Vector rBefore = system.residualFunction(x).head(dofNumber);
        for (int row : stage.rowsToZero) {
            if (row >= 0 && row < workTables.elementTable.rows()
                && workTables.elementTable.cols() > 3) {
                workTables.elementTable(row, 2) = 0.0; // 轴向刚度 EA（type1 弹性索）
                workTables.elementTable(row, 3) = 0.0; // 初力（type0 力/索单元）
            }
            const int brokenId = lineRowToElementId(row);
            if (brokenId > 0 && brokenIds.insert(brokenId).second) {
                CableRuptureEvent triggered;
                triggered.elementId = brokenId;
                triggered.ruptureTime = effectiveTime;
                result.triggeredRuptures.push_back(triggered);
            }
            // 已断的索不再驱动（EA=0 后驱动无意义；且重建后该行不再被元素 AD 覆盖，
            // 留着会让驱动快路径永远失败、退化成每步重建）。
            for (DriveState& drive : drives) {
                if (drive.row == row) {
                    drive.row = -1;
                }
            }
        }
        system = buildEquilibriumSystem(workTables);
        bindProfiles();
        invalidateJacobianCache();
        const Vector rAfter = system.residualFunction(x).head(dofNumber);
        // 用缩减系统的刚度重算阻尼矩阵/有效雅可比常量项，使被断索的刚度不再残留在阻尼中。
        rebuildDampingMatrices(x);
        return (rAfter - rBefore).norm();
    };
    // 自动应力断索检测：用当前状态 x 计算每根仍存活索的轴向拉应力 σ=N/A，返回超阈值的
    // elementTable 行（升序、去重）。已断（EA=0/力=0）与截面积不可用的索跳过。
    bool autoRuptureAreaWarned = false;
    const auto detectStressRuptures = [&](double t) -> std::vector<int> {
        (void)t;
        std::vector<int> rows;
        if (!autoRuptureByStress || !system.coordinateFunction) {
            return rows;
        }
        const Matrix coords = system.coordinateFunction(x.head(dofNumber));
        bool missingArea = false;
        for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
            if (tables.axialSprings.contains(static_cast<int>(i))) continue;
            if (stressRuptureCableIds && !stressRuptureCableIds->count(tables.lineElementIds[i])) {
                continue; // 线单元还包含撑杆，受拉时也不能按索的破断阈值切断。
            }
            const int row = lineRowOffset + static_cast<int>(i);
            if (row < 0 || row >= workTables.elementTable.rows()) {
                continue;
            }
            const int elemType = static_cast<int>(std::llround(workTables.elementTable(row, 1)));
            const double axialRigidity = workTables.elementTable(row, 2);
            const double forceValue = workTables.elementTable(row, 3);
            const double restLength = workTables.elementTable(row, 4);
            double axialForce = 0.0; // 拉为正
            if (elemType == 1) {
                if (!(axialRigidity > 0.0) || !(restLength > 0.0)) {
                    continue; // 已断或退化，不再评估
                }
                // 当前长度：沿节点序列逐段求和（折线索也用总长，与能量/内力口径一致）。
                const int nodeCount = static_cast<int>(std::llround(workTables.elementTable(row, 5)));
                const auto pulley = pulleys.find(row);
                double length = pulley != pulleys.end() ? pulley->second.lengthAt(coords) : 0.;
                for (int k = 0; pulley == pulleys.end() && k + 1 < nodeCount; ++k) {
                    const int a = static_cast<int>(std::llround(workTables.elementTable(row, 6 + k))) - 1;
                    const int b = static_cast<int>(std::llround(workTables.elementTable(row, 6 + k + 1))) - 1;
                    if (a < 0 || b < 0 || a >= coords.rows() || b >= coords.rows()) {
                        length = -1.0;
                        break;
                    }
                    length += (coords.row(a) - coords.row(b)).norm();
                }
                if (!(length > 0.0)) {
                    continue;
                }
                axialForce = axialRigidity / restLength * (length - restLength);
            } else if (elemType == 0) {
                if (forceValue == 0.0) {
                    continue; // 已断
                }
                axialForce = forceValue; // type0 力索：内力为常值初力
            } else {
                continue;
            }
            if (!(axialForce > 0.0)) {
                continue; // 仅拉应力触发断索；压/松弛不触发
            }
            const double area = (i < tables.lineElementAreas.size())
                                    ? tables.lineElementAreas[i]
                                    : 0.0;
            if (!(area > 0.0)) {
                missingArea = true;
                continue; // 截面积不可用则无法折算应力
            }
            const double stress = axialForce / area;
            if (stress >= options.ruptureStressThreshold) {
                rows.push_back(row);
            }
        }
        if (missingArea && !autoRuptureAreaWarned) {
            result.warnings.push_back(QStringLiteral(
                "自动断索：部分索单元未设置横截面积（且无法由 EA/E 推得），已跳过其应力判据。"
                "请在单元属性里补充截面积/弹性模量。"));
            autoRuptureAreaWarned = true;
        }
        return rows;
    };
    const auto recomputeAccelAfterRupture = [&](double tCut) {
        Vector rhs = externalForce(tCut) - system.residualFunction(x).head(dofNumber);
        if (useGroundFriction) {
            Vector frictionNow;
            groundFriction.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                    frictionNowParams, &frictionNow, nullptr);
            rhs += frictionNow;
        }
        if (useNormalContactDamping && normalContact.evaluate) {
            Vector normalContactNow;
            normalContact.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                   normalContactNowParams, normalContactDamping,
                                   &normalContactNow, nullptr);
            rhs += normalContactNow;
        }
        if (surfaces && !unified) rhs += surfaces->force(x,velocity,0.,0.);
        if (useDamping) {
            rhs -= damping * velocity;
            gasDamping.addForce(rhs, velocity, -1.);
        }
        rhs -= eventBias(tCut);
        if (projectAcceleration(rhs, tCut)) return;
        if (!massFactorized) {
            massSolver.analyzePattern(currentMass);
            massSolver.factorize(currentMass);
            massFactorized = massSolver.info() == Eigen::Success;
        }
        if (!massFactorized) {
            result.warnings.push_back(
                QStringLiteral("断索：质量矩阵分解失败，断索瞬间加速度沿用上一步（近似）。"));
            return;
        }
        const Vector updated = massSolver.solve(rhs);
        if (massSolver.info() != Eigen::Success || !updated.allFinite())
            throw std::runtime_error("断索瞬间加速度求解失败，请检查质量和约束。");
        accel = updated;
    };

    // 速度跳变保持位移连续，但速度相关的阻尼、接触和摩擦力会同步跳变；因此必须在
    // 事件帧用当前 q/v 与该帧外载重新建立 a=M^-1(F-r-Cv+F_contact/friction)。
    const auto recomputeAccelerationAtEvent = [&](double eventFrameTime) {
        Vector rhs = externalForce(eventFrameTime)
                     - system.residualFunction(x).head(dofNumber);
        if (useGroundFriction) {
            Vector frictionNow;
            groundFriction.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                    frictionNowParams, &frictionNow, nullptr);
            rhs += frictionNow;
        }
        if (useNormalContactDamping && normalContact.evaluate) {
            Vector normalContactNow;
            normalContact.evaluate(x, frictionZeroDof, velocity, frictionZeroDof,
                                   normalContactNowParams, normalContactDamping,
                                   &normalContactNow, nullptr);
            rhs += normalContactNow;
        }
        if (surfaces && !unified) rhs += surfaces->force(x,velocity,0.,0.);
        if (useDamping) {
            rhs -= damping * velocity;
            gasDamping.addForce(rhs, velocity, -1.);
        }
        rhs -= eventBias(eventFrameTime);
        if (projectAcceleration(rhs, eventFrameTime)) return;
        if (!massFactorized) {
            massSolver.analyzePattern(currentMass);
            massSolver.factorize(currentMass);
            massFactorized = massSolver.info() == Eigen::Success;
        }
        if (!massFactorized) {
            result.warnings.push_back(
                QStringLiteral("速度冲击：质量矩阵分解失败，事件帧加速度沿用冲击前数值（近似）。"));
            return;
        }
        const Vector updatedAccel = massSolver.solve(rhs);
        if (massSolver.info() != Eigen::Success || !updatedAccel.allFinite()) {
            result.warnings.push_back(
                QStringLiteral("速度冲击：事件帧加速度求解失败，已沿用冲击前数值（近似）。"));
            return;
        }
        accel = updatedAccel;
    };

    // 在时刻 t 反复施加自动应力断索直至稳定（一次断索后力重分配可能触发新的超阈值 → 级联）。
    // 每轮：检测超阈值行 → 切断 → 重算加速度。轮数以线单元总数为上界防止意外死循环。
    // 返回本时刻累计切断的索单元数（>0 时调用方据此告警）。
    const auto applyAutoRupturesAt = [&](double t) -> int {
        if (!autoRuptureByStress) {
            return 0;
        }
        int totalCut = 0;
        const int maxRounds = static_cast<int>(tables.lineElementIds.size()) + 1;
        for (int round = 0; round < maxRounds; ++round) {
            const std::vector<int> rows = detectStressRuptures(t);
            if (rows.empty()) {
                break;
            }
            RuptureStage stage;
            stage.time = t;
            stage.rowsToZero = rows;
            applyRupture(stage, t);
            recomputeAccelAfterRupture(t);
            totalCut += static_cast<int>(rows.size());
        }
        return totalCut;
    };

    // 施加时刻 t 的全部驱动：原长改为 L0+ΔL(t)。优先走元素 AD 参数热更新（零开销）；
    // 未覆盖的行退化为用 workTables 整体重建系统（每步一次 build，慢，仅告警一次）。
    // 驱动值同时写入 workTables，保证后续任何重建（断索/慢路径驱动）不丢驱动进度。
    bool driveSlowPathWarned = false;
    const auto applyDrivesAtTime = [&](double t) -> bool {
        // The shared work table also contains all cable rest lengths at t.
        const bool chamberChanged = inflation.apply(workTables, t);
        bool anyChanged = chamberChanged;
        bool needRebuild = false;
        for (DriveState& drive : drives) {
            if (drive.segment) {
                const double delta=drivenCableDeltaAt(drive.schedule,t);
                if (drive.lastApplied!=delta) {
                    sliding->prescribe(drive.schedule.elementId,drive.segment,delta);
                    drive.lastApplied=delta;
                    anyChanged=true;
                }
                continue;
            }
            if (drive.row < 0) {
                continue;
            }
            double target = drive.baseRestLength + drivenCableDeltaAt(drive.schedule, t);
            const double minLength = 1.0e-6 * drive.baseRestLength;
            if (!(target > minLength)) {
                if (requested) throw std::runtime_error("Cannot differentiate a clamped cable drive.");
                if (!drive.clampWarned) {
                    result.warnings.push_back(
                        QStringLiteral("驱动：索单元 id=%1 在 t=%2s 的目标原长 %3 过小，已钳位到 %4。")
                            .arg(drive.schedule.elementId)
                            .arg(t)
                            .arg(target)
                            .arg(minLength));
                    drive.clampWarned = true;
                }
                target = minLength;
            }
            if (drive.lastApplied == target) {
                continue;
            }
            workTables.elementTable(drive.row, 4) = target;
            if (!(system.setLineRestLength && system.setLineRestLength(drive.row, target))) {
                needRebuild = true;
            }
            drive.lastApplied = target;
            anyChanged = true;
        }
        if (needRebuild || (chamberChanged && !(gas && gas->update(workTables)))) {
            if (needRebuild && !driveSlowPathWarned) {
                result.warnings.push_back(
                    QStringLiteral("驱动：存在未被元素级导数覆盖的驱动索（如端点连接刚体），"
                                   "每个时间步需整体重建求解系统，速度会明显变慢。"));
                driveSlowPathWarned = true;
            }
            system = buildEquilibriumSystem(workTables);
            bindProfiles();
        }
        if (anyChanged) {
            invalidateJacobianCache();
        }
        return anyChanged;
    };

    // t<=0 的断索先于时程施加：结构从已断状态起步，初始即不平衡。
    if (hasRuptures) {
        while (nextRuptureStage < ruptureStages.size()
               && ruptureStages[nextRuptureStage].time <= 0.0) {
            const double released = applyRupture(ruptureStages[nextRuptureStage], 0.0);
            recomputeAccelAfterRupture(0.0);
            const int cutCount =
                static_cast<int>(ruptureStages[nextRuptureStage].rowsToZero.size());
            if (released <= ruptureReleaseNearZeroTolerance) {
                result.warnings.push_back(
                    QStringLiteral("断索：t=0 起切断的 %1 根索单元在自由自由度上释放的力≈0"
                                   "（两端可能均为约束/支座，或索力为零），不会产生位移响应。")
                        .arg(cutCount));
            } else {
                result.warnings.push_back(
                    QStringLiteral("断索：t=0 起即切断 %1 根索单元。").arg(cutCount));
            }
            ++nextRuptureStage;
        }
    }

    // t=0 的自动断索识别：从初始静力平衡态直接读应力，超阈值的索在 t=0 即切断（含级联）。
    // 这样"从初始静力工况结果里识别断索"与"时程中持续识别"共用同一判据。
    if (autoRuptureByStress) {
        const int cut = applyAutoRupturesAt(0.0);
        if (cut > 0) {
            result.warnings.push_back(
                QStringLiteral("自动断索：初始静力态识别到 %1 根索单元应力超过阈值 %2 MPa，已在 t=0 切断。")
                    .arg(cut)
                    .arg(options.ruptureStressThreshold * 1.0e-6, 0, 'g', 4));
        }
    }

    // t=0 的驱动初值（斜坡从 0 起步时无操作；时程表在 t=0 非零时结构从已驱动状态
    // 起步，初始即不平衡，动力响应即由此驱动突变激起）。
    if (hasDrives && applyDrivesAtTime(0.0)) {
        rebuildDampingMatrices(x);
        // The initial acceleration above was based on the stored cable
        // lengths. If a table starts at a nonzero offset, match the cable
        // forces recorded in frame zero before making the first prediction.
        if (std::any_of(drives.begin(), drives.end(), [](const DriveState& d) {
                return d.row >= 0 && d.lastApplied != d.baseRestLength;
            }))
            recomputeAccelerationAtEvent(0.);
    }

    // 7) 时间步进 + Newton-Raphson。
    const double rawOuterSteps = options.totalTime / requestedDt;
    if (!std::isfinite(rawOuterSteps)
        || rawOuterSteps > static_cast<double>(std::numeric_limits<int>::max())) {
        throw std::runtime_error(
            "DynamicAnalysisService: automatic contact substepping produces too many time steps.");
    }
    const long long outerSteps =
        std::max<long long>(0, static_cast<long long>(std::llround(rawOuterSteps)));
    const long long totalSteps64 = outerSteps * static_cast<long long>(contactSubsteps);
    if (totalSteps64 >= static_cast<long long>(std::numeric_limits<int>::max())) {
        throw std::runtime_error(
            "DynamicAnalysisService: automatic contact substepping produces too many time steps.");
    }
    const int totalSteps = static_cast<int>(totalSteps64);
    result.totalSteps = totalSteps;
    if (std::abs(rawOuterSteps - outerSteps) > 1.0e-8) {
        result.warnings.push_back(QStringLiteral("总时长不是步长的整数倍，按最近整步积分至 %1 s。")
                                      .arg(outerSteps * requestedDt, 0, 'g', 12));
    }
    const long long scaledOutputEvery =
        static_cast<long long>(std::max(1, options.outputEveryNSteps))
        * static_cast<long long>(contactSubsteps);
    const int outputEvery = static_cast<int>(std::min<long long>(
        scaledOutputEvery, static_cast<long long>(std::numeric_limits<int>::max())));

    std::vector<double> dissipated(springs.size(), 0.);
    const auto recordStep = [&](int index, double time, int newtonIters, double residualNorm,
                                bool converged) {
        DynamicStepState state;
        state.index = index;
        state.time = time;
        state.newtonIterations = newtonIters;
        state.residualNorm = residualNorm;
        state.converged = converged;
        state.kineticEnergy = movingMass
            ? kineticEnergy(massSystem.sparseMassMatrixFunction(x.head(dofNumber)), velocity)
            : kineticEnergy(mass, velocity);
        state.displacement = x.head(dofNumber);
        // Report the constrained impulse per accepted time interval, without
        // putting that jump back into the next smooth Newmark predictor.
        if(unified && surfaces) surfaces->finishFrame();
        Vector frameState=x;
        state.acceleration = accel;
        if (surfaces && unified && surfaces->contactRate().size()) {
            const Vector& rate=surfaces->contactRate();
            frameState.segment(dofNumber,kinematicRows)+=rate.tail(kinematicRows);
            state.acceleration+=rate.head(dofNumber);
        }
        state.frameForces = frameReactions(tables, frameState, dofNumber);
        if (!inflation.empty()) {
            FormFindingResult frame;
            frame.tables.solverNodeToSubnodeId = tables.solverNodeToSubnodeId;
            frame.tables.inflationLoadRecords = workTables.inflationLoadRecords;
            const Matrix xyz = system.coordinateFunction(state.displacement);
            for (int i = 0; i < xyz.rows(); ++i)
                frame.solvedSubnodeCoords.emplace(tables.solverNodeToSubnodeId.at(i), xyz.row(i).transpose());
            appendPressureFrameForces(frame, state.frameForces);
        }
        if (massSystem.springResponse) {
            const Matrix response = massSystem.springResponse(state.displacement, velocity);
            for (int i = 0; i < response.cols(); ++i) {
                const double length = response(0, i), rate = response(1, i);
                const double viscous = gt::model::springViscousForce(springs[i], length, rate);
                const double total = gt::model::springForce(springs[i], length) + viscous;
                if (!std::isfinite(total) || !std::isfinite(rate) || !std::isfinite(dissipated[i]))
                    throw std::runtime_error("Non-finite axial spring response.");
                state.frameForces.push_back({FrameForce::Kind::Spring, tables.lineElementIds[springRows[i]],
                    0, -1, gt::math::Vector3(viscous, rate, dissipated[i]), total});
            }
        }
        if(timedPairs) {
            auto contact=surfaceReactions(*scheduled,x);
            if (!pairIndices.empty())
                for (auto& force:contact) force.pairIndex=pairIndices.at(force.pairIndex);
            state.frameForces.insert(state.frameForces.end(),contact.begin(),contact.end());
        }
        if (surfaces) {
            // At t=0 no accepted contact patch has been recorded yet.
            if (!index) surfaces->force(x, velocity, 0., 0.);
            const auto& forces = surfaces->lastReactions();
            state.frameForces.insert(state.frameForces.end(), forces.begin(), forces.end());
        }
        state.velocity = velocity;
        if (massSystem.motorResponse) {
            const auto values = massSystem.motorResponse(state.displacement, velocity, time);
            if (!values.allFinite()) throw std::runtime_error("Non-finite motor response. Check joint motion.");
            int driven = 0;
            for (int i = 0; i < values.cols(); ++i) {
                std::array<double, 7> sample{};
                for (int j = 0; j < 7; ++j)
                    sample[j] = values(j, i);
                auto &history = result.motorHistory.at(i);
                if (history.mode == "ideal") {
                    const auto target = idealJointStateAt(ideal.at(driven), time);
                    sample[1] = target.position;
                    sample[2] = target.position + idealError(driven, sample[2], target.position);
                    sample[3] = target.velocity;
                    // The structural residual contains +G'λ, so the physical
                    // effort delivered by the driver is -λ.
                    sample[5] = -frameState[idealOffset + driven];
                    sample[6] = sample[4] * sample[5];
                    ++driven;
                }
                history.samples.push_back(sample);
            }
        }
        if(sliding){
            state.frictionContacts=sliding->records();
            if(!result.frictionSegmentElementIds.empty())state.frictionSegmentRestLengths=sliding->segmentRestLengths();
        }
        if (options.storeDeformedNodeTables && system.coordinateFunction) {
            const Matrix activeCoords = system.coordinateFunction(x.head(dofNumber));
            Matrix nodeTable = tables.nodeTable;
            if (activeCoords.rows() == nodeTable.rows() && activeCoords.cols() == 3
                && nodeTable.cols() >= 4) {
                nodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
            }
            state.nodeTable = nodeTable;
        }
        result.steps.push_back(std::move(state));
    };

    // 记录初始帧 (t=0)。
    if(sliding && !options.slidingLaw)sliding->commit(x);
    recordStep(0, 0.0, 0, 0.0, true);

    gt::math::SparseLUSolver linearSolver;
    // J_eff = K_T + a0M + a1C 的稀疏 pattern 在整个时程内恒定（只有断索/慢路径驱动重建
    // 系统才会改变），符号分析只需在 pattern 变化时重跑，其余 Newton 迭代只做数值分解。
    // 与 LM 求解器 CachedSparseDampedSolver 的符号复用同一优化。
    std::vector<int> analyzedOuter;
    std::vector<int> analyzedInner;
    bool eigenAnalyzed = false;
    // 正则化求解路径：J 奇异（冗余约束使 KKT 约束块秩亏，或瞬时机构）时，给约束行对角
    // 加 -ε（拟定值系统正则化，同内点法/增广拉格朗日的标准手法）。dof 块本就有 a0*M
    // 正则，故只需补约束块。相比正规方程 (JᵀJ+λI)（条件数平方、大模型上多一次矩阵乘），
    // 该做法保持原条件数量级、继续用稀疏 LU，位移解误差 O(ε)。约束相容（冗余支座彼此
    // 一致）时解不受影响。linearSolver 选项 "damped_lm" 从头启用；"auto" 在 LU 分解
    // 失败时粘性切换并告警。环境变量 GT_DYNAMIC_LINEAR_SOLVER 可覆盖（auto|lu|damped_lm）。
    const QString linearSolverEnv =
        QString::fromLocal8Bit(qgetenv("GT_DYNAMIC_LINEAR_SOLVER")).trimmed().toLower();
    const QString linearSolverMode =
        !linearSolverEnv.isEmpty() ? linearSolverEnv : options.linearSolver.trimmed().toLower();
    if (!linearSolverEnv.isEmpty()) {
        result.warnings.push_back(
            QStringLiteral("线性求解模式由环境变量 GT_DYNAMIC_LINEAR_SOLVER 覆盖为 %1。")
                .arg(linearSolverMode));
    }
    bool dampedSolveActive = linearSolverMode == QStringLiteral("damped_lm");
    const bool allowDampedFallback = linearSolverMode != QStringLiteral("lu");
    gt::math::SparseLUSolver dampedSolver;
    SparseMatrix constraintDiag; // 约束行对角的稀疏单位阵（惰性构建）
    bool dampedAnalyzed = false;
    bool dampedSwitchWarned = false;
    const auto jeffPatternMatchesAnalyzed = [&](const SparseMatrix& jeff) {
        return jeff.isCompressed()
               && static_cast<std::size_t>(jeff.outerSize()) + 1 == analyzedOuter.size()
               && static_cast<std::size_t>(jeff.nonZeros()) == analyzedInner.size()
               && std::equal(analyzedOuter.begin(), analyzedOuter.end(), jeff.outerIndexPtr())
               && std::equal(analyzedInner.begin(), analyzedInner.end(), jeff.innerIndexPtr());
    };
#ifdef GT_HAS_MKL_PARDISO
    // 首选 MKL PardisoLU（多线程数值 LU，比 Eigen SparseLU 快数倍）。J_eff 行缩放后
    // 不对称，须用非对称 LU。符号分析同样按 pattern 复用；任何一步分解失败即永久回退
    // Eigen SparseLU（行为与旧版一致）。GT_LINEAR_SOLVER=eigen 可强制回退。
    using PardisoMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, long long>;
    Eigen::PardisoLU<PardisoMatrix> pardisoLu;
    PardisoMatrix pardisoJeff;
    bool pardisoAnalyzed = false;
    // 小模型上 MKL 每次调用的固定开销反而超过 Eigen SparseLU 的分解本身（114 dof 实测
    // 慢 ~45%），大模型上 Pardiso 快 ~40%（11k dof A/B 实测）——按规模门控。
    constexpr int kPardisoMinUnknowns = 1000;
    bool pardisoUsable = !preferEigenLinearSolver() && unknownNumber >= kPardisoMinUnknowns;
    bool pardisoFallbackWarned = false;
#endif
    bool aborted = false;
    // 不收敛二分重试的统计：上一内部步成功的层级（下一步据此起试）、以缩小步长积分的内部步数。
    int lastStepBisectionDepth = 0;
    int bisectedStepCount = 0;
    int deepestBisectionDepth = 0;

    // 不收敛的处置建议。内部步长已被接触子步压到接触精度建议值时，减小用户步长只会减少子步数，
    // 内部步长不变；真正起作用的是加密每个接触周期的步数。
    const auto nonConvergenceAdvice = [&]() -> QString {
        const bool contactLimited = recommendedContactTimeStep > 0.0;
        if (contactLimited && contactSubsteps > 1
            && dt <= recommendedContactTimeStep * (1.0 + 1.0e-9)) {
            return QStringLiteral("内部步长已按接触周期自动细分（%1 个子步），减小时间步长不会改变"
                                  "内部步长；请在高级设置中增大“每接触周期最少步数”（当前 %2），"
                                  "或降低接触刚度后重算。")
                .arg(contactSubsteps)
                .arg(std::clamp(options.contactStepsPerPeriod, 10, 1000));
        }
        if (contactLimited && dt > recommendedContactTimeStep) {
            return options.autoContactTimeStep
                       ? QStringLiteral("接触子步已达自动上限 %1，内部步长仍大于接触精度建议 %2 s；"
                                        "请在高级设置中增大“自动接触子步上限”，或减小时间步长后重算。")
                             .arg(contactSubsteps)
                             .arg(recommendedContactTimeStep, 0, 'g', 6)
                       : QStringLiteral("时间步长大于接触精度建议 %1 s；请开启自动接触子步，"
                                        "或把时间步长减小到该值以下后重算。")
                             .arg(recommendedContactTimeStep, 0, 'g', 6);
        }
        return QStringLiteral("请减小时间步长 dt 后重算。");
    };

    // Rotation coordinates use atan2. A complete turn inside one integration
    // step would otherwise be indistinguishable from no movement. Sum the
    // variation across intervening knots as well, including reversals.
    const auto needsAngularSubstep = [&](double t0, double t1) {
        for (const auto &motor : ideal) {
            if (motor.axis == "translation")
                continue;
            const auto start = idealJointStateAt(motor, t0);
            const double h = t1 - t0;
            const double prediction = h * (start.velocity + h * (0.5 - beta) * start.acceleration);
            const double travel = idealJointTravel(motor, t0, t1);
            if (std::max(travel, std::abs(prediction)) > std::acos(-1.) / 3.)
                return true;
        }
        return false;
    };
    bool angularSubstepWarned = false;
    bool travelWarning = false;
    int travelSplits = 0, impactSplits = 0;
    for (int step = 1; step <= totalSteps; ++step) {
        const double tNext = static_cast<double>(step) * dt;

        // 断索：跨过断裂时刻则切换到缩减系统并重算加速度（位移/速度连续）。须在捕获
        // aPrev 之前完成，使本步预测使用断索后的 a⁺。
        // 时刻判据：本步在缩减系统下从 tPrev=tNext-dt 积分到 tNext，即索在整个
        // [tPrev, tNext] 区间已不存在——生效时刻是 tPrev 而非 tNext。故要让设定时刻
        // t_r 落在 tPrev 上（就近取整），判据是 tPrev >= t_r - dt/2，即
        // tNext >= t_r + dt/2。写成 tNext >= t_r - dt/2 会让断索整整提前一个时间步，
        // 也与自动应力断索（在收敛步末切断、作用于后续步）差一个步长。
        while (nextRuptureStage < ruptureStages.size()
               && tNext >= ruptureStages[nextRuptureStage].time + 0.5 * dt) {
            const RuptureStage& stage = ruptureStages[nextRuptureStage];
            const double cutTime = tNext - dt; // 缩减系统真正开始生效的时刻
            const double released = applyRupture(stage, cutTime);
            recomputeAccelAfterRupture(cutTime);
            if (released <= ruptureReleaseNearZeroTolerance) {
                result.warnings.push_back(
                    QStringLiteral("断索：t≈%1s 切断的 %2 根索单元在自由自由度上释放的力≈0"
                                   "（两端可能均为约束/支座，或索力为零），不会产生位移响应。")
                        .arg(cutTime)
                        .arg(stage.rowsToZero.size()));
            } else {
                result.warnings.push_back(QStringLiteral("断索：t≈%1s 切断 %2 根索单元（步 %3）。")
                                              .arg(cutTime)
                                              .arg(stage.rowsToZero.size())
                                              .arg(step));
            }
            ++nextRuptureStage;
        }

        // 本内部步 [tPrev, tNext] 的积分：先按内部步长整步求解；Newton 不收敛时丢弃该段、
        // 回到段起点二分为两个半步依次重试（最多 kMaxDynamicStepBisections 层）。下一内部步
        // 从本步成功层级的一半细度起试、逐步恢复整步，避免接触持续阶段每步先白跑一次必然
        // 失败的整步。驱动原长与外载在每段末时刻取值；断索、速度事件与自动断索仍只在内部步
        // 边界处理，输出帧时刻不变。
        const double tPrev = tNext - dt;
        const Vector stepStartX = x;
        const Vector stepStartVelocity = velocity;
        const Vector stepStartAccel = accel;
        struct StepPiece {
            double tEnd = 0.0;
            double h = 0.0;
            int depth = 0;
        };
        std::vector<StepPiece> pendingPieces;
        {
            const int startDepth = std::max(0, lastStepBisectionDepth - 1);
            const int pieceCount = 1 << startDepth;
            const double h = dt / static_cast<double>(pieceCount);
            for (int index = pieceCount; index >= 1; --index) {
                pendingPieces.push_back(
                    {index == pieceCount ? tNext : tPrev + static_cast<double>(index) * h, h,
                     startDepth});
            }
        }
        int stepNewtonIters = 0;
        double residualNorm = std::numeric_limits<double>::quiet_NaN();
        bool stepConverged = true;
        int stepDeepestDepth = 0;
        StepPiece failedPiece;
        QString failedPieceNote;
        while (!pendingPieces.empty()) {
            const StepPiece piece = pendingPieces.back();
            pendingPieces.pop_back();
            if (idealCount && needsAngularSubstep(piece.tEnd - piece.h, piece.tEnd)) {
                if (piece.h <= std::ldexp(dt, -kMaxDynamicStepBisections))
                    throw std::runtime_error("Ideal joint rotation is too fast to resolve. Reduce the time step "
                                             "or lengthen the prescribed rotation interval.");
                if (!angularSubstepWarned) {
                    result.warnings.push_back(QStringLiteral(
                        "理想转动驱动在单步内的转角过大，已自动细分积分步以跟踪连续转角。"
                        "输出时刻保持不变，如需观察中间转动，请减小时间步长。"));
                    angularSubstepWarned = true;
                }
                const double half = .5 * piece.h;
                pendingPieces.push_back({piece.tEnd, half, piece.depth});
                pendingPieces.push_back({piece.tEnd - half, half, piece.depth});
                continue;
            }
            // In addition to the contact period, bound motion relative to
            // the thinnest solid. This is discrete subdivision, not exact CCD.
            if (surfaces && (surfaces->needsSubdivision(velocity,piece.h)
                             || surfaces->needsSubdivision(velocity+piece.h*accel,piece.h))) {
                if (options.autoContactTimeStep && piece.depth<kMaxDynamicStepBisections &&
                    piece.h*std::clamp(options.maxAutomaticContactSubsteps,1,100000)>=2.*requestedDt) {
                    const double half=.5*piece.h;
                    pendingPieces.push_back({piece.tEnd,half,piece.depth+1});
                    pendingPieces.push_back({piece.tEnd-half,half,piece.depth+1});
                    ++travelSplits;
                    continue;
                }
                if (!travelWarning) {
                    result.warnings.push_back(QStringLiteral("刚体单步位移相对最薄实体过大，可能漏检高速碰撞。"
                        "请减小步长、开启自动接触子步或提高子步上限。"));
                    travelWarning=true;
                }
            }
            setNewmarkStepSize(piece.h);
            const double pieceConvTol = convergenceToleranceFor(piece.h);

            // 驱动：施加本段末时刻的原长（与外载 fNext 同在段末取值，Newmark 解的正是段末
            // 状态）。参数热更新后缓存的雅可比已在 applyDrivesAtTime 内失效。
            if (hasDrives) {
                applyDrivesAtTime(piece.tEnd);
            }

            if(scheduled) {
                if(path && path->updatePotential) {
                    path->updatePotential(*scheduled,piece.tEnd);
                    bool rebuild=path->restLengthRows.empty() || !system.setLineRestLength;
                    if (path->inflationOnly && path->restLengthRows.empty() && gas)
                        rebuild = !gas->update(*scheduled);
                    for(int row:path->restLengthRows){
                        const int index=row-int(tables.elementTable.rows())+int(tables.lineElementIds.size());
                        if(sliding && index>=0 && sliding->contains(tables.lineElementIds.at(index))) continue;
                        if(!rebuild && !system.setLineRestLength(row,scheduled->elementTable(row,4))) rebuild=true;
                    }
                    if(rebuild) {
                        system=buildEquilibriumSystem(*scheduled);
                        if (timedPairs) plain=system;
                    }
                }
                if(timedPairs) {
                    // Reference the last accepted configuration on each trial
                    // (also after bisection). Keep the underlying AD graph.
                    // Use a fixed velocity scale, even when a failed trial is
                    // bisected. A fixed slip distance changes the friction law
                    // when the integration step is refined.
                    QJsonObject contact{{"surfaceContacts",tables.surfaceContacts},
                                        {"_slipWidth",options.frictionRegularizationVelocity*piece.h}};
                    setDrivenContactReference(contact,tables,x);
                    scheduled->surfaceContacts=contact.value("surfaceContacts").toArray();
                    system=*plain;
                    addDrivenContact(system,*scheduled);
                }
                invalidateJacobianCache();
            }
            const Vector xStart = x; // 本段起点（上一收敛段），本段不收敛时回退

            // 切线刚度阻尼：每段用当前状态的 K_T 重算阻尼矩阵/有效雅可比常量项，使断索后松弛
            // (机构化)的索段阻尼随刚度掉下来，自由下落不被冻结的初始刚度过阻尼。
            if (useDamping && dampingUsesTangent) {
                rebuildDampingMatrices(xStart);
            }

            const Vector qPrev = x.head(dofNumber);
            const Vector vPrev = velocity;
            const Vector aPrev = accel;
            const Vector fNext = externalForce(piece.tEnd);

            // The condensed law solves all slip coordinates at each trial,
            // including the Newmark displacement predictor.
            x.head(dofNumber) = qPrev + stepSize * vPrev
                + (stepSize * stepSize * (0.5 - beta)) * aPrev;
            Vector aNext = Vector::Zero(dofNumber);
            Vector vNext = vPrev;
            int newtonIters = 0;
            residualNorm = std::numeric_limits<double>::quiet_NaN();
            bool converged = false;
            bool factorized = false;
            int gasRows = 0;
            QString pieceFailureNote;
            // 惰性回溯（watchdog）：摩擦/接触阻尼工况默认仍走全步 Newton（顺利路径零额外
            // 残差装配、保持二阶收敛），只有当某次全步未使残差实质下降（振荡/走坏的信号）
            // 才从下一次迭代起启用 Armijo 回溯，直到本时间步结束。
            bool backtrackingArmed = false;
            double previousResidualNorm = std::numeric_limits<double>::infinity();
            bool stepUsedPardiso = false;
            bool stepUsedDamped = false;
            (void)stepUsedPardiso;

            // 本步残差装配（迭代头部与摩擦线搜索共用同一口径）：静力残差（含约束行）
            // + dof 行的惯性/阻尼/外载/摩擦贡献。摩擦是施加于结构的广义力（非保守，
            // 进不了能量框架），残差取 −F；力与 dF/dq 同一次求值拿到。
            SparseMatrix inertiaTangent;
            const Vector baseAccel = movingMass ? groundInput(piece.tEnd) : Vector();
            const Vector offset=timedConstraints ? path->constraintOffset(piece.tEnd,0) : Vector{};
            Vector prescribed(idealCount);
            for (int i = 0; i < idealCount; ++i)
                prescribed[i] = idealPositionAt(ideal[i], piece.tEnd);
            const auto compatible = [&](const Vector &residual) {
                // Never accept an inconsistent redundant row just because the
                // relative Newton residual is small compared to inertia.
                if (!kinematicRows || (!idealCount && !timedConstraints && !initialRedundancy))
                    return true;
                const double limit = (idealCount || timedConstraints) ? 1.e-9 : 1.e-8;
                return residual.segment(dofNumber, kinematicRows).lpNorm<Eigen::Infinity>() <= limit;
            };
            SparseMatrix surfaceJacobian;
            SparseMatrix frictionJacobianBlock;
            SparseMatrix normalContactJacobianBlock;
            const auto assembleStepResidual = [&](const Vector& xTrial,
                                                  Vector* aOut,
                                                  Vector* vOut,
                                                  SparseMatrix* frictionJacobianOut,
                                                  SparseMatrix* normalContactJacobianOut) {
                const Vector qTrial = xTrial.head(dofNumber);
                const Vector aTrial = a0 * (qTrial - qPrev) - a2 * vPrev - a3 * aPrev;
                const Vector vTrial = vPrev + a6 * aPrev + a7 * aTrial;
                Vector residual = system.residualFunction(xTrial);
                if(timedConstraints) residual.segment(dofNumber,kinematicRows)-=offset;
                for (int i = 0; i < idealCount; ++i)
                    residual[idealOffset + i] = idealError(i, residual[idealOffset + i], prescribed[i]);
                Vector dofResidual;
                if (movingMass) {
                    const SparseMatrix M = massSystem.sparseMassMatrixFunction(qTrial);
                    const Vector absAccel = aTrial + baseAccel;
                    const bool linearize = aOut && (surfaces || !options.modifiedNewton || !factorized);
                    dofResidual = M*absAccel + massSystem.velocityBias(qTrial,vTrial,absAccel,
                        piece.tEnd,a1,linearize ? &inertiaTangent : nullptr);
                    if (linearize) inertiaTangent = inertiaTangent + a0*M;
                } else {
                    dofResidual = mass * aTrial;
                }
                if (useDamping) {
                    dofResidual += damping * vTrial;
                    gasDamping.addForce(dofResidual, vTrial);
                }
                dofResidual -= fNext;
                if (useGroundFriction) {
                    Vector frictionForce;
                    groundFriction.evaluate(xTrial, qPrev, vPrev, aPrev, frictionStepParams,
                                            &frictionForce, frictionJacobianOut);
                    dofResidual -= frictionForce;
                }
                if (useNormalContactDamping && normalContact.evaluate) {
                    Vector normalContactForce;
                    normalContact.evaluate(xTrial, qPrev, vPrev, aPrev,
                                           normalContactStepParams, normalContactDamping,
                                           &normalContactForce, normalContactJacobianOut);
                    dofResidual -= normalContactForce;
                }
                if (surfaces && !unified)
                    dofResidual -= surfaces->force(xTrial,vTrial,piece.h,a1,
                        frictionJacobianOut ? &surfaceJacobian : nullptr);
                residual.head(dofNumber) += dofResidual;

                if (aOut != nullptr) {
                    *aOut = aTrial;
                }
                if (vOut != nullptr) {
                    *vOut = vTrial;
                }
                return residual;
            };

            if(surfaces) surfaces->beginPiece();
            // Alternate primal equilibrium and the projected normal multiplier
            // update. Line searches and failed pieces never advance history.
            int augmentation=0;
            auto updateMultipliers=[&]() {
                if(!surfaces || !surfaces->augment()) return false;
                if(++augmentation>24) {
                    pieceFailureNote=QStringLiteral("增广拉格朗日接触未达到间隙容差，请检查支座是否强制穿透。");
                    return false;
                }
                factorized=false;
                previousResidualNorm=std::numeric_limits<double>::infinity();
                backtrackingArmed=false;
                return true;
            };
            for (int iter = 0; iter < options.maxNewtonIterations; ++iter) {
                const Vector residual =
                    assembleStepResidual(x, &aNext, &vNext, &frictionJacobianBlock,
                                         &normalContactJacobianBlock);

                // 收敛判据用未缩放残差（物理量纲）；行缩放仅用于线性求解的预处理。
                residualNorm = residualRmsNorm(residual);
                if (!residual.allFinite()) {
                    break; // 迭代点发散到非有限值：本段按不收敛处理，交给二分重试
                }
                if ((surfaces || useGroundFriction || useNormalContactDamping || motorKinematics) && !backtrackingArmed
                    && iter > 0 && !(residualNorm < 0.9 * previousResidualNorm)) {
                    backtrackingArmed = true;
                }
                previousResidualNorm = residualNorm;
                if (residualNorm <= pieceConvTol && compatible(residual)) {
                    if(updateMultipliers()) {
                        stepNewtonIters+=iter;
                        newtonIters=0;
                        iter=-1;
                        continue;
                    }
                    converged = augmentation<=24;
                    newtonIters = iter;
                    break;
                }

                // 有效雅可比 J_eff = K_T(x) + a0*M + a1*C。
                // A new contact patch can add off-diagonal blocks even when
                // a modified Newton factorization is still cached.
                const bool needFactorize = surfaces || !options.modifiedNewton || !factorized;
                if (needFactorize) {
                    SparseMatrix jacobian = currentJacobian(x);
                    SparseMatrix jeff = jacobian + effMassDamp;
                    if (movingMass) jeff = jeff + embedDofBlock(inertiaTangent, unknownNumber);
                    if (surfaces && !unified) jeff -= embedDofBlock(surfaceJacobian, unknownNumber);
                    if (useGroundFriction && frictionJacobianBlock.rows() == dofNumber) {
                        // 残差含 −F_fric → 雅可比并入 −dF/dq（含 ∂F/∂v·γ/(βΔt) 项，非对称）。
                        jeff = jeff - embedDofBlock(frictionJacobianBlock, unknownNumber);
                    }
                    if (useNormalContactDamping
                        && normalContactJacobianBlock.rows() == dofNumber) {
                        jeff = jeff - embedDofBlock(normalContactJacobianBlock, unknownNumber);
                    }

                    jeff.makeCompressed();
                    if (!std::all_of(jeff.valuePtr(), jeff.valuePtr() + jeff.nonZeros(),
                                     [](double value) { return std::isfinite(value); })) {
                        // 非有限切线来自发散的迭代点而非结构奇异：不切换正则化求解，
                        // 本段按不收敛处理，交给二分重试。
                        break;
                    }
                    if (gas || gasDamping.basis.cols()) {
                        auto [left, right] = gasDamping.correction(gas.get(), x, a1);
                        if (!left.allFinite() || !right.allFinite()) break;
                        // A redundant reaction gauge uses the true diagonal for
                        // its scale, but it is applied only to the physical KKT.
                        if (initialRedundancy) {
                            SparseMatrix fullDiagonal = jeff;
                            for (int i = 0; i < dofNumber; ++i)
                                fullDiagonal.coeffRef(i,i) += left.row(i).dot(right.row(i));
                            ConstraintReactionGauge(fullDiagonal, dofNumber, constraintNumber).apply(jeff);
                        } else {
                            fixReactionGauge(jeff);
                        }
                        scaleSparseRows(&jeff, rowScale);
                        left.array().colwise() *= rowScale.array();
                        gasRows = static_cast<int>(left.cols());
                        jeff = borderedSystem(jeff, left, right, -Matrix::Identity(gasRows, gasRows));
                    } else {
                        fixReactionGauge(jeff);
                        scaleSparseRows(&jeff, rowScale);
                    }
                    if (!jeffPatternMatchesAnalyzed(jeff)) {
                        analyzedOuter.assign(jeff.outerIndexPtr(),
                                             jeff.outerIndexPtr() + jeff.outerSize() + 1);
                        analyzedInner.assign(jeff.innerIndexPtr(),
                                             jeff.innerIndexPtr() + jeff.nonZeros());
                        eigenAnalyzed = false;
                        dampedAnalyzed = false;
#ifdef GT_HAS_MKL_PARDISO
                        pardisoAnalyzed = false;
#endif
                    }
                    stepUsedPardiso = false;
                    stepUsedDamped = false;
#ifdef GT_HAS_MKL_PARDISO
                    if (!dampedSolveActive && pardisoUsable) {
                        if (!pardisoAnalyzed) {
                            std::vector<Eigen::Triplet<double, long long>> triplets;
                            triplets.reserve(static_cast<std::size_t>(jeff.nonZeros()));
                            for (int outer = 0; outer < jeff.outerSize(); ++outer) {
                                for (SparseMatrix::InnerIterator it(jeff, outer); it; ++it) {
                                    triplets.emplace_back(static_cast<long long>(it.row()),
                                                          static_cast<long long>(it.col()),
                                                          it.value());
                                }
                            }
                            pardisoJeff = PardisoMatrix(jeff.rows(), jeff.cols());
                            pardisoJeff.setFromTriplets(triplets.begin(), triplets.end());
                            pardisoJeff.makeCompressed();
                            pardisoLu.analyzePattern(pardisoJeff);
                            pardisoAnalyzed = pardisoLu.info() == Eigen::Success;
                            if (!pardisoAnalyzed) {
                                pardisoUsable = false;
                            }
                        } else if (pardisoJeff.nonZeros() == jeff.nonZeros()) {
                            // 两边同为排序 CSC 且 pattern 相同 → 值数组逐位对齐，直接覆盖。
                            std::copy(jeff.valuePtr(), jeff.valuePtr() + jeff.nonZeros(),
                                      pardisoJeff.valuePtr());
                        } else {
                            pardisoUsable = false;
                        }
                        if (pardisoUsable) {
                            pardisoLu.factorize(pardisoJeff);
                            if (pardisoLu.info() == Eigen::Success) {
                                stepUsedPardiso = true;
                            } else {
                                pardisoUsable = false;
                            }
                        }
                        if (!pardisoUsable && !pardisoFallbackWarned) {
                            result.warnings.push_back(QStringLiteral(
                                "动力线性求解：MKL Pardiso 不可用或分解失败，已回退 Eigen SparseLU（较慢）。"));
                            pardisoFallbackWarned = true;
                        }
                    }
#endif
                    if (!dampedSolveActive && !stepUsedPardiso) {
                        if (!eigenAnalyzed) {
                            linearSolver.analyzePattern(jeff);
                            eigenAnalyzed = true;
                        }
                        linearSolver.factorize(jeff);
                        if (linearSolver.info() != Eigen::Success) {
                            if (allowDampedFallback) {
                                // 典型奇异来源：同一刚体上的冗余支座/过约束使 KKT 约束块秩亏，
                                // 或断索/放松后结构瞬时机构化。阻尼最小二乘给出最小范数解，
                                // 位移解不受影响（约束相容时），故切换后可继续时程。
                                dampedSolveActive = true;
                                if (!dampedSwitchWarned) {
                                    result.warnings.push_back(
                                        QStringLiteral("时间步 %1：有效雅可比稀疏 LU 分解失败（典型原因："
                                                       "支座/约束冗余使系统奇异，或结构瞬时机构化），"
                                                       "已自动切换正则化求解并继续。")
                                            .arg(step));
                                    dampedSwitchWarned = true;
                                }
                            } else {
                                result.warnings.push_back(
                                    QStringLiteral("时间步 %1 第 %2 次迭代稀疏 LU 分解失败"
                                                   "（线性求解=纯LU；改用 auto/damped_lm 可处理冗余约束）。")
                                        .arg(step)
                                        .arg(iter));
                                aborted = true;
                                break;
                            }
                        }
                    }
                    if (dampedSolveActive) {
                        // 正则化 KKT：约束行 (dofNumber..unknownNumber) 对角加 -ε。ε 相对约束
                        // 行最大元取值，从 1e-10 起步（约束相容时位移解偏差可忽略），分解失败
                        // 再逐级放大。dof 行不动（a0*M 已正则）。
                        if (constraintDiag.rows() != jeff.rows()) {
                            std::vector<Triplet> triplets;
                            triplets.reserve(static_cast<std::size_t>(
                                std::max(0, unknownNumber - dofNumber)));
                            for (int i = dofNumber; i < unknownNumber; ++i) {
                                if (i >= idealOffset && i < idealOffset + idealCount)
                                    continue;
                                triplets.emplace_back(i, i, 1.0);
                            }
                            constraintDiag = SparseMatrix(jeff.rows(), jeff.cols());
                            constraintDiag.setFromTriplets(triplets.begin(), triplets.end());
                            constraintDiag.makeCompressed();
                        }
                        double constraintScale = 0.0;
                        for (int outer = 0; outer < jeff.outerSize(); ++outer) {
                            for (SparseMatrix::InnerIterator it(jeff, outer); it; ++it) {
                                if (it.row() >= dofNumber && it.row() < unknownNumber) {
                                    constraintScale = std::max(constraintScale, std::abs(it.value()));
                                }
                            }
                        }
                        if (!(constraintScale > 0.0)) {
                            constraintScale = 1.0;
                        }
                        bool dampedOk = false;
                        for (const double epsRel : {1.0e-10, 1.0e-6, 1.0e-2}) {
                            SparseMatrix regularized =
                                jeff - (epsRel * constraintScale) * constraintDiag;
                            regularized.makeCompressed();
                            if (!dampedAnalyzed) {
                                dampedSolver.analyzePattern(regularized);
                                dampedAnalyzed = true;
                            }
                            dampedSolver.factorize(regularized);
                            if (dampedSolver.info() == Eigen::Success) {
                                dampedOk = true;
                                break;
                            }
                        }
                        if (!dampedOk) {
                            result.warnings.push_back(
                                QStringLiteral("时间步 %1 第 %2 次迭代正则化 KKT 分解仍失败。")
                                    .arg(step)
                                    .arg(iter));
                            aborted = true;
                            break;
                        }
                        stepUsedDamped = true;
                    }
                    factorized = true;
                }
                // 求解 (D·J_eff) Δ = -(D·R)，D 为行缩放对角阵；Δ 与未缩放系统一致。
                Vector scaledRhs =
                    rowScale.size() == residual.size() ? Vector(rowScale.cwiseProduct(residual)) : residual;
                if (gasRows) {
                    scaledRhs.conservativeResize(unknownNumber + gasRows);
                    scaledRhs.tail(gasRows).setZero();
                }
                Vector delta;
                bool solveOk = false;
                if (stepUsedDamped) {
                    delta = dampedSolver.solve(-scaledRhs);
                    solveOk = dampedSolver.info() == Eigen::Success && delta.allFinite();
                } else
#ifdef GT_HAS_MKL_PARDISO
                    if (stepUsedPardiso) {
                    const Vector negScaledRhs = -scaledRhs; // Pardiso 的 solve 需要实体向量
                    delta = pardisoLu.solve(negScaledRhs);
                    solveOk = pardisoLu.info() == Eigen::Success && delta.allFinite();
                } else
#endif
                {
                    delta = linearSolver.solve(-scaledRhs);
                    solveOk = linearSolver.info() == Eigen::Success;
                }
                if (gasRows && solveOk) {
                    solveOk = delta.allFinite();
                    delta.conservativeResize(unknownNumber);
                }
                if (!solveOk) {
                    // 回代失败多因步长过大致有效雅可比病态：本段按不收敛处理、交给二分重试，
                    // 最细一层仍失败时随中止信息一并报告。
                    pieceFailureNote =
                        QStringLiteral("第 %1 次迭代线性求解失败。").arg(iter);
                    break;
                }
                if (backtrackingArmed) {
                    // 正则化摩擦或单边法向阻尼在状态切换区高度非线性，全步 Newton 易跨过切换面
                    // 振荡不收敛：带回溯的阻尼 Newton（Armijo 下降判据，最多减半 6 次，取
                    // 试过的最优步长）。惰性激活：仅在循环头部检测到全步未获实质下降后活跃，
                    // 顺利收敛路径不做任何额外残差装配。
                    const Vector xBase = x;
                    double bestNorm = std::numeric_limits<double>::infinity();
                    double bestScale = 1.0;
                    double trialScale = 1.0;
                    for (int backtrack = 0; backtrack < 6; ++backtrack) {
                        const Vector xTrial = xBase + trialScale * delta;
                        const double trialNorm = residualRmsNorm(
                            assembleStepResidual(xTrial, nullptr, nullptr, nullptr, nullptr));
                        if (trialNorm < bestNorm) {
                            bestNorm = trialNorm;
                            bestScale = trialScale;
                        }
                        if (trialNorm <= (1.0 - 1.0e-4 * trialScale) * residualNorm) {
                            break;
                        }
                        trialScale *= 0.5;
                    }
                    x = xBase + bestScale * delta;
                } else {
                    x += delta;
                }
                newtonIters = iter + 1;

                // 刚度很大时修正量很小仍可能有显著不平衡力。用更新后的状态复核残差。
                if (delta.norm() <= options.stepTolerance) {
                    const Vector updated = assembleStepResidual(x, &aNext, &vNext, nullptr, nullptr);
                    residualNorm = residualRmsNorm(updated);
                    if (!updated.allFinite()) {
                        break;
                    }
                    if (residualNorm <= pieceConvTol && compatible(updated)) {
                        if(updateMultipliers()) {
                            stepNewtonIters+=newtonIters;
                            newtonIters=0;
                            iter=-1;
                            continue;
                        }
                        converged = augmentation<=24;
                        break;
                    }
                }
            }

            if (aborted) {
                break;
            }
            stepNewtonIters += newtonIters;
            if (!converged) {
                // 丢弃未收敛的本段，回到段起点二分重试；已到最细层仍不收敛则放弃本内部步。
                x = xStart;
                if (piece.depth < kMaxDynamicStepBisections) {
                    const double half = 0.5 * piece.h;
                    pendingPieces.push_back({piece.tEnd, half, piece.depth + 1});
                    pendingPieces.push_back({piece.tEnd - half, half, piece.depth + 1});
                    continue;
                }
                failedPiece = piece;
                failedPieceNote = pieceFailureNote;
                stepConverged = false;
                break;
            }

            // Check the converged path before committing any friction, impact
            // or material history. Retry from the last accepted state at TOI.
            if(surfaces && piece.depth<kMaxDynamicStepBisections) {
                const double toi=surfaces->impactFraction(xStart,x);
                if(toi>1.e-5 && toi<1.-1.e-5) {
                    // Limit successive TOI refinement by the same smallest
                    // substep as Newton bisection. Newmark differences lose
                    // precision if an event leaves a vanishing time sliver.
                    const double floor=std::ldexp(dt,-kMaxDynamicStepBisections);
                    if(piece.h>=2.*floor) {
                        const double tail=std::clamp(piece.h*(1.-toi),floor,piece.h-floor);
                        x=xStart;
                        ++impactSplits;
                        pendingPieces.push_back({piece.tEnd,tail,piece.depth+1});
                        pendingPieces.push_back({piece.tEnd-tail,piece.h-tail,piece.depth+1});
                        continue;
                    }
                }
            }

            // 提交本段状态（已收敛）。
            accel = a0 * (x.head(dofNumber) - qPrev) - a2 * vPrev - a3 * aPrev;
            velocity = vPrev + a6 * aPrev + a7 * accel;
            if (unified && surfaces) {
                projectVelocity(piece.tEnd);
                const auto metric=[&](bool instantaneous) -> SparseMatrix {
                    if(instantaneous && !idealCount && !timedConstraints) return {};
                    SparseMatrix kkt=movingMass ? massSystem.sparseMassMatrixFunction(x.head(dofNumber)) : mass;
                    // Condense the same implicit structural tangent used by
                    // Newmark. A contact correction must move stiff cable ends
                    // and flexible members along with the incident bodies.
                    const SparseMatrix& jac=currentJacobian(x);
                    if(!instantaneous) {
                        const SparseMatrix stiffness=jac.topLeftCorner(dofNumber,dofNumber);
                        kkt=kkt+(1./a0)*stiffness;
                        if(useDamping) kkt=kkt+(a1/a0)*damping;
                    }
                    if (kinematicRows) {
                        kkt=constrainedMassMatrix(jac,kinematicRows,kkt);
                        // Unified contact factors a copy and checks the raw KKT.
                    }
                    return kkt;
                };
                if (!surfaces->solveUnified(x,velocity,vPrev,piece.h,metric,pieceFailureNote)) {
                    x=xStart;
                    velocity=vPrev;
                    accel=aPrev;
                    if (piece.depth < kMaxDynamicStepBisections) {
                        const double half=.5*piece.h;
                        pendingPieces.push_back({piece.tEnd,half,piece.depth+1});
                        pendingPieces.push_back({piece.tEnd-half,half,piece.depth+1});
                        continue;
                    }
                    failedPiece=piece;
                    failedPieceNote=pieceFailureNote;
                    stepConverged=false;
                    break;
                }
            }
            const Vector qFinal = x.head(dofNumber);
            if (!pulleys.empty()) checkPulleys(qFinal);
            if(sliding){
                sliding->commit(x);
                invalidateJacobianCache();
            }
            if (groundFriction.commit) groundFriction.commit(x,qPrev,vPrev,aPrev,frictionStepParams);
            const bool hardContact=surfaces && surfaces->hasAugmentedPairs();
            if (surfaces && !unified && !hardContact) surfaces->force(x,velocity,piece.h,0.,nullptr,true);
            if (idealCount || timedConstraints || (initialRedundancy > 0 && !(unified && surfaces))) {
                // A position-only Newmark solve can oscillate in the normal
                // velocity and acceleration. Recover the instantaneous
                // constrained rates and reactions before advancing or saving.
                projectVelocity(piece.tEnd);
            }
            // Record the same normal damping force that the instantaneous
            // acceleration solve uses after enforcing driven velocities.
            if(hardContact) surfaces->force(x,velocity,piece.h,0.,nullptr,true);
            if(idealCount || timedConstraints) recomputeAccelerationAtEvent(piece.tEnd);
            // Position constraints alone do not determine the jump in normal
            // velocity at a hard impact. Use the same constrained mass metric
            // as for a prescribed velocity impulse, at the accepted pose.
            if(surfaces && surfaces->hasClosingImpact(vPrev)) {
                SparseMatrix projection=constrainedMassMatrix(currentJacobian(x),kinematicRows,
                    movingMass ? massSystem.sparseMassMatrixFunction(qFinal) : mass);
                surfaces->resolveImpact(projection,vPrev,velocity,accel);
            }
            // Integrate viscous power on every accepted substep irrespective
            // of output stride. Velocity jumps at events do no viscous work.
            if (hasDashpots) {
                const Matrix start = massSystem.springResponse(qPrev, vPrev);
                const Matrix end = massSystem.springResponse(qFinal, velocity);
                for (int i = 0; i < start.cols(); ++i) {
                    const auto power = [&](const Matrix& state) {
                        return gt::model::springViscousForce(springs[i], state(0, i), state(1, i))
                               * state(1, i);
                    };
                    dissipated[i] += 0.5 * piece.h * (power(start) + power(end));
                }
            }
            if (requested) {
                // Differentiate the converged Newmark residual, not the Newton iterates.
                // a'=a0*q'+aHist, v'=a1*q'+vHist. Contact Jacobians with velocity
                // slope 0 and 1 give the independent configuration/velocity blocks.
                const Matrix aHist = -a0 * dq - a2 * dv - a3 * da;
                const Matrix vHist = dv + a6 * da + a7 * aHist;
                const SparseMatrix M = movingMass ? massSystem.sparseMassMatrixFunction(qFinal) : mass;
                const auto localSlope = [&](double slope) {
                    SparseMatrix block(dofNumber, dofNumber);
                    if (movingMass)
                        massSystem.velocityBias(qFinal, velocity, accel + baseAccel, piece.tEnd, slope,
                                                &block);
                    if (useDamping)
                        block = block + slope * damping;
                    SparseMatrix J;
                    Vector force;
                    if (useGroundFriction) {
                        std::array<double, 7> params{1., 0., 0., 0., slope, frictionMu, frictionV0};
                        groundFriction.evaluate(x, qFinal, velocity, frictionZeroDof, params, &force, &J);
                        block = block - J;
                    }
                    if (useNormalContactDamping && normalContact.evaluate) {
                        std::array<double, 5> params{1., 0., 0., 0., slope};
                        normalContact.evaluate(x, qFinal, velocity, frictionZeroDof, params,
                                               normalContactDamping, &force, &J);
                        block = block - J;
                    }
                    return block;
                };
                const SparseMatrix Kq = localSlope(0.), Kv = localSlope(1.) - Kq;
                SparseMatrix tangent =
                    currentJacobian(x) + embedDofBlock(SparseMatrix(a0 * M + Kq + a1 * Kv), unknownNumber);
                fixReactionGauge(tangent);
                dLength.setZero();
                for (int col = 0; col < pCount; ++col)
                    for (const auto &d : requested->directions[col])
                        dLength(driveColumns.at(d.elementId), col) += drivenCableDeltaAt(d, piece.tEnd);
                Matrix rhs = -(partials.evaluate(x) * dLength);
                rhs.topRows(dofNumber) -= M * aHist + Kv * vHist;
                gt::math::SparseLUSolver linear;
                linear.compute(tangent);
                if (linear.info() != Eigen::Success)
                    throw std::runtime_error("Singular drive sensitivity system.");
                const Matrix update = linear.solve(rhs);
                if (linear.info() != Eigen::Success || !update.allFinite())
                    throw std::runtime_error("Invalid drive sensitivity.");
                dq = update.topRows(dofNumber);
                da = a0 * dq + aHist;
                dv = a1 * dq + vHist;
                requested->sample(piece.tEnd, qFinal, dq);
            }
            stepDeepestDepth = std::max(stepDeepestDepth, piece.depth);
        }

        if (aborted) {
            break;
        }

        // 二分到最细层仍不收敛才中止分析（与 OpenSees transient 行为一致）：回退到上一收敛的
        // 内部步，不再用未收敛状态硬算下去（否则误差累积会发散）。
        if (!stepConverged) {
            result.warnings.push_back(
                QStringLiteral("t=%1 s（内部步 %2）在 %3 次 Newton 迭代内未收敛（残差 %4），"
                               "自动二分缩步到 %5 s（内部步长的 1/%6）仍未收敛，"
                               "已停在 t=%7 s（最后收敛的内部步）。%8")
                    .arg(failedPiece.tEnd, 0, 'g', 6)
                    .arg(step)
                    .arg(options.maxNewtonIterations)
                    .arg(residualNorm)
                    .arg(failedPiece.h, 0, 'g', 6)
                    .arg(1 << failedPiece.depth)
                    .arg(tPrev, 0, 'g', 6)
                    .arg(failedPieceNote + nonConvergenceAdvice()));
            x = stepStartX;
            velocity = stepStartVelocity;
            accel = stepStartAccel;
            aborted = true;
            break;
        }
        lastStepBisectionDepth = stepDeepestDepth;
        if (stepDeepestDepth > 0) {
            ++bisectedStepCount;
            deepestBisectionDepth = std::max(deepestBisectionDepth, stepDeepestDepth);
        }

        // 定时速度冲击只在首个到达该时刻的收敛帧施加一次。位移保持当前收敛值，
        // 速度发生跳变后立即按当前外载/阻尼/接触/摩擦重算加速度，再记录这一帧。
        bool velocityImpulseAppliedThisFrame = false;
        if (nextImpulse < mappedEvents.size() && mappedEvents[nextImpulse].time <= tNext) {
            Vector frameVelocityJump = Vector::Zero(dofNumber);
            addImpulsesThrough(tNext, frameVelocityJump);
            if (frameVelocityJump.norm() > 1.0e-14) {
                velocity += frameVelocityJump;
                velocityImpulseAppliedThisFrame = true;
            }
        }
        if (velocityImpulseAppliedThisFrame) {
            projectVelocity(tNext);
            if (useDamping && dampingUsesTangent) {
                rebuildDampingMatrices(x);
            }
            recomputeAccelerationAtEvent(tNext);
        }

        result.completedSteps = step;
        if (step % outputEvery == 0 || step == totalSteps
            || (path && path->turnaround>0. && step==totalSteps/2)
            || velocityImpulseAppliedThisFrame) {
            recordStep(step, tNext, stepNewtonIters, residualNorm, true);
        }

        if (options.progressCallback) {
            DynamicAnalysisProgress progress;
            progress.stageKey = QStringLiteral("timestep");
            progress.step = step;
            progress.totalSteps = totalSteps;
            progress.time = tNext;
            progress.progress = totalSteps > 0 ? static_cast<double>(step) / totalSteps : 1.0;
            if (!options.progressCallback(progress)) {
                aborted = true;
                break;
            }
        }

        // 自动应力断索：用本步收敛态检测超阈值索并在 tNext 切断（含级联）。断索作用于后续
        // 步（缩减系统 + 重算加速度），当前帧仍记录触发瞬间的状态，其内力由后处理据
        // triggeredRuptures 逐帧清零。
        if (autoRuptureByStress) {
            const int cut = applyAutoRupturesAt(tNext);
            if (cut > 0) {
                result.warnings.push_back(
                    QStringLiteral("自动断索：t≈%1s（步 %2）识别到 %3 根索单元应力超过阈值，已切断。")
                        .arg(tNext)
                        .arg(step)
                        .arg(cut));
            }
        }
    }

    if (bisectedStepCount > 0) {
        result.warnings.push_back(
            QStringLiteral("自动缩步：%1 个内部步因 Newton 不收敛改用二分步长积分，最细 %2 s"
                           "（内部步长的 1/%3）；输出帧时刻不变。")
                .arg(bisectedStepCount)
                .arg(dt / static_cast<double>(1 << deepestBisectionDepth), 0, 'g', 6)
                .arg(1 << deepestBisectionDepth));
    }

    // 断索时刻落在时程末端（生效时刻 t_r 需要一个完整步才能体现，已超出总时长）时不会被
    // 施加；此处显式告警，避免"设了断索却毫无响应"变成静默行为。
    if (!aborted && nextRuptureStage < ruptureStages.size()) {
        QStringList missedTimes;
        for (std::size_t i = nextRuptureStage; i < ruptureStages.size(); ++i) {
            missedTimes.push_back(QString::number(ruptureStages[i].time, 'g', 6));
        }
        result.warnings.push_back(
            QStringLiteral("断索：断裂时刻 %1s 落在时程末端（总时长 %2s、步长 %3s），"
                           "切断后已无剩余时间步可积分，未施加。请增大总时长或提前断裂时刻。")
                .arg(missedTimes.join(QStringLiteral("、")))
                .arg(options.totalTime, 0, 'g', 6)
                .arg(dt, 0, 'g', 6));
    }

    // 子节点 → 平动 dof 基址映射（按 BodyRecord.baseIndex），供后处理读取节点位移/速度/加速度。
    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.baseIndex + 2 >= dofNumber) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId > 0) {
                result.subnodeToDofBase[ownedId] = record.baseIndex;
            }
        }
    }

    if (surfaces) surfaces->summarize(result.warnings);
    if (impactSplits)
        result.warnings.push_back(QStringLiteral("连续碰撞检测在首次接触附近细分 %1 次，输出时刻不变。").arg(impactSplits));
    if (travelSplits)
        result.warnings.push_back(QStringLiteral("已按实体厚度与相对运动速度额外细分 %1 次，输出时刻不变。").arg(travelSplits));
    result.completed = !aborted && result.completedSteps == totalSteps;
    return result;
}

DynamicAnalysisResult DynamicAnalysisService::analyze(const SolverTables& tables,
                                                      const Vector& equilibriumState,
                                                      const DynamicAnalysisOptions& options,
                                                      const std::unordered_set<int>* stressRuptureCableIds,
                                                      FrameCoordinates* frameCoordinates) {
    if (options.robotDynamics["slidingInterface"].toObject()["mode"] == "cycle")
        throw std::invalid_argument("旧版专用循环已停用。请用驱动模拟中的支座位移重新定义工况。");
    if (options.analysisType == "driven" && options.robotDynamics.value("quasiStatic").toBool()) {
        const auto overrides = options.robotDynamics.value("motorOverrides");
        if (options.useJointMotors && !overrides.isUndefined()) {
            if (!overrides.isArray())
                throw std::invalid_argument("motorOverrides must be an array of joint motor settings.");
            if (!overrides.toArray().isEmpty()) {
                auto adjusted = tables;
                applyMotorOverrides(adjusted, overrides.toArray());
                return analyzeDriveEquilibrium(adjusted, equilibriumState, options, frameCoordinates);
            }
        }
        return analyzeDriveEquilibrium(tables, equilibriumState, options, frameCoordinates);
    }
    return integrateTimeHistory(tables, equilibriumState, options, stressRuptureCableIds,
                                nullptr, nullptr, frameCoordinates);
}

DynamicAnalysisResult DynamicAnalysisService::analyze(const SolverTables& tables,
        const Vector& initial, const DynamicAnalysisOptions& options,const DriveTimePath& path) {
    return integrateTimeHistory(tables,initial,options,nullptr,nullptr,&path);
}

DynamicAnalysisResult differentiateCableTrajectory(const SolverTables& tables,
        const Vector& initial, const DynamicAnalysisOptions& options,
        const CableTrajectoryDerivative& derivative) {
    return integrateTimeHistory(tables, initial, options, nullptr, &derivative);
}

bool DynamicAnalysisService::buildFrictionFrameRowMap(
    const DynamicAnalysisResult& result,
    const SolverTables& tables,
    std::vector<int>* elementTableRows,
    QString* errorMessage) {
    if (errorMessage) {
        errorMessage->clear();
    }
    const auto fail = [&](const QString& message) {
        if (errorMessage) {
            *errorMessage = message;
        }
        if (elementTableRows) {
            elementTableRows->clear();
        }
        return false;
    };
    if (!elementTableRows) {
        return fail(QStringLiteral("连续索摩擦后处理：输出行映射为空。"));
    }
    elementTableRows->clear();
    if (result.frictionSegmentElementIds.empty()) {
        return true;
    }
    const int lineCount = static_cast<int>(tables.lineElementIds.size());
    const int lineRowOffset = static_cast<int>(tables.elementTable.rows()) - lineCount;
    if (lineRowOffset < 0 || tables.elementTable.cols() <= 4) {
        return fail(QStringLiteral("连续索摩擦后处理：单元表布局无效。"));
    }
    std::unordered_map<int, int> rowByElementId;
    rowByElementId.reserve(tables.lineElementIds.size());
    for (int index = 0; index < lineCount; ++index) {
        const int elementId = tables.lineElementIds[static_cast<std::size_t>(index)];
        if (elementId <= 0 || !rowByElementId.emplace(elementId, lineRowOffset + index).second) {
            return fail(QStringLiteral("连续索摩擦后处理：线单元 id 无效或重复。"));
        }
    }
    elementTableRows->reserve(result.frictionSegmentElementIds.size());
    std::unordered_set<int> seenSegmentIds;
    for (int elementId : result.frictionSegmentElementIds) {
        const auto rowIt = rowByElementId.find(elementId);
        if (elementId <= 0 || !seenSegmentIds.insert(elementId).second
            || rowIt == rowByElementId.end()) {
            return fail(QStringLiteral("连续索摩擦后处理：找不到摩擦索段单元 %1。")
                            .arg(elementId));
        }
        elementTableRows->push_back(rowIt->second);
    }
    return true;
}

bool DynamicAnalysisService::applyFrictionFrameRestLengths(
    const std::vector<int>& elementTableRows,
    const DynamicStepState& step,
    SolverTables* frameTables,
    QString* errorMessage) {
    if (errorMessage) {
        errorMessage->clear();
    }
    const auto fail = [&](const QString& message) {
        if (errorMessage) {
            *errorMessage = message;
        }
        return false;
    };
    if (!frameTables) {
        return fail(QStringLiteral("连续索摩擦后处理：帧单元表为空。"));
    }
    if (elementTableRows.empty() && step.frictionSegmentRestLengths.empty()) {
        return true;
    }
    if (elementTableRows.size() != step.frictionSegmentRestLengths.size()) {
        return fail(QStringLiteral("连续索摩擦后处理：第 %1 帧的索段原长数量不匹配（%2/%3）。")
                        .arg(step.index)
                        .arg(step.frictionSegmentRestLengths.size())
                        .arg(elementTableRows.size()));
    }
    if (frameTables->elementTable.cols() <= 4) {
        return fail(QStringLiteral("连续索摩擦后处理：帧单元表缺少原长列。"));
    }
    for (std::size_t index = 0; index < elementTableRows.size(); ++index) {
        const int row = elementTableRows[index];
        const double restLength = step.frictionSegmentRestLengths[index];
        if (row < 0 || row >= frameTables->elementTable.rows()
            || !std::isfinite(restLength) || restLength <= 1.0e-12) {
            return fail(QStringLiteral("连续索摩擦后处理：第 %1 帧第 %2 个索段的原长或行号无效。")
                            .arg(step.index)
                            .arg(index + 1));
        }
        frameTables->elementTable(row, 4) = restLength;
    }
    return true;
}

} // namespace gt::analysis
