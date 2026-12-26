// 动力时程 × 地面接触回归测试（程序化建表，无需工程文件）：
//  ① 冻结 K0 的瑞雷刚度阻尼不得含地面罚刚度——静置质点上抛离地后应按真空抛体到达解析高度；
//  ② 切线刚度阻尼 + 模态标定：地面罚弹簧模态不参与标定，切线阻尼也不得在回弹时产生吸附力；
//     （点对点接触单元仍按结构刚度参与全局阻尼，见 --diagnose-point-contact 的 ①③）
//  ③ 动力任务对话框：静力起步且所选静力任务考虑了地面时，地面接触随之继承并锁定。
//  ④ 支座节点上的地面接触（法向被约束固定）不进时间步控制、不配阻尼、不报"退化"；
//  ⑤ 内部步 Newton 不收敛时自动二分缩步重试，结果与正常收敛一致；
//  ⑥ 二分到最细仍不收敛时，提示按内部步长受谁限制给出有效的处置建议。
// 运行：python tests/run_native_dynamic_ground_contact_tests.py（需先构建 general_tensegrity_native）。
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QTextStream>

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"

namespace {

constexpr double kGravity = 9.81;
constexpr double kMass = 10.0;
constexpr double kContactStiffness = 1.0e5; // 建模页默认
constexpr double kSmoothWidth = 1.0e-3;     // 建模页默认

void check(bool value, const std::string& message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}

double contactNormalForce(double z) {
    const double activation = -z;
    const double root = std::sqrt(activation * activation + kSmoothWidth * kSmoothWidth);
    const double penetration = 0.5 * (activation + root);
    return kContactStiffness * penetration * 0.5 * (1.0 + activation / root);
}

// 质点自重与光滑罚接触力平衡的静置高度（二分）。
double restingHeight() {
    double low = -0.1;
    double high = 0.0;
    for (int iter = 0; iter < 200; ++iter) {
        const double mid = 0.5 * (low + high);
        (contactNormalForce(mid) > kMass * kGravity ? low : high) = mid;
    }
    return 0.5 * (low + high);
}

// 若干 3-dof 质点静置地面，可选在相邻质点间连一根 type1 弹性单元（原长 = 初始间距，无预张力）。
gt::analysis::SolverTables makeParticleTables(const std::vector<gt::math::Vector3>& coords,
                                              double springAxialRigidity) {
    gt::analysis::SolverTables tables;
    const int count = static_cast<int>(coords.size());
    tables.nodeTable = gt::math::Matrix::Zero(count, 4);
    tables.loadTable = gt::math::Matrix::Zero(count, 4);
    tables.groundContactTable = gt::math::Matrix::Zero(count, 7);
    for (int node = 0; node < count; ++node) {
        const gt::math::Vector3& coord = coords[static_cast<std::size_t>(node)];
        for (int axis = 0; axis < 3; ++axis) {
            tables.nodeTable(node, axis) = coord(axis);
        }
        gt::analysis::BodyRecord record;
        record.nodeId = node + 1;
        record.solverType = 4;
        record.baseIndex = 3 * node;
        record.ownedSubnodeIds = {node + 1};
        record.activeSubnodeIds = {node + 1};
        record.solverNodeIds = {node + 1};
        record.initialOwnedCoords = {coord};
        record.initialActiveCoords = {coord};
        record.mass = kMass;
        tables.bodyRecords.push_back(record);
        tables.subnodeIdToSolverId[node + 1] = node + 1;
        tables.solverNodeToSubnodeId.push_back(node + 1);
        tables.referencedSubnodeIds.push_back(node + 1);

        tables.loadTable(node, 0) = node + 1;
        tables.loadTable(node, 3) = -kMass * kGravity;

        tables.groundContactTable(node, 0) = node + 1;
        tables.groundContactTable(node, 1) = node + 1;
        tables.groundContactTable(node, 3) = kContactStiffness;
        tables.groundContactTable(node, 5) = kSmoothWidth;
    }
    if (springAxialRigidity > 0.0 && count >= 2) {
        tables.elementTable = gt::math::Matrix::Zero(count - 1, 8);
        for (int row = 0; row + 1 < count; ++row) {
            // [0, type=1, EA, 0, L0, nodeCount=2, nodeA, nodeB]
            tables.elementTable(row, 1) = 1.0;
            tables.elementTable(row, 2) = springAxialRigidity;
            tables.elementTable(row, 4) =
                (coords[static_cast<std::size_t>(row + 1)] - coords[static_cast<std::size_t>(row)])
                    .norm();
            tables.elementTable(row, 5) = 2.0;
            tables.elementTable(row, 6) = row + 1;
            tables.elementTable(row, 7) = row + 2;
            tables.modelElementIds.push_back(101 + row);
            tables.lineElementIds.push_back(101 + row);
        }
    }
    return tables;
}

gt::math::Vector stateFromCoords(const std::vector<gt::math::Vector3>& coords) {
    gt::math::Vector state = gt::math::Vector::Zero(3 * static_cast<int>(coords.size()));
    for (std::size_t node = 0; node < coords.size(); ++node) {
        state.segment<3>(3 * static_cast<int>(node)) = coords[node];
    }
    return state;
}

gt::analysis::DynamicAnalysisOptions bounceOptions(double totalTime,
                                                   int particleCount,
                                                   double verticalVelocity) {
    gt::analysis::DynamicAnalysisOptions options;
    options.analysisType = QStringLiteral("impact");
    options.totalTime = totalTime;
    options.timeStep = 1.0e-4;
    options.massModel = QStringLiteral("lumped");
    options.dampingRatio = 0.0;
    options.outputEveryNSteps = 1;
    options.initialCondition.rawVelocity = gt::math::Vector::Zero(3 * particleCount);
    for (int node = 0; node < particleCount; ++node) {
        options.initialCondition.rawVelocity(3 * node + 2) = verticalVelocity;
    }
    return options;
}

bool hasWarningContaining(const gt::analysis::DynamicAnalysisResult& result, const QString& text) {
    return std::any_of(result.warnings.begin(), result.warnings.end(),
                       [&text](const QString& warning) { return warning.contains(text); });
}

// ① 冻结 K0 瑞雷：βK 只作用于结构刚度。质点从静置态以 2 m/s 上抛，离地后为真空抛体。
void testFrozenRayleighIgnoresGroundPenalty(QTextStream& out) {
    const double z0 = restingHeight();
    const std::vector<gt::math::Vector3> coords = {gt::math::Vector3(0.0, 0.0, z0)};
    gt::analysis::DynamicAnalysisOptions options = bounceOptions(0.5, 1, 2.0);
    options.rayleighBetaK = 4.0e-4;
    const gt::analysis::DynamicAnalysisResult result = gt::analysis::DynamicAnalysisService::analyze(
        makeParticleTables(coords, 0.0), stateFromCoords(coords), options);
    check(result.completed && !result.steps.empty(), "frozen Rayleigh lift-off run failed");
    double apex = -std::numeric_limits<double>::infinity();
    for (const gt::analysis::DynamicStepState& step : result.steps) {
        apex = std::max(apex, step.displacement(2));
    }
    const double rise = apex - z0;
    const double analytic = 2.0 * 2.0 / (2.0 * kGravity);
    out << "frozen_rayleigh_liftoff,rise," << rise << ",analytic," << analytic << Qt::endl;
    // 修复前接触点离地后仍挂着 βK·k 的阻尼器，只能升到解析高度的 ~68%。
    check(std::abs(rise / analytic - 1.0) < 0.02,
          "ground penalty stiffness leaked into Rayleigh damping (lift-off apex too low)");
}

// ② 切线刚度阻尼 + 模态标定：两质点由水平弹性单元相连并同时以 1 m/s 落地。
//    结构模态只有轴向伸缩；竖向弹跳/摇摆是地面罚弹簧模态，不得参与标定，
//    切线阻尼也不得含地面罚刚度（否则回弹时地面会把质点往下拽）。
void testTangentDampingHasNoGroundAdhesion(QTextStream& out) {
    const double z0 = restingHeight();
    const std::vector<gt::math::Vector3> coords = {gt::math::Vector3(0.0, 0.0, z0),
                                                   gt::math::Vector3(1.0, 0.0, z0)};
    gt::analysis::DynamicAnalysisOptions options = bounceOptions(0.25, 2, -1.0);
    options.dampingRatio = 0.3;
    options.dampingModel = QStringLiteral("stiffness");
    const gt::analysis::DynamicAnalysisResult result = gt::analysis::DynamicAnalysisService::analyze(
        makeParticleTables(coords, 1.0e3), stateFromCoords(coords), options);
    check(result.completed && !result.steps.empty(), "tangent damping bounce run failed");
    check(hasWarningContaining(result, QStringLiteral("以地面接触罚弹簧变形为主的模态")),
          "contact-dominated modes were not excluded from damping calibration");
    check(hasWarningContaining(result, QStringLiteral("切线刚度阻尼")),
          "structural mode should still calibrate tangent stiffness damping");

    double minGroundForce = std::numeric_limits<double>::infinity();
    double maxReboundVelocity = 0.0;
    for (const gt::analysis::DynamicStepState& step : result.steps) {
        for (int node = 0; node < 2; ++node) {
            const double z = step.displacement(3 * node + 2);
            if (z < 0.0) {
                // 竖向只受自重与地面（弹性单元水平、无预张力）：地面力 = m(a_z + g)。
                minGroundForce = std::min(minGroundForce,
                                          kMass * (step.acceleration(3 * node + 2) + kGravity));
            }
            maxReboundVelocity = std::max(maxReboundVelocity, step.velocity(3 * node + 2));
        }
    }
    out << "tangent_damping_bounce,minGroundForce," << minGroundForce << ",maxReboundVelocity,"
        << maxReboundVelocity << Qt::endl;
    // 修复前 βK·k 的双边阻尼让地面在回弹段对质点施加数百牛的拉力且几乎不回弹。
    check(minGroundForce > -1.0e-3 * kMass * kGravity, "ground pulls the particle (adhesion)");
    check(maxReboundVelocity > 0.9, "global damping still dissipates the contact bounce");
}

// 单边 Kelvin-Voigt 正碰（提前脱离）的解析恢复系数。
double analyticRestitution(double dampingRatio) {
    return std::exp(-dampingRatio * (M_PI - 2.0 * std::asin(dampingRatio))
                    / std::sqrt(1.0 - dampingRatio * dampingRatio));
}

// 无重力的竖直落地：质点在 z=0.002 处以 1 m/s 下落，接触为硬罚弹簧。
gt::analysis::SolverTables stiffDropTables(double contactStiffness) {
    const std::vector<gt::math::Vector3> coords = {gt::math::Vector3(0.0, 0.0, 0.002)};
    gt::analysis::SolverTables tables = makeParticleTables(coords, 0.0);
    tables.loadTable(0, 3) = 0.0;
    tables.groundContactTable(0, 3) = contactStiffness;
    tables.groundContactTable(0, 5) = 1.0e-6;
    return tables;
}

gt::analysis::DynamicAnalysisOptions stiffDropOptions() {
    gt::analysis::DynamicAnalysisOptions options = bounceOptions(0.02, 1, -1.0);
    options.timeStep = 1.0e-2;
    return options;
}

// ④ 支座节点三向固定且恰在地面上，另一质点带地面阻尼比落地。支座节点的地面接触法向被
//    约束锁死：约束 KKT 投影的柔度只剩舍入残差，不能当成"退化"告警，也不能换算出巨大阻尼。
void testSupportedNodeContactExcluded(QTextStream& out) {
    constexpr double kDampingRatio = 0.2;
    const std::vector<gt::math::Vector3> coords = {gt::math::Vector3(0.0, 0.0, 0.0),
                                                   gt::math::Vector3(1.0, 0.0, 0.002)};
    gt::analysis::SolverTables tables = makeParticleTables(coords, 0.0);
    tables.loadTable.col(3).setZero();
    for (int row = 0; row < 2; ++row) {
        tables.groundContactTable(row, 5) = 1.0e-6;
        tables.groundContactTable(row, 6) = kDampingRatio;
    }
    tables.constraintTable = gt::math::Matrix::Zero(3, 5);
    for (int axis = 0; axis < 3; ++axis) {
        // [constraintId, nodeCount=1, solverNode, dof(1..3), 目标坐标]
        tables.constraintTable(axis, 0) = axis + 1;
        tables.constraintTable(axis, 1) = 1.0;
        tables.constraintTable(axis, 2) = 1.0;
        tables.constraintTable(axis, 3) = axis + 1;
    }
    gt::analysis::DynamicAnalysisOptions options = bounceOptions(0.08, 2, 0.0);
    options.initialCondition.rawVelocity(5) = -1.0;
    const gt::analysis::DynamicAnalysisResult result = gt::analysis::DynamicAnalysisService::analyze(
        tables, gt::math::Vector(), options);
    check(result.completed && !result.steps.empty(), "supported-node ground contact run failed");
    const double expectedDt = 2.0 * M_PI / std::sqrt(kContactStiffness / kMass) / 40.0;
    const double dtError = std::abs(result.recommendedContactTimeStep / expectedDt - 1.0);
    const double restitution = result.steps.back().velocity(5);
    out << "supported_node_contact,dtRecommended," << result.recommendedContactTimeStep
        << ",analytic," << expectedDt << ",restitution," << restitution << ",analytic,"
        << analyticRestitution(kDampingRatio) << Qt::endl;
    check(!hasWarningContaining(result, QStringLiteral("退化")),
          "a contact fixed by supports must not be reported as degenerate");
    check(hasWarningContaining(result, QStringLiteral("共 1 个接触点启用")),
          "only the free node may get normal contact damping");
    check(dtError < 1.0e-6, "the free node must still control the contact time step");
    check(std::abs(restitution - analyticRestitution(kDampingRatio)) < 0.02,
          "free node restitution does not match the contact damping ratio");
}

// ⑤ 每步只许 1 次 Newton 迭代：接触步按内部步长必然不收敛，二分缩步后预测足够准而收敛。
//    修复前第一次触地即中止；修复后应完成全程，弹性回弹速度与常规迭代次数的结果一致。
void testNonConvergedStepBisects(QTextStream& out) {
    gt::analysis::DynamicAnalysisOptions options = stiffDropOptions();
    const gt::analysis::DynamicAnalysisResult baseline = gt::analysis::DynamicAnalysisService::analyze(
        stiffDropTables(1.0e8), gt::math::Vector(), options);
    options.maxNewtonIterations = 1;
    const gt::analysis::DynamicAnalysisResult result = gt::analysis::DynamicAnalysisService::analyze(
        stiffDropTables(1.0e8), gt::math::Vector(), options);
    check(baseline.completed && !baseline.steps.empty(), "stiff drop baseline run failed");
    check(result.completed && !result.steps.empty(),
          "a non-converged contact step must be retried with bisected steps");
    const double rebound = result.steps.back().velocity(2);
    const double baselineRebound = baseline.steps.back().velocity(2);
    out << "nonconverged_step_bisection,substeps," << result.contactSubsteps << ",rebound,"
        << rebound << ",baselineRebound," << baselineRebound << Qt::endl;
    check(result.contactSubsteps > 1, "stiff drop should use automatic contact substeps");
    check(hasWarningContaining(result, QStringLiteral("自动缩步")),
          "bisected steps must be reported");
    check(std::abs(rebound - baselineRebound) < 1.0e-3 && std::abs(rebound - 1.0) < 2.0e-3,
          "bisected integration changed the elastic rebound");
}

// ⑥ 以非有限外载制造任何步长都无法收敛的步：内部步长已贴着接触精度建议时，提示须指向
//    "每接触周期最少步数"而不是减小 dt；关闭自动子步时提示开启它。
void testUnrecoverableStepAdvice(QTextStream& out) {
    gt::analysis::SolverTables tables = stiffDropTables(1.0e8);
    tables.loadTable(0, 3) = std::numeric_limits<double>::quiet_NaN();
    gt::analysis::DynamicAnalysisOptions options = stiffDropOptions();
    const gt::analysis::DynamicAnalysisResult autoResult =
        gt::analysis::DynamicAnalysisService::analyze(tables, gt::math::Vector(), options);
    options.autoContactTimeStep = false;
    const gt::analysis::DynamicAnalysisResult manualResult =
        gt::analysis::DynamicAnalysisService::analyze(tables, gt::math::Vector(), options);
    out << "unrecoverable_step_advice,autoCompleted," << autoResult.completed
        << ",manualCompleted," << manualResult.completed << Qt::endl;
    check(!autoResult.completed && !manualResult.completed,
          "a step with non-finite loads cannot converge");
    check(hasWarningContaining(autoResult, QStringLiteral("二分缩步"))
              && hasWarningContaining(autoResult, QStringLiteral("每接触周期最少步数")),
          "with contact substeps active the advice must point to steps per contact period");
    check(!hasWarningContaining(autoResult, QStringLiteral("请减小时间步长 dt")),
          "reducing dt does not change a contact-limited internal step");
    check(hasWarningContaining(manualResult, QStringLiteral("请开启自动接触子步")),
          "with contact substeps disabled the advice must suggest enabling them");
}

QCheckBox* findGroundContactCheck(QWidget& dialog) {
    for (QCheckBox* box : dialog.findChildren<QCheckBox*>()) {
        if (box->text() == QStringLiteral("考虑地面接触")) {
            return box;
        }
    }
    throw std::runtime_error("ground contact checkbox not found");
}

QComboBox* findStaticTaskCombo(QWidget& dialog) {
    for (QComboBox* combo : dialog.findChildren<QComboBox*>()) {
        if (combo->count() == 2 && combo->itemData(0).toInt() == 1
            && combo->itemData(1).toInt() == 2) {
            return combo;
        }
    }
    throw std::runtime_error("static task combo not found");
}

// ③ 静力起步：所选静力任务考虑了地面 → 地面接触继承并锁定；否则（或当前状态起步）可自由勾选。
void testDialogInheritsStaticGroundContact(QTextStream& out) {
    const std::vector<DynamicAnalysisTaskDialog::StaticTaskOption> staticTasks = {
        {1, QStringLiteral("静力-地面"), true}, {2, QStringLiteral("静力-支座"), false}};
    const auto openDialog = [&](int baseStaticTaskId, bool startFromCurrentState) {
        auto dialog = std::make_unique<DynamicAnalysisTaskDialog>();
        dialog->setStaticTaskOptions(staticTasks);
        gt::analysis::AnalysisTask task = gt::analysis::makeDynamicTask(10);
        task.dynamicOptions.baseStaticTaskId = baseStaticTaskId;
        task.dynamicOptions.startFromCurrentState = startFromCurrentState;
        task.dynamicOptions.considerGroundContact = false;
        dialog->setTask(task);
        return dialog;
    };

    {
        auto dialog = openDialog(1, false);
        QCheckBox* ground = findGroundContactCheck(*dialog);
        check(ground->isChecked() && !ground->isEnabled(),
              "ground contact must be inherited and locked from the static task");
        check(dialog->resultTask().dynamicOptions.considerGroundContact,
              "inherited ground contact must be saved into the dynamic task");
        findStaticTaskCombo(*dialog)->setCurrentIndex(1);
        check(ground->isEnabled(), "switching to a static task without ground must unlock it");
    }
    {
        auto dialog = openDialog(2, false);
        QCheckBox* ground = findGroundContactCheck(*dialog);
        check(!ground->isChecked() && ground->isEnabled(),
              "a static task without ground must not force ground contact");
        findStaticTaskCombo(*dialog)->setCurrentIndex(0);
        check(ground->isChecked() && !ground->isEnabled(),
              "selecting a grounded static task must inherit ground contact");
    }
    {
        auto dialog = openDialog(1, true);
        QCheckBox* ground = findGroundContactCheck(*dialog);
        check(!ground->isChecked() && ground->isEnabled(),
              "current-state start must not inherit ground contact");
    }
    out << "dialog_ground_contact_inheritance,OK" << Qt::endl;
}

void testContactFrictionLaw(QTextStream& out) {
    using gt::analysis::CasadiEquilibriumSystemBuilder;
    using gt::math::Vector;
    auto t=makeParticleTables({gt::math::Vector3::Zero()},0.);
    t.groundContactTable(0,3)=80000.;
    t.groundContactTable(0,5)=.0003;
    const auto damping=Vector::Constant(1,467.63445647);
    auto friction=CasadiEquilibriumSystemBuilder::buildGroundFriction(t,damping);
    Vector q=Vector::Zero(3), v=Vector::Zero(3), zero=Vector::Zero(3), f;
    q[2]=-.001183;
    v << 0.,1.149,.21;
    const std::array<double,7> instant{0.,0.,0.,0.,0.,.65,.05};
    friction.evaluate(q,zero,v,zero,instant,&f,nullptr);
    check(f.norm()==0., "no compressive reaction must imply no friction");
    q[2]=0.;
    v << 1.,0.,-.2;
    gt::math::SparseMatrix jac;
    friction.evaluate(q,zero,v,zero,instant,&f,&jac);
    const double normal=6.+.25*467.63445647*.2;
    check(std::abs(f[0]+.65*normal/std::hypot(1.,.05))<1.e-8 && f.dot(v)<0.,
          "friction must use the damped positive reaction");
    Vector fp,fm;
    Vector dx=Vector::Zero(3); dx[2]=1.e-9;
    friction.evaluate(q+dx,zero,v,zero,instant,&fp,nullptr);
    friction.evaluate(q-dx,zero,v,zero,instant,&fm,nullptr);
    check(((fp-fm)/2.e-9-jac.col(2)).norm()<.001,"incorrect contact tangent");
    auto anchor=CasadiEquilibriumSystemBuilder::buildGroundFriction(t,damping,true,.8);
    const std::array<double,7> step{0.,0.,0.,.0005,.0005,.65,.05};
    v << .005,0.,0.;
    anchor.evaluate(q,zero,v,zero,step,&f,nullptr);
    anchor.evaluate(q,zero,v,zero,step,&fp,nullptr);
    check(std::abs(f[0]+.2)<1.e-10 && fp.isApprox(f),"rejected trial updated the stick state");
    anchor.commit(q,zero,v,zero,step);
    anchor.evaluate(q,zero,zero,zero,instant,&fp,nullptr);
    check(fp.isApprox(f),"committed static friction did not survive zero speed");
    v << 0.,0.,1.;
    anchor.commit(q,zero,v,zero,step);
    anchor.evaluate(q,zero,zero,zero,instant,&fp,nullptr);
    check(fp.norm()==0.,"lift-off did not clear the tangent anchor");

    t=makeParticleTables({gt::math::Vector3::Zero(),gt::math::Vector3(0.,0.,1.)},0.);
    t.groundContactTable.resize(0,7);
    t.contactPairTable.resize(1,9);
    t.contactPairTable << 1,2,3,1.01,1000.,0.,.00001,1.,.5;
    friction=CasadiEquilibriumSystemBuilder::buildGroundFriction(t,Vector::Constant(1,5.));
    q=Vector::Zero(6);q[5]=1.;
    zero=Vector::Zero(6);v=zero;v[0]=.2;
    friction.evaluate(q,zero,v,zero,instant,&f,nullptr);
    check(f[0]<0. && (f.head(3)+f.tail(3)).norm()<1.e-10,"explicit pair lost action/reaction");
    t.contactPairTable(0,7)=-1.;
    check(!CasadiEquilibriumSystemBuilder::buildGroundFriction(t).evaluate,
          "adhesion must not produce compressive dry friction");
    out << "contact_friction_law,OK" << Qt::endl;
}

} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTextStream out(stdout);
    bool pass = true;
    for (void (*test)(QTextStream&) : {testContactFrictionLaw,
                                       testFrozenRayleighIgnoresGroundPenalty,
                                       testTangentDampingHasNoGroundAdhesion,
                                       testDialogInheritsStaticGroundContact,
                                       testSupportedNodeContactExcluded,
                                       testNonConvergedStepBisects,
                                       testUnrecoverableStepAdvice}) {
        try {
            test(out);
        } catch (const std::exception& ex) {
            out << "FAIL " << ex.what() << Qt::endl;
            pass = false;
        }
    }
    out << "RESULT," << (pass ? "PASS" : "FAIL") << Qt::endl;
    return pass ? 0 : 1;
}
